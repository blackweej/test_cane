/* 코어1 메인 루프 (명세 §5.1 sched). 세션 1: 상시 계층(F1·F2 감지, 촉각 중재, 모드, 고장). 세션 2: F3 길찾기(f1_nav),
 * 포인터(out_arb → ptr_drv), BLE(ble_svc).
 * 한 바퀴의 순서:
 *   0. 20 ms 틱: 밀린 틱을 하나씩 모두, 각자의 명목 시각 k·SYS.TICK으로(§2.3).
 *      [해석, §13 #52] §5.1은 틱을 거리 사건 뒤에 두었지만 바퀴 맨 앞으로 옮겼다. 그래야 재생이 "루프 시각 N의 입력
 *      레코드(ALIGN·CORE·BTN, t = N)보다 명목 시각 ≤ N인 틱이 먼저"라는 규칙 하나로 실기와 같은 순서를 만든다(§12.3).
 *      틱 처리는 수십 µs라 거리 사건 지연에 거의 영향이 없다. F1 경보 시작은 틱을 기다리지 않는다(사건 처리 안에서 바로).
 *   1. 코어0 사건 큐(STILL, EPOCH, MOVING, TURN, IMU_FAULT) → CORE 레코드 → f4_pipe·mode_mgr·fault_mgr.
 *   2. 거리 사건: us_seq 끝난 바퀴 → US 레코드 + f4_pipe, ToF 프레임 → TOF 레코드 + f4_pipe. 자세가 덮인 사건부터 처리(§3.3).
 *   3. 코어0 IMU 로그 큐 → IMU 레코드(버퍼가 차면 먼저 버림).
 *   4. 버튼(짧게 → 측정 요청, 길게 → 페어링 창), BLE(받은 쓰기 → BLE_IN 레코드 → f1_nav, 사건·주기 송신), UART 수신, 킵얼라이브.
 *      f1_nav는 0의 틱에서(명목 시각), 포인터 요청은 out_arb_step에서 구동한다.
 *   5. 1 s 통계 (CFG·S1INIT는 포트가 열릴 때 바퀴 맨 앞에서), USB 처리와 로그 송신.
 * 초기화 순서: 전원 스위치 → ToF(펌웨어 적재, 수백 ms) → 초음파 PIO 준비 → BLE(무선 칩 펌웨어 적재) → USB 연결 →
 *   진동·중재·모드·판정·포인터 → 초음파 발사 시작 → 코어0에 준비 알림.
 *   USB를 ToF·BLE 다음에 붙이는 이유: 긴 적재 동안 tud_task를 못 불러 열거가 실패하지 않게.
 *   BLE를 초음파 다음에 두는 이유: cyw43 드라이버가 빈 PIO 상태기계를 잡는다(us_seq는 pio0 SM0–2를 고정으로 쓴다).
 *   발사 시작(us_seq_start)은 맨 끝: 적재 동안 결과를 못 꺼내면 거리와 시각의 짝이 밀린다(§13 #55, 2026-11-23 실측).
 *   포인터는 fault_mgr_init 뒤(엔코더 이상이면 FAULT 0x0B를 그 위에 낸다). */
#include "core1_main.h"

#include "ble_svc.h"
#include "button.h"
#include "cfg_stat.h"
#include "core_shared.h"
#include "dist_tof.h"
#include "dist_us.h"
#include "dist_pipe.h"
#include "f1_nav.h"
#include "f4_pipe.h"
#include "fault_mgr.h"
#include "log_frame.h"
#include "mode_mgr.h"
#include "out_arb.h"
#include "params.h"
#include "pico/time.h"
#include "pwr_sw.h"
#include "rec.h"
#include "f3_coord.h"
#include "f5_ref.h"
#include "pi_hw.h"
#include "pi_power.h"
#include "uart_link.h"
#include "us_seq.h"
#include "vib_gpio.h"
#if CANE_LOG_USB
#include "tusb.h"
#endif

/* 한 바퀴에 비우는 IMU 표본 상한(배열 크기 아님, 루프 공정성): 큐 칸 수의 1/4 */
#define IMU_DRAIN_PER_LOOP (IMU_LOG_Q_CAP / 4)

static void drain_imu(void) {
    imu_log_entry_t e;
    for (int i = 0; i < IMU_DRAIN_PER_LOOP && imu_log_q_pop(&g_imu_log_q, &e); i++) {
        uint8_t p[LOG_IMU_PAYLOAD_LEN];
        size_t n = log_imu_payload(p, e.raw.gyro, e.raw.accel, e.raw.chip_ts, e.raw.flags);
        rec_put_imu(e.t_read, p, n);
    }
}

/* 코어0 메시지 원문을 CORE 레코드로(t = 루프 시각, 재생 입력) */
static void log_core(const c0_msg_t *m, uint64_t now) {
    uint8_t p[LOG_CORE_STILL_LEN];
    size_t n = 0;
    switch (m->type) {
        case C0_STILL:
            n = log_core_still(p, m->epoch, m->t, m->qc, m->bg, m->f, m->len_s);
            break;
        case C0_EPOCH:
            n = log_core_epoch(p, m->epoch, m->t, m->qc);
            break;
        case C0_MOVING:
            n = log_core_moving(p, m->t);
            break;
        case C0_TURN:
            n = log_core_turn(p, m->t, m->psi, m->T_sw, m->Psi);
            break;
        case C0_IMU_FAULT:
            n = log_core_imu_fault(p, m->t, m->code);
            break;
        default:
            return;
    }
    rec_put(now, LK_CORE, p, n);
}

static void handle_core0(uint64_t now) {
    c0_msg_t m;
    while (c0_msg_q_pop(&g_c0_msg_q, &m)) {
        log_core(&m, now);
        f4_pipe_core_msg(&m, now);   /* q_C·COLD 해제·TURN·IMU 무효를 먼저(모드 전이가 같은 정지를 보게) */
        if (m.type == C0_STILL) {
            f3_coord_still(&m);   /* g_B = f̄/‖f̄‖ (모드 전이가 측정을 시작하기 전에) */
            mode_mgr_event(MDE_STILL, now);
        }
        else if (m.type == C0_MOVING) mode_mgr_event(MDE_MOVING, now);
    }
}

void core1_main(void) {
    rec_init();
    uint64_t now = time_us_64();
    pwr_sw_init(now);
    button_init();
    pi_hw_init();
    uart_link_init();
#if CANE_LOG_WAIT_HOST && CANE_LOG_USB
    /* 재생 검증 빌드(시험 3 층 4): 기록 포트가 열린 뒤에야 판정을 시작해 로그가 초기화부터 담기게 한다(host/compare.py).
     * 센서 초기화보다 먼저 기다린다. 2026-11-29 실기: ToF를 측정 시작한 뒤 156 s 기다리는 동안 프레임을 읽지 않았더니
     * 그 뒤 INT·데이터 준비가 다시 오지 않았다(tof_int 0, FAULT 0x03). 원인은 확인하지 못했다(추정: 읽지 않은 프레임). */
    tusb_init();
    while (!rec_host_connected()) rec_pump();
#endif
    int tof_ok = dist_tof_init();
    dist_tof_stats_t ts;
    dist_tof_get_stats(&ts);
    int us_ok = us_seq_init();
    int ble_ok = ble_svc_init(time_us_64());
#if CANE_LOG_USB && !CANE_LOG_WAIT_HOST
    tusb_init();
#endif
    now = time_us_64();
    cfg_emit(now);
    vib_gpio_init();
    out_arb_init();
    now = time_us_64();
    mode_mgr_init(now);
    f4_pipe_init(now);
    f1_nav_init(now);
    fault_mgr_init(now);   /* 필수 키 null이면 FAULT(PARAM_MISSING) + HP_FAULT (규칙 3) */
    f3_coord_init();
    f5_ref_init();         /* 기준 문서는 RAM(저장은 세션 4): 부팅마다 비어 있고 앱이 연결 때 다시 보낸다 */
    pi_power_init(now);    /* Pi 전원 꺼짐에서 시작(EN 낮음은 pwr_sw_init) */
    int ptr_ok = out_arb_ptr_init(now);   /* 엔코더 이상이면 FAULT 0x0B(out_arb) */
    if (us_ok) us_ok = us_seq_start();
    stat_init_report(now, (int)g_core0_stats.imu_ok, g_core0_stats.spi_whoami, tof_ok, ts.init_status, us_ok, ptr_ok, ble_ok);
    if (!g_core0_stats.imu_ok) fault_raise(FAULT_IMU, now);   /* 부팅 때 IMU가 없으면 자세가 없다(F1 비상 경로) */
    g_core1_ready = 1;
    mode_mgr_event(MDE_INIT_DONE, now);   /* BOOT → STOP (HINT: 잠시 멈춰 주세요) */

    uint64_t t_tick = (now / (uint64_t)P_SYS_TICK_US + 1u) * (uint64_t)P_SYS_TICK_US;   /* 명목 시각 k·SYS.TICK */
    us_frame_t f;
    static dist_tof_frame_t tf;   /* 330 B: 스택(8 KB)에 두지 않는다 */
    for (;;) {
        now = time_us_64();
        /* 포트가 새로 열리면 그 기록의 첫 레코드가 CFG·S1INIT가 되게 다른 레코드보다 먼저 낸다 */
        if (rec_take_connect_event()) {
            cfg_emit(now);
            stat_init_emit(now);
        }
        while (t_tick <= now) {   /* 0. 틱 */
            f4_pipe_tick(t_tick, now);
            mode_mgr_tick(t_tick);
            f1_nav_tick(t_tick);
            pi_power_tick(t_tick);
            f3_coord_tick(t_tick);
            uart_link_tick(t_tick);
            out_arb_tick(t_tick, now);
            t_tick += (uint64_t)P_SYS_TICK_US;
        }
        out_arb_step(now);
        handle_core0(now);   /* 1 */
        while (us_seq_poll(&f)) {   /* 2 */
            /* ptr_active(FR-OUT-06): 트리거나 에코 하강이 서보 구동 구간 안 */
            uint8_t pa_d = (uint8_t)(out_arb_ptr_active(f.down.t_trig) || out_arb_ptr_active(f.down.t_fall));
            uint8_t pa_u = (uint8_t)(out_arb_ptr_active(f.up.t_trig) || out_arb_ptr_active(f.up.t_fall));
            us_sample_t d = us_down_sample(&f.down, pa_d), u = us_up_sample(&f.up, pa_u);
            dist_us_log(f.down.t_trig, &d);
            dist_usu_log(f.up.t_trig, &u);
            f4_pipe_us_sample(DP_US, f.down.t_trig, &d, now);
            f4_pipe_us_sample(DP_USU, f.up.t_trig, &u, now);
        }
        dist_tof_poll(now);
        if (dist_tof_take_frame(&tf)) f4_pipe_tof_frame(&tf, now);
        f4_pipe_poll(now);
        drain_imu();   /* 3 */
        int bev = button_poll(now);   /* 4 */
        if (bev == BTN_EV_SHORT) mode_mgr_event(MDE_BTN_SHORT, now);
        else if (bev == BTN_EV_LONG) ble_svc_pair_window(now);
        ble_svc_poll(now);
        uart_link_poll(now);
        pi_power_poll(now);
        f3_coord_poll(now);
        pwr_sw_tick(now);
        stat_tick(now);   /* 5 */
        rec_pump();
    }
}

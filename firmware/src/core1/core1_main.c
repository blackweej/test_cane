/* 코어1 메인 루프 (명세 §5.1 sched의 S1판). 판정은 없다(1단계 "원시 센서를 기록만 하는 펌웨어").
 *   1. 거리 사건: us_seq 끝난 바퀴 → dist_us·dist_usu US 레코드, ToF INT → TOF 레코드
 *   2. 코어0 IMU 로그 큐 → IMU 레코드(버퍼가 차면 먼저 버림)
 *   3. 버튼, UART 수신, 킵얼라이브
 *   4. 1 s 통계 (CFG·S1INIT는 포트가 열릴 때 바퀴 맨 앞에서)
 *   5. USB 처리(tud_task)와 로그 송신
 * 초기화 순서: 전원 스위치 → ToF(펌웨어 적재, 수백 ms) → USB 연결 → 초음파 순차 발사 시작 → 코어0에 준비 알림.
 *   USB를 ToF 다음에 붙이는 이유: ULD init 동안 tud_task를 못 불러 열거가 실패하지 않게. */
#include "core1_main.h"

#include "button.h"
#include "cfg_stat.h"
#include "core_shared.h"
#include "dist_tof.h"
#include "dist_us.h"
#include "log_frame.h"
#include "pico/time.h"
#include "pwr_sw.h"
#include "rec.h"
#include "uart_in.h"
#include "us_seq.h"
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

void core1_main(void) {
    rec_init();
    uint64_t now = time_us_64();
    pwr_sw_init(now);
    button_init();
    uart_in_init();
    int tof_ok = dist_tof_init();
    dist_tof_stats_t ts;
    dist_tof_get_stats(&ts);
#if CANE_LOG_USB
    tusb_init();
#endif
    now = time_us_64();
    cfg_emit(now);
    int us_ok = us_seq_init();
    stat_init_report(now, (int)g_core0_stats.imu_ok, g_core0_stats.spi_whoami, tof_ok, ts.init_status, us_ok);
    g_core1_ready = 1;

    us_frame_t f;
    for (;;) {
        now = time_us_64();
        /* 포트가 새로 열리면 그 기록의 첫 레코드가 CFG·S1INIT가 되게 다른 레코드보다 먼저 낸다 */
        if (rec_take_connect_event()) {
            cfg_emit(now);
            stat_init_emit(now);
        }
        while (us_seq_poll(&f)) {
            dist_us_log(&f);
            dist_usu_log(&f);
        }
        dist_tof_poll(now);
        drain_imu();
        button_poll(now);
        uart_in_poll(now);
        pwr_sw_tick(now);
        stat_tick(now);
        rec_pump();
    }
}

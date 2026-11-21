/* f4_pipe — F1 공중 장애물(명세 §6.1)의 코어1 접착층이자 거리 사건 처리 순서(§3.3)의 1–2단계. 판정은 algo/dist_pipe.c.
 *  1. 표본 시각: 초음파 (t_tx + t_rx)/2 − US.FIXED_DELAY/2(무에코면 트리거 시각), ToF INT − TOF.INT_DELAY − TOF.INT_T/2.
 *  2. 자세 조회(align). NOT_READY면 TIME.ALIGN_WAIT까지 미룬다. 받은 순서대로만 처리하므로 뒤 사건도 함께 기다린다
 *     (처리 순서가 재생과 같아야 한다). 넘으면 DROPPED. IMU 무효면 조회하지 않고 비상 경로(NOPOSE).
 * ALIGN 레코드(사건마다, t = 처리한 루프 시각)에 결과와 자세를 남겨, 재생이 같은 순서·같은 자세로 다시 판정한다(§12.3).
 * F1 상태는 사건 뒤(now = 루프 시각)와 20 ms 틱(명목 시각)마다 out_arb에 넘긴다(시작은 틱을 기다리지 않는다, §3.3).
 * I7: pi_power.h·ble_svc.h·f1_nav.h·f3_coord.h를 포함하지 않는다(check_includes). 코어1. */
#ifndef CANE_CORE1_F4_PIPE_H
#define CANE_CORE1_F4_PIPE_H

#include <stdint.h>

#include "core_shared.h"
#include "dist_tof.h"
#include "us_decode.h"

typedef struct {
    uint32_t ev[3];            /* 받은 사건(아래, 위, ToF) */
    uint32_t al_ok, al_waited, al_drop, al_nopose, pend_full;
    uint32_t al_wait_max_us;
    uint32_t epoch_gap;
} f4_pipe_stats_t;

void f4_pipe_init(uint64_t now);
/* 거리 사건 받기. 초음파는 해독한 표본(US 레코드와 같은 값, ch = DP_US | DP_USU, t_trig = 그 채널 트리거 = US 레코드 t).
 * 재생(host/replay)이 US·TOF 레코드에서 같은 입력을 만들어 같은 함수를 부른다 */
void f4_pipe_us_sample(uint8_t ch, uint64_t t_trig, const us_sample_t *s, uint64_t now);
void f4_pipe_tof_frame(const dist_tof_frame_t *fr, uint64_t now);
/* 대기 중 사건을 받은 순서대로 처리(루프마다) */
void f4_pipe_poll(uint64_t now);
/* 코어0 사건(core1_main이 CORE 레코드를 남긴 뒤 넘긴다) */
void f4_pipe_core_msg(const c0_msg_t *m, uint64_t now);
/* mode_mgr의 MDA_TP_RESET */
void f4_pipe_tp_reset(void);
/* 20 ms 틱. t_tick = 명목 시각 k·20 ms, now = 루프 시각(진동 구동용) */
void f4_pipe_tick(uint64_t t_tick, uint64_t now);
void f4_pipe_get_stats(f4_pipe_stats_t *out);
/* F3(f1_nav, 세션 2)가 읽는 진행 방위. 정해지지 않았으면 0 */
int f4_pipe_theta_center(float *theta);
/* F3 게이트의 추정기 COLD(dp_cold) */
int f4_pipe_cold(void);
/* F1 경보가 켜지거나 꺼질 때마다 seq가 1 는다. BLE 사건 0x01·0x02는 ble_svc가 이것을 읽어 보낸다(I7: 이 모듈은 BLE를 모른다) */
typedef struct {
    uint32_t seq;
    uint8_t active, ch_bits;   /* 켜짐, 채널 비트(bit0 아래 초음파, bit1 위 초음파, bit2 ToF) */
    uint16_t x_mm;             /* 켜질 때의 x_alarm [mm] */
} f4_f1_ev_t;
void f4_pipe_f1_ev(f4_f1_ev_t *out);

/* metrics(§9.3 0x03·0x04·0x05·0x0B)의 원천. 부팅 뒤 누적. ble_svc가 읽는다(I7: 이 모듈은 BLE를 모른다).
 * [해석] 비율의 분모는 모드 STOP·WALK의 20 ms 틱(센서가 연속으로 도는 동안). IDLE·ARM·MEAS·BOOT는 넣지 않는다 */
typedef struct {
    uint32_t ticks;                    /* STOP·WALK 틱 */
    uint32_t us_normal, tof_normal;    /* 그중 아래 초음파·ToF 지면 추정기가 NORMAL인 틱 (0x03) */
    uint32_t f2_unavail;               /* 그중 F2 감지 비가용 틱 (0x05) */
    uint32_t f1_on;                    /* F1 경보 시작 수 (0x04) */
    uint32_t f1_done;                  /* 끝난 경보 수 */
    uint64_t f1_on_us;                 /* 끝난 경보의 지속 합 [µs] */
    uint32_t usu_pings, usu_echo;      /* 위 초음파 표본, 그중 에코 있음 (0x0B) */
} f4_pipe_metrics_t;
void f4_pipe_get_metrics(f4_pipe_metrics_t *out);

/* F2 측정 CAPTURE_REQ(f3_coord, 세션 3)가 읽는 지면 상태와 자세. I7 방향: f3_coord가 이 헤더를 읽고, 이 모듈은 f3_coord를 모른다 */
typedef struct {
    uint8_t mode;        /* ge_mode_t */
    float m[3];          /* 판정에 쓰는 평면 m ({W}, gc_plane) */
    float sig_th, rho, h_ref;
} f4_ground_t;
void f4_pipe_ground(f4_ground_t *us, f4_ground_t *tof);
/* 마지막으로 자세 조회에 성공한 거리 사건의 자세 {B}→{W} (w, x, y, z). 없으면 0 */
int f4_pipe_last_pose(float q[4], uint64_t *t_s);

#endif

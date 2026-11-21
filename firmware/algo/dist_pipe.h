/* 거리 사건 하나의 처리 (명세 §3.3 3–11단계, §6.1 F1 판정, §6.2 F2 감지 판정). 순수 C11(규칙 13), now를 인자로.
 * 코어1 f4_pipe.c(F1)·f2_pipe.c(F2 감지)와 host/replay가 같은 입력으로 같은 함수를 부른다(재생 결정성, §12.3).
 * 1–2단계(표본 시각, 자세 조회)와 결과의 실행(out_arb, 고장, 로그 레코드)은 호출자 몫이다.
 * 입력의 비결정 요소는 자세(ALIGN 레코드에 싣는다)와 모드(CORE·BTN 레코드에서 다시 만든다)뿐이다.
 *
 * 순서(§3.3): epoch 맞춤(3) → 광선(4) → begin(5) → 표본마다 judge(6) → tof_cols(7, ToF) → F1 표본 양성(8)
 *   → F2 프레임 판정(9, ToF) → 표본마다 add(10) → solve·모드(11).  I3: add는 같은 사건의 judge 토큰만.
 *
 * epoch(I10, §3.3 3단계): 표본 epoch가 추정기 epoch보다 크면 사이의 q_C로 추정기를 돌린다. [해석] 반대로 표본이 더 오래된
 * epoch면(다른 채널 표본이 먼저 추정기를 올린 경우, 위 초음파가 ToF 추정기를 빌릴 때 생김) 표본 자세를 q_C로 올린다
 * (q ← q_C ⊗ q). q_C는 STILL·EPOCH 메시지에서 받아 DP_QC_HIST개 보관한다. 없으면 돌리지 않고 epoch_gap으로 센다.
 *
 * I7: Pi·폰 헤더를 포함하지 않는다(check_includes GUARDED). */
#ifndef CANE_ALGO_DIST_PIPE_H
#define CANE_ALGO_DIST_PIPE_H

#include <stdint.h>

#include "classify.h"
#include "f1_alarm.h"
#include "f2_detect.h"
#include "ground_est.h"
#include "quat.h"
#include "theta_ctr.h"
#include "tof_cols.h"

typedef enum { DP_US = F1_US, DP_USU = F1_USU, DP_TOF = F1_TOF } dp_ch_t;   /* ALIGN 사건 id의 채널 번호와 같다 */

#define DP_QC_HIST 8   /* 보관하는 q_C 수(배열 크기, 명세 §5.3 "최근 epoch의 q_C를 8개") */

typedef struct {
    quatf q;           /* 표본 시각의 자세 {B}→{W} (align) */
    uint16_t epoch;
} dp_pose_t;

typedef struct {
    uint64_t t_s;        /* 표본 시각 (§3.3 1단계) */
    uint8_t have_pose;   /* 0 = 자세 없음(IMU 무효 비상 경로, 또는 건강 판정만) */
    dp_pose_t pose;
    float r;             /* [m] (noecho면 쓰지 않음) */
    uint8_t noecho;
    uint8_t no_response; /* 위 초음파: 트리거 뒤 USU.ALIVE_T 안에 에코 핀이 안 오름 */
    uint8_t ptr_active;  /* 포인터 서보 구동 중: add하지 않음(FR-OUT-06) */
} dp_us_in_t;

typedef struct {
    uint64_t t_s;
    uint8_t have_pose;
    dp_pose_t pose;
    uint16_t dist_mm[TC_ZONES], sigma_mm[TC_ZONES];
    uint8_t status[TC_ZONES];
    uint8_t ptr_active;
} dp_tof_in_t;

typedef struct {
    uint8_t ch;                              /* dp_ch_t */
    uint8_t n;                               /* 표본 수 */
    uint8_t cls[TC_ZONES], pos[TC_ZONES];    /* judge 분류, F1 양성 (DECISION 레코드) */
    uint8_t est_changed, est_prev, est_mode; /* 이 사건 채널 추정기의 모드 전이 (EVT 출처 2·3) */
    uint8_t mount_on, mount_off;             /* 채널 불일치(FAULT 0x06) 섬·풀림 */
    uint8_t f2_run;                          /* F2 판정을 했다(ToF, 전제 충족) */
    uint8_t shift;                           /* tof_cols SHIFT 프레임 */
    f2_dec_t f2d;
    f2_out_t f2;
    uint16_t epoch_gap;                      /* q_C가 없어 돌리지 못한 epoch 수 */
} dp_out_t;

typedef struct {
    ge_chan_t us, tof;
    uint16_t ep_us, ep_tof;            /* 각 추정기가 놓인 epoch */
    quatf qc[DP_QC_HIST];
    uint16_t qc_ep[DP_QC_HIST];
    uint8_t qc_have[DP_QC_HIST];
    f1_t f1;
    f1_health_t h;
    f2_t f2;
    thc_t thc;
    float T_sw;                        /* 마지막 TURN의 T̂_sw [s] (없으면 0) */
    uint8_t imu_fail;
    uint64_t mount_since;
    uint8_t mount_latched;
    float psi_prev;                    /* 고착 판정용 요 속도(초음파 표본 자세의 ψ 차분) */
    uint64_t t_psi_prev;
    uint8_t have_psi;
    uint32_t epoch_gap;
    /* 장착(레지스트리 MNT.*, dp_init에서 단위로) */
    float e_us[3], t_us[3], e_usu[3], t_usu[3], t_tof[3];
    float tof_dir[TC_ZONES][3];        /* R_ToF·d_ij ({B}) */
    /* ToF 사건 작업 공간(코어1 스택 8 KB에 두지 않는다) */
    cl_sample_t s[TC_ZONES];
    cl_out_t jo[TC_ZONES];
    ge_tok_t tok[TC_ZONES];
    tc_frame_t fr;
} dp_t;

void dp_init(dp_t *p, uint64_t now);

/* ── 코어0 사건 (CORE 레코드) ── */
/* STILL·EPOCH: 새 epoch의 q_C (w, x, y, z) 보관 */
void dp_epoch(dp_t *p, uint16_t epoch, const float qc[4]);
/* STILL: 추정기 COLD 해제(§5.5 "COLD = 부팅 ~ 첫 STILL"), IMU 무효 뒤 다시 시작 */
void dp_still(dp_t *p);
void dp_turn(dp_t *p, uint64_t t, float psi, float T_sw);
/* STOP → WALK 등(MDA_TP_RESET) */
void dp_tp_reset(dp_t *p);
/* IMU 무효(§6.1 고장): 자세가 없으므로 지면 모델을 버린다(두 추정기 COLD, 다음 STILL까지) */
void dp_imu_fault(dp_t *p, int on);

/* ── 거리 사건 (§3.3). mode = md_mode_t ── */
void dp_us_down(dp_t *p, const dp_us_in_t *in, int mode, dp_out_t *o);
void dp_us_up(dp_t *p, const dp_us_in_t *in, int mode, dp_out_t *o);
void dp_tof(dp_t *p, const dp_tof_in_t *in, int mode, dp_out_t *o);

/* ── F1 상태 ── 사건 뒤(now = 처리 시각)와 20 ms 틱(now = 명목 시각 k·20 ms)마다 */
void dp_f1_update(dp_t *p, uint64_t now, int mode, f1_out_t *out);
/* 20 ms 틱: 채널 무효. IDLE에서는 핑·프레임 없음 판정을 멈춘다(센서를 끄거나 단발로 쓴다) */
void dp_health_tick(dp_t *p, uint64_t now, int mode, f1_health_ev_t *ev);
/* f1_nav(세션 2)와 로그가 읽는 θ_center. 정해지지 않았으면 0 반환 */
int dp_theta_center(const dp_t *p, float *theta);
/* F3 게이트의 "추정기 COLD"(§6.4): 부팅 ~ 첫 STILL, IMU 무효 뒤 다음 STILL까지(두 추정기의 warm이 없다) */
int dp_cold(const dp_t *p);

#endif

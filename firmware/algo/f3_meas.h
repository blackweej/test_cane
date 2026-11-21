/* F2 측정 순서 (명세 §6.5 시퀀스와 RESULT 상태 표, 최종 v3 §5.2.2). 순수 C11(규칙 13), now를 인자로.
 * 코어1 f3_coord.c(접착층)가 사건마다 부르고, 돌려준 동작(f3m_out_t)을 UART·pi_power·mode_mgr·BLE·로그로 옮긴다.
 * 재생(host/replay)은 UART_IN·ALIGN(채널 3)·GPIO_IN 레코드로 같은 사건 열을 만든다.
 *
 * 상태: IDLE → (WAIT_PI) → CAPTURE → RESULT → IDLE.
 *   시작        Pi가 READY면 바로 CAPTURE_REQ, 아니면 기동을 기다린다(F2_STATUS 0x02). 대기 상한 = ready_factor × PI.T_BOOT.
 *               Pi가 세션 고정 FAULT면 바로 0x83.
 *   CAPTURE     CAPTURE_REQ(또는 RETRY)부터 노출 CAP.SEQ개의 촬영 펄스. 펄스마다 glue가 그 즉시 자세를 조회해 준다.
 *               상한 F2.MEAS_TIMEOUT.capture. 다 모이면 수용: A1 기준 상대 회전각이 모두 < F2.ROT_ACCEPT이고 자세가 모두 있음.
 *               [해석] 자세 조회가 버려진(DROPPED) 노출이 있으면 수용하지 않는다(외삽하지 않는다, I4).
 *               수용 → POSES(A1 기준 상대 시각, 상대 회전 q_A1* ⊗ q_i), 0x04. 불수용 → RETRY(F2.RETAKE.motion회까지), 다시
 *               불수용이면 ABORT(흔들림), 0x80. 수용 전의 MOVING은 mode_mgr가 MEAS를 끝내며 f3m_abort를 부른다(0x81은 mode_mgr).
 *   RESULT      상한 F2.MEAS_TIMEOUT.result. req_id가 다르면 버린다(로그만). 상태별 동작은 명세 §6.5 표:
 *               OK → 균일성(f5_compare), MOTION → RETRY(같은 재촬영 횟수를 쓴다), 그 밖 → 실패 사유 0x87·0x88·0x89·0x82·0x8A·0x8B.
 *   시간 초과   Pi 무응답 0x83. 촬영·결과 시간 초과에는 ABORT(시간 초과)를 보내 Pi를 측정 밖으로 돌린다 [해석].
 *   FAIL 프레임·UART 링크 실패(ACK 없음)·Pi 꺼짐은 0x83.
 * ABORT 사유 u8은 명세에 값이 없다 [제안]: 1 움직임(MOVING), 2 흔들림(수용 실패), 3 시간 초과. */
#ifndef CANE_ALGO_F3_MEAS_H
#define CANE_ALGO_F3_MEAS_H

#include <stdint.h>

#include "params.h"

enum { F3M_IDLE = 0, F3M_WAIT_PI = 1, F3M_CAPTURE = 2, F3M_RESULT = 3 };
#define F3M_EXPO_MAX 3   /* CAP.SEQ 노출 수 상한(배열 크기, 명세 §9.2 POSES n ≤ 3) */

/* F2_STATUS 단계 (명세 §9.4 0x13. proto/events.h F2ST_*와 같은 값, f3_coord.c가 정적 단언) */
enum {
    F3M_ST_NONE = 0x00, F3M_ST_PI_BOOT = 0x02, F3M_ST_CAPTURE = 0x03, F3M_ST_COMPUTE = 0x04,
    F3M_ST_FAIL_MOTION = 0x80, F3M_ST_FAIL_NO_STAIR = 0x82, F3M_ST_FAIL_DEVICE = 0x83, F3M_ST_FAIL_AMBIGUOUS = 0x87,
    F3M_ST_FAIL_FEW_BACK = 0x88, F3M_ST_FAIL_FEW_FWD = 0x89, F3M_ST_FAIL_CAM = 0x8A, F3M_ST_FAIL_OFF_AXIS = 0x8B,
};
/* RESULT 상태 (명세 §9.2) */
enum {
    F3M_RS_OK = 0, F3M_RS_AMBIGUOUS = 1, F3M_RS_FEW_BACK = 2, F3M_RS_FEW_FWD = 3, F3M_RS_NO_STAIR = 4, F3M_RS_MOTION = 5,
    F3M_RS_CAM_ERR = 6, F3M_RS_OFF_AXIS = 7,
};
enum { F3M_AB_MOVING = 1, F3M_AB_SHAKE = 2, F3M_AB_TIMEOUT = 3 };

/* 동작 비트 */
enum {
    F3M_A_SEND_REQ = 1u << 0,    /* CAPTURE_REQ(req_id) 보냄, pi_power READY → BUSY */
    F3M_A_SEND_POSES = 1u << 1,  /* POSES(out.poses) */
    F3M_A_SEND_RETRY = 1u << 2,
    F3M_A_SEND_ABORT = 1u << 3,  /* ABORT(req_id, out.abort_reason) */
    F3M_A_RESULT_OK = 1u << 4,   /* RESULT OK: 균일성·비교·f3_result·촉각 */
    F3M_A_DONE = 1u << 5,        /* 측정 끝: mode_mgr MDE_MEAS_DONE, f3_result(상태 ≠ OK면 실패) */
    F3M_A_ABORTED = 1u << 6,     /* 모드가 먼저 끝냈다(mode_mgr에 알리지 않는다) */
    F3M_A_PI_IDLE = 1u << 7,     /* pi_power BUSY → READY */
};

typedef struct {
    uint64_t t;
    float q[4];   /* {B}→{W} (w, x, y, z) */
    uint8_t ok;   /* 자세 조회 성공 */
} f3m_expo_t;

typedef struct {
    uint8_t state, req_id, retakes, accepted, n_exp, n_got;
    uint8_t last_status;    /* 마지막 RESULT 상태(F3M_RS_*) 또는 0xFF */
    uint64_t t_state, deadline;
    f3m_expo_t ex[F3M_EXPO_MAX];
    float rot_max;          /* 마지막 수용 판정의 최대 상대 회전각 [rad] */
    uint32_t n_start, n_ok, n_fail, n_retake, n_timeout, n_stale, n_extra_pulse;
} f3m_t;

typedef struct {
    uint32_t act;           /* F3M_A_* */
    uint8_t status;         /* 낼 F2_STATUS(F3M_ST_*), 0 = 없음 */
    uint8_t abort_reason;   /* F3M_AB_* */
    uint8_t changed, prev, next;
    uint8_t result_status;  /* DONE일 때 f3_result 상태(F3M_RS_*), 장치 실패면 F3M_RS_CAM_ERR가 아니라 0xFF */
    uint8_t n_poses;
    uint32_t t_rel_us[F3M_EXPO_MAX];
    float q_rel[F3M_EXPO_MAX][4];
} f3m_out_t;

void f3m_init(f3m_t *m);
/* 측정 시작. pi = pp_request 반환(1 READY, 0 기동 중, −1 세션 고정 FAULT) */
void f3m_start(f3m_t *m, uint64_t now, int pi, f3m_out_t *o);
void f3m_pi_ready(f3m_t *m, uint64_t now, f3m_out_t *o);
/* Pi가 측정 중에 꺼짐·FAULT */
void f3m_pi_down(f3m_t *m, uint64_t now, f3m_out_t *o);
/* 촬영 펄스 하나(t = 펄스 시각)의 자세 조회 결과 */
void f3m_pulse(f3m_t *m, uint64_t t, int ok, const float q[4], uint64_t now, f3m_out_t *o);
/* RESULT. 반환 0 = 지금 측정의 것이 아니라 버렸다 */
int f3m_result(f3m_t *m, uint8_t req_id, uint8_t status, uint64_t now, f3m_out_t *o);
void f3m_fail(f3m_t *m, uint8_t req_id, uint64_t now, f3m_out_t *o);
void f3m_link_fail(f3m_t *m, uint64_t now, f3m_out_t *o);
/* 모드가 MEAS를 끝냄(수용 전 MOVING 등) */
void f3m_abort(f3m_t *m, uint64_t now, f3m_out_t *o);
void f3m_tick(f3m_t *m, uint64_t now, f3m_out_t *o);
int f3m_active(const f3m_t *m);
/* 촬영 수용 뒤(mode_mgr의 capture_accepted) */
int f3m_accepted(const f3m_t *m);
/* 노출 수(CAP.SEQ의 "-"로 나눈 칸 수) */
int f3m_expo_count(void);

/* CAPTURE_REQ의 m 고르기(§6.5 2): "m은 ρ가 높고 σ_θ가 작은 채널, 둘 다 LOCKED면 m = −e_z/h_ref, 품질 낮음".
 * [해석] 쓸 수 있는 채널 = 추정기 NORMAL·PRIOR. 둘 다면 σ_θ가 작은 쪽, 같으면 ρ가 큰 쪽, 그래도 같으면 ToF.
 *   하나도 없으면(COLD·LOCKED) h_ref 평면(ToF의 h_ref, 없으면 아래 초음파), m 출처 2.
 * 품질 u8 0–255는 명세에 사상이 없다 [임시: 명세 §6.5]: NORMAL 채널에서 온 m = 255, 그 밖(PRIOR, h_ref) = 0.
 *   Pi는 품질이 낮으면 바닥 선만으로 바닥을 정한다(명세 §11 다 3). 반환: m 출처(0 아래 초음파, 1 ToF, 2 h_ref), 고를 수 없으면 −1 */
typedef struct {
    uint8_t mode;     /* ge_mode_t */
    float m[3];       /* {W} */
    float sig_th, rho, h_ref;
} f3m_chan_t;
int f3m_pick_plane(const f3m_chan_t *us, const f3m_chan_t *tof, float m_w[3], uint8_t *quality);
/* 계단 방향 힌트(§6.5 2): 마지막 F2 예고가 F2.REARM_T 안이면 상승 +1, 하강·낙차 −1, 아니면 0. kind = f2_kind_t */
int8_t f3m_stair_hint(int have_note, uint8_t kind, uint64_t t_note, uint64_t now);

#endif

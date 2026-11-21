/* F2 감지 판정 (명세 §6.2 f2_pipe, 5–8단계). 순수 C11(규칙 13), now를 인자로. 코어1(f2_pipe)이 ToF 프레임마다 부른다.
 * 전제(로직 §4.1): 모드 ≠ IDLE, ToF 추정기 ≠ COLD. 호출자가 거른다.
 *  5. 프레임 판정: 같은 분류(DESC·DROP은 한 무리)의 인접 유효 열이 F2.MIN_COLS 이상이면 그 분류. x_e = 일치 열 중앙값.
 *  6. 시간 확정: 상승·하강 두 상태기계 NONE → CAND → NOTE. CAND → NOTE는 최근 n프레임 중 k프레임(F2.VOTE_UP·VOTE_DOWN)이
 *     그 분류이고 연속 판정 프레임의 |Δx_e| ≤ F2.XE_CONT. CAND → NONE은 n프레임 동안 조건 미달.
 *     NOTE → NONE은 그 분류가 F2.REARM_T 동안 없음. LOCKED·SHIFT 프레임은 CAND → NOTE를 막고 CAND를 얼린다.
 *  7. 예고는 NOTE 진입 때 한 번(f2_out_t.note_*). 사건 0x10, HP, 투기적 Pi 기동은 호출자가 한다.
 *  8. 가용성: 지면 예상 존의 유효 비율이 F2.AVAIL_OFF.hold 내내 ratio 미만이면 UNAVAILABLE, F2.AVAIL_ON.hold 내내 ratio 이상이면
 *     AVAILABLE. UNAVAILABLE 동안 두 상태기계 NONE. F2.UNAVAIL_NOTIFY 넘게 이어지면 알림, 알린 경우에만 복귀 알림. */
#ifndef CANE_ALGO_F2_DETECT_H
#define CANE_ALGO_F2_DETECT_H

#include <stdint.h>

#include "tof_cols.h"

typedef enum { F2K_NONE = 0, F2K_UP = 1, F2K_DOWN = 2, F2K_DROP = 3 } f2_kind_t;   /* 사건 0x10 분류(1 상승, 2 하강, 3 낙차) */

typedef struct {
    uint8_t kind;   /* f2_kind_t: 이 프레임의 판정 */
    float x_e;      /* 일치 열 x_e 중앙값 [m] */
    float depth;    /* 일치 열 깊이 중앙값 [m] (하강·낙차) */
} f2_dec_t;

typedef struct {
    uint8_t st;          /* 0 NONE, 1 CAND, 2 NOTE */
    uint8_t hist;        /* 최근 n프레임 비트(LSB가 최근) */
    uint8_t n_cand;      /* CAND에서 지난 프레임 수 */
    uint8_t have_xe;
    float last_xe;
    uint64_t t_seen;     /* 그 분류를 마지막으로 본 프레임 시각 */
} f2_sm_t;

typedef struct {
    f2_sm_t up, down;
    uint8_t avail;              /* 1 AVAILABLE */
    uint8_t notified;           /* UNAVAILABLE 진입을 알렸다 */
    uint64_t t_bad, t_good, t_unavail;
} f2_t;

typedef struct {
    uint8_t note;        /* 이 프레임에서 예고(NOTE 진입) */
    uint8_t note_kind;   /* f2_kind_t */
    float x_e, depth;
    uint8_t avail;
    uint8_t unavail_on, unavail_off;   /* 비가용 진입·복귀 알림 */
    uint8_t up_st, down_st;            /* 상태기계(EVT 로그용) */
} f2_out_t;

/* 5단계 프레임 판정. 하강·낙차가 상승보다 먼저(위험한 쪽이 이김) */
void f2_decide(const tc_frame_t *fr, f2_dec_t *d);
void f2_init(f2_t *f);
/* 프레임 하나. locked: ToF 추정기 LOCKED. 가용성은 이 프레임까지 반영한 값이 out->avail(다음 프레임의 무리턴 해석에 쓴다) */
void f2_frame(f2_t *f, uint64_t t, const tc_frame_t *fr, const f2_dec_t *d, int locked, f2_out_t *out);

#endif

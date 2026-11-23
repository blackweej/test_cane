/* F1 공중 장애물 (명세 §6.1): 표본 양성(식 6-1·6-2), 유지 시간(식 6-3·6-3a), 경보 상태기계, 초음파 다수결,
 * IMU 고장 비상 경로, 채널 무효 판정. 순수 C11(규칙 13), now를 인자로 받는다. 코어1(f4_pipe)이 부른다.
 * 기준 구현: host/ref/f1_alarm.py(표본 양성, 유지, x_alarm). 상태기계·다수결·채널 무효는 기준 구현에 없다. */
#ifndef CANE_ALGO_F1_ALARM_H
#define CANE_ALGO_F1_ALARM_H

#include <stdint.h>

#include "classify.h"

typedef enum { F1_US = 0, F1_USU = 1, F1_TOF = 2, F1_NCH = 3 } f1_ch_t;   /* 사건 0x01 채널 비트 순서와 같다(§9.4) */
typedef enum { F1_CLEAR = 0, F1_ALERT = 1, F1_HOLD = 2, F1_REMIND = 3 } f1_state_t;

#define F1_HIST 64   /* 채널마다 보관하는 양성 사건 수(배열 크기). 사건율 × 최장 유지보다 커야 한다(f1_alarm.c 정적 단언) */

/* (식 6-1) x_max: F1.BAND.x_max (아래 초음파, ToF), USU.X_MAX (위 초음파) */
float f1_x_max(int ch);
/* (식 6-2) β: US.BETA | USU.BETA | ½·TOF.FOV.v/8 (ToF 존 하나) */
float f1_beta(int ch);
/* (식 6-2) w = r·sin β·cos ε + 2·r·σ_θ.  sin ε = n·c(아래 채널은 −sin α) */
float f1_half_width(float r, float sin_eps, float beta, float sig_th);
/* (식 6-1) 양성 ⇔ NEAR ∧ x ≤ x_max ∧ [z − w, z + w] ∩ [F1.BAND.z_lo, z_hi] ≠ ∅.
 * cold: 추정기 COLD면 대역 없이 NEAR ∧ x ≤ x_max. asc: ToF 존의 열이 ASC면 뺀다(FR-F4-02, ToF만) */
int f1_sample_positive(const cl_out_t *o, int ch, float sig_th, int cold, int asc);
/* IMU 무효(§6.1 고장): 위 초음파 r < USU.IMU_FAIL_R이면 양성(x = r). 아래 초음파 F1.IMU_FAIL_R은 enabled false */
int f1_imu_fail_positive(int ch, float r);
/* (식 6-3) T_hold = clamp(walk_factor·T̂_sw, walk_min, walk_max) (WALK, T̂_sw > 0), 그 밖 still */
float f1_t_hold(int walk, float T_sw);
/* (식 6-3a) T_hold,up = max(T_hold, x_last,up / F1.HOLD_UP.v_min) */
float f1_t_hold_up(float T_hold, float x_last_up);

typedef struct {
    uint64_t t;
    float x;
} f1_pos_t;

typedef struct {
    f1_pos_t hist[F1_NCH][F1_HIST];   /* 채널마다 양성 사건(시각, 그 사건의 최소 x) */
    uint8_t hh[F1_NCH], hn[F1_NCH];
    uint64_t t_last[F1_NCH];
    uint8_t have[F1_NCH];
    float x_last_up;
    uint8_t vote[F1_NCH];             /* 초음파 다수결: 최근 핑의 양성 비트(LSB가 최근) */
    uint8_t state;                    /* f1_state_t */
    uint8_t bits_since;               /* 이번 경보에서 양성을 낸 채널 비트 */
    uint64_t t_active_since;
    uint64_t t_remind_next;
    float x_remind_ref;
} f1_t;

typedef struct {
    uint8_t active;     /* 경보 켜짐(ALERT·HOLD·REMIND) */
    uint8_t state;      /* f1_state_t */
    uint8_t remind;     /* REMIND: 연속 리듬 대신 상기 펄스 */
    uint8_t pulse;      /* REMIND의 상기 펄스를 지금 낸다 */
    uint8_t ev_start;   /* 사건 0x01을 낸다(이번 경보의 시작) */
    uint8_t ev_clear;   /* 사건 0x02 */
    uint8_t ch_bits;    /* 0x01의 채널 비트(시작 때 양성 채널) */
    float x_alarm;      /* (식 6-3) 유지 창 안의 최소 x. 꺼졌으면 0 */
} f1_out_t;

void f1_init(f1_t *f);
/* 채널 사건 하나의 결과: n_pos = 그 사건의 양성 표본 수, x_min = 그중 최소 x.
 * 초음파는 핑 하나 = 사건 하나. F1.US_VOTE.enabled면 최근 n핑 중 k핑 양성일 때만 양성으로 친다(ToF에는 걸지 않음) */
void f1_event(f1_t *f, int ch, uint64_t t, int n_pos, float x_min);
/* 상태 갱신(사건 뒤와 20 ms 틱마다). walk: 시스템 모드 WALK, T_sw: 마지막 TURN의 T̂_sw(없으면 ≤ 0), stop: 모드 STOP */
void f1_update(f1_t *f, uint64_t now, int walk, float T_sw, int stop, f1_out_t *out);

/* ── 채널 무효 (§6.1 표, §6.8) ── */
typedef struct {
    /* 아래 초음파 */
    uint64_t us_noecho_since, us_stuck_since;
    float us_stuck_r;
    uint8_t us_invalid;
    /* 위 초음파 */
    uint8_t usu_dead_run;
    uint64_t usu_stuck_since;
    float usu_stuck_r;
    uint8_t usu_invalid;
    /* ToF */
    uint64_t tof_last_frame, tof_novalid_since;
    uint8_t tof_seen, tof_invalid;
    /* 세 채널 모두 */
    uint64_t all_since;
    uint8_t all_invalid;
    uint8_t us_rep, usu_rep;   /* 틱에서 마지막으로 알린 초음파 무효 상태 */
    uint64_t judged_last[F1_NCH];   /* 채널마다 마지막으로 판정에 쓴 사건(I6 "처리한 거리 사건", FLT.DIST_EVENT_T) */
} f1_health_t;

typedef struct {
    uint8_t us_on, us_off, usu_on, usu_off, tof_on, tof_off, all_on, all_off;   /* 이번에 바뀐 것(FAULT·HP 알림용) */
} f1_health_ev_t;

void f1h_init(f1_health_t *h, uint64_t now);
/* 아래 초음파 핑: noecho, r(유효할 때), walk(모드 WALK), w_abs = |ω_z| [rad/s] */
/* 이 사건을 판정에 썼다(자세가 있음, 또는 IMU 무효라 비상 경로). 자세를 못 얻어 버린 사건에는 부르지 않는다: 핑이 와도 판정이
 * 없으면 그 채널은 일하지 않는 것이다(규칙 10, §13 #55) */
void f1h_judged(f1_health_t *h, int ch, uint64_t t);
void f1h_us_ping(f1_health_t *h, uint64_t t, int noecho, float r, int walk, float w_abs);
/* 위 초음파 핑: no_response(트리거 뒤 USU.ALIVE_T 안에 에코 핀이 안 오름), noecho, r */
void f1h_usu_ping(f1_health_t *h, uint64_t t, int no_response, int noecho, float r, float w_abs);
/* ToF 프레임: 유효 존 수 */
void f1h_tof_frame(f1_health_t *h, uint64_t t, int n_valid);
/* 20 ms 틱: ToF 프레임 없음, 초음파 핑 없음(FLT.DIST_EVENT_T, I6), 세 채널 무효를 본다. 바뀐 것을 ev에 */
void f1h_tick(f1_health_t *h, uint64_t now, f1_health_ev_t *ev);
/* IDLE(센서를 끄거나 단발로 쓰는 동안): 핑·프레임 없음 판정을 멈춘다. 틱마다 부르면 나올 때 한 주기 여유가 생긴다 */
void f1h_suspend(f1_health_t *h, uint64_t now);

#endif

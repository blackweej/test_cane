/* F3 길찾기 판정 (명세 §6.4, 식 6-4–6-6, 6-10). 순수 C11(규칙 13), now를 인자로. 코어1.
 * 코어1 f1_nav.c(접착층)와 host/replay가 같은 입력(BLE_IN nav_input, 20 ms 틱, θ_center, 모드)으로 같은 함수를 부른다(§12.3).
 *
 * 입력
 *   f3n_rx    nav_input 하나를 받은 순간(루프 시각). 순번 누락을 세고 "보관 칸"에 둔다(더 새것이 오면 덮는다).
 *   f3n_tick  20 ms 틱(명목 시각). 바깥 상태(f3n_ctx_t)는 그 틱에서 읽은 값.
 * 틱 하나의 순서
 *   1. COLD로 들어가면 오프셋을 버린다 [해석]: IMU 무효 뒤 자세가 다시 시작하면 {W}의 요 기준이 바뀌어 ô가 뜻을 잃는다.
 *   2. (식 6-4) √P ← √P + q·Δt, q = F3.OFFSET_Q.
 *   3. θ_center 이력(F3.GATE_WIN.window).
 *   4. 보관 칸의 nav_input을 관측으로: 앞 관측에서 F3.NAV_INPUT_PERIOD가 지났을 때만(§9.3 "1 Hz를 넘는 쓰기는 마지막 것만").
 *      게이트(FR-F3-04)가 열리면 (식 6-5) z = wrap180(χ − θ_center), R = (s·σ_χ)², K = P/(P + R), ô, P 갱신.
 *      첫 관측(P = ∞)은 K = 1: ô = z, P = R.
 *   5. 내비 상태(§6.4 표).
 *   6. 포인터 목표(식 6-6, 6-10)와 게이트(로직 §5.5): 요청은 f1_nav가 out_arb의 arb_pointer로 낸다(I9).
 *
 * [해석] 상태 판정 순서: LOST(끊김·시간 초과) → 폰 nav_state 0·4 → ARR(3 또는 잔여거리 < F3.ARR_DIST) → IDLE(θ_target 무효,
 *   COLD, 오프셋 없음, √P > F3.OFFSET_DEG_FACTOR·VALID_SD) → NAV(폰 1, √P ≤ VALID_SD) → DEG(그 밖: 폰 2, 또는
 *   VALID_SD < √P ≤ F3.OFFSET_DEG_FACTOR·VALID_SD).
 *   표의 IDLE 행과 ARR 행이 함께 맞는 경우(폰이 0인데 잔여거리가 작음)는 폰 상태를 먼저 본다.
 * [해석] σ_χ = 0은 R = 0이라 첫 관측이면 P = 0, 그다음 K = 0/0이 된다. 무효값처럼 게이트에서 막는다.
 * [해석] 포인터 요청: 목표와 마지막 명령의 차 |e|가 문턱을 넘을 때만 낸다. 중립(0°, ptr_neutral)도 같은 규칙이고 neutral 표시를 싣는다.
 *   문턱 = F3.SERVO_DEADBAND (+ F3.SERVO_HYST: 직전 구동과 반대 방향이고 F3.SERVO_HYST_T 안). 최소 간격 F3.SERVO_MIN_INT
 *   (WALK면 walk, 그 밖 stop) × 듀티 배수. 듀티 = F3.SERVO_DUTY_WIN.window 동안 예상 구동 시간 합 ÷ 창,
 *   예상 구동 시간 = |Δθ|/min(PTR.SPEED, PTR.SLEW) + PTR.HOLD_PULSE(재생이 엔코더 없이 같은 게이트를 만들게).
 *   듀티 > F3.SERVO_DUTY_MAX이면 최소 간격 × F3.SERVO_DUTY_WIN.backoff, 문턱 아래로 돌아오면 원래대로. */
#ifndef CANE_ALGO_F3_NAV_H
#define CANE_ALGO_F3_NAV_H

#include <stdint.h>

#include "params.h"

/* 내비 상태 (nav_status 바이트 3, §6.4 표) */
enum { F3N_IDLE = 0, F3N_NAV = 1, F3N_DEG = 2, F3N_ARR = 3, F3N_LOST = 4 };
/* 폰 nav_state (nav_input 바이트 4, §9.3). 모르는 값은 코덱이 0으로 바꿔 준다 */
enum { F3N_PS_IDLE = 0, F3N_PS_NAV = 1, F3N_PS_GPS_POOR = 2, F3N_PS_ARRIVING = 3, F3N_PS_OFF_ROUTE = 4 };

/* 게이트가 닫힌 이유(비트, 0 = 열림). NAV 레코드에 싣는다 */
enum {
    F3N_G_MODE = 1u << 0,      /* 모드 ≠ WALK */
    F3N_G_COLD = 1u << 1,      /* 추정기 COLD */
    F3N_G_STALE = 1u << 2,     /* nav_input이 F3.NAV_TIMEOUT보다 오래됨 */
    F3N_G_INVALID = 1u << 3,   /* χ·속도·σ_χ 무효(σ_χ = 0 포함) */
    F3N_G_SPEED = 1u << 4,     /* 속도 < F3.GATE_SPEED */
    F3N_G_GPS_POOR = 1u << 5,  /* 폰 nav_state 2 */
    F3N_G_THETA = 1u << 6,     /* θ_center 없음, 또는 이력이 F3.GATE_WIN.window보다 짧음 */
    F3N_G_TURNING = 1u << 7,   /* θ_center 원형 범위 > F3.GATE_WIN.max_change */
};

typedef struct {   /* nav_input 하나(proto nav_input_decode의 정수 필드 그대로). 무효 필드는 valid = 0 */
    uint16_t theta_target_x10;
    uint8_t theta_valid;
    uint16_t remaining_m;
    uint8_t remaining_valid;
    uint8_t nav_state;
    uint16_t chi_x10;
    uint8_t chi_valid;
    uint16_t speed_cmps;
    uint8_t speed_valid;
    uint8_t sigma_chi_deg;
    uint8_t sigma_valid;
    uint8_t seq;
} f3n_input_t;

typedef struct {   /* 틱마다 바깥에서 읽은 것 */
    int mode;              /* md_mode_t */
    uint8_t cold;          /* 지면 추정기가 COLD(부팅 ~ 첫 STILL, IMU 무효 뒤) */
    uint8_t have_theta;    /* θ_center가 정해졌다 */
    float theta_center;    /* [rad], [0, 2π) */
    uint8_t connected;     /* BLE 연결 */
    uint8_t ptr_ok;        /* 포인터 요청을 낼 수 있다(걸림·엔코더 고장·영점 없음·앱이 끔·배터리 단계가 아님) */
} f3n_ctx_t;

/* θ_center 이력 칸 수(배열 크기): F3.GATE_WIN.window를 틱으로 덮고 하나 더 */
#define F3N_HIST ((P_F3_GATE_WIN_WINDOW_US + P_SYS_TICK_US - 1) / P_SYS_TICK_US + 1)
/* 듀티 창 안의 구동 수 상한(배열 크기): 창 ÷ 가장 짧은 최소 간격 + 1 */
#define F3N_DUTY_N (P_F3_SERVO_DUTY_WIN_WINDOW_US / P_F3_SERVO_MIN_INT_STOP_US + 1)

typedef struct {
    /* 오프셋 (식 6-4, 6-5) */
    uint8_t have_off;
    float off;            /* ô [rad], (−π, π] */
    float sd;             /* √P [rad] */
    uint8_t was_cold;
    uint8_t have_tick;
    uint64_t t_tick;
    /* θ_center 이력 */
    float hist[F3N_HIST];
    uint16_t hist_n, hist_w;
    /* nav_input */
    uint8_t have_in;      /* 받은 적 있다 */
    f3n_input_t in;       /* 마지막으로 처리한 것(상태 판정) */
    uint64_t t_rx;        /* 마지막으로 받은 시각(LOST, 게이트 STALE) */
    uint8_t pending;
    f3n_input_t pend;
    uint8_t have_obs;
    uint64_t t_obs;       /* 마지막으로 처리한 틱 */
    uint8_t have_seq, last_seq;
    uint32_t received, missed, dup;
    uint8_t state;
    /* 포인터 */
    uint8_t have_cmd, cmd_neutral;
    float cmd;            /* 마지막 명령 [rad] (±π/2) */
    uint64_t t_cmd;
    int8_t dir;           /* 마지막 구동 방향 (+1, −1) */
    int8_t behind_sign;   /* 식 6-10 끝 붙임의 직전 부호(0 = 아직 없음) */
    /* 듀티 */
    uint64_t duty_t[F3N_DUTY_N];
    float duty_d[F3N_DUTY_N];
    uint16_t duty_head, duty_n;
    float duty_sum;       /* [s] */
    uint8_t backoff;      /* 1 또는 F3.SERVO_DUTY_WIN.backoff */
    uint32_t n_obs_used, n_obs_gated, n_ptr_req;
} f3n_t;

typedef struct {
    uint8_t state, prev_state, state_changed;
    uint8_t obs;           /* 이 틱에 nav_input 하나를 관측으로 다뤘다 */
    uint8_t obs_used;      /* 게이트가 열려 오프셋을 갱신했다 */
    uint8_t gate;          /* F3N_G_* (obs일 때) */
    float z;               /* 관측 z [rad] (obs이고 θ_center·χ가 있을 때) */
    uint8_t ptr_req;       /* arb_pointer(ptr_deg, ptr_neutral)를 부른다 */
    uint8_t ptr_neutral;
    float ptr_deg;         /* 명령각 [°], PTR.RANGE 안 */
    uint8_t backoff_changed;
} f3n_out_t;

void f3n_init(f3n_t *f);
/* nav_input 받음(루프 시각) */
void f3n_rx(f3n_t *f, uint64_t now, const f3n_input_t *in);
/* 20 ms 틱(명목 시각) */
void f3n_tick(f3n_t *f, uint64_t now, const f3n_ctx_t *c, f3n_out_t *o);

/* (식 6-10) 180° 포인터 끝 붙임. theta_rel [rad] → 명령각 [rad], |명령| ≤ PTR.RANGE.max.
 * |r| > π − F3.BEHIND_HYST이면 *behind_sign(0이 아니면)을 유지하고, 그 밖에서는 sign(r)로 갱신한다 */
float f3n_ptr_target(float theta_rel, int8_t *behind_sign);

/* nav_status 바이트 0–2: 지팡이 방위 θ_cane = θ_center + ô [°, 0–360). 오프셋이나 θ_center가 없으면 0 반환 */
int f3n_heading_deg(const f3n_t *f, const f3n_ctx_t *c, float *deg);
/* 오프셋 유효(√P ≤ F3.OFFSET_VALID_SD) */
int f3n_offset_valid(const f3n_t *f);
/* 듀티 [0, 1] (창 안 예상 구동 시간 ÷ 창) */
float f3n_duty(const f3n_t *f);

#endif

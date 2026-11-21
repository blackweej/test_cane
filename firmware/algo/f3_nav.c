/* F3 길찾기 판정 (명세 §6.4). 설명은 f3_nav.h. 코어1(ALGO_RAM 아님). */
#include "f3_nav.h"

#include <string.h>

#include "mathx.h"
#include "mode_rules.h"

/* 단위 정의 */
#define US_PER_S 1000000.0f
#define RAD_PER_DEG (MX_PI / 180.0f)
#define DEG_PER_RAD (180.0f / MX_PI)
#define RAD_PER_DECIDEG (MX_PI / 1800.0f)   /* nav_input 0.1° 필드 */
#define M_PER_CM 0.01f                      /* nav_input 속도 cm/s */

/* 예상 구동 속도: 속도 제한(PTR.SLEW)이 더 느리면 그것으로 [해석] */
#define PTR_V_EXP (P_PTR_SLEW_SI < P_PTR_SPEED_SI ? P_PTR_SLEW_SI : P_PTR_SPEED_SI)

_Static_assert(P_F3_OFFSET_VALID_SD_SI > 0.0f, "F3.OFFSET_VALID_SD > 0");
_Static_assert(P_F3_SERVO_DUTY_WIN_BACKOFF >= 1, "듀티 배수 ≥ 1");
_Static_assert(P_PTR_RANGE_MIN_SI < 0.0f && P_PTR_RANGE_MAX_SI > 0.0f, "PTR.RANGE가 0°를 낀다");
_Static_assert(P_F3_BEHIND_HYST_SI < MX_PI - P_PTR_RANGE_MAX_SI, "뒤쪽 이력 띠가 끝(±90°) 밖에만 있다");

void f3n_init(f3n_t *f) {
    memset(f, 0, sizeof *f);
    f->state = F3N_LOST;
    f->backoff = 1;
}

static float dt_s(uint64_t a, uint64_t b) {   /* b − a [s], 음수는 0, 과대는 묶는다 */
    if (b <= a) return 0.0f;
    uint64_t d = b - a;
    return (float)(d > UINT32_MAX ? UINT32_MAX : (uint32_t)d) / US_PER_S;
}

static float absf(float x) { return x < 0.0f ? -x : x; }

void f3n_rx(f3n_t *f, uint64_t now, const f3n_input_t *in) {
    if (f->have_seq) {   /* 순번 누락(§9.3, metrics 0x08). u8 돌아감은 뺄셈이 처리한다(255 → 0은 차 1) */
        uint8_t d = (uint8_t)(in->seq - f->last_seq);
        if (d == 0u) f->dup++;
        else if (d > 1u) f->missed += (uint32_t)(d - 1u);
    }
    f->have_seq = 1;
    f->last_seq = in->seq;
    f->received++;
    f->have_in = 1;
    f->t_rx = now;
    f->pend = *in;   /* 1 Hz를 넘는 쓰기는 마지막 것만(§9.3) */
    f->pending = 1;
}

/* ── θ_center 이력과 원형 범위 (게이트 F3.GATE_WIN) ── */

static void hist_push(f3n_t *f, const f3n_ctx_t *c) {
    if (!c->have_theta) {
        f->hist_n = 0;
        return;
    }
    f->hist[f->hist_w] = c->theta_center;
    f->hist_w = (uint16_t)((f->hist_w + 1u) % F3N_HIST);
    if (f->hist_n < F3N_HIST) f->hist_n++;
}

/* 이력의 원형 범위: 지금 값 기준 편차 wrap180의 최대 − 최소 (범위가 반 바퀴보다 작을 때 맞다) */
static float hist_range(const f3n_t *f, float now_theta) {
    float lo = 0.0f, hi = 0.0f;
    for (uint16_t i = 0; i < f->hist_n; i++) {
        float d = mx_wrap_pi(f->hist[i] - now_theta);
        if (d < lo) lo = d;
        if (d > hi) hi = d;
    }
    return hi - lo;
}

/* ── 관측 (식 6-5) ── */

static void observe(f3n_t *f, uint64_t now, const f3n_ctx_t *c, f3n_out_t *o) {
    const f3n_input_t *in = &f->in;
    uint8_t g = 0;
    if (c->mode != MD_WALK) g |= F3N_G_MODE;
    if (c->cold) g |= F3N_G_COLD;
    if (now > f->t_rx && now - f->t_rx > (uint64_t)P_F3_NAV_TIMEOUT_US) g |= F3N_G_STALE;
    if (!in->chi_valid || !in->speed_valid || !in->sigma_valid || in->sigma_chi_deg == 0u) g |= F3N_G_INVALID;
    if (in->speed_valid && (float)in->speed_cmps * M_PER_CM < P_F3_GATE_SPEED_SI) g |= F3N_G_SPEED;
    if (in->nav_state == F3N_PS_GPS_POOR) g |= F3N_G_GPS_POOR;
    if (!c->have_theta || f->hist_n < F3N_HIST) g |= F3N_G_THETA;
    else if (hist_range(f, c->theta_center) > P_F3_GATE_WIN_MAX_CHANGE_SI) g |= F3N_G_TURNING;
    o->obs = 1;
    o->gate = g;
    if (c->have_theta && in->chi_valid)
        o->z = mx_wrap_pi((float)in->chi_x10 * RAD_PER_DECIDEG - c->theta_center);   /* z = wrap180(χ − θ_center) */
    if (g) {
        f->n_obs_gated++;
        return;
    }
    float s = P_F3_SIGMA_CHI_SCALE * (float)in->sigma_chi_deg * RAD_PER_DEG;   /* √R = s·σ_χ */
    if (!f->have_off) {   /* P = ∞ → K = 1: ô = z, P = R */
        f->off = o->z;
        f->sd = s;
        f->have_off = 1;
    } else {
        float P = f->sd * f->sd, R = s * s;
        float K = P / (P + R);
        f->off = mx_wrap_pi(f->off + K * mx_wrap_pi(o->z - f->off));   /* ô ← wrap180(ô + K·wrap180(z − ô)) */
        f->sd = mx_sqrtf((1.0f - K) * P);                              /* P ← (1 − K)·P */
    }
    f->n_obs_used++;
    o->obs_used = 1;
}

/* ── 내비 상태 (§6.4 표, 판정 순서는 f3_nav.h) ── */

static uint8_t nav_state(const f3n_t *f, uint64_t now, const f3n_ctx_t *c) {
    if (!c->connected || !f->have_in || !f->have_obs) return F3N_LOST;
    if (now > f->t_rx && now - f->t_rx > (uint64_t)P_F3_NAV_TIMEOUT_US) return F3N_LOST;
    const f3n_input_t *in = &f->in;
    if (in->nav_state == F3N_PS_IDLE || in->nav_state == F3N_PS_OFF_ROUTE) return F3N_IDLE;
    if (in->nav_state == F3N_PS_ARRIVING || (in->remaining_valid && (float)in->remaining_m < P_F3_ARR_DIST_SI))
        return F3N_ARR;
    if (!in->theta_valid || c->cold || !f->have_off || !(f->sd <= (float)P_F3_OFFSET_DEG_FACTOR * P_F3_OFFSET_VALID_SD_SI)) return F3N_IDLE;
    if (in->nav_state == F3N_PS_NAV && f->sd <= P_F3_OFFSET_VALID_SD_SI) return F3N_NAV;
    return F3N_DEG;
}

/* ── 듀티 (F3.SERVO_DUTY_WIN) ── */

static void duty_push(f3n_t *f, uint64_t now, float d) {
    if (f->duty_n == F3N_DUTY_N) {   /* 가득: 가장 오래된 것을 뺀다 */
        uint16_t old = (uint16_t)((f->duty_head + F3N_DUTY_N - f->duty_n) % F3N_DUTY_N);
        f->duty_sum -= f->duty_d[old];
        f->duty_n--;
    }
    f->duty_t[f->duty_head] = now;
    f->duty_d[f->duty_head] = d;
    f->duty_head = (uint16_t)((f->duty_head + 1u) % F3N_DUTY_N);
    f->duty_n++;
    f->duty_sum += d;
}

static void duty_expire(f3n_t *f, uint64_t now, f3n_out_t *o) {
    while (f->duty_n) {
        uint16_t old = (uint16_t)((f->duty_head + F3N_DUTY_N - f->duty_n) % F3N_DUTY_N);
        if (now - f->duty_t[old] < (uint64_t)P_F3_SERVO_DUTY_WIN_WINDOW_US) break;
        f->duty_sum -= f->duty_d[old];
        f->duty_n--;
    }
    if (!f->duty_n) f->duty_sum = 0.0f;   /* 더하고 빼며 쌓인 반올림을 지운다 */
    uint8_t b = f3n_duty(f) > P_F3_SERVO_DUTY_MAX_FRAC ? (uint8_t)P_F3_SERVO_DUTY_WIN_BACKOFF : 1u;
    o->backoff_changed = (uint8_t)(b != f->backoff);
    f->backoff = b;
}

float f3n_duty(const f3n_t *f) { return f->duty_sum / P_F3_SERVO_DUTY_WIN_WINDOW_SI; }

/* ── 포인터 (식 6-6, 6-10, 로직 §5.5 게이트) ── */

float f3n_ptr_target(float theta_rel, int8_t *behind_sign) {
    float r = mx_wrap_pi(theta_rel);   /* r = wrap180(θ_rel) */
    int8_t s = r < 0.0f ? -1 : 1;
    if (r >= P_PTR_RANGE_MIN_SI && r <= P_PTR_RANGE_MAX_SI) {   /* |r| ≤ 90°: θ_cmd = r */
        *behind_sign = s;
        return r;
    }
    if (absf(r) > MX_PI - P_F3_BEHIND_HYST_SI && *behind_sign != 0) s = *behind_sign;   /* 정확히 뒤쪽: 직전 부호 유지 */
    *behind_sign = s;
    return s > 0 ? P_PTR_RANGE_MAX_SI : P_PTR_RANGE_MIN_SI;
}

static void pointer(f3n_t *f, uint64_t now, const f3n_ctx_t *c, f3n_out_t *o) {
    int neutral = 1;
    float target = 0.0f;   /* 중립: 기구가 정해질 때까지 정면 0°(§6.4 [미결: 기구]) */
    if ((f->state == F3N_NAV || f->state == F3N_DEG) && c->have_theta && f->have_off && f->in.theta_valid) {
        float cane = c->theta_center + f->off;                                         /* (식 6-6) θ_cane */
        float rel = (float)f->in.theta_target_x10 * RAD_PER_DECIDEG - cane;           /* θ_rel = θ_target − θ_cane */
        target = f3n_ptr_target(rel, &f->behind_sign);
        neutral = 0;
    }
    if (!c->ptr_ok) return;
    float e = f->have_cmd ? mx_wrap_pi(target - f->cmd) : target;
    float ae = absf(e);
    int8_t d = e > 0.0f ? 1 : (e < 0.0f ? -1 : 0);
    if (f->have_cmd) {
        float thr = P_F3_SERVO_DEADBAND_SI;
        if (d != 0 && f->dir != 0 && d != f->dir && now - f->t_cmd < (uint64_t)P_F3_SERVO_HYST_T_US)
            thr += P_F3_SERVO_HYST_SI;   /* 직전 구동과 반대 방향이고 F3.SERVO_HYST_T 안 */
        if (!(ae > thr)) return;
        uint64_t min_int = (c->mode == MD_WALK ? (uint64_t)P_F3_SERVO_MIN_INT_WALK_US : (uint64_t)P_F3_SERVO_MIN_INT_STOP_US) *
                           (uint64_t)f->backoff;
        if (now - f->t_cmd < min_int) return;
    }
    o->ptr_req = 1;
    o->ptr_neutral = (uint8_t)neutral;
    o->ptr_deg = target * DEG_PER_RAD;
    duty_push(f, now, ae / PTR_V_EXP + P_PTR_HOLD_PULSE_SI);
    f->have_cmd = 1;
    f->cmd = target;
    f->cmd_neutral = (uint8_t)neutral;
    f->t_cmd = now;
    if (d) f->dir = d;
    f->n_ptr_req++;
}

void f3n_tick(f3n_t *f, uint64_t now, const f3n_ctx_t *c, f3n_out_t *o) {
    memset(o, 0, sizeof *o);
    if (c->cold && !f->was_cold) f->have_off = 0;   /* 1. 요 기준이 다시 시작한다 [해석] */
    f->was_cold = c->cold;
    float dt = f->have_tick ? dt_s(f->t_tick, now) : 0.0f;
    f->have_tick = 1;
    f->t_tick = now;
    if (f->have_off) f->sd += P_F3_OFFSET_Q_SI * dt;   /* 2. (식 6-4) √P ← √P + q·Δt */
    hist_push(f, c);                                    /* 3 */
    if (f->pending && (!f->have_obs || now - f->t_obs >= (uint64_t)P_F3_NAV_INPUT_PERIOD_US)) {   /* 4 */
        f->pending = 0;
        f->in = f->pend;
        f->have_obs = 1;
        f->t_obs = now;
        observe(f, now, c, o);
    }
    uint8_t st = nav_state(f, now, c);   /* 5 */
    o->prev_state = f->state;
    o->state = st;
    o->state_changed = (uint8_t)(st != f->state);
    f->state = st;
    duty_expire(f, now, o);   /* 6 */
    pointer(f, now, c, o);
}

int f3n_heading_deg(const f3n_t *f, const f3n_ctx_t *c, float *deg) {
    if (!c->have_theta || !f->have_off) return 0;
    float a = mx_wrap_pi(c->theta_center + f->off);
    if (a < 0.0f) a += MX_TWO_PI;
    float d = a * DEG_PER_RAD;
    if (d >= 360.0f) d = 0.0f;   /* 반올림으로 360이 되면 0 */
    *deg = d;
    return 1;
}

int f3n_offset_valid(const f3n_t *f) { return f->have_off && f->sd <= P_F3_OFFSET_VALID_SD_SI; }

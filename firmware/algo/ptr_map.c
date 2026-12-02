/* 포인터 구동 판정 (명세 §6.4, 식 6-11). 설명은 ptr_map.h. 코어1(ALGO_RAM 아님). */
#include "ptr_map.h"

#include <string.h>

#include "mathx.h"
#include "params.h"

/* 단위 정의 */
#define US_PER_S 1000000.0f
#define DEG_PER_RAD (180.0f / MX_PI)

/* 예상 구동 속도: 속도 제한(PTR.SLEW)이 더 느리면 그것으로 [해석] */
#define PTR_V (P_PTR_SLEW_SI < P_PTR_SPEED_SI ? P_PTR_SLEW_SI : P_PTR_SPEED_SI)
/* 이력 칸 간격: 창의 1/(PM_HIST/2) → 이력이 창의 두 배를 덮는다 */
#define HIST_DT ((uint64_t)P_PTR_STALL_WINDOW_US / (PM_HIST / 2))

_Static_assert(P_PTR_PULSE_US_MIN < P_PTR_PULSE_US_MAX, "PTR.PULSE us_min < us_max");
_Static_assert(P_PTR_ENC_DIR == 1 || P_PTR_ENC_DIR == -1, "PTR.ENC_DIR는 +1 또는 −1");
_Static_assert(P_PTR_ARRIVE_TOL_SI < P_F3_SERVO_DEADBAND_SI, "도착 허용 < 구동 문턱(도착 직후 다시 구동하지 않게)");
_Static_assert(P_PTR_STALL_MIN_PROGRESS_SI < P_PTR_HOLD_SLIP_SI, "멈춤 문턱 < 밀림 문턱");
_Static_assert(HIST_DT > 0, "PTR.STALL.window가 이력 칸보다 길다");

static float absf(float x) { return x < 0.0f ? -x : x; }

static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

static float dt_s(uint64_t a, uint64_t b) {
    if (b <= a) return 0.0f;
    uint64_t d = b - a;
    return (float)(d > UINT32_MAX ? UINT32_MAX : (uint32_t)d) / US_PER_S;
}

static uint64_t s_to_us(float s) { return s <= 0.0f ? 0u : (uint64_t)(s * US_PER_S); }

uint16_t pm_pulse_us(const pm_map_t *m, float theta_rad, float corr_us) {
    float us = m->us_at_zero + m->us_per_deg * theta_rad * DEG_PER_RAD + corr_us;   /* (식 6-11) */
    us = clampf(us, (float)P_PTR_PULSE_US_MIN, (float)P_PTR_PULSE_US_MAX);
    return (uint16_t)(us + 0.5f);   /* 양수: 가장 가까운 정수 */
}

float pm_enc_angle(uint16_t raw, float zero_counts, float gain_rad) {
    /* (식 6-11) θ_enc = wrap180(PTR.ENC_DIR · PTR.FB_GAIN · (원값 − PTR.ENC_ZERO)) */
    return mx_wrap_pi((float)P_PTR_ENC_DIR * gain_rad * ((float)raw - zero_counts));
}

void pm_init(pm_t *p, const pm_map_t *map) {
    memset(p, 0, sizeof *p);
    p->map = *map;
    p->state = PM_IDLE;
}

int pm_active(const pm_t *p) { return p->state == PM_MOVING || p->state == PM_HOLD; }

/* ── 이력 (걸림·멈춤 창) ── */

static void hist_add(pm_t *p, uint64_t now, float cmd, float enc) {
    if (p->h_n) {
        const pm_sample_t *last = &p->h[(p->h_w + PM_HIST - 1u) % PM_HIST];
        if (now - last->t < HIST_DT) return;
    }
    p->h[p->h_w] = (pm_sample_t){now, cmd, enc};
    p->h_w = (uint8_t)((p->h_w + 1u) % PM_HIST);
    if (p->h_n < PM_HIST) p->h_n++;
}

/* t_at 이전(같음 포함)의 가장 늦은 표본. 없으면 0 */
static const pm_sample_t *hist_at(const pm_t *p, uint64_t t_at) {
    for (uint8_t k = 0; k < p->h_n; k++) {
        const pm_sample_t *s = &p->h[(p->h_w + PM_HIST - 1u - k) % PM_HIST];
        if (s->t <= t_at) return s;
    }
    return 0;
}

/* ── 구동 ── */

static float ramp_cmd(const pm_t *p, uint64_t now) {
    float d = mx_wrap_pi(p->target - p->start);
    float moved = P_PTR_SLEW_SI * dt_s(p->t0, now);   /* 명령각을 PTR.SLEW 이하로 올린다(§6.4 전원과 속도 제한) */
    if (moved >= absf(d)) return p->target;
    return d < 0.0f ? p->start - moved : p->start + moved;
}

/* 걸림 타임아웃: |Δθ|/v × timeout_factor + timeout_add */
static uint64_t limit_at(uint64_t now, float target, float enc) {
    float dist = absf(mx_wrap_pi(clampf(target, P_PTR_RANGE_MIN_SI, P_PTR_RANGE_MAX_SI) - enc));
    return now + s_to_us(dist / PTR_V * P_PTR_STALL_TIMEOUT_FACTOR) + (uint64_t)P_PTR_STALL_TIMEOUT_ADD_US;
}

uint64_t pm_expect_end(uint64_t now, float target, float enc) {
    /* 예상 끝: 보정 하나가 더하는 시간의 상한(창 + π/v·factor + add) × CORR_MAX + HOLD_PULSE.
     * 실제 끝은 이것을 넘지 않는다(ACT_END는 줄이기만, act_span.c) */
    uint64_t corr_max = (uint64_t)P_PTR_STALL_WINDOW_US + s_to_us(MX_PI / PTR_V * P_PTR_STALL_TIMEOUT_FACTOR) +
                        (uint64_t)P_PTR_STALL_TIMEOUT_ADD_US;
    return limit_at(now, target, enc) + (uint64_t)P_PTR_CORR_MAX * corr_max + (uint64_t)P_PTR_HOLD_PULSE_US;
}

uint64_t pm_start(pm_t *p, uint64_t now, float target, float enc) {
    if (p->state == PM_STALLED || p->state == PM_FAULT) return 0;
    p->target = clampf(target, P_PTR_RANGE_MIN_SI, P_PTR_RANGE_MAX_SI);
    p->start = enc;   /* 첫 펄스는 지금 엔코더 각(§6.4 부팅) */
    p->cmd = enc;
    p->corr_us = 0.0f;
    p->n_corr = 0;
    p->t0 = now;
    p->t_prog_from = now;
    float dist = absf(mx_wrap_pi(p->target - enc));
    p->t_ramp_end = now + s_to_us(dist / P_PTR_SLEW_SI);
    p->t_settle_from = p->t_ramp_end;
    p->t_limit = limit_at(now, target, enc);
    p->h_n = 0;
    p->h_w = 0;
    hist_add(p, now, enc, enc);
    p->state = PM_MOVING;
    p->n_moves++;
    return pm_expect_end(now, target, enc);
}

static void cut(pm_t *p, float enc, uint8_t state) {
    p->state = state;
    p->rest = enc;
    p->have_rest = 1;
}

/* 쉬는 동안: 펄스 없음, 서보 전원 켬(피드백 판독, 2026-12-02 사용자 결정 안 (나)) */
static void rest_out(pm_out_t *o) { o->power = 1; }

static void stall(pm_t *p, float enc, pm_out_t *o) {
    cut(p, enc, PM_STALLED);   /* 펄스·전원을 즉시 끊는다(o->pulse_on = 0, o->power = 0) */
    p->n_stall++;
    o->stalled = 1;
}

static void corr_angle_pulse(const pm_t *p, float ang, pm_out_t *o) {
    o->pulse_on = 1;
    o->power = 1;
    o->pulse_us = pm_pulse_us(&p->map, ang, p->corr_us);
}

static void step_moving(pm_t *p, uint64_t now, float enc, pm_out_t *o) {
    float ramp = ramp_cmd(p, now);
    p->cmd = ramp;
    float corr_ang = p->map.us_per_deg != 0.0f ? p->corr_us / (p->map.us_per_deg * DEG_PER_RAD) : 0.0f;
    float cmd_eff = ramp + corr_ang;   /* 펄스가 가리키는 각(보정 포함) */
    hist_add(p, now, cmd_eff, enc);
    uint64_t win = (uint64_t)P_PTR_STALL_WINDOW_US;
    const pm_sample_t *old = now >= p->t_prog_from + win ? hist_at(p, now - win) : 0;
    if (old) {   /* [해석] 진행 규칙: 명령각은 움직였는데 엔코더가 따라오지 않음(시작·보정 뒤 한 창부터) */
        float dcmd = absf(mx_wrap_pi(cmd_eff - old->cmd)), denc = absf(mx_wrap_pi(enc - old->enc));
        if (dcmd >= P_PTR_STALL_MIN_PROGRESS_SI && denc < P_PTR_STALL_MIN_PROGRESS_SI) {
            stall(p, enc, o);
            return;
        }
    }
    if (now > p->t_limit) {   /* 예상 시간 안에 도착하지 못함 */
        stall(p, enc, o);
        return;
    }
    const pm_sample_t *ref = now >= p->t_settle_from + win ? hist_at(p, now - win) : 0;
    if (now >= p->t_ramp_end && ref && absf(mx_wrap_pi(enc - ref->enc)) < P_PTR_STALL_MIN_PROGRESS_SI) {
        float e = mx_wrap_pi(p->target - enc);   /* 멈춤: e = θ_cmd − θ_enc */
        if (absf(e) <= P_PTR_ARRIVE_TOL_SI) {
            p->n_arrive++;
        } else if (p->n_corr < (uint8_t)P_PTR_CORR_MAX) {   /* 펄스 += us_per_deg·e 로 다시 보냄 */
            p->corr_us += p->map.us_per_deg * e * DEG_PER_RAD;
            p->n_corr++;
            p->n_corr_total++;
            p->t_settle_from = now;
            p->t_prog_from = now;   /* 서보가 바뀐 펄스에 반응할 한 창 */
            /* [해석] 보정 하나는 작은 구동 하나: 그 타임아웃만큼 마감을 늦춘다(걸림은 진행 규칙이 창 안에 잡는다) */
            uint64_t lim = now + win + s_to_us(absf(e) / PTR_V * P_PTR_STALL_TIMEOUT_FACTOR) +
                           (uint64_t)P_PTR_STALL_TIMEOUT_ADD_US;
            if (lim > p->t_limit) p->t_limit = lim;
            o->corrected = 1;
            corr_angle_pulse(p, p->target, o);
            return;
        } else {   /* 보정을 다 썼다: PTR.MAP이 틀린 것으로 남기고 도착처럼 끝낸다 */
            p->n_map_bad++;
            o->map_bad = 1;
        }
        p->state = PM_HOLD;
        p->t_hold_end = now + (uint64_t)P_PTR_HOLD_PULSE_US;
        corr_angle_pulse(p, p->target, o);
        return;
    }
    corr_angle_pulse(p, ramp, o);
}

void pm_step(pm_t *p, uint64_t now, float enc, pm_out_t *o) {
    memset(o, 0, sizeof *o);
    switch (p->state) {
        case PM_MOVING:
            step_moving(p, now, enc, o);
            return;
        case PM_HOLD:
            if (now >= p->t_hold_end) {   /* 도착 확인 뒤 PTR.HOLD_PULSE: 펄스를 끊는다(전원은 쉬는 동안도 켬) */
                cut(p, enc, PM_IDLE);
                o->done = 1;
                rest_out(o);
                return;
            }
            corr_angle_pulse(p, p->target, o);
            return;
        case PM_IDLE:
            rest_out(o);
            if (p->have_rest && absf(mx_wrap_pi(enc - p->rest)) > P_PTR_HOLD_SLIP_SI) {   /* 밀림 */
                p->state = PM_SLIP_WAIT;
                p->slip_ref = enc;
                p->t_slip_ref = now;
            }
            return;
        case PM_SLIP_WAIT:
            rest_out(o);
            if (absf(mx_wrap_pi(enc - p->rest)) <= P_PTR_HOLD_SLIP_SI) {   /* 제자리로 돌아왔다 */
                p->state = PM_IDLE;
                return;
            }
            if (absf(mx_wrap_pi(enc - p->slip_ref)) >= P_PTR_STALL_MIN_PROGRESS_SI) {   /* 아직 미는 중 */
                p->slip_ref = enc;
                p->t_slip_ref = now;
                return;
            }
            if (now - p->t_slip_ref >= (uint64_t)P_PTR_SLIP_SETTLE_US) {   /* 손가락을 뗐다: 다시 맞춘다 */
                p->state = PM_IDLE;
                p->n_slip++;
                o->resend = 1;
            }
            return;
        default:   /* PM_STALLED, PM_FAULT: 펄스·전원 끔 */
            return;
    }
}

int pm_abort(pm_t *p, float enc) {
    if (!pm_active(p)) return 0;
    cut(p, enc, PM_IDLE);
    p->n_abort++;
    return 1;
}

int pm_fault(pm_t *p) {
    int was = pm_active(p);
    p->state = PM_FAULT;
    return was;
}

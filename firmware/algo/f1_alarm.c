#include "f1_alarm.h"

#include <string.h>

#include "algo_assert.h"
#include "mathx.h"
#include "params.h"

#define F1_TOF_GRID 8              /* VL53L8CX 8×8 존(배열 크기) */
#define US_PER_S 1000000.0f        /* 단위 정의 */

/* 양성 고리가 최장 유지 창의 사건을 다 담는지(위 채널: x ≤ USU.X_MAX라 T_hold,up ≤ USU.X_MAX / v_min) */
_Static_assert(P_USU_RATE_SI * (P_USU_X_MAX_SI / P_F1_HOLD_UP_V_MIN_SI) < (float)F1_HIST, "F1_HIST < 위 채널 최장 유지 창");
_Static_assert(P_TOF_RATE_SI * P_F1_HOLD_WALK_MAX_SI < (float)F1_HIST, "F1_HIST < ToF 최장 유지 창");
_Static_assert(P_US_RATE_SI * P_F1_HOLD_WALK_MAX_SI < (float)F1_HIST, "F1_HIST < 아래 초음파 최장 유지 창");
_Static_assert(P_F1_US_VOTE_N <= 8 && P_F1_US_VOTE_K <= P_F1_US_VOTE_N, "F1.US_VOTE: n ≤ 8(비트 이력), k ≤ n");

float f1_x_max(int ch) { return ch == F1_USU ? P_USU_X_MAX_SI : P_F1_BAND_X_MAX_SI; }

float f1_beta(int ch) {
    if (ch == F1_US) return P_US_BETA_SI;
    if (ch == F1_USU) return P_USU_BETA_SI;
    return P_TOF_FOV_V_SI / (2.0f * F1_TOF_GRID);
}

/* (식 6-2) w = w_beam + 2·r·σ_θ,  w_beam = r·sin β·cos ε,  cos ε = sqrt(1 − sin²ε) (ε ∈ [−90°, 90°]) */
float f1_half_width(float r, float sin_eps, float beta, float sig_th) {
    float c2 = 1.0f - sin_eps * sin_eps;
    float cos_eps = mx_sqrtf(c2 > 0.0f ? c2 : 0.0f);
    return r * mx_sinf(beta) * cos_eps + 2.0f * r * sig_th;
}

/* (식 6-1) */
int f1_sample_positive(const cl_out_t *o, int ch, float sig_th, int cold, int asc) {
    if (o->cls != CL_NEAR) return 0;
    if (o->x > f1_x_max(ch)) return 0;
    if (cold) return 1;                    /* COLD: 대역 없이(로직 §2.2) */
    if (ch == F1_TOF && asc) return 0;     /* ToF 열이 ASC면 뺀다(FR-F4-02) */
    float w = f1_half_width(o->r, o->sin_eps, f1_beta(ch), sig_th);
    return o->z - w <= P_F1_BAND_Z_HI_SI && o->z + w >= P_F1_BAND_Z_LO_SI;
}

int f1_imu_fail_positive(int ch, float r) {
    if (ch == F1_USU) return r < P_USU_IMU_FAIL_R_SI;
#if P_F1_IMU_FAIL_R_ENABLED
    if (ch == F1_US) return r < P_F1_IMU_FAIL_R_SI;
#endif
    return 0;
}

/* (식 6-3) */
float f1_t_hold(int walk, float T_sw) {
    if (!walk || !(T_sw > 0.0f)) return P_F1_HOLD_STILL_SI;
    float t = P_F1_HOLD_WALK_FACTOR_SI * T_sw;
    if (t < P_F1_HOLD_WALK_MIN_SI) t = P_F1_HOLD_WALK_MIN_SI;
    if (t > P_F1_HOLD_WALK_MAX_SI) t = P_F1_HOLD_WALK_MAX_SI;
    return t;
}

/* (식 6-3a) */
float f1_t_hold_up(float T_hold, float x_last_up) {
    float t = x_last_up / P_F1_HOLD_UP_V_MIN_SI;
    return t > T_hold ? t : T_hold;
}

void f1_init(f1_t *f) { memset(f, 0, sizeof *f); }

static int popcount8(uint8_t v) {
    int n = 0;
    for (; v; v &= (uint8_t)(v - 1u)) n++;
    return n;
}

void f1_event(f1_t *f, int ch, uint64_t t, int n_pos, float x_min) {
    ALGO_ASSERT(ch >= 0 && ch < F1_NCH);
    if (ch < 0 || ch >= F1_NCH) return;   /* 펌웨어 단언은 세고 계속 가므로(fw_assert.c) 범위 밖 쓰기를 막는다 */
    int pos = n_pos > 0;
#if P_F1_US_VOTE_ENABLED
    if (ch != F1_TOF) {   /* 초음파 다수결 [미결]: 최근 n핑 중 k핑 */
        uint8_t mask = (uint8_t)((1u << P_F1_US_VOTE_N) - 1u);
        f->vote[ch] = (uint8_t)(((f->vote[ch] << 1) | (uint8_t)pos) & mask);
        pos = pos && popcount8(f->vote[ch]) >= P_F1_US_VOTE_K;
    }
#else
    (void)popcount8;
#endif
    if (!pos) return;
    f->t_last[ch] = t;
    f->have[ch] = 1;
    if (ch == F1_USU) f->x_last_up = x_min;
    uint8_t i = (uint8_t)((f->hh[ch] + f->hn[ch]) % F1_HIST);
    if (f->hn[ch] == F1_HIST) {
        f->hh[ch] = (uint8_t)((f->hh[ch] + 1u) % F1_HIST);
        f->hn[ch]--;
        i = (uint8_t)((f->hh[ch] + f->hn[ch]) % F1_HIST);
    }
    f->hist[ch][i].t = t;
    f->hist[ch][i].x = x_min;
    f->hn[ch]++;
    f->bits_since |= (uint8_t)(1u << ch);
}

static uint64_t s_to_us(float s) { return (uint64_t)(s * US_PER_S); }

/* now보다 hold 넘게 이른가(t가 now보다 늦으면 아님) */
static int older_than(uint64_t t, uint64_t now, uint64_t hold_us) { return now > t && now - t > hold_us; }

void f1_update(f1_t *f, uint64_t now, int walk, float T_sw, int stop, f1_out_t *out) {
    memset(out, 0, sizeof *out);
    float T = f1_t_hold(walk, T_sw);
    uint64_t hold[F1_NCH];
    hold[F1_US] = hold[F1_TOF] = s_to_us(T);
    hold[F1_USU] = s_to_us(f->have[F1_USU] ? f1_t_hold_up(T, f->x_last_up) : T);
    int active = 0, recent = 0;
    float xa = 0.0f;
    int have_x = 0;
    uint64_t period = s_to_us(P_US_FRAME_SI > 1.0f / P_TOF_RATE_SI ? P_US_FRAME_SI : 1.0f / P_TOF_RATE_SI);
    for (int ch = 0; ch < F1_NCH; ch++) {
        while (f->hn[ch] && older_than(f->hist[ch][f->hh[ch]].t, now, hold[ch])) {   /* 창 밖 양성을 버린다 */
            f->hh[ch] = (uint8_t)((f->hh[ch] + 1u) % F1_HIST);
            f->hn[ch]--;
        }
        if (f->have[ch] && !older_than(f->t_last[ch], now, hold[ch])) active = 1;
        if (f->have[ch] && !older_than(f->t_last[ch], now, period)) recent = 1;
        for (uint8_t k = 0; k < f->hn[ch]; k++) {   /* (식 6-3) x_alarm = 유지 창 안 최소 x(채널마다 자기 창) */
            float x = f->hist[ch][(f->hh[ch] + k) % F1_HIST].x;
            if (!have_x || x < xa) {
                xa = x;
                have_x = 1;
            }
        }
    }
    uint8_t prev = f->state;
    if (!active) {
        if (prev != F1_CLEAR) out->ev_clear = 1;
        f->state = F1_CLEAR;
    } else {
        if (prev == F1_CLEAR) {
            out->ev_start = 1;
            out->ch_bits = f->bits_since;
            f->t_active_since = now;
            f->state = F1_ALERT;
        }
        if (f->state == F1_REMIND) {
            if (!stop || (have_x && xa <= f->x_remind_ref - P_F1_REMIND_APPROACH_SI)) {   /* 다가가거나 걸음 → ALERT */
                f->state = F1_ALERT;
                f->t_active_since = now;
            } else if (now >= f->t_remind_next) {
                out->pulse = 1;
                f->t_remind_next = now + (uint64_t)P_F1_REMIND_PERIOD_US;
            }
        }
        if (f->state != F1_REMIND) {
            f->state = recent ? F1_ALERT : F1_HOLD;
            if (stop && now - f->t_active_since > (uint64_t)P_F1_REMIND_AFTER_US) {   /* 정지 중 오래 지속 → 상기 */
                f->state = F1_REMIND;
                f->x_remind_ref = xa;
                out->pulse = 1;
                f->t_remind_next = now + (uint64_t)P_F1_REMIND_PERIOD_US;
            }
        }
    }
    f->bits_since = 0;
    out->state = f->state;
    out->active = f->state != F1_CLEAR;
    out->remind = f->state == F1_REMIND;
    out->x_alarm = out->active && have_x ? xa : 0.0f;
}

/* ── 채널 무효 ── */

void f1h_init(f1_health_t *h, uint64_t now) {
    memset(h, 0, sizeof *h);
    h->tof_last_frame = now;   /* 부팅 뒤 첫 프레임까지도 FLT.TOF_NOFRAME 주기로 본다 */
    for (int c = 0; c < F1_NCH; c++) h->judged_last[c] = now;
}

void f1h_judged(f1_health_t *h, int ch, uint64_t t) {
    if (t > h->judged_last[ch]) h->judged_last[ch] = t;
}

/* (I6, FLT.DIST_EVENT_T) 판정에 쓴 사건이 이 시간 동안 하나도 없다: 핑이 없거나, 와도 자세를 못 얻어 모두 버린다 */
static int not_judged(const f1_health_t *h, int ch, uint64_t now) {
    return now > h->judged_last[ch] && now - h->judged_last[ch] > (uint64_t)P_FLT_DIST_EVENT_T_US;
}

/* 고착: 지팡이가 FLT.US_STUCK.min_rate 넘게 돌고 있는데 r이 dr 안에서 hold 동안 같다 */
static int stuck_step(uint64_t t, float r, float w_abs, float *ref, uint64_t *since) {
    if (!(w_abs >= P_FLT_US_STUCK_MIN_RATE_SI)) {
        *since = 0;
        return 0;
    }
    float d = r - *ref;
    if (!*since || d > P_FLT_US_STUCK_DR_SI || d < -P_FLT_US_STUCK_DR_SI) {
        *ref = r;
        *since = t;
        return 0;
    }
    return t - *since >= (uint64_t)P_FLT_US_STUCK_HOLD_US;
}

void f1h_us_ping(f1_health_t *h, uint64_t t, int noecho, float r, int walk, float w_abs) {
    int noecho_inv = 0, stuck = 0;
    if (noecho) {
        h->us_stuck_since = 0;
        if (!walk) {
            h->us_noecho_since = 0;
        } else {
            if (!h->us_noecho_since) h->us_noecho_since = t;
            noecho_inv = t - h->us_noecho_since >= (uint64_t)P_FLT_US_NOECHO_INVALID_US;
        }
    } else {
        h->us_noecho_since = 0;
        stuck = stuck_step(t, r, w_abs, &h->us_stuck_r, &h->us_stuck_since);
    }
    h->us_invalid = (uint8_t)(noecho_inv || stuck);
}

void f1h_usu_ping(f1_health_t *h, uint64_t t, int no_response, int noecho, float r, float w_abs) {
    if (no_response) {
        if (h->usu_dead_run < 255) h->usu_dead_run++;
    } else {
        h->usu_dead_run = 0;
    }
    int dead = h->usu_dead_run >= P_USU_DEAD_N;
    int stuck = 0;
    if (noecho || no_response) h->usu_stuck_since = 0;   /* 무에코는 고장이 아니다("앞이 비어 있음") */
    else stuck = stuck_step(t, r, w_abs, &h->usu_stuck_r, &h->usu_stuck_since);
    h->usu_invalid = (uint8_t)(dead || stuck);
}

void f1h_tof_frame(f1_health_t *h, uint64_t t, int n_valid) {
    h->tof_last_frame = t;
    h->tof_seen = 1;
    if (n_valid > 0) h->tof_novalid_since = 0;
    else if (!h->tof_novalid_since) h->tof_novalid_since = t;
}

void f1h_tick(f1_health_t *h, uint64_t now, f1_health_ev_t *ev) {
    uint64_t lim = s_to_us((float)P_FLT_TOF_NOFRAME / P_TOF_RATE_SI);   /* FLT.TOF_NOFRAME 주기 */
    memset(ev, 0, sizeof *ev);
    /* 판정한 사건이 없으면 그 채널은 쓸 수 없다. 조용히 멈추지 않는다(규칙 10) */
    uint8_t us_bad = (uint8_t)(h->us_invalid || not_judged(h, F1_US, now));
    uint8_t usu_bad = (uint8_t)(h->usu_invalid || not_judged(h, F1_USU, now));
    ev->us_on = us_bad && !h->us_rep;
    ev->us_off = !us_bad && h->us_rep;
    ev->usu_on = usu_bad && !h->usu_rep;
    ev->usu_off = !usu_bad && h->usu_rep;
    h->us_rep = us_bad;
    h->usu_rep = usu_bad;
    uint8_t tof_prev = h->tof_invalid;
    int noframe = now > h->tof_last_frame && now - h->tof_last_frame > lim;
    /* [해석] "유효 존 0개 지속"의 길이는 원문에 없어 프레임 없음과 같은 FLT.TOF_NOFRAME 주기로 본다 */
    int novalid = h->tof_novalid_since && now > h->tof_novalid_since && now - h->tof_novalid_since > lim;
    h->tof_invalid = (uint8_t)(noframe || novalid || not_judged(h, F1_TOF, now));
    ev->tof_on = h->tof_invalid && !tof_prev;
    ev->tof_off = !h->tof_invalid && tof_prev;
    int all = us_bad && usu_bad && h->tof_invalid;
    uint8_t all_prev = h->all_invalid;
    if (!all) {
        h->all_since = 0;
        h->all_invalid = 0;
    } else {
        if (!h->all_since) h->all_since = now;
        if (now - h->all_since >= (uint64_t)P_F1_BOTH_INVALID_T_US) h->all_invalid = 1;
    }
    ev->all_on = h->all_invalid && !all_prev;
    ev->all_off = !h->all_invalid && all_prev;
}

void f1h_suspend(f1_health_t *h, uint64_t now) {
    for (int c = 0; c < F1_NCH; c++) h->judged_last[c] = now;
    h->tof_last_frame = now;
    h->tof_novalid_since = 0;
    h->us_noecho_since = 0;
}

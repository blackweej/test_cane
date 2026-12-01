#include "f5_compare.h"

#include <string.h>

#include "mathx.h"

#define HALF 0.5f
#define QUARTER 0.25f
#define K_SIGMA_UNIF 3.0f   /* 식 6-8의 3σ (명세 식 안의 상수) */

int f5_usable(uint8_t flags) {
    return (flags & (uint8_t)(F5_FLAG_EDGE_MIX | F5_FLAG_GAP2 | F5_FLAG_FAR)) == 0u;
}

static float maxf(float a, float b) { return a > b ? a : b; }
static float absf(float a) { return a < 0.0f ? -a : a; }

void f5_uniformity(const f5_step_t *steps, int n_steps, f5_unif_t *o) {
    memset(o, 0, sizeof *o);
    o->state = F5_UNIF_UNKNOWN;
    uint8_t idx[P_F2_STEPS_MAX];
    int n = 0;
    for (int i = 0; i < n_steps && i < P_F2_STEPS_MAX; i++)
        if (f5_usable(steps[i].flags)) idx[n++] = (uint8_t)i;
    o->n = (uint8_t)n;
    if (n == 0) return;
    /* h 오름차순, 같으면 입력 순서(삽입 정렬은 안정) */
    uint8_t srt[P_F2_STEPS_MAX];
    for (int i = 0; i < n; i++) {
        uint8_t v = idx[i];
        int j = i;
        while (j > 0 && steps[srt[j - 1]].h > steps[v].h) {
            srt[j] = srt[j - 1];
            j--;
        }
        srt[j] = v;
    }
    if (n & 1) {
        const f5_step_t *m = &steps[srt[n / 2]];
        o->med = m->h;
        o->sig_med = m->sigma;
    } else {
        const f5_step_t *a = &steps[srt[n / 2 - 1]], *b = &steps[srt[n / 2]];
        o->med = HALF * (a->h + b->h);
        o->sig_med = mx_sqrtf(QUARTER * (a->sigma * a->sigma + b->sigma * b->sigma));   /* √((σ_a² + σ_b²)/4) */
    }
    o->has_med = 1;
    if (n == 1) return;   /* n ≤ 1: 판정 불가 */
    if (n == 2) {
        /* (식 6-8) n = 2: 심함 ⟺ |h_1 − h_2| > max(τ, 3·√(σ_1² + σ_2²))  (F2.UNIF_RULE_N2) */
        const f5_step_t *a = &steps[idx[0]], *b = &steps[idx[1]];
        o->dev = absf(a->h - b->h);
        o->thr = maxf(P_F2_UNIF_SEVERE_SI, K_SIGMA_UNIF * mx_sqrtf(a->sigma * a->sigma + b->sigma * b->sigma));
        o->worst = idx[1];
        if (!P_F2_UNIF_RULE_N2) return;   /* 규칙을 끄면 판정 불가 */
        o->state = o->dev > o->thr ? F5_UNIF_SEVERE : F5_UNIF_OK;
        return;
    }
    /* (식 6-8) n ≥ 3: 심함 ⟺ max_k |h_k − med(h)| > max(τ, 3·√(σ_h,k² + σ_med²)) */
    float best = -1.0f;
    o->state = F5_UNIF_OK;
    for (int i = 0; i < n; i++) {
        const f5_step_t *s = &steps[idx[i]];
        float dev = absf(s->h - o->med);
        float thr = maxf(P_F2_UNIF_SEVERE_SI, K_SIGMA_UNIF * mx_sqrtf(s->sigma * s->sigma + o->sig_med * o->sig_med));
        float margin = dev - thr;
        if (margin > best) {
            best = margin;
            o->worst = idx[i];
            o->dev = dev;
            o->thr = thr;
        }
        if (dev > thr) o->state = F5_UNIF_SEVERE;
    }
}

int8_t f5_compare(const f5_unif_t *u, const f5_ref_t *ref) {
    if (!u->has_med || ref == 0 || ref->samples == 0u) return F5_LEVEL_NONE;
    /* (식 6-7) Δ = x̃ − riser_ref,  σ_Δ = √(σ_med² + sd_ref²/samples_ref),  τ_c = max(floor, k_sigma·σ_Δ)
     *          단계 0 (|Δ| ≤ τ_c), ±1 (τ_c < |Δ| ≤ much_factor·τ_c), ±2 (그 이상), 부호 = sign(Δ) */
    float d = u->med - ref->riser;
    float sd = mx_sqrtf(u->sig_med * u->sig_med + ref->sd * ref->sd / (float)ref->samples);
    float tau = maxf(P_F2_CMP_TAU_FLOOR_SI, (float)P_F2_CMP_TAU_K_SIGMA * sd);
    float a = absf(d);
    int8_t lv = a <= tau ? 0 : (a <= P_F2_CMP_TAU_MUCH_FACTOR * tau ? 1 : 2);
    return d < 0.0f ? (int8_t)-lv : lv;
}

_Static_assert(P_F2_REG_MIN_STEPS >= 2, "표본 표준편차는 단이 둘 이상이어야 한다");

int f5_reg_candidate(const f5_step_t *steps, int n_steps, const f5_unif_t *u, f5_cand_t *o) {
    memset(o, 0, sizeof *o);
    int n = 0;
    float sum = 0.0f;
    for (int i = 0; i < n_steps && i < P_F2_STEPS_MAX; i++) {
        if (!f5_usable(steps[i].flags)) continue;
        o->h[n++] = steps[i].h;
        sum += steps[i].h;
        if (steps[i].flags & F5_FLAG_FIRST_FROM_IMU) o->warn |= (uint8_t)F5_WARN_FIRST_FROM_IMU;
    }
    o->n = (uint8_t)n;
    if (n < P_F2_REG_MIN_STEPS) return 0;
    /* 표본 표준편차 s = √(Σ(h_k − h̄)² / (n − 1)) (§6.6 "그 단들의 표본 표준편차") */
    float mean = sum / (float)n, ss = 0.0f;
    for (int i = 0; i < n; i++) {
        float d = o->h[i] - mean;
        ss += d * d;
    }
    o->sd = mx_sqrtf(ss / (float)(n - 1));
    o->med = u->med;
    if (o->sd > P_F2_REG_SD_WARN_SI) o->warn |= (uint8_t)F5_WARN_SD;
    if (u->state == F5_UNIF_SEVERE) o->warn |= (uint8_t)F5_WARN_SEVERE;
    return 1;
}

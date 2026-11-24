#include "variants.h"

#include <string.h>

#include "mathx.h"
#include "params.h"

#define US_PER_S 1000000.0f   /* 단위 정의 */

void vs_init(vs_t *v, int variant, float gap_min, float t_agree) {
    memset(v, 0, sizeof *v);
    v->variant = variant;
    v->gap_min = gap_min;
    v->t_agree = t_agree;
    si_init(&v->s);
}

void vs_stop_begin(vs_t *v, uint64_t now) {
    if (v->variant == V_FW) {
        si_stop_begin(&v->s, now);
        return;
    }
    float gap = v->had_stop ? (float)(now - v->t_stop_end) / US_PER_S : 0.0f;
    if (!v->had_stop || gap >= v->gap_min) v->open = 0;   /* 다른 정지: 새 표를 낸다 */
}

void vs_stop_end(vs_t *v, uint64_t now) {
    if (v->variant == V_FW) si_stop_end(&v->s, now);
    v->t_stop_end = now;
    v->had_stop = 1;
}

static float absf(float x) { return x < 0.0f ? -x : x; }

static int agree(const float a[3], const float b[3], float tol) {
    for (int i = 0; i < 3; i++)
        if (absf(a[i] - b[i]) > tol) return 0;
    return 1;
}

/* k·σ_b̂ + abs,  σ_b̂ = N_g/√T (식 4-5에서 D·Δt를 뺀 부분) */
static float gate0(float T) {
    return (float)P_GND_BIAS_GATE_K_SIGMA * (P_IMU_GYRO_ND_SI / mx_sqrtf(T)) + P_GND_BIAS_GATE_ABS_SI;
}

static void take(vs_t *v, const float b[3], float T, uint64_t now) {
    si_t *s = &v->s;
    for (int i = 0; i < 3; i++) s->b[i] = b[i];
    s->L = T < P_STILL_BIAS_WMAX_SI ? T : P_STILL_BIAS_WMAX_SI;
    s->t_accept = now;
    s->n_rej = 0;
}

static void chain_reset(vs_t *v) {
    v->have_last = 0;
    v->chain_t = 0.0f;
    memset(v->sum, 0, sizeof v->sum);
}

int vs_bias(vs_t *v, const float bc[3], float T, const float seg[3], float T_seg, uint64_t now) {
    if (v->variant == V_FW) return si_bias(&v->s, bc, T, now);
    si_t *s = &v->s;
    if (!(T > 0.0f)) return SI_REJECT;
    if (!s->have) {   /* 첫 정지: 원본에 맡긴다(게이트 없음) */
        v->open = 0;
        chain_reset(v);
        return si_bias(s, bc, T, now);
    }
    /* (식 4-5) 원본 si_bias와 같은 게이트. 통과면 원본이 가중 평균을 한다 */
    uint64_t d = now > s->t_accept ? now - s->t_accept : 0u;
    uint32_t d32 = d > UINT32_MAX ? UINT32_MAX : (uint32_t)d;
    float tol = gate0(T) + P_STILL_BIAS_DRIFT_SI * ((float)d32 / US_PER_S);
    if (agree(bc, s->b, tol)) {
        v->open = 0;
        chain_reset(v);
        return si_bias(s, bc, T, now);
    }
    if (v->variant == V_CUR) {   /* 옛 규칙: 재적용마다 한 표 */
        if (s->n_rej == SI_AGREE_MAX) {
            for (int k = 1; k < SI_AGREE_MAX; k++) memcpy(s->rej[k - 1], s->rej[k], sizeof s->rej[0]);
            s->n_rej--;
        }
        memcpy(s->rej[s->n_rej++], bc, sizeof s->rej[0]);
        if (s->n_rej < P_STILL_BIAS_AGREE) return SI_REJECT;
        for (int k = s->n_rej - P_STILL_BIAS_AGREE + 1; k < s->n_rej; k++)
            if (!agree(s->rej[k - 1], s->rej[k], gate0(T))) return SI_REJECT;
        take(v, bc, T, now);
        return SI_AGREE;
    }
    if (v->variant == V_A) {
        if (!v->open) {
            if (s->n_rej == SI_AGREE_MAX) {
                for (int k = 1; k < SI_AGREE_MAX; k++) memcpy(s->rej[k - 1], s->rej[k], sizeof s->rej[0]);
                s->n_rej--;
            }
            s->n_rej++;
            v->open = 1;
        }
        memcpy(s->rej[s->n_rej - 1], bc, sizeof s->rej[0]);   /* 이 정지의 표를 새 후보로 덮어쓴다 */
        if (s->n_rej < P_STILL_BIAS_AGREE) return SI_REJECT;
        for (int k = s->n_rej - P_STILL_BIAS_AGREE + 1; k < s->n_rej; k++)
            if (!agree(s->rej[k - 1], s->rej[k], gate0(T))) return SI_REJECT;
        take(v, bc, T, now);
        v->open = 0;
        return SI_AGREE;
    }
    if (v->variant == V_B) {
        if (!(T_seg > 0.0f)) return SI_REJECT;
        if (!v->have_last || !agree(v->last, seg, gate0(T_seg))) chain_reset(v);
        int first = !v->have_last;
        memcpy(v->last, seg, sizeof v->last);
        v->have_last = 1;
        v->chain_t += T_seg;
        for (int i = 0; i < 3; i++) v->sum[i] += seg[i] * T_seg;
        if (first || v->chain_t < v->t_agree) return SI_REJECT;
        float m[3] = {v->sum[0] / v->chain_t, v->sum[1] / v->chain_t, v->sum[2] / v->chain_t};
        take(v, m, v->chain_t, now);
        chain_reset(v);
        return SI_AGREE;
    }
    return SI_REJECT;   /* C */
}

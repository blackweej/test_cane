#include "stopinit.h"

#include "algo_ram.h"
#include "mathx.h"
#include "params.h"

_Static_assert(P_STILL_BIAS_AGREE >= 1 && P_STILL_BIAS_AGREE <= SI_AGREE_MAX, "STILL.BIAS_AGREE ≤ SI_AGREE_MAX");

#define US_PER_S 1000000.0f   /* 단위 정의 */

void ALGO_RAM(si_init)(si_t *s) {
    volatile unsigned char *p = (volatile unsigned char *)s;   /* memset 대신(코어0, 규칙 5) */
    for (unsigned i = 0; i < sizeof *s; i++) p[i] = 0;
}

void ALGO_RAM(si_stop_begin)(si_t *s, uint64_t now) {
    if (!s->had_stop || now - s->t_stop_end >= (uint64_t)P_STILL_BIAS_VOTE_GAP_US) s->open = 0;   /* 다른 정지: 새 표 */
}

void ALGO_RAM(si_stop_end)(si_t *s, uint64_t now) {
    s->t_stop_end = now;
    s->had_stop = 1;
}

static float abs_f(float x) { return x < 0.0f ? -x : x; }

/* 이웃한 두 후보가 일치하는가: 축마다 차 ≤ k·σ_b̂ + abs (연속 일치 규칙, 명세 §4.5 [제안]) */
static int agree(const float a[3], const float b[3], float tol) {
    for (int i = 0; i < 3; i++)
        if (abs_f(a[i] - b[i]) > tol) return 0;
    return 1;
}

int ALGO_RAM(si_bias)(si_t *s, const float bc[3], float T_still, uint64_t now) {
    if (!(T_still > 0.0f)) return SI_REJECT;
    float tol0 = (float)P_GND_BIAS_GATE_K_SIGMA * (P_IMU_GYRO_ND_SI / mx_sqrtf(T_still)) + P_GND_BIAS_GATE_ABS_SI;
    if (!s->have) {   /* COLD의 첫 정지: b_p를 모르니 게이트 없이 받는다 */
        int fl = SI_FIRST;
        for (int i = 0; i < 3; i++) {
            s->b[i] = bc[i];
            if (abs_f(bc[i]) > P_IMU_GYRO_B0_MAX_SI) fl |= SI_B0_BIG;
        }
        s->L = T_still < P_STILL_BIAS_WMAX_SI ? T_still : P_STILL_BIAS_WMAX_SI;
        s->t_accept = now;
        s->have = 1;
        s->n_rej = 0;
        s->open = 0;
        return fl;
    }
    uint64_t d = now > s->t_accept ? now - s->t_accept : 0u;
    uint32_t d32 = d > UINT32_MAX ? UINT32_MAX : (uint32_t)d;   /* 32비트로 묶어 VCVT로 바꾼다 */
    float dt = (float)d32 / US_PER_S;
    float tol = tol0 + P_STILL_BIAS_DRIFT_SI * dt;   /* (식 4-5) D·Δt 항이 온도 모델을 대신한다 */
    int pass = 1;
    for (int i = 0; i < 3; i++)
        if (abs_f(bc[i] - s->b[i]) > tol) pass = 0;
    if (pass) {   /* 정지 길이로 가중 평균: b ← (L·b_p + T·b_c)/(L + T),  L은 STILL.BIAS_WMAX에서 자름 */
        float L = s->L;
        for (int i = 0; i < 3; i++) s->b[i] = (L * s->b[i] + T_still * bc[i]) / (L + T_still);
        L += T_still;
        s->L = L < P_STILL_BIAS_WMAX_SI ? L : P_STILL_BIAS_WMAX_SI;
        s->t_accept = now;
        s->n_rej = 0;
        s->open = 0;
        return SI_ACCEPT;
    }
    /* 거부: 이 정지의 표로 보관한다(같은 정지의 재적용은 덮어쓴다). 서로 다른 STILL.BIAS_AGREE번 연속 정지의 표가 이웃끼리 일치하면
     * 마지막 후보를 받는다 */
    if (!s->open) {
        if (s->n_rej == SI_AGREE_MAX) {
            for (int k = 1; k < SI_AGREE_MAX; k++)
                for (int i = 0; i < 3; i++) s->rej[k - 1][i] = s->rej[k][i];
            s->n_rej--;
        }
        s->n_rej++;
        s->open = 1;
    }
    for (int i = 0; i < 3; i++) s->rej[s->n_rej - 1][i] = bc[i];
    if (s->n_rej >= P_STILL_BIAS_AGREE) {
        int ok = 1;
        for (int k = s->n_rej - P_STILL_BIAS_AGREE + 1; k < s->n_rej; k++)
            if (!agree(s->rej[k - 1], s->rej[k], tol0)) ok = 0;
        if (ok) {
            for (int i = 0; i < 3; i++) s->b[i] = bc[i];
            s->L = T_still < P_STILL_BIAS_WMAX_SI ? T_still : P_STILL_BIAS_WMAX_SI;
            s->t_accept = now;
            s->n_rej = 0;
            s->open = 0;
            return SI_AGREE;
        }
    }
    return SI_REJECT;
}

/* (식 4-6) q_C = normalize(1 + v_z, v_y, −v_x, 0): v를 e_z로 돌리는 최소 회전(축이 수평이라 요는 그대로) */
int ALGO_RAM(si_gravity)(quatf q, const float f_mean[3], quatf *qc) {
    float n = mx_sqrtf(f_mean[0] * f_mean[0] + f_mean[1] * f_mean[1] + f_mean[2] * f_mean[2]);
    if (!(n > 0.0f)) return 0;
    float fu[3] = {f_mean[0] / n, f_mean[1] / n, f_mean[2] / n};
    float v[3];
    q_rotate(q, fu, v);
    if (v[2] <= P_STILL_FLIP_VZ) return 0;   /* 뒤집힘: 재정렬하지 않고 로그 */
    quatf c = {1.0f + v[2], v[1], -v[0], 0.0f};
    *qc = q_normalize(c);
    return 1;
}

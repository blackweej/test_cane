/* 진행 방위 θ_center (명세 §6.4). 설명은 theta_ctr.h */
#include "theta_ctr.h"

#include <string.h>

#include "mathx.h"
#include "params.h"

#define US_PER_S 1000000.0f   /* 단위 정의 */

void thc_init(thc_t *h) { memset(h, 0, sizeof *h); }

void thc_reset_tp(thc_t *h) { h->n_tp = 0; }

void thc_turn(thc_t *h, uint64_t t, float psi) {
    h->tp_s[1] = h->tp_s[0];
    h->tp_c[1] = h->tp_c[0];
    h->tp_s[0] = mx_sinf(mx_wrap_pi(psi));
    h->tp_c[0] = mx_cosf(mx_wrap_pi(psi));
    if (h->n_tp < 2) h->n_tp++;
    h->t_tp = t;
}

static float dt_s(uint64_t a, uint64_t b) {   /* b − a [s], 음수·과대는 묶는다 */
    if (b <= a) return 0.0f;
    uint64_t d = b - a;
    return (float)(d > UINT32_MAX ? UINT32_MAX : (uint32_t)d) / US_PER_S;
}

void thc_update(thc_t *h, uint64_t t, float psi, int walk, int idle) {
    if (idle) return;   /* IDLE: 마지막 값 유지 */
    float ps = mx_sinf(mx_wrap_pi(psi)), pc = mx_cosf(mx_wrap_pi(psi));
    if (!h->have) {
        h->s = ps;
        h->c = pc;
        h->have = 1;
        h->t_last = t;
        h->theta = mx_heading(ps, pc);
        return;
    }
    int tp_ok = walk && h->n_tp >= 2 && t >= h->t_tp && t - h->t_tp <= (uint64_t)P_F3_NO_TP_T_US;
    if (tp_ok) {   /* 마지막 두 반환점 ψ의 원형 평균 */
        float s = h->tp_s[0] + h->tp_s[1], c = h->tp_c[0] + h->tp_c[1];
        float n = mx_sqrtf(s * s + c * c);
        if (n > 0.0f) {   /* 정반대 두 방위면 평균이 없다: 저역통과로 */
            h->s = s / n;
            h->c = c / n;
            h->t_last = t;
            h->theta = mx_heading(h->s, h->c);
            return;
        }
    }
    float tau = walk ? P_F3_LPF_TAU_WALK_NO_TP_SI : P_F3_LPF_TAU_STOP_SI;
    float x = -dt_s(h->t_last, t) / tau;
    float a = x < -1.0f ? 1.0f : 1.0f - mx_expf(x);   /* mx_expf 범위 [−1, 0]. Δt > τ면 e⁻¹ 아래라 그냥 새 값 쪽으로 [해석] */
    h->s += a * (ps - h->s);
    h->c += a * (pc - h->c);
    h->t_last = t;
    if (h->s != 0.0f || h->c != 0.0f) h->theta = mx_heading(h->s, h->c);
}

float thc_heading(quatf q) {
    static const float shaft_raw[3] = P_MNT_CANE_AXIS_SHAFT_BODY, fwd_raw[3] = P_MNT_CANE_AXIS_FWD_BODY;
    float sh[3], fw[3], a[3];
    float ns = mx_sqrtf(shaft_raw[0] * shaft_raw[0] + shaft_raw[1] * shaft_raw[1] + shaft_raw[2] * shaft_raw[2]);
    float nf = mx_sqrtf(fwd_raw[0] * fwd_raw[0] + fwd_raw[1] * fwd_raw[1] + fwd_raw[2] * fwd_raw[2]);
    for (int i = 0; i < 3; i++) {   /* 레지스트리 값은 반올림돼 있어 단위로(sweep.c와 같은 처리) */
        sh[i] = shaft_raw[i] / ns;
        fw[i] = fwd_raw[i] / nf;
    }
    q_rotate(q, sh, a);
    if (mx_sqrtf(a[0] * a[0] + a[1] * a[1]) < mx_sinf(P_F3_SHAFT_VERTICAL_SI)) q_rotate(q, fw, a);
    return mx_heading(a[0], a[1]);
}

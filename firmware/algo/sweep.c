#include "sweep.h"

#include "algo_ram.h"
#include "mathx.h"
#include "params.h"

#define US_PER_S 1000000.0f   /* 단위 정의 */

/* const 배열은 .rodata(플래시)에 들어가므로 코어0에서 읽지 않게 RAM 변수로 둔다(att_prop.c와 같은 이유) */
static float s_shaft[3] = P_MNT_CANE_AXIS_SHAFT_BODY;
static float s_fwd[3] = P_MNT_CANE_AXIS_FWD_BODY;

void ALGO_RAM(sw_reset)(sw_t *s) {
    volatile unsigned char *p = (volatile unsigned char *)s;   /* memset 대신(코어0, 규칙 5) */
    for (unsigned i = 0; i < sizeof *s; i++) p[i] = 0;
    s->sin_sv = mx_sinf(P_F3_SHAFT_VERTICAL_SI);
    float ns = mx_sqrtf(s_shaft[0] * s_shaft[0] + s_shaft[1] * s_shaft[1] + s_shaft[2] * s_shaft[2]);
    float nf = mx_sqrtf(s_fwd[0] * s_fwd[0] + s_fwd[1] * s_fwd[1] + s_fwd[2] * s_fwd[2]);
    for (int i = 0; i < 3; i++) {   /* 레지스트리 값은 반올림돼 있어 단위로 맞춘다(연직 판정이 ‖(a_x, a_y)‖를 본다) */
        s_shaft[i] /= ns;
        s_fwd[i] /= nf;
    }
}

static float abs_f(float x) { return x < 0.0f ? -x : x; }

static float us_to_s(uint64_t d) {
    uint32_t d32 = d > UINT32_MAX ? UINT32_MAX : (uint32_t)d;   /* 64비트 → float는 libgcc(플래시)라 32비트로 묶는다 */
    return (float)d32 / US_PER_S;
}

void ALGO_RAM(sw_sample)(sw_t *s, quatf q, const float w_mb[3], uint64_t t, sw_out_t *o) {
    float ww[3], a[3];
    q_rotate(q, w_mb, ww);
    float wz = ww[2];                        /* (식 4-7) ω_z = e_zᵀ(q ⊗ (ω̃ − b̂) ⊗ q*) */
    q_rotate(q, s_shaft, a);
    uint8_t fwd = 0;
    if (mx_sqrtf(a[0] * a[0] + a[1] * a[1]) < s->sin_sv) {   /* 축이 거의 연직: 손잡이 전방 축으로 */
        q_rotate(q, s_fwd, a);
        fwd = 1;
    }
    float psi = mx_heading(a[0], a[1]);
    o->wz = wz;
    o->psi = psi;
    o->fwd = fwd;
    o->switched = fwd != s->fwd;
    o->turn = 0;
    o->T_sw = 0.0f;
    o->Psi = 0.0f;
    s->fwd = fwd;
    if (!s->have_ref) {
        s->psi_ref = psi;
        s->have_ref = 1;
    }
    int8_t sg = (int8_t)((wz > 0.0f) - (wz < 0.0f));
    if (sg && s->sign && sg != s->sign && s->wmax > P_F3_TP_MIN_RATE_SI &&
        abs_f(mx_wrap_pi(psi - s->psi_ref)) >= P_F3_TP_MIN_AMP_SI) {
        o->turn = 1;
        if (s->n_tp >= 2) o->T_sw = us_to_s(t - s->t_tp[1]);                   /* T̂_sw = t_k − t_{k−2} */
        if (s->n_tp >= 1) o->Psi = abs_f(mx_wrap_pi(psi - s->psi_tp[0])) * 0.5f;   /* Ψ̂ = |wrap(ψ_k − ψ_{k−1})|/2 */
        s->t_tp[1] = s->t_tp[0];
        s->psi_tp[1] = s->psi_tp[0];
        s->t_tp[0] = t;
        s->psi_tp[0] = psi;
        if (s->n_tp < 2) s->n_tp++;
        s->psi_ref = psi;
        s->wmax = 0.0f;
    }
    if (abs_f(wz) > s->wmax) s->wmax = abs_f(wz);
    if (sg) s->sign = sg;
}

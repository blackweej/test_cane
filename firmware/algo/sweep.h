/* 요와 반환점 (명세 §4.6, 식 4-7). 코어0(sweep_tp)이 IMU 표본마다 부른다. 순수 C11(규칙 13), ALGO_RAM(규칙 5).
 *
 *   (식 4-7)  ω_z = e_zᵀ·(q ⊗ (ω̃ − b̂_g) ⊗ q*)
 *             a = q ⊗ e_shaft ⊗ q*;  ‖(a_x, a_y)‖ < sin(F3.SHAFT_VERTICAL)이면 a = q ⊗ e_fwd ⊗ q*
 *             ψ = heading(a) = atan2(a_x, a_y)
 *
 * 반환점(로직 §5.2, FR-F1-01): ω_z 부호가 바뀌는 표본에서, 직전 반환점 이후 |ω_z| 최댓값 > F3.TP_MIN_RATE이고
 * |wrap180(ψ − ψ_prev_tp)| ≥ F3.TP_MIN_AMP이면 TP_k = (t, ψ). TURN(t, ψ_k, T̂_sw = t_k − t_{k−2}, Ψ̂ = |wrap180(ψ_k − ψ_{k−1})|/2).
 * `[해석]` 첫 반환점의 ψ_prev_tp는 sw_reset 뒤 첫 표본의 ψ(STOP → WALK에서 반환점 기록을 지운다, §5.2). */
#ifndef CANE_ALGO_SWEEP_H
#define CANE_ALGO_SWEEP_H

#include <stdint.h>

#include "quat.h"

typedef struct {
    uint64_t t_tp[2];   /* 직전 두 반환점 시각: [0] = k−1, [1] = k−2 */
    float psi_tp[2];
    uint8_t n_tp;       /* 기억한 반환점 수(0–2) */
    float psi_ref;      /* 진폭 비교 기준(직전 반환점 ψ, 없으면 시작 ψ) */
    uint8_t have_ref;
    float wmax;         /* 직전 반환점 이후 |ω_z| 최대 */
    int8_t sign;        /* 직전 0이 아닌 ω_z 부호 */
    uint8_t fwd;        /* 전방축으로 바꿔 쓰는 중 */
    float sin_sv;       /* sin(F3.SHAFT_VERTICAL) */
} sw_t;

typedef struct {
    float wz;           /* ω_z [rad/s] */
    float psi;          /* ψ [rad], [0, 2π) */
    uint8_t fwd;        /* 전방축 사용 중(지팡이 축이 거의 연직) */
    uint8_t switched;   /* 이 표본에서 축을 바꿨다(ψ가 튈 수 있다, 요 상태 플래그) */
    uint8_t turn;       /* 이 표본이 반환점 */
    float T_sw;         /* TURN의 T̂_sw [s] (반환점이 셋 미만이면 0) */
    float Psi;          /* TURN의 Ψ̂ [rad] (반환점이 둘 미만이면 0) */
} sw_out_t;

void sw_reset(sw_t *s);
/* q: 자세, w_mb: ω̃ − b̂_g [rad/s], t: 표본 시각(Pico) */
void sw_sample(sw_t *s, quatf q, const float w_mb[3], uint64_t t, sw_out_t *o);

#endif

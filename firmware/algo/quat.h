/* 쿼터니언 (명세 §2.1, §4.3). q = (w, x, y, z), {B} → {W}, v_W = q ⊗ v_B ⊗ q*.
 * 각속도는 몸체 양이라 오른쪽에 곱한다(q ← q ⊗ δq). 중력 재정렬은 왼쪽(q_C ⊗ q, S3 stop_init).
 * 순수 C11(규칙 13). 코어0에서 부르는 함수는 ALGO_RAM(규칙 5). */
#ifndef CANE_ALGO_QUAT_H
#define CANE_ALGO_QUAT_H

typedef struct {
    float w, x, y, z;
} quatf;

#define QUATF_IDENTITY ((quatf){1.0f, 0.0f, 0.0f, 0.0f})

/* a ⊗ b (해밀턴 곱) */
quatf q_mul(quatf a, quatf b);
/* q / ‖q‖. ‖q‖ = 0이면 단언 */
quatf q_normalize(quatf q);

/* v' = q ⊗ (0, v) ⊗ q* (단위 q). t = 2(u × v), v' = v + w·t + u × t (u = 벡터부) */
void q_rotate(quatf q, const float v[3], float out[3]);

/* (식 4-2)  φ = (ω̃ − b̂_g) Δt,  θ = ‖φ‖,  δq = (c, s·φ),
 *           c = 1 − θ²/8 + θ⁴/384,  s = 1/2 − θ²/48 + θ⁴/3840,   q ← normalize(q ⊗ δq)
 * omega, bias는 rad/s, dt는 s. θ > MX_QEXP_THETA_MAX면 mx_qexp_cs가 단언한다. */
quatf q_propagate(quatf q, const float omega[3], const float bias[3], float dt);

#endif

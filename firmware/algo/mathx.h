/* 결정적 수학 (명세 §3.4). libm의 sinf, cosf, atan2f, acosf 등을 쓰지 않고 이 함수만 쓴다.
 * 순수 C11, pico-sdk 없음. 같은 코드가 호스트 재생에서 비트 단위로 같은 값을 내야 한다
 * (-ffp-contract=off -fno-fast-math, 기본 연산과 sqrt는 IEEE 정확 반올림).
 *
 * 허용 오차와 입력 범위 (명세 §3.4 표, 2026-11-03 결정). firmware/test/test_mathx.c가 잰다.
 *   mx_qexp_cs        |θ| ≤ 0.05 rad (밖이면 단언)   상대 ≤ 1e-7
 *   mx_sinf, mx_cosf  [−π, π]   (밖이면 단언)         절대 ≤ 1e-6
 *   mx_atan2f         모든 유한값, (0, 0) → 0         절대 ≤ 1e-6
 *   mx_asinf, acosf   |x| ≤ 0.95 (밖이면 단언)        절대 ≤ 1e-6
 *   mx_expf           [−1, 0]   (밖이면 단언)         상대 ≤ 1e-6
 *   sqrt              __builtin_sqrtf (M33 VSQRT, -fno-math-errno). IEEE 정확 반올림
 *
 * 두 벡터 사이 각, 쿼터니언 회전각에는 acos를 쓰지 않는다(1 근처 float 간격 때문에 작은 각을 못 가린다).
 * mx_vec_angle, mx_quat_angle을 쓴다. tools/check_math_usage.py가 강제한다.
 */
#ifndef CANE_ALGO_MATHX_H
#define CANE_ALGO_MATHX_H

/* 수학 상수 (float로 반올림한 값과 그 나머지). MX_PI는 float(π) = 3.14159274 > π. */
#define MX_PI 3.14159274101257324f
#define MX_PI_LO (-8.74227800037248e-08f)   /* π − MX_PI */
#define MX_HALF_PI 1.57079637050628662f
#define MX_HALF_PI_LO (-4.37113900018624e-08f)
#define MX_TWO_PI 6.28318548202514648f
#define MX_TWO_PI_LO (-1.74845560007450e-07f)

/* mx_qexp_cs의 입력 범위(명세 §3.4: 4000 dps × 1/1667 s = 0.042 rad를 덮는다) */
#define MX_QEXP_THETA_MAX 0.05f
/* mx_asinf, mx_acosf의 입력 범위 */
#define MX_ASIN_X_MAX 0.95f

/* 식 4-2: c = cos(θ/2) = 1 − θ²/8 + θ⁴/384,  s = sin(θ/2)/θ = 1/2 − θ²/48 + θ⁴/3840.
 * θ² = φ·φ 를 받는다(θ 자체는 필요 없어 sqrt를 아낀다). θ² ≤ MX_QEXP_THETA_MAX² 가 아니면 단언. */
void mx_qexp_cs(float theta_sq, float *c, float *s);

float mx_sinf(float x);
float mx_cosf(float x);
float mx_atan2f(float y, float x);
float mx_asinf(float x);
float mx_acosf(float x);
float mx_expf(float x);
float mx_sqrtf(float x);

/* wrap180의 SI판: ((a + π) mod 2π) − π, 결과 [−π, π). 직접 빼지 말고 이것을 거친다(명세 §2.1). */
float mx_wrap_pi(float a);
/* 방위 heading(v) = atan2(v_x, v_y), 시계방향 양수, 결과 [0, 2π) (명세 §2.1) */
float mx_heading(float vx, float vy);
/* 두 벡터 사이 각 atan2(‖a×b‖, a·b), [0, π] */
float mx_vec_angle(const float a[3], const float b[3]);
/* 쿼터니언 (w, x, y, z)의 회전각 2·atan2(‖v‖, |w|), [0, π] */
float mx_quat_angle(float w, float x, float y, float z);

#endif

/* 결정적 수학 (명세 §3.4). 다항식 계수는 테일러 전개의 1/n! 등 수학 상수다(규칙 2의 예외).
 * 코어0이 부르는 함수(sqrt, qexp, sin, cos, atan2, wrap, heading, vec_angle)는 ALGO_RAM이고, 그 안의 도우미는 항상 인라인이다(규칙 5).
 * 계수는 컴파일 시 IEEE float 나눗셈으로 접히므로 컴파일러와 무관하게 같은 비트다. */
#include "mathx.h"

#include <stdint.h>
#include <string.h>

#include "algo_assert.h"
#include "algo_ram.h"

float ALGO_RAM(mx_sqrtf)(float x) { return __builtin_sqrtf(x); }

static inline __attribute__((always_inline)) int sign_bit(float x) {
    uint32_t u;
    memcpy(&u, &x, sizeof u);
    return (int)(u >> 31);
}

/* ── 식 4-2 ── */
void ALGO_RAM(mx_qexp_cs)(float theta_sq, float *c, float *s) {
    ALGO_ASSERT(theta_sq >= 0.0f && theta_sq <= MX_QEXP_THETA_MAX * MX_QEXP_THETA_MAX);
    /* (식 4-2) c = 1 − θ²/8 + θ⁴/384,  s = 1/2 − θ²/48 + θ⁴/3840 */
    *c = 1.0f + theta_sq * (-(1.0f / 8.0f) + theta_sq * (1.0f / 384.0f));
    *s = 0.5f + theta_sq * (-(1.0f / 48.0f) + theta_sq * (1.0f / 3840.0f));
}

/* ── sin, cos: [−π/2, π/2]로 접은 뒤 테일러. 절단 오차 sin x¹³/13! ≤ 5.7e-8, cos x¹⁴/14! ≤ 6.4e-9 ── */
static inline __attribute__((always_inline)) float sin_poly(float x) {
    float x2 = x * x;
    float p = -(1.0f / 39916800.0f);              /* −1/11! */
    p = (1.0f / 362880.0f) + x2 * p;              /* +1/9! */
    p = -(1.0f / 5040.0f) + x2 * p;               /* −1/7! */
    p = (1.0f / 120.0f) + x2 * p;                 /* +1/5! */
    p = -(1.0f / 6.0f) + x2 * p;                  /* −1/3! */
    return x + x * x2 * p;
}

static inline __attribute__((always_inline)) float cos_poly(float x) {
    float x2 = x * x;
    float p = (1.0f / 479001600.0f);              /* +1/12! */
    p = -(1.0f / 3628800.0f) + x2 * p;            /* −1/10! */
    p = (1.0f / 40320.0f) + x2 * p;               /* +1/8! */
    p = -(1.0f / 720.0f) + x2 * p;                /* −1/6! */
    p = (1.0f / 24.0f) + x2 * p;                  /* +1/4! */
    p = -0.5f + x2 * p;                           /* −1/2! */
    return 1.0f + x2 * p;
}

/* π − |x| 를 두 조각 상수로 (|x| ∈ (π/2, π]) */
static inline __attribute__((always_inline)) float pi_minus(float ax) { return (MX_PI - ax) + MX_PI_LO; }

float ALGO_RAM(mx_sinf)(float x) {
    ALGO_ASSERT(x >= -MX_PI && x <= MX_PI);
    float ax = x < 0.0f ? -x : x;
    float r = ax > MX_HALF_PI ? sin_poly(pi_minus(ax)) : sin_poly(ax);
    return x < 0.0f ? -r : r;
}

float ALGO_RAM(mx_cosf)(float x) {
    ALGO_ASSERT(x >= -MX_PI && x <= MX_PI);
    float ax = x < 0.0f ? -x : x;
    return ax > MX_HALF_PI ? -cos_poly(pi_minus(ax)) : cos_poly(ax);
}

/* ── atan: t ∈ [0, 1]. t > tan(π/12)이면 atan t = π/6 + atan((√3 t − 1)/(t + √3)).
 *    접은 뒤 |u| ≤ tan(π/12) = 0.268, 급수 u¹¹까지: 절단 오차 |u|¹³/13 ≤ 2.8e-9 ── */
#define MX_TAN_PI_12 0.267949192431122706f        /* 2 − √3 */
#define MX_SQRT3 1.73205080756887729f
#define MX_PI_6 0.523598775598298873f

static inline __attribute__((always_inline)) float atan_poly(float u) {
    float u2 = u * u;
    float p = -(1.0f / 11.0f);
    p = (1.0f / 9.0f) + u2 * p;
    p = -(1.0f / 7.0f) + u2 * p;
    p = (1.0f / 5.0f) + u2 * p;
    p = -(1.0f / 3.0f) + u2 * p;
    return u + u * u2 * p;
}

static inline __attribute__((always_inline)) float atan_unit(float t) { /* t ∈ [0, 1] */
    if (t > MX_TAN_PI_12) {
        float u = (t * MX_SQRT3 - 1.0f) / (t + MX_SQRT3);
        return MX_PI_6 + atan_poly(u);
    }
    return atan_poly(t);
}

float ALGO_RAM(mx_atan2f)(float y, float x) {
    float ax = x < 0.0f ? -x : x;
    float ay = y < 0.0f ? -y : y;
    if (ax == 0.0f && ay == 0.0f) return 0.0f;      /* (0, 0) → 0 (명세 §3.4) */
    float r;
    if (ay > ax) {
        r = (MX_HALF_PI - atan_unit(ax / ay)) + MX_HALF_PI_LO;
    } else {
        r = atan_unit(ay / ax);
    }
    if (sign_bit(x)) r = (MX_PI - r) + MX_PI_LO;
    return sign_bit(y) ? -r : r;
}

/* ── asin, acos: |x| ≤ 0.95 ── */
float mx_asinf(float x) {
    ALGO_ASSERT(x >= -MX_ASIN_X_MAX && x <= MX_ASIN_X_MAX);
    return mx_atan2f(x, mx_sqrtf((1.0f - x) * (1.0f + x)));
}

float mx_acosf(float x) {
    ALGO_ASSERT(x >= -MX_ASIN_X_MAX && x <= MX_ASIN_X_MAX);
    return mx_atan2f(mx_sqrtf((1.0f - x) * (1.0f + x)), x);
}

/* ── exp: [−1, 0]. e^x = e^(−1/2) · e^u, u = x + 1/2 ∈ [−1/2, 1/2], 급수 u⁸까지: 절단 u⁹/9! ≤ 5.4e-9 ── */
#define MX_EXP_M_HALF 0.606530659712633424f       /* e^(−1/2) */

float mx_expf(float x) {
    ALGO_ASSERT(x >= -1.0f && x <= 0.0f);
    float u = x + 0.5f;
    float p = (1.0f / 40320.0f);                  /* 1/8! */
    p = (1.0f / 5040.0f) + u * p;
    p = (1.0f / 720.0f) + u * p;
    p = (1.0f / 120.0f) + u * p;
    p = (1.0f / 24.0f) + u * p;
    p = (1.0f / 6.0f) + u * p;
    p = 0.5f + u * p;
    p = 1.0f + u * p;
    p = 1.0f + u * p;
    return MX_EXP_M_HALF * p;
}

/* ── 각도 ── */
float ALGO_RAM(mx_wrap_pi)(float a) {
    /* k = floor((a + π) / 2π), r = a − k·2π (두 조각 상수). int 변환이 넘치지 않는 범위만 받는다. */
    float t = (a + MX_PI) * (1.0f / MX_TWO_PI);
    ALGO_ASSERT(t > -2147483648.0f && t < 2147483648.0f);
    int32_t k = (int32_t)t;
    if ((float)k > t) k -= 1;
    float kf = (float)k;
    float r = (a - kf * MX_TWO_PI) - kf * MX_TWO_PI_LO;
    if (r >= MX_PI) r -= MX_TWO_PI;
    if (r < -MX_PI) r += MX_TWO_PI;
    return r;
}

float ALGO_RAM(mx_heading)(float vx, float vy) {
    float h = mx_atan2f(vx, vy);                  /* heading(v) = atan2(v_x, v_y) */
    if (h < 0.0f) h += MX_TWO_PI;
    if (h >= MX_TWO_PI) h = 0.0f;
    return h;
}

float ALGO_RAM(mx_vec_angle)(const float a[3], const float b[3]) {
    float cx = a[1] * b[2] - a[2] * b[1];
    float cy = a[2] * b[0] - a[0] * b[2];
    float cz = a[0] * b[1] - a[1] * b[0];
    float d = a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    return mx_atan2f(mx_sqrtf(cx * cx + cy * cy + cz * cz), d);
}

float mx_quat_angle(float w, float x, float y, float z) {
    float aw = w < 0.0f ? -w : w;
    return 2.0f * mx_atan2f(mx_sqrtf(x * x + y * y + z * z), aw);
}

/* 광선 표본 하나의 지면 기하와 분류 (명세 §5.4 식 5-1a·5-1–5-3, §5.7). 순수 C11(규칙 13), 코어1에서 부른다.
 *
 * 평면 m = −n/h({W}, +z 위). 지면 위 점 p는 m·p = 1. 원점은 IMU.
 * 아래 초음파 표본은 원뿔 반각 β(> 0)를 싣는다. 그러면 지면 판정(r̂, 분류, add의 p·w)은 표본마다 u*(식 5-1a, D1)로,
 * F1 높이(z, x, sin ε)는 원뿔 중심 c로 한다. β = 0이면(ToF 존, 위 초음파) 광선 하나(c = u*).
 * 기준 구현: host/ref/ground_est.py(u_star, judge_sample, classify). float64 대 float32라 비교는 허용 오차로 한다. */
#ifndef CANE_ALGO_CLASSIFY_H
#define CANE_ALGO_CLASSIFY_H

#include <stdint.h>

typedef enum { CL_INVALID = 0, CL_NEAR = 1, CL_FAR = 2, CL_GROUND = 3, CL_DEAD = 4 } cl_cls_t;

typedef struct {
    float t[3];      /* 센서 원점 {W} (IMU 기준) */
    float u[3];      /* 단위 방향 {W}. β > 0이면 원뿔 중심 c */
    float r;         /* 거리 [m] (valid = 0이면 쓰지 않음) */
    float sigma_r;   /* 거리 σ [m] */
    float beta;      /* 원뿔 반각 [rad]. 0이면 광선 하나 */
    uint8_t valid;   /* 0 = 무에코(초음파)·무효 존(ToF) */
} cl_sample_t;

typedef struct {
    uint8_t cls;     /* cl_cls_t */
    uint8_t has_rhat;/* 1 = m·u* > 0 (지면을 볼 수 있는 광선). 무효 표본에도 낸다(F2 무리턴 해석, §6.2) */
    float rhat;      /* (식 5-1) 지면 예상 거리 r̂ (has_rhat = 0이면 0) */
    float mu;        /* m·u* (judge 때의 m) */
    float d;         /* r̂ − r (has_rhat = 0이면 0) */
    float z, x;      /* (식 5-3) 원뿔 중심 c로 잰 높이·수평거리 (F1) */
    float sin_eps;   /* 광선 앙각 sin ε = n·c (식 6-2, 아래 채널은 −sin α) */
    float z_g;       /* 지면 에코점 p = t + r·u*의 높이 */
    float p[3];      /* 지면 에코점 (add에 쓰는 점) */
    float w;         /* (식 5-5) 1/(σ_r·m·u*)². GROUND가 아니면 0 */
    float r;         /* 표본 거리 (invalid면 0) */
} cl_out_t;

/* (식 5-1a) 원뿔(중심 c, 반각 β) 안에서 평면 m에 가장 가까운 광선. g = m/‖m‖ (= −n̂, 연직 아래)
 *   ∠(c, g) ≤ β → u* = g,   그 밖 → u* = cos β·c + sin β·ŵ,  ŵ = unit(g − (g·c)c)
 *   c가 g와 정반대라 ŵ가 정해지지 않으면 c를 그대로 돌려준다(지면을 볼 수 없는 광선). */
void cl_ustar(const float m[3], const float c[3], float beta, float out[3]);

/* 표본 하나를 평면 m으로 판정한다(§5.7 표, 위에서부터 처음 맞는 행):
 *   1 무효 → INVALID, 2 m·u* ≤ 0 → NEAR, 3 d > GND.M → NEAR, 4 d < −GND.Z_D / sin α → FAR,
 *   5 |d| ≤ GND.G_R → GROUND, 6 DEAD.     d = r̂ − r,  (식 5-1) r̂ = (1 − m·t)/(m·u*)
 * 위 초음파는 추정기가 없으므로 ToF 추정기의 평면(또는 사전 평면)으로 이 함수를 바로 부른다. */
void cl_judge(const float m[3], const cl_sample_t *s, cl_out_t *o);

/* (식 5-2) h = 1/‖m‖ */
float cl_height(const float m[3]);

#endif

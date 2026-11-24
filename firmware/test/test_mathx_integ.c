/* 자세 적분 시험 (명세 §3.4, 2026-11-03 결정).
 * 식 4-2(mx_qexp_cs)로 float32 적분한 쿼터니언을 float64 정확 적분과 비교한다.
 * 입력 세 가지를 각각 5 s(IMU.ODR × 5 s 표본) 동안:
 *   A. 일정 각속도 3 rad/s (축 (1,2,3)/√14)
 *   B. 1 Hz 스윕 ω_z = A·sin(2π·t), A = 190 °/s (명세 §4.3 "스윕 최대 190 °/s")
 *   C. 잡음: 축마다 백색 가우스, σ = IMU.GYRO_ND × √ODR (앨런 N: 평균 시간 τ에서 N/√τ, 한 표본 τ = 1/ODR)
 * 오차 = 두 쿼터니언 사이 회전각 2·atan2(‖v‖, |w|)(double). 문턱 0.01° (M5 5 s 드리프트 0.1°의 10 %). */
#include <math.h>
#include <stdint.h>
#include <stdio.h>

#include "mathx.h"
#include "params.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define DURATION_S 5.0
#define TOL_DEG 0.01
#define CONST_RATE 3.0
#define SWEEP_HZ 1.0
#define SWEEP_AMP_DPS 190.0

typedef struct { double w, x, y, z; } qd;
typedef struct { float w, x, y, z; } qf;

static qd qd_mul(qd a, qd b) {
    return (qd){a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z, a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
                a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x, a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}
static qf qf_mul(qf a, qf b) {
    return (qf){a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z, a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
                a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x, a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}
static qd qd_norm(qd q) {
    double n = sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    return (qd){q.w / n, q.x / n, q.y / n, q.z / n};
}
static qf qf_norm(qf q) {
    float n = mx_sqrtf(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    return (qf){q.w / n, q.x / n, q.y / n, q.z / n};
}

/* 결정적 난수: xorshift64* + Box–Muller(시험 전용, double libm) */
static uint64_t rng = 0x9E3779B97F4A7C15ull;
static double urand(void) {
    rng ^= rng >> 12; rng ^= rng << 25; rng ^= rng >> 27;
    return ((rng * 2685821657736338717ull) >> 11) * (1.0 / 9007199254740992.0);
}
static double grand(void) {
    double u1 = urand(), u2 = urand();
    if (u1 < 1e-300) u1 = 1e-300;
    return sqrt(-2.0 * log(u1)) * cos(2.0 * M_PI * u2);
}

static void omega_at(int which, long k, double t, double out[3]) {
    (void)k;
    if (which == 0) {
        double s = CONST_RATE / sqrt(14.0);
        out[0] = 1 * s; out[1] = 2 * s; out[2] = 3 * s;
    } else if (which == 1) {
        out[0] = 0; out[1] = 0;
        out[2] = SWEEP_AMP_DPS * M_PI / 180.0 * sin(2.0 * M_PI * SWEEP_HZ * t);
    } else {
        double sigma = (double)P_IMU_GYRO_ND_SI * sqrt((double)P_IMU_ODR);
        for (int i = 0; i < 3; i++) out[i] = sigma * grand();
    }
}

static double run(int which, long *n_out) {
    const double odr = (double)P_IMU_ODR;
    const long n = lround(DURATION_S * odr);
    const float dt_f = 1.0f / (float)P_IMU_ODR;
    const double dt_d = 1.0 / odr;
    qd qD = {1, 0, 0, 0};
    qf qF = {1, 0, 0, 0};
    double maxerr = 0;
    for (long k = 0; k < n; k++) {
        double w[3];
        omega_at(which, k, k * dt_d, w);
        /* float32 경로: 식 4-2 */
        float wf[3] = {(float)w[0], (float)w[1], (float)w[2]};
        float phi[3] = {wf[0] * dt_f, wf[1] * dt_f, wf[2] * dt_f};
        float c, s;
        mx_qexp_cs(phi[0] * phi[0] + phi[1] * phi[1] + phi[2] * phi[2], &c, &s);
        qF = qf_norm(qf_mul(qF, (qf){c, s * phi[0], s * phi[1], s * phi[2]}));
        /* float64 기준: 같은 float 입력, 정확한 지수 */
        double pd[3] = {(double)wf[0] * dt_d, (double)wf[1] * dt_d, (double)wf[2] * dt_d};
        double th = sqrt(pd[0] * pd[0] + pd[1] * pd[1] + pd[2] * pd[2]);
        double sd = th > 0 ? sin(th / 2) / th : 0.5;
        qD = qd_norm(qd_mul(qD, (qd){cos(th / 2), sd * pd[0], sd * pd[1], sd * pd[2]}));
        /* 오차: qD* ⊗ qF 의 회전각 */
        qd e = qd_mul((qd){qD.w, -qD.x, -qD.y, -qD.z}, (qd){qF.w, qF.x, qF.y, qF.z});
        double ang = 2.0 * atan2(sqrt(e.x * e.x + e.y * e.y + e.z * e.z), fabs(e.w));
        if (ang > maxerr) maxerr = ang;
    }
    *n_out = n;
    return maxerr * 180.0 / M_PI;
}

int main(void) {
    const char *names[] = {"A 일정 3 rad/s", "B 1 Hz 스윕 190 °/s", "C 잡음 (IMU.GYRO_ND)"};
    int fail = 0;
    for (int i = 0; i < 3; i++) {
        long n;
        double e = run(i, &n);
        int ok = e <= TOL_DEG;
        printf("%-24s 표본 %ld  최대 오차 %.3e °  문턱 %.2f °  %s\n", names[i], n, e, TOL_DEG, ok ? "통과" : "실패");
        if (!ok) fail = 1;
    }
    printf("잡음 σ = %.4g rad/s (IMU.GYRO_ND %s)\n", (double)P_IMU_GYRO_ND_SI * sqrt((double)P_IMU_ODR),
#ifdef P_IMU_GYRO_ND_PROVISIONAL
           "PROVISIONAL"
#else
           "레지스트리 값"
#endif
    );
    return fail;
}

/* mathx 최대 오차 시험 (명세 §3.4 표). 호스트 전용: 기준값은 double libm.
 * 각 범위를 1e6점 이상 훑고 경계점을 더한다. 함수별 최대 오차와 문턱을 출력하고, 넘으면 실패.
 * 끝에 전 출력의 비트 해시(FNV-1a)를 찍는다. 같은 해시가 M33에서 나와야 한다(내가 측정할 것). */
#include <float.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "mathx.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define N_GRID 1000001

/* 문턱 (명세 §3.4) */
#define TOL_QEXP_REL 1e-7
#define TOL_TRIG_ABS 1e-6
#define TOL_EXP_REL 1e-6
/* mx_wrap_pi: 명세 표에 없다. sin·cos 입력 정밀도와 같은 1e-6 rad로 보고, 시험 범위 [−4π, 4π]는 이 시험이 정했다 */
#define TOL_WRAP_ABS 1e-6
#define WRAP_RANGE (4.0 * M_PI)

static int failures = 0;
static uint64_t fnv = 1469598103934665603ull;

static void hash_f(float f) {
    uint32_t u;
    memcpy(&u, &f, sizeof u);
    for (int i = 0; i < 4; i++) { fnv ^= (u >> (8 * i)) & 0xFF; fnv *= 1099511628211ull; }
}

static void report(const char *name, double maxerr, double at, double tol, const char *kind, long n) {
    int ok = maxerr <= tol;
    printf("%-28s 점 %8ld  최대 %s 오차 %.3e (x=%.9g)  문턱 %.0e  %s\n", name, n, kind, maxerr, at, tol,
           ok ? "통과" : "실패");
    if (!ok) failures++;
}

static float lerpf(double lo, double hi, long i, long n) { return (float)(lo + (hi - lo) * (double)i / (double)(n - 1)); }

static void test_qexp(void) {
    double mc = 0, ms = 0, at_c = 0, at_s = 0;
    long n = 0;
    for (long i = 0; i < N_GRID; i++) {
        float th = lerpf(0.0, MX_QEXP_THETA_MAX, i, N_GRID);
        float th2 = th * th;
        if (th2 > MX_QEXP_THETA_MAX * MX_QEXP_THETA_MAX) th2 = MX_QEXP_THETA_MAX * MX_QEXP_THETA_MAX;
        float c, s;
        mx_qexp_cs(th2, &c, &s);
        hash_f(c); hash_f(s);
        double t = sqrt((double)th2);
        double rc = cos(t / 2.0);
        double rs = t > 0 ? sin(t / 2.0) / t : 0.5;
        double ec = fabs((double)c - rc) / fabs(rc), es = fabs((double)s - rs) / fabs(rs);
        if (ec > mc) { mc = ec; at_c = t; }
        if (es > ms) { ms = es; at_s = t; }
        n++;
    }
    report("qexp c=cos(θ/2)", mc, at_c, TOL_QEXP_REL, "상대", n);
    report("qexp s=sin(θ/2)/θ", ms, at_s, TOL_QEXP_REL, "상대", n);
}

static void test_sincos(void) {
    double ms = 0, mc = 0, as = 0, ac = 0;
    long n = 0;
    float extra[] = {0.0f, -0.0f, MX_PI, -MX_PI, MX_HALF_PI, -MX_HALF_PI, nextafterf(MX_HALF_PI, 0),
                     nextafterf(MX_HALF_PI, 4), 1e-30f, -1e-30f, FLT_MIN, 1e-45f};
    for (long i = 0; i < N_GRID + (long)(sizeof extra / sizeof extra[0]); i++) {
        float x = i < N_GRID ? lerpf(-MX_PI, MX_PI, i, N_GRID) : extra[i - N_GRID];
        float s = mx_sinf(x), c = mx_cosf(x);
        hash_f(s); hash_f(c);
        double es = fabs((double)s - sin((double)x)), ec = fabs((double)c - cos((double)x));
        if (es > ms) { ms = es; as = x; }
        if (ec > mc) { mc = ec; ac = x; }
        n++;
    }
    report("sin [-π, π]", ms, as, TOL_TRIG_ABS, "절대", n);
    report("cos [-π, π]", mc, ac, TOL_TRIG_ABS, "절대", n);
}

static double ref_atan2(float y, float x) {
    if (x == 0.0f && y == 0.0f) return 0.0;
    return atan2((double)y, (double)x);
}

static void test_atan2(void) {
    double m = 0, at = 0;
    long n = 0;
    const double radii[] = {1e-38, 1e-20, 1e-3, 1.0, 7.5, 1e3, 1e20, 1e38};
    for (long i = 0; i < N_GRID; i++) {
        double a = -M_PI + 2.0 * M_PI * (double)i / (double)(N_GRID - 1);
        for (unsigned k = 0; k < sizeof radii / sizeof radii[0]; k += (i % 4 == 0) ? 1 : 4) {
            float y = (float)(radii[k] * sin(a)), x = (float)(radii[k] * cos(a));
            float r = mx_atan2f(y, x);
            hash_f(r);
            double e = fabs((double)r - ref_atan2(y, x));
            if (e > m) { m = e; at = a; }
            n++;
        }
    }
    const float sp[][2] = {{0, 0}, {-0.0f, 0}, {0, -0.0f}, {-0.0f, -0.0f}, {0, 1}, {-0.0f, 1}, {0, -1},
                           {-0.0f, -1}, {1, 0}, {-1, 0}, {1, -0.0f}, {1, 1}, {-1, -1}, {1e-45f, 1}, {1, 1e-45f},
                           {-1e-45f, -1}, {FLT_MAX, FLT_MAX}, {FLT_MAX, -FLT_MAX}, {-FLT_MAX, 1e-45f},
                           {FLT_MIN, -FLT_MIN}, {3.0f, 1e-30f}, {1e-30f, -3.0f}};
    for (unsigned i = 0; i < sizeof sp / sizeof sp[0]; i++) {
        float r = mx_atan2f(sp[i][0], sp[i][1]);
        hash_f(r);
        double e = fabs((double)r - ref_atan2(sp[i][0], sp[i][1]));
        if (e > m) { m = e; at = sp[i][0]; }
        n++;
    }
    report("atan2 (유한값 전체)", m, at, TOL_TRIG_ABS, "절대", n);
}

static void test_asin_acos(void) {
    double ma = 0, mc = 0, aa = 0, ac = 0;
    long n = 0;
    for (long i = 0; i < N_GRID; i++) {
        float x = lerpf(-MX_ASIN_X_MAX, MX_ASIN_X_MAX, i, N_GRID);
        if (x < -MX_ASIN_X_MAX) x = -MX_ASIN_X_MAX;
        if (x > MX_ASIN_X_MAX) x = MX_ASIN_X_MAX;
        float s = mx_asinf(x), c = mx_acosf(x);
        hash_f(s); hash_f(c);
        double es = fabs((double)s - asin((double)x)), ec = fabs((double)c - acos((double)x));
        if (es > ma) { ma = es; aa = x; }
        if (ec > mc) { mc = ec; ac = x; }
        n++;
    }
    report("asin |x|≤0.95", ma, aa, TOL_TRIG_ABS, "절대", n);
    report("acos |x|≤0.95", mc, ac, TOL_TRIG_ABS, "절대", n);
}

static void test_exp(void) {
    double m = 0, at = 0;
    long n = 0;
    for (long i = 0; i < N_GRID; i++) {
        float x = lerpf(-1.0, 0.0, i, N_GRID);
        float r = mx_expf(x);
        hash_f(r);
        double ref = exp((double)x), e = fabs((double)r - ref) / ref;
        if (e > m) { m = e; at = x; }
        n++;
    }
    report("exp [-1, 0]", m, at, TOL_EXP_REL, "상대", n);
}

static void test_wrap(void) {
    double m = 0, at = 0;
    long n = 0, range_bad = 0;
    for (long i = 0; i < N_GRID; i++) {
        float a = lerpf(-WRAP_RANGE, WRAP_RANGE, i, N_GRID);
        float r = mx_wrap_pi(a);
        hash_f(r);
        if (!(r >= -MX_PI && r < MX_PI)) range_bad++;
        double ref = (double)a - 2.0 * M_PI * floor(((double)a + M_PI) / (2.0 * M_PI));
        double e = fabs((double)r - ref);
        if (e > M_PI) e = fabs(e - 2.0 * M_PI);   /* ±π 경계에서 같은 각의 두 표현 */
        if (e > m) { m = e; at = a; }
        n++;
    }
    report("wrap180(rad) [-4π, 4π]", m, at, TOL_WRAP_ABS, "절대", n);
    if (range_bad) { printf("  wrap 결과가 [-π, π) 밖: %ld개  실패\n", range_bad); failures++; }
}

static void test_heading(void) {
    struct { float vx, vy; double want; } c[] = {
        {0, 1, 0}, {1, 0, M_PI / 2}, {0, -1, M_PI}, {-1, 0, 1.5 * M_PI}, {1, 1, M_PI / 4}, {-1, 1, 1.75 * M_PI},
        {-1e-30f, 1, 0}};
    double m = 0;
    int range_bad = 0;
    for (unsigned i = 0; i < sizeof c / sizeof c[0]; i++) {
        float h = mx_heading(c[i].vx, c[i].vy);
        hash_f(h);
        if (!(h >= 0.0f && h < MX_TWO_PI)) range_bad++;
        double e = fabs((double)h - c[i].want);
        if (e > M_PI) e = fabs(e - 2 * M_PI);
        if (e > m) m = e;
    }
    report("heading = atan2(vx, vy)", m, 0, TOL_TRIG_ABS, "절대", (long)(sizeof c / sizeof c[0]));
    if (range_bad) { printf("  heading 결과가 [0, 2π) 밖  실패\n"); failures++; }
}

/* 작은 각: acos(a·b)는 0.02°보다 작은 각을 못 가린다(명세 §3.4). atan2 형태는 상대 오차가 작아야 한다. */
static void test_small_angles(void) {
    double m_vec = 0, m_q = 0, worst_acos_rel = 0;
    long n = 0;
    for (int i = 0; i <= 2000; i++) {
        double deg = pow(10.0, -4.0 + 6.0 * i / 2000.0);  /* 1e-4° … 90°(이상은 자름) */
        if (deg > 90.0) deg = 90.0;
        double ang = deg * M_PI / 180.0;
        float a[3] = {0.3f, -0.4f, 0.8660254f};
        /* a를 a⊥ 축으로 ang만큼 돌린 b */
        double ax = a[0], ay = a[1], az = a[2];
        double na = sqrt(ax * ax + ay * ay + az * az);
        double px = -ay, py = ax, pz = 0;
        double np = sqrt(px * px + py * py);
        px /= np; py /= np;
        double bx = cos(ang) * ax + sin(ang) * na * px, by = cos(ang) * ay + sin(ang) * na * py,
               bz = cos(ang) * az + sin(ang) * na * pz;
        float b[3] = {(float)bx, (float)by, (float)bz};
        double ref = acos((ax * b[0] + ay * b[1] + az * b[2]) /
                          (na * sqrt((double)b[0] * b[0] + (double)b[1] * b[1] + (double)b[2] * b[2])));
        /* float 입력 자체의 각을 기준으로(입력 반올림은 함수 오차가 아니다): 교차곱 노름으로 다시 계산 */
        double cx = ay * b[2] - az * b[1], cy = az * b[0] - ax * b[2], cz = ax * b[1] - ay * b[0];
        ref = atan2(sqrt(cx * cx + cy * cy + cz * cz), ax * b[0] + ay * b[1] + az * b[2]);
        float r = mx_vec_angle(a, b);
        hash_f(r);
        double e = fabs((double)r - ref);
        if (e > m_vec) m_vec = e;

        float w = (float)cos(ang / 2), qx = (float)(sin(ang / 2) * 0.6), qy = (float)(sin(ang / 2) * 0.8);
        float rq = mx_quat_angle(w, qx, qy, 0.0f);
        hash_f(rq);
        double refq = 2.0 * atan2(sqrt((double)qx * qx + (double)qy * qy), fabs((double)w));
        double eq = fabs((double)rq - refq);
        if (eq > m_q) m_q = eq;

        /* 비교용: float acos(정규화 내적) — 쓰지 말아야 하는 방식 */
        float dn = (a[0] * b[0] + a[1] * b[1] + a[2] * b[2]) /
                   (sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]) * sqrtf(b[0] * b[0] + b[1] * b[1] + b[2] * b[2]));
        if (dn > 1.0f) dn = 1.0f;
        if (deg >= 0.05 && deg <= 0.06) {
            double rel = fabs((double)acosf(dn) - ref) / ref;
            if (rel > worst_acos_rel) worst_acos_rel = rel;
        }
        n++;
    }
    report("vec_angle atan2(|a×b|, a·b)", m_vec, 0, TOL_TRIG_ABS, "절대", n);
    report("quat_angle 2atan2(|v|,|w|)", m_q, 0, TOL_TRIG_ABS, "절대", n);
    printf("  (참고) float acos 방식의 0.05–0.06° 상대 오차 최대 %.1f %%\n", worst_acos_rel * 100.0);
}

int main(void) {
    test_qexp();
    test_sincos();
    test_atan2();
    test_asin_acos();
    test_exp();
    test_wrap();
    test_heading();
    test_small_angles();
    printf("mathx 출력 비트 해시 (FNV-1a 64): %016llx\n", (unsigned long long)fnv);
    printf("%s\n", failures ? "mathx: 실패" : "mathx: 전부 통과");
    return failures ? 1 : 0;
}

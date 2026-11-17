/* mathx 입력 범위 단언 시험: 범위 밖 입력은 단언 실패여야 한다(명세 §3.4).
 * mathx.c를 ALGO_ASSERT 훅과 함께 직접 포함해 단언을 센다(abort 없이). */
#include <stdio.h>

static int g_assert_hits = 0;
#define ALGO_ASSERT(cond) do { if (!(cond)) g_assert_hits++; } while (0)
#include "../algo/mathx.c"

static int fails = 0;

static void expect(const char *what, int hits_before, int want_hit) {
    int hit = g_assert_hits > hits_before;
    int ok = hit == want_hit;
    printf("%-36s 단언 %s  %s\n", what, hit ? "걸림" : "안 걸림", ok ? "통과" : "실패");
    if (!ok) fails++;
}

#define CHECK(expr, want) do { int h = g_assert_hits; volatile float r_ = (expr); (void)r_; expect(#expr, h, want); } while (0)

int main(void) {
    float c, s;
    int h = g_assert_hits;
    mx_qexp_cs(MX_QEXP_THETA_MAX * MX_QEXP_THETA_MAX, &c, &s);
    expect("qexp θ = 0.05 (경계 안)", h, 0);
    h = g_assert_hits;
    mx_qexp_cs(0.0026f, &c, &s);
    expect("qexp θ² = 0.0026 (θ ≈ 0.051, 밖)", h, 1);
    CHECK(mx_sinf(MX_PI), 0);
    CHECK(mx_sinf(3.2f), 1);
    CHECK(mx_cosf(-3.2f), 1);
    CHECK(mx_asinf(0.95f), 0);
    CHECK(mx_asinf(0.951f), 1);
    CHECK(mx_acosf(-0.96f), 1);
    CHECK(mx_expf(-1.0f), 0);
    CHECK(mx_expf(0.0f), 0);
    CHECK(mx_expf(0.001f), 1);
    CHECK(mx_expf(-1.001f), 1);
    CHECK(mx_atan2f(1e30f, -1e30f), 0);
    return fails ? 1 : 0;
}

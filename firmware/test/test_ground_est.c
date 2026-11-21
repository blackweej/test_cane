/* 지면 기하·분류·추정기 시험 (명세 §5.4, §5.5, §5.7, 식 5-1a·5-1–5-9). 정답을 아는 합성 입력으로 본다.
 *   분류 표 6행, u*(D1) 세 경우, 기울어진 평면 복원, 관측 없을 때 σ_θ → σ_θπ·σ_h → σ_hπ(테스트 원칙),
 *   I3 깨뜨리기(다른 세대·다른 추정기의 토큰 → 단언), 모드 COLD → NORMAL → LOCKED → 재포착, epoch 회전.
 * classify.c·ground_est.c를 ALGO_ASSERT 훅과 함께 직접 포함해 단언을 센다(abort 없이). */
#include <math.h>
#include <stdio.h>

static int g_assert_hits = 0;
#define ALGO_ASSERT(cond) do { if (!(cond)) g_assert_hits++; } while (0)
#include "../algo/classify.c"
#include "../algo/ground_est.c"

static int fails;
#define CHECK(c)                                                         \
    do {                                                                 \
        if (!(c)) {                                                      \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c);          \
            fails++;                                                     \
        }                                                                \
    } while (0)

static const double DEG = 3.14159265358979323846 / 180.0;

static void ray_at(float pitch_deg, float yaw_deg, float u[3]) {   /* 앙각(아래가 음), 방위(+y 기준 시계) */
    double p = pitch_deg * DEG, y = yaw_deg * DEG;
    u[0] = (float)(cos(p) * sin(y));
    u[1] = (float)(cos(p) * cos(y));
    u[2] = (float)sin(p);
}

static cl_sample_t sample(const float u[3], float r, float sigma, float beta, int valid) {
    cl_sample_t s = {{0.0f, 0.0f, 0.0f}, {u[0], u[1], u[2]}, r, sigma, beta, (uint8_t)valid};
    return s;
}

static void test_classify_rows(void) {
    float m[3] = {0.0f, 0.0f, -1.0f};   /* h = 1 m 평지 */
    float u[3];
    cl_out_t o;
    ray_at(-30.0f, 0.0f, u);            /* r̂ = 1/sin 30° = 2 m, sin α = 0.5 */
    cl_sample_t s = sample(u, 2.0f, 0.03f, 0.0f, 1);
    cl_judge(m, &s, &o);
    CHECK(o.cls == CL_GROUND && fabsf(o.d) < 1e-5f && o.w > 0.0f);
    CHECK(fabsf(o.mu - 0.5f) < 1e-6f && fabsf(o.sin_eps + 0.5f) < 1e-6f);
    s.r = 1.5f;                          /* d = 0.5 > GND.M → NEAR (3행) */
    cl_judge(m, &s, &o);
    CHECK(o.cls == CL_NEAR && fabsf(o.z - 0.25f) < 1e-5f && fabsf(o.x - 1.5f * (float)cos(30 * DEG)) < 1e-5f);
    CHECK(o.w == 0.0f);
    s.r = 2.5f;                          /* d = −0.5 < −Z_D/sin α = −0.2 → FAR (4행) */
    cl_judge(m, &s, &o);
    CHECK(o.cls == CL_FAR);
    s.r = 2.16f;                         /* d = −0.16: FAR 아님, |d| > G_R → DEAD (6행) */
    cl_judge(m, &s, &o);
    CHECK(o.cls == CL_DEAD);
    s.r = 1.9f;                          /* d = 0.1 ≤ G_R → GROUND (5행) */
    cl_judge(m, &s, &o);
    CHECK(o.cls == CL_GROUND);
    s.r = 1.83f;                         /* d = 0.17: NEAR(> 0.2) 아님, GROUND 아님 → DEAD */
    cl_judge(m, &s, &o);
    CHECK(o.cls == CL_DEAD);
    ray_at(13.0f, 0.0f, u);              /* 위를 보는 광선: m·u ≤ 0 → NEAR (2행) */
    s = sample(u, 1.7f, 0.03f, 0.0f, 1);
    cl_judge(m, &s, &o);
    CHECK(o.cls == CL_NEAR && !o.has_rhat);
    s.valid = 0;                         /* 무효 → INVALID (1행) */
    cl_judge(m, &s, &o);
    CHECK(o.cls == CL_INVALID);
    /* 가파른 광선(α > 42°)에서 깊이 0.12 m 낙차는 GROUND보다 FAR가 먼저다(§5.7 [제안]) */
    ray_at(-60.0f, 0.0f, u);
    s = sample(u, (1.0f + 0.12f) / (float)sin(60 * DEG), 0.03f, 0.0f, 1);
    cl_judge(m, &s, &o);
    CHECK(o.cls == CL_FAR && fabsf(o.d) <= P_GND_G_R_SI);
}

static void test_ustar(void) {
    float m[3] = {0.0f, 0.0f, -1.0f / 0.93f};
    float c[3], us[3];
    float beta = (float)(22.0 * DEG);
    ray_at(-10.0f, 30.0f, c);            /* 원뿔이 연직 아래를 품지 않음: 내림각 10 + 22 = 32° 쪽 가장자리 */
    cl_ustar(m, c, beta, us);
    float down[3] = {0.0f, 0.0f, -1.0f};
    CHECK(fabsf(mx_vec_angle(us, c) - beta) < 1e-5f);
    CHECK(fabsf(mx_vec_angle(us, down) - (float)(58.0 * DEG)) < 1e-5f);
    CHECK(fabsf(mx_heading(us[0], us[1]) - (float)(30.0 * DEG)) < 1e-5f);   /* 방위는 그대로 */
    ray_at(-80.0f, 0.0f, c);             /* 원뿔이 연직 아래를 품음 → u* = g */
    cl_ustar(m, c, beta, us);
    CHECK(fabsf(us[2] + 1.0f) < 1e-6f && fabsf(us[0]) < 1e-6f && fabsf(us[1]) < 1e-6f);
    float upv[3] = {0.0f, 0.0f, 1.0f};   /* 연직 위: ŵ가 정해지지 않으면 c */
    cl_ustar(m, upv, beta, us);
    CHECK(us[2] == 1.0f);
    /* D1 분류: u* 방향의 지면 거리면 GROUND, z·x는 원뿔 중심으로 */
    ray_at(-25.0f, 0.0f, c);
    cl_ustar(m, c, beta, us);
    float r = 1.0f / (m[0] * us[0] + m[1] * us[1] + m[2] * us[2]);   /* (식 5-1) t = 0 */
    cl_sample_t s = sample(c, r, 0.03f, beta, 1);
    cl_out_t o;
    cl_judge(m, &s, &o);
    CHECK(o.cls == CL_GROUND && fabsf(o.d) < 1e-4f && fabsf(o.z_g) < 1e-4f);
    CHECK(fabsf(o.z - (0.93f + r * c[2])) < 1e-4f);   /* 중심 광선 높이 */
}

static uint64_t lcg = 777;
static double urand(void) {
    lcg = lcg * 6364136223846793005ull + 1442695040888963407ull;
    return (double)(lcg >> 11) / 9007199254740992.0 - 0.5;
}

/* 알려진 기울어진 평면(h 0.93 m, 법선 기울기 약 3°)에서 판정·더하기를 되풀이하면 m을 복원한다 */
static void test_plane_recovery(void) {
    double n[3] = {0.04, -0.03, 1.0};
    double nn = sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
    for (int i = 0; i < 3; i++) n[i] /= nn;
    double h = 0.93, mt[3] = {-n[0] / h, -n[1] / h, -n[2] / h};
    ge_chan_t c;
    gc_init(&c, GE_CH_TOF, 0.0f);
    gc_warm(&c);
    uint64_t t = 1000000;
    for (int ev = 0; ev < 400; ev++, t += 90000) {
        gc_begin(&c);
        cl_out_t o[16];
        ge_tok_t tk[16];
        for (int k = 0; k < 16; k++) {
            float u[3];
            ray_at((float)(-35.0 + 20.0 * urand()), (float)(60.0 * urand()), u);
            double mu = mt[0] * u[0] + mt[1] * u[1] + mt[2] * u[2];
            float r = (float)(1.0 / mu + 0.005 * urand());
            cl_sample_t s = sample(u, r, 0.01f, 0.0f, 1);
            gc_judge(&c, &s, &o[k], &tk[k]);
        }
        for (int k = 0; k < 16; k++) gc_add(&c, &tk[k]);
        gc_end(&c, t);
    }
    double hm = est_h(&c.est);
    float mf[3];
    ge_plane(&c.est, mf);
    float nf[3] = {-mf[0], -mf[1], -mf[2]}, ntrue[3] = {(float)n[0], (float)n[1], (float)n[2]};
    float ang = mx_vec_angle(nf, ntrue);
    printf("평면 복원: h %.4f m (참 0.93), 법선 오차 %.4f°, σ_θ %.4f°, 모드 %d\n", hm, ang / DEG, c.sig_th / DEG, c.mode);
    CHECK(fabs(hm - h) < 0.002);
    CHECK(ang < (float)(0.2 * DEG));
    CHECK(c.mode == GE_NORMAL);
    CHECK(c.est.solve_fail == 0);
}

/* 관측이 없으면 σ_θ → σ_θπ, σ_h → σ_hπ (식 5-9와 식 5-8의 계수가 역수 형태) */
static void test_prior_convergence(void) {
    ge_est_t g;
    ge_init(&g, 0.93f);
    for (int i = 0; i < 3000; i++) {
        ge_begin(&g, 1.0 / sqrt(g.m[0] * g.m[0] + g.m[1] * g.m[1] + g.m[2] * g.m[2]), P_GND_LAMBDA_TOF);
        ge_solve(&g);
    }
    float st, sh;
    CHECK(ge_quality(&g, &st, &sh));
    printf("사전 수렴: σ_θ %.5f (σ_θπ %.5f), σ_h %.5f (σ_hπ %.5f)\n", st, P_GND_PRIOR_SIGMA_THETA_SI, sh, P_GND_PRIOR_SIGMA_H_SI);
    CHECK(fabsf(st - P_GND_PRIOR_SIGMA_THETA_SI) < 1e-4f * P_GND_PRIOR_SIGMA_THETA_SI);
    CHECK(fabsf(sh - P_GND_PRIOR_SIGMA_H_SI) < 1e-4f * P_GND_PRIOR_SIGMA_H_SI);
}

/* I3: add는 judge의 토큰만, 같은 세대로. 다른 세대·다른 추정기의 토큰은 단언 실패 */
static void test_i3_breaks(void) {
    ge_chan_t a, b;
    gc_init(&a, GE_CH_TOF, 0.0f);
    gc_init(&b, GE_CH_TOF, 0.0f);
    float u[3];
    ray_at(-30.0f, 0.0f, u);
    cl_sample_t s = sample(u, 0.93f / 0.5f, 0.01f, 0.0f, 1);
    cl_out_t o;
    ge_tok_t tok;
    gc_begin(&a);
    gc_begin(&b);
    gc_judge(&a, &s, &o, &tok);
    int h = g_assert_hits;
    gc_add(&a, &tok);
    CHECK(g_assert_hits == h);          /* 같은 세대: 통과 */
    gc_add(&b, &tok);
    CHECK(g_assert_hits > h);           /* 다른 추정기 */
    h = g_assert_hits;
    gc_begin(&a);                       /* 세대가 바뀐 뒤 옛 토큰 */
    gc_add(&a, &tok);
    CHECK(g_assert_hits > h);
    g_assert_hits = 0;
}

static void feed(ge_chan_t *c, uint64_t *t, int events, int ground) {
    for (int ev = 0; ev < events; ev++, *t += 90000) {
        gc_begin(c);
        cl_out_t o[16];
        ge_tok_t tk[16];
        for (int k = 0; k < 16; k++) {
            float u[3];
            ray_at((float)(-35.0 + 20.0 * urand()), (float)(60.0 * urand()), u);
            float r = ground ? (float)(0.93 / -u[2]) : 0.0f;
            cl_sample_t s = sample(u, r, 0.01f, 0.0f, ground);
            gc_judge(c, &s, &o[k], &tk[k]);
        }
        for (int k = 0; k < 16; k++) gc_add(c, &tk[k]);
        gc_end(c, *t);
    }
}

static void test_modes(void) {
    ge_chan_t c;
    gc_init(&c, GE_CH_TOF, 0.0f);
    uint64_t t = 1000000;
    feed(&c, &t, 40, 1);
    CHECK(c.mode == GE_COLD);           /* 첫 STILL 전 */
    gc_warm(&c);
    feed(&c, &t, 40, 1);
    CHECK(c.mode == GE_NORMAL);
    CHECK(c.h_ref > 0.92f && c.h_ref < 0.94f);
    /* 지면이 사라짐(유효 표본 0): ρ 창이 옛 지면 표본을 밀어낸 뒤(GND.RHO_WIN) ρ가 정의되지 않고,
     * 그 상태가 GND.LOCK_T 이어지면 LOCKED. 판정 평면은 m_lock = −e_z/h_ref */
    int ev_lock = (int)((P_GND_RHO_WIN_SI + P_GND_LOCK_T_SI) / 0.09f) + 2;
    feed(&c, &t, ev_lock - 4, 0);
    CHECK(c.mode != GE_LOCKED);
    feed(&c, &t, 8, 0);
    CHECK(c.mode == GE_LOCKED);
    float m[3], sig;
    gc_plane(&c, m, &sig);
    CHECK(m[0] == 0.0f && m[1] == 0.0f && fabsf(m[2] + 1.0f / c.h_ref) < 1e-6f && sig == P_GND_PRIOR_SIGMA_THETA_SI);
    /* 지면이 돌아옴: 후보가 GND.LOCK_T 동안 조건을 맞추면 채택 */
    feed(&c, &t, ev_lock + 8, 1);
    CHECK(c.mode == GE_NORMAL || c.mode == GE_PRIOR);
    printf("모드 시험: 재포착 뒤 모드 %d, h %.4f, h_ref %.3f\n", c.mode, gc_h(&c), c.h_ref);
}

/* (식 5-7) q_C로 돌리면 m이 같은 회전을 받는다 */
static void test_rotate(void) {
    ge_est_t g;
    ge_init(&g, 1.0f);
    double a = 2.0 * DEG;
    quatf q = {(float)cos(a / 2), (float)sin(a / 2), 0.0f, 0.0f};   /* x축 +2°: (0, 0, −1) → (0, sin a, −cos a) */
    ge_rotate(&g, q);
    CHECK(fabs(g.m[1] - sin(a)) < 1e-6 && fabs(g.m[2] - (-cos(a))) < 1e-6);
    float st, sh;
    CHECK(ge_quality(&g, &st, &sh));
}

int main(void) {
    test_classify_rows();
    test_ustar();
    test_plane_recovery();
    test_prior_convergence();
    test_i3_breaks();
    test_modes();
    test_rotate();
    CHECK(g_assert_hits == 0);
    printf("%s\n", fails ? "실패" : "통과");
    return fails ? 1 : 0;
}

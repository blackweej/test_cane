/* F3 길찾기 판정 시험 (명세 §6.4, 식 6-4–6-6, 6-10, 시험 3 층 0·1).
 *   합성 정답: 알려진 오프셋 ô_true와 GPS 잡음(σ_χ)으로 만든 nav_input에서 ô가 수렴하고, 오프셋 오차 95 백분위와
 *             정규화 오차 (ô − ô_true)/√P의 표준편차가 T3-2.11 기준(≤ 15°, 0.7–1.4) 안인지(합성판).
 *   경계: 359° ↔ 1°(z의 wrap180), 오프셋 ±180° 근처, nav_input 순번 255 → 0(T3-0.5).
 *   게이트(FR-F3-04) 조건마다 닫힘, 1 Hz를 넘는 쓰기는 마지막 것만, 예측(식 6-4), 내비 상태 표, COLD에서 오프셋 버림,
 *   끝 붙임과 뒤쪽 이력(식 6-10), 포인터 게이트(문턱, 반대 방향 이력, 최소 간격), 듀티 배수. */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "f3_nav.h"
#include "mode_rules.h"
#include "params.h"

static int fails;
#define CHECK(c)                                                         \
    do {                                                                 \
        if (!(c)) {                                                      \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c);          \
            fails++;                                                     \
        }                                                                \
    } while (0)

#define MS 1000ull
#define S 1000000ull
#define TICK ((uint64_t)P_SYS_TICK_US)
static const double D2R = 3.14159265358979323846 / 180.0;

/* 결정적 난수: LCG + Box–Muller(시험 코드라 libm을 쓴다) */
static uint64_t g_rng = 12345u;
static double urand(void) {
    g_rng = g_rng * 6364136223846793005ull + 1442695040888963407ull;
    return ((double)(g_rng >> 11) + 0.5) / 9007199254740992.0;
}
static double nrand(void) { return sqrt(-2.0 * log(urand())) * cos(2.0 * 3.14159265358979323846 * urand()); }

static double wrap180d(double a) {
    a = fmod(a + 180.0, 360.0);
    if (a < 0) a += 360.0;
    return a - 180.0;
}

static f3n_input_t nav_in(double theta_deg, int nav_state, double chi_deg, double speed_mps, int sigma_deg, uint8_t seq) {
    f3n_input_t in;
    memset(&in, 0, sizeof in);
    if (theta_deg >= 0) {
        in.theta_valid = 1;
        in.theta_target_x10 = (uint16_t)lround(fmod(theta_deg + 360.0, 360.0) * 10.0) % 3600u;
    }
    in.remaining_valid = 1;
    in.remaining_m = 500;
    in.nav_state = (uint8_t)nav_state;
    if (chi_deg >= -1000.0) {
        in.chi_valid = 1;
        in.chi_x10 = (uint16_t)(lround(fmod(fmod(chi_deg, 360.0) + 360.0, 360.0) * 10.0) % 3600);
    }
    if (speed_mps >= 0) {
        in.speed_valid = 1;
        in.speed_cmps = (uint16_t)lround(speed_mps * 100.0);
    }
    if (sigma_deg >= 0) {
        in.sigma_valid = 1;
        in.sigma_chi_deg = (uint8_t)sigma_deg;
    }
    in.seq = seq;
    return in;
}

static f3n_ctx_t ctx_walk(double theta_center_deg) {
    f3n_ctx_t c;
    memset(&c, 0, sizeof c);
    c.mode = MD_WALK;
    c.have_theta = 1;
    c.theta_center = (float)(fmod(fmod(theta_center_deg, 360.0) + 360.0, 360.0) * D2R);
    c.connected = 1;
    c.ptr_ok = 1;
    return c;
}

/* now부터 dur 동안 틱을 돌린다(맥락 고정). 마지막 출력을 돌려준다 */
static f3n_out_t run_ticks(f3n_t *f, uint64_t *now, uint64_t dur, const f3n_ctx_t *c) {
    f3n_out_t o;
    memset(&o, 0, sizeof o);
    uint64_t end = *now + dur;
    while (*now < end) {
        *now += TICK;
        f3n_tick(f, *now, c, &o);
    }
    return o;
}

/* ── 합성 정답: 오프셋 수렴과 T3-2.11 기준(합성판) ──
 * 독립 GPS 잡음(σ_χ)과 F3.OFFSET_Q보다 작은 결정적 드리프트로 만든 nav_input. 씨앗 여러 개를 모아 본다.
 *   T3-2.11: 오프셋 오차 95 백분위 ≤ 15°, 정규화 오차 (ô − ô_true)/√P의 SD ≤ 1.4(과신하지 않음).
 *   구현 확인: 정규화 오차 SD가 같은 식(6-4, 6-5)의 정상 상태에서 계산한 기댓값과 맞는다.
 *     정상 상태 이득 K에서 지수 평활의 잡음 오차 SD = σ·√(K/(2 − K)), 표본 시점의 √P = √P⁺ + q·(관측 간격 − 틱).
 *     (식 6-4)는 √P를 선형으로 키워(결정적 드리프트 상한) 잡음만 있으면 보수적이라 기댓값이 0.7 안팎이다.
 *     그래서 T3-2.11의 하한 0.7은 합성 자료로 판정하지 않는다. 실제 GPS 진행방위 오차는 수 초 동안 상관되어(명세 §6.4
 *     "알려진 약점") 오차가 이보다 커지므로, 하한은 실로그(S4 보행)에서 본다. */
#define SYN_SEEDS 16
#define SYN_N 400
#define SYN_SKIP 100
static void test_offset_synthetic(void) {
    const double off_true0 = 37.0, sigma = 9.0, drift = 0.03;   /* 잔여 드리프트 0.03 °/s < F3.OFFSET_Q */
    static double err[SYN_SEEDS * (SYN_N - SYN_SKIP)], nerr[SYN_SEEDS * (SYN_N - SYN_SKIP)];
    int n = 0, conv = 1, valid = 1;
    for (int seed = 0; seed < SYN_SEEDS; seed++) {
        g_rng = 12345u + 7919u * (uint64_t)seed;
        f3n_t f;
        f3n_init(&f);
        uint64_t now = 10 * S;
        double heading_w = 100.0 + 13.0 * seed;   /* {W}에서 본 걸음 방향(θ_center가 보는 값) */
        f3n_ctx_t c = ctx_walk(heading_w);
        run_ticks(&f, &now, 6 * S, &c);   /* 이력 채우기(F3.GATE_WIN.window) */
        for (int k = 0; k < SYN_N; k++) {
            double t = (double)k;
            double tc = heading_w + drift * t;                     /* 자이로 잔여 드리프트로 θ_center가 떠내려간다 */
            double off_true = off_true0 - drift * t;               /* 그만큼 참 오프셋이 반대로 */
            double chi = tc + off_true + sigma * nrand();          /* χ = θ_center + ô_true + 잡음 */
            c = ctx_walk(tc);
            f3n_input_t in = nav_in(200.0, F3N_PS_NAV, chi, 1.3, (int)sigma, (uint8_t)k);
            f3n_rx(&f, now, &in);
            run_ticks(&f, &now, S, &c);
            if (k >= SYN_SKIP && f.have_off) {   /* 수렴 뒤 */
                double e = wrap180d((double)f.off / D2R - off_true);
                err[n] = fabs(e);
                nerr[n] = e / ((double)f.sd / D2R);
                n++;
            }
        }
        conv = conv && f.have_off && f.n_obs_used == SYN_N;
        valid = valid && f3n_offset_valid(&f);
    }
    CHECK(conv && valid && n == SYN_SEEDS * (SYN_N - SYN_SKIP));
    /* 95 백분위 */
    for (int i = 1; i < n; i++)
        for (int j = i; j > 0 && err[j] < err[j - 1]; j--) {
            double x = err[j];
            err[j] = err[j - 1];
            err[j - 1] = x;
        }
    double p95 = err[(int)(0.95 * n)];
    double m = 0, v = 0;
    for (int i = 0; i < n; i++) m += nerr[i];
    m /= n;
    for (int i = 0; i < n; i++) v += (nerr[i] - m) * (nerr[i] - m);
    double sd_norm = sqrt(v / (n - 1));
    /* 같은 식의 정상 상태(관측 1 s마다, 틱 SYS.TICK) */
    const double q = (double)P_F3_OFFSET_Q, dt = (double)P_SYS_TICK_US / 1e6, T = 1.0;
    const double r = (double)P_F3_SIGMA_CHI_SCALE * sigma;
    double sdp = r, K = 1.0;
    for (int it = 0; it < 20000; it++) {
        double sdm = sdp + q * T, P = sdm * sdm;
        K = P / (P + r * r);
        sdp = sqrt((1.0 - K) * P);
    }
    double expect = sigma * sqrt(K / (2.0 - K)) / (sdp + q * (T - dt));
    printf("f3_nav 합성(씨앗 %d): 오프셋 오차 95 백분위 %.2f°, 정규화 오차 SD %.3f (모형 기댓값 %.3f, 정상 K %.4f), 평균 %.2f\n",
           SYN_SEEDS, p95, sd_norm, expect, K, m);
    CHECK(p95 <= 15.0);                          /* T3-2.11: 직진 구간 오프셋 오차 95 백분위 ≤ 15° */
    CHECK(sd_norm <= 1.4);                       /* T3-2.11: 과신하지 않음 */
    CHECK(fabs(sd_norm - expect) <= 0.15 * expect);   /* 구현이 식대로(씨앗 16개 모음의 표집 오차 약 5 %) */
}

/* ── 경계: 359° ↔ 1°, 오프셋 ±180° ── */
static void test_wrap(void) {
    f3n_t f;
    f3n_init(&f);
    uint64_t now = 10 * S;
    f3n_ctx_t c = ctx_walk(359.5);
    run_ticks(&f, &now, 6 * S, &c);
    f3n_input_t in = nav_in(10.0, F3N_PS_NAV, 0.5, 1.2, 5, 1);   /* χ = 0.5°, θ_center = 359.5° → z = +1° */
    f3n_rx(&f, now, &in);
    f3n_out_t o = run_ticks(&f, &now, TICK, &c);
    CHECK(o.obs && o.obs_used);
    CHECK(fabs((double)o.z / D2R - 1.0) < 0.05);
    CHECK(fabs((double)f.off / D2R - 1.0) < 0.05);
    float h;
    CHECK(f3n_heading_deg(&f, &c, &h) && fabs(h - 0.5) < 0.05);   /* θ_cane = 359.5 + 1 = 0.5° */

    /* 참 오프셋 180°: 관측이 +179°와 −179°를 오가도 평균이 0°로 끌리지 않는다 */
    f3n_init(&f);
    now = 10 * S;
    c = ctx_walk(90.0);
    run_ticks(&f, &now, 6 * S, &c);
    for (int k = 0; k < 40; k++) {
        double chi = 90.0 + 180.0 + ((k & 1) ? 1.0 : -1.0);
        in = nav_in(10.0, F3N_PS_NAV, chi, 1.2, 5, (uint8_t)k);
        f3n_rx(&f, now, &in);
        run_ticks(&f, &now, S, &c);
    }
    CHECK(fabs(fabs((double)f.off / D2R) - 180.0) < 2.0);
}

/* ── 순번 255 → 0, 누락·중복 ── */
static void test_seq(void) {
    f3n_t f;
    f3n_init(&f);
    f3n_input_t in = nav_in(10.0, F3N_PS_NAV, 10.0, 1.2, 5, 254);
    f3n_rx(&f, 1 * S, &in);
    in.seq = 255;
    f3n_rx(&f, 2 * S, &in);
    in.seq = 0;   /* 255 → 0: 누락 아님 */
    f3n_rx(&f, 3 * S, &in);
    CHECK(f.missed == 0 && f.dup == 0);
    in.seq = 3;   /* 1, 2 누락 */
    f3n_rx(&f, 4 * S, &in);
    CHECK(f.missed == 2);
    f3n_rx(&f, 5 * S, &in);   /* 같은 순번 */
    CHECK(f.dup == 1 && f.received == 5);
}

/* ── 게이트 조건마다 ── */
static uint8_t gate_with(int mode, int cold, double speed, int nav_state, int sigma, int chi_valid, int short_hist,
                         int turning) {
    f3n_t f;
    f3n_init(&f);
    uint64_t now = 10 * S;
    f3n_ctx_t c = ctx_walk(50.0);
    c.mode = mode;
    c.cold = (uint8_t)cold;
    if (turning) {   /* 5 s 안에 θ_center가 10° 돈다 */
        for (int i = 0; i < 300; i++) {
            c.theta_center = (float)((50.0 + i * 10.0 / 300.0) * D2R);
            now += TICK;
            f3n_out_t o;
            f3n_tick(&f, now, &c, &o);
        }
    } else {
        run_ticks(&f, &now, short_hist ? 2 * S : 6 * S, &c);
    }
    f3n_input_t in = nav_in(10.0, nav_state, chi_valid ? 80.0 : -2000.0, speed, sigma, 1);
    f3n_rx(&f, now, &in);
    f3n_out_t o = run_ticks(&f, &now, TICK, &c);
    CHECK(o.obs);
    return o.gate;
}

static void test_gate(void) {
    CHECK(gate_with(MD_WALK, 0, 1.2, F3N_PS_NAV, 5, 1, 0, 0) == 0);                     /* 열림 */
    CHECK(gate_with(MD_STOP, 0, 1.2, F3N_PS_NAV, 5, 1, 0, 0) == F3N_G_MODE);
    CHECK(gate_with(MD_WALK, 1, 1.2, F3N_PS_NAV, 5, 1, 0, 0) == F3N_G_COLD);
    CHECK(gate_with(MD_WALK, 0, 0.5, F3N_PS_NAV, 5, 1, 0, 0) == F3N_G_SPEED);           /* < F3.GATE_SPEED */
    CHECK(gate_with(MD_WALK, 0, 1.2, F3N_PS_GPS_POOR, 5, 1, 0, 0) == F3N_G_GPS_POOR);
    CHECK(gate_with(MD_WALK, 0, 1.2, F3N_PS_NAV, 0, 1, 0, 0) == F3N_G_INVALID);         /* σ_χ = 0 */
    CHECK(gate_with(MD_WALK, 0, 1.2, F3N_PS_NAV, -1, 1, 0, 0) == F3N_G_INVALID);        /* σ_χ 무효 */
    CHECK(gate_with(MD_WALK, 0, 1.2, F3N_PS_NAV, 5, 0, 0, 0) == F3N_G_INVALID);         /* χ 무효 */
    CHECK(gate_with(MD_WALK, 0, -1.0, F3N_PS_NAV, 5, 1, 0, 0) == F3N_G_INVALID);        /* 속도 무효 */
    CHECK(gate_with(MD_WALK, 0, 1.2, F3N_PS_NAV, 5, 1, 1, 0) == F3N_G_THETA);           /* 이력 < 5 s */
    CHECK(gate_with(MD_WALK, 0, 1.2, F3N_PS_NAV, 5, 1, 0, 1) == F3N_G_TURNING);         /* 범위 > 5° */
}

/* ── 1 Hz를 넘는 쓰기는 마지막 것만 ── */
static void test_rate(void) {
    f3n_t f;
    f3n_init(&f);
    uint64_t now = 10 * S;
    f3n_ctx_t c = ctx_walk(0.0);
    run_ticks(&f, &now, 6 * S, &c);
    f3n_input_t a = nav_in(10.0, F3N_PS_NAV, 20.0, 1.2, 5, 1);
    f3n_rx(&f, now, &a);
    f3n_out_t o = run_ticks(&f, &now, TICK, &c);
    CHECK(o.obs_used && fabs((double)f.off / D2R - 20.0) < 0.05);   /* 첫 관측 K = 1 */
    f3n_input_t b = nav_in(10.0, F3N_PS_NAV, 60.0, 1.2, 5, 2), d = nav_in(10.0, F3N_PS_NAV, 30.0, 1.2, 5, 3);
    f3n_rx(&f, now + 100 * MS, &b);
    f3n_rx(&f, now + 300 * MS, &d);
    uint32_t used = f.n_obs_used;
    o = run_ticks(&f, &now, 900 * MS, &c);   /* 앞 관측에서 1 s가 아직 안 됨 */
    CHECK(f.n_obs_used == used && f.pending);
    o = run_ticks(&f, &now, 200 * MS, &c);
    CHECK(f.n_obs_used == used + 1 && !f.pending);
    CHECK(f.in.seq == 3);   /* 마지막 것(30°)만 썼다 */
    CHECK((double)f.off / D2R > 20.0 && (double)f.off / D2R < 30.0);
}

/* ── 예측 (식 6-4): √P가 q·Δt로 는다 ── */
static void test_predict(void) {
    f3n_t f;
    f3n_init(&f);
    uint64_t now = 10 * S;
    f3n_ctx_t c = ctx_walk(0.0);
    run_ticks(&f, &now, 6 * S, &c);
    f3n_input_t in = nav_in(10.0, F3N_PS_NAV, 5.0, 1.2, 3, 1);
    f3n_rx(&f, now, &in);
    run_ticks(&f, &now, TICK, &c);
    double sd0 = (double)f.sd;
    run_ticks(&f, &now, 100 * S, &c);
    double grow = ((double)f.sd - sd0) / D2R;
    CHECK(fabs(grow - (double)P_F3_OFFSET_Q * 100.0) < 0.01);   /* 100 s × F3.OFFSET_Q °/s */
}

/* ── 내비 상태 (§6.4 표) ── */
static void test_states(void) {
    f3n_t f;
    f3n_init(&f);
    uint64_t now = 10 * S;
    f3n_ctx_t c = ctx_walk(0.0);
    f3n_out_t o = run_ticks(&f, &now, 6 * S, &c);
    CHECK(o.state == F3N_LOST);   /* nav_input 없음 */
    f3n_input_t in = nav_in(10.0, F3N_PS_IDLE, 5.0, 1.2, 3, 1);
    f3n_rx(&f, now, &in);
    o = run_ticks(&f, &now, TICK, &c);
    CHECK(o.state == F3N_IDLE && f.have_off);   /* 폰 0: 오프셋은 미리 잡는다(경로 유무는 게이트에 없음) */
    in = nav_in(10.0, F3N_PS_NAV, 5.0, 1.2, 3, 2);
    f3n_rx(&f, now, &in);
    o = run_ticks(&f, &now, S, &c);
    CHECK(o.state == F3N_NAV);   /* √P = 3·…° ≤ 7.5° */
    in = nav_in(10.0, F3N_PS_GPS_POOR, 5.0, 1.2, 3, 3);
    f3n_rx(&f, now, &in);
    o = run_ticks(&f, &now, S, &c);
    CHECK(o.state == F3N_DEG);
    in = nav_in(10.0, F3N_PS_ARRIVING, 5.0, 1.2, 3, 4);
    f3n_rx(&f, now, &in);
    o = run_ticks(&f, &now, S, &c);
    CHECK(o.state == F3N_ARR);
    in = nav_in(10.0, F3N_PS_NAV, 5.0, 1.2, 3, 5);
    in.remaining_m = 10;   /* < F3.ARR_DIST */
    f3n_rx(&f, now, &in);
    o = run_ticks(&f, &now, S, &c);
    CHECK(o.state == F3N_ARR);
    in = nav_in(10.0, F3N_PS_OFF_ROUTE, 5.0, 1.2, 3, 6);
    f3n_rx(&f, now, &in);
    o = run_ticks(&f, &now, S, &c);
    CHECK(o.state == F3N_IDLE);
    in = nav_in(-1.0, F3N_PS_NAV, 5.0, 1.2, 3, 7);   /* θ_target 무효 */
    f3n_rx(&f, now, &in);
    o = run_ticks(&f, &now, S, &c);
    CHECK(o.state == F3N_IDLE);
    in = nav_in(10.0, F3N_PS_NAV, 5.0, 1.2, 3, 8);
    f3n_rx(&f, now, &in);
    o = run_ticks(&f, &now, S, &c);
    CHECK(o.state == F3N_NAV);
    o = run_ticks(&f, &now, (uint64_t)P_F3_NAV_TIMEOUT_US + TICK, &c);   /* nav_input 끊김 */
    CHECK(o.state == F3N_LOST);
    in.seq = 9;
    f3n_rx(&f, now, &in);
    o = run_ticks(&f, &now, S, &c);
    CHECK(o.state == F3N_NAV);
    c.connected = 0;
    o = run_ticks(&f, &now, TICK, &c);
    CHECK(o.state == F3N_LOST);
    c.connected = 1;
    /* √P가 VALID_SD와 2·VALID_SD 사이면 DEG: 예측만 돌려 키운다 */
    double t_deg = ((double)P_F3_OFFSET_VALID_SD - (double)f.sd / D2R) / (double)P_F3_OFFSET_Q + 5.0;
    for (double t = 0; t < t_deg; t += 1.0) {
        f3n_input_t hb = nav_in(10.0, F3N_PS_NAV, -2000.0, 1.2, 3, (uint8_t)(10 + (int)t));   /* χ 무효: 관측 없음 */
        f3n_rx(&f, now, &hb);
        o = run_ticks(&f, &now, S, &c);
    }
    CHECK(o.state == F3N_DEG);
    /* COLD: 오프셋을 버린다 */
    c.cold = 1;
    o = run_ticks(&f, &now, TICK, &c);
    CHECK(!f.have_off && o.state == F3N_IDLE);
}

/* ── 끝 붙임 (식 6-10) ── */
static void test_ptr_target(void) {
    int8_t bs = 0;
    CHECK(fabs(f3n_ptr_target((float)(45.0 * D2R), &bs) / D2R - 45.0) < 1e-4);
    CHECK(fabs(f3n_ptr_target((float)(-80.0 * D2R), &bs) / D2R + 80.0) < 1e-4);
    CHECK(fabs(f3n_ptr_target((float)(120.0 * D2R), &bs) / D2R - 90.0) < 1e-4);    /* 옆: 끝에 붙임 */
    CHECK(fabs(f3n_ptr_target((float)(-120.0 * D2R), &bs) / D2R + 90.0) < 1e-4);
    bs = 0;
    CHECK(fabs(f3n_ptr_target((float)(170.0 * D2R), &bs) / D2R - 90.0) < 1e-4);    /* 정확히 뒤쪽 근처 */
    CHECK(fabs(f3n_ptr_target((float)(-175.0 * D2R), &bs) / D2R - 90.0) < 1e-4);   /* 이력 띠 안: +끝 유지 */
    CHECK(fabs(f3n_ptr_target((float)(179.0 * D2R), &bs) / D2R - 90.0) < 1e-4);
    CHECK(fabs(f3n_ptr_target((float)(-150.0 * D2R), &bs) / D2R + 90.0) < 1e-4);   /* 띠 밖: 부호 따라감 */
    CHECK(fabs(f3n_ptr_target((float)(175.0 * D2R), &bs) / D2R + 90.0) < 1e-4);    /* 다시 띠 안: −끝 유지 */
    CHECK(fabs(f3n_ptr_target((float)(540.0 * D2R), &bs) / D2R + 90.0) < 1e-3);    /* 540° = 180°: 띠 안, −끝 */
}

/* ── 포인터 게이트 ── */
static void test_ptr_gate(void) {
    f3n_t f;
    f3n_init(&f);
    uint64_t now = 10 * S;
    f3n_ctx_t c = ctx_walk(0.0);
    f3n_out_t o = run_ticks(&f, &now, 6 * S, &c);
    CHECK(f.have_cmd && f.cmd_neutral);   /* LOST: 처음 한 번 중립 */
    /* 오프셋 0°, 목표 30° → θ_rel 30° */
    f3n_input_t in = nav_in(30.0, F3N_PS_NAV, 0.0, 1.2, 2, 1);
    f3n_rx(&f, now, &in);
    int got = 0;
    for (int i = 0; i < 100 && !got; i++) {
        o = run_ticks(&f, &now, TICK, &c);
        if (o.ptr_req) got = 1;
    }
    CHECK(got && !o.ptr_neutral && fabs(o.ptr_deg - 30.0) < 0.5);
    /* 목표를 4° 옮김: 문턱(5°) 안이라 요청 없음 */
    uint32_t nreq = f.n_ptr_req;
    in = nav_in(34.0, F3N_PS_NAV, -2000.0, 1.2, 2, 2);
    f3n_rx(&f, now, &in);
    run_ticks(&f, &now, 3 * S, &c);
    CHECK(f.n_ptr_req == nreq);
    /* 6°: 문턱 밖 → 요청(최소 간격 1 s 지났다) */
    in = nav_in(36.5, F3N_PS_NAV, -2000.0, 1.2, 2, 3);
    f3n_rx(&f, now, &in);
    run_ticks(&f, &now, 2 * S, &c);
    CHECK(f.n_ptr_req == nreq + 1 && f.dir == 1);
    /* 반대 방향 6°를 1 s 안에: 문턱 5 + 2 = 7°라 요청 없음 → 1 s 뒤엔 5°라 요청(최소 간격 walk 1 s와 같다) */
    in = nav_in(30.5, F3N_PS_NAV, -2000.0, 1.2, 2, 4);
    f3n_rx(&f, now, &in);
    uint64_t t_cmd = f.t_cmd;
    for (int i = 0; i < 200; i++) {
        o = run_ticks(&f, &now, TICK, &c);
        if (o.ptr_req) break;
    }
    CHECK(f.n_ptr_req == nreq + 2 && f.t_cmd - t_cmd >= (uint64_t)P_F3_SERVO_HYST_T_US);
    /* STOP: 최소 간격 0.3 s */
    c.mode = MD_STOP;
    in = nav_in(60.0, F3N_PS_NAV, -2000.0, 1.2, 2, 5);
    f3n_rx(&f, now, &in);
    t_cmd = f.t_cmd;
    for (int i = 0; i < 200; i++) {
        o = run_ticks(&f, &now, TICK, &c);
        if (o.ptr_req) break;
    }
    CHECK(o.ptr_req && f.t_cmd - t_cmd >= (uint64_t)P_F3_SERVO_MIN_INT_STOP_US);
    /* 포인터를 쓸 수 없으면 요청 없음 */
    c.ptr_ok = 0;
    nreq = f.n_ptr_req;
    in = nav_in(0.0, F3N_PS_NAV, -2000.0, 1.2, 2, 6);
    f3n_rx(&f, now, &in);
    run_ticks(&f, &now, 3 * S, &c);
    CHECK(f.n_ptr_req == nreq);
}

/* ── 듀티 배수 ── */
static void test_duty(void) {
    f3n_t f;
    f3n_init(&f);
    uint64_t now = 10 * S;
    f3n_ctx_t c = ctx_walk(0.0);
    run_ticks(&f, &now, 6 * S, &c);
    f3n_input_t in = nav_in(0.0, F3N_PS_NAV, 0.0, 1.2, 2, 0);
    f3n_rx(&f, now, &in);
    run_ticks(&f, &now, TICK, &c);   /* 오프셋은 WALK에서만 잡힌다(게이트) */
    CHECK(f.have_off);
    c.mode = MD_STOP;   /* 그다음 정지: 최소 간격 0.3 s로 빠르게 오가게(오프셋은 예측으로만 커진다) */
    int saw_backoff = 0;
    for (int k = 1; k < 200; k++) {   /* 목표가 ±80°를 오간다 */
        in = nav_in((k & 1) ? 80.0 : 280.0, F3N_PS_NAV, -2000.0, 1.2, 2, (uint8_t)k);
        f3n_rx(&f, now, &in);
        f3n_out_t o = run_ticks(&f, &now, S, &c);
        if (f.backoff > 1) saw_backoff = 1;
        (void)o;
    }
    CHECK(saw_backoff);
    CHECK(f3n_duty(&f) <= 1.0f);
    /* 창이 비면 원래대로. 입력이 끊기면 NAV_TIMEOUT 뒤 LOST → 중립으로 한 번 더 구동하므로 그만큼 더 기다린다 */
    run_ticks(&f, &now, (uint64_t)P_F3_SERVO_DUTY_WIN_WINDOW_US + (uint64_t)P_F3_NAV_TIMEOUT_US + 2 * S, &c);
    CHECK(f.backoff == 1 && f.duty_n == 0);
}

int main(void) {
    test_offset_synthetic();
    test_wrap();
    test_seq();
    test_gate();
    test_rate();
    test_predict();
    test_states();
    test_ptr_target();
    test_ptr_gate();
    test_duty();
    if (fails) {
        printf("f3_nav: %d개 실패\n", fails);
        return 1;
    }
    printf("f3_nav: 통과\n");
    return 0;
}

/* 포인터 구동 판정·구동 구간 시험 (명세 §6.4, 식 6-11, §6.7 구동 구간 등록, 시험 3 층 0·1, T3-0.4 포인터 ACT_SPAN).
 *   흉내 서보(지연 + 속도 한계 + 펄스↔각 오차 + 막힘)와 엔코더로:
 *     정상 도착, PTR.MAP 오차 보정(작은 구동 포함 — 보정이 걸림 타임아웃에 걸리지 않음), 막힘 → 걸림(펄스·전원 즉시 끊음),
 *     너무 느림 → 타임아웃 걸림, 밀림 → 손가락을 뗀 뒤 다시 맞춤, 밀었다가 제자리로 → 그대로.
 *   모든 경우 실제 끝 ≤ 예상 끝(pm_start 반환): ACT_END가 구간을 줄이기만 한다.
 *   act_span: 열기·줄이기·늘리려는 ACT_END 무시(깨뜨리는 시험)·구간 안 판정·칸 재사용. */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "act_span.h"
#include "params.h"
#include "ptr_map.h"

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
static const double D2R = 3.14159265358979323846 / 180.0;

/* ── 흉내 서보 ── */
typedef struct {
    double ang;          /* 출력축 각 [°] */
    double v;            /* 최대 속도 [°/s] */
    double map_err;      /* 펄스가 가리키는 각과 실제 자리의 차 [°] */
    double block;        /* 이 각을 넘어가지 못함(NAN = 막힘 없음) */
    uint16_t pulse;      /* 마지막으로 받은 펄스(0 = 없음) */
    int powered;
    double push;         /* 손가락이 미는 자리(NAN = 없음) */
} servo_t;

static void servo_step(servo_t *s, double dt) {
    if (!isnan(s->push)) {   /* 펄스가 없으면 손가락이 이긴다 */
        if (!s->pulse) s->ang = s->push;
        return;
    }
    if (!s->pulse || !s->powered) return;
    double goal = ((double)s->pulse - (double)P_PTR_MAP_US_AT_ZERO) / (double)P_PTR_MAP_US_PER_DEG + s->map_err;
    double d = goal - s->ang, step = s->v * dt;
    double next = fabs(d) <= step ? goal : s->ang + (d > 0 ? step : -step);
    if (!isnan(s->block)) {
        if (s->ang <= s->block && next > s->block) next = s->block;
        if (s->ang >= s->block && next < s->block) next = s->block;
    }
    s->ang = next;
}

static void servo_init(servo_t *s, double ang) {
    memset(s, 0, sizeof *s);
    s->ang = ang;
    s->v = 300.0;
    s->block = NAN;
    s->push = NAN;
}

typedef struct {
    uint64_t t_end;      /* done·stalled가 난 시각 */
    int done, stalled, corrections, map_bad, resend;
    double final_ang;
} run_t;

/* PTR.ENC_POLL마다 판독. 펄스는 다음 판독까지 유지(서보 PWM 주기보다 짧은 간격이지만 흉내에는 충분) */
static run_t run(pm_t *p, servo_t *s, uint64_t *now, uint64_t dur) {
    run_t r;
    memset(&r, 0, sizeof r);
    uint64_t end = *now + dur;
    const uint64_t dt = (uint64_t)P_PTR_ENC_POLL_US;
    while (*now < end) {
        *now += dt;
        servo_step(s, (double)dt / 1e6);
        pm_out_t o;
        pm_step(p, *now, (float)(s->ang * D2R), &o);
        s->pulse = o.pulse_on ? o.pulse_us : 0;
        s->powered = o.power;
        if (o.corrected) r.corrections++;
        if (o.map_bad) r.map_bad++;
        if (o.resend) r.resend++;
        if (o.done || o.stalled) {
            r.done += o.done;
            r.stalled += o.stalled;
            r.t_end = *now;
            CHECK(!o.pulse_on);                 /* 끝·걸림이면 펄스를 끊는다 */
            CHECK(o.power == (o.done ? 1 : 0));   /* 서보 전원은 걸림에서만 끊고, 끝나면 켜 둔다(피드백 판독, 안 (나)) */
        }
        if (o.resend) break;
    }
    r.final_ang = s->ang;
    return r;
}

static pm_map_t map_nominal(void) {
    pm_map_t m = {(float)P_PTR_MAP_US_PER_DEG, (float)P_PTR_MAP_US_AT_ZERO};
    return m;
}

static void test_map_and_encoder(void) {
    pm_map_t m = map_nominal();
    CHECK(pm_pulse_us(&m, 0.0f, 0.0f) == (uint16_t)P_PTR_MAP_US_AT_ZERO);
    CHECK(abs((int)pm_pulse_us(&m, (float)(90.0 * D2R), 0.0f) -
              (int)lround(P_PTR_MAP_US_AT_ZERO + 90.0 * P_PTR_MAP_US_PER_DEG)) <= 1);
    CHECK(pm_pulse_us(&m, (float)(170.0 * D2R), 0.0f) == (uint16_t)P_PTR_PULSE_US_MAX);    /* 범위로 자름 */
    CHECK(pm_pulse_us(&m, (float)(-170.0 * D2R), 0.0f) == (uint16_t)P_PTR_PULSE_US_MIN);
    /* 피드백 ADC: 영점 2000 계수, 이득 0.1 °/계수(합성값) */
    const float gain = (float)(0.1 * D2R);
    CHECK(fabs(pm_enc_angle(2000, 2000.0f, gain)) < 1e-6);                                          /* 영점 = 0° */
    CHECK(fabs(pm_enc_angle(2900, 2000.0f, gain) / D2R - P_PTR_ENC_DIR * 90.0) < 1e-3);             /* +900 계수 = dir·90° */
    CHECK(fabs(pm_enc_angle(1100, 2000.0f, gain) / D2R + P_PTR_ENC_DIR * 90.0) < 1e-3);             /* −900 계수 = −dir·90° */
    CHECK(fabs(pm_enc_angle(0, 0.0f, (float)(0.1 * D2R)) / D2R) < 1e-6);
    CHECK(fabs(fabs(pm_enc_angle(3900, 2000.0f, gain) / D2R) - 170.0) < 1e-3);                     /* 190° → wrap180 */
}

static void test_arrive(void) {
    pm_t p;
    pm_map_t m = map_nominal();
    pm_init(&p, &m);
    servo_t s;
    servo_init(&s, 0.0);
    uint64_t now = 10 * S;
    uint64_t exp_end = pm_start(&p, now, (float)(60.0 * D2R), 0.0f);
    run_t r = run(&p, &s, &now, 3 * S);
    CHECK(r.done == 1 && !r.stalled && r.corrections == 0);
    CHECK(fabs(r.final_ang - 60.0) <= P_PTR_ARRIVE_TOL);   /* T1-4.3 기준: ±PTR.ARRIVE_TOL */
    CHECK(r.t_end <= exp_end);                              /* 실제 끝 ≤ 예상 끝 */
    CHECK(p.state == PM_IDLE && p.n_arrive == 1);
}

static void test_map_error(double from, double to, double err) {
    pm_t p;
    pm_map_t m = map_nominal();
    pm_init(&p, &m);
    servo_t s;
    servo_init(&s, from);
    s.map_err = err;   /* 서보는 펄스가 가리키는 각보다 err만큼 더 간다 */
    uint64_t now = 10 * S;
    uint64_t exp_end = pm_start(&p, now, (float)(to * D2R), (float)(from * D2R));
    run_t r = run(&p, &s, &now, 5 * S);
    CHECK(r.done == 1 && !r.stalled);
    CHECK(r.corrections >= 1 && r.corrections <= P_PTR_CORR_MAX);
    CHECK(fabs(r.final_ang - to) <= P_PTR_ARRIVE_TOL);
    CHECK(r.t_end <= exp_end);
}

static void test_block(void) {
    pm_t p;
    pm_map_t m = map_nominal();
    pm_init(&p, &m);
    servo_t s;
    servo_init(&s, 0.0);
    s.block = 20.0;   /* 20°에서 막힌다 */
    uint64_t now = 10 * S;
    uint64_t t0 = now;
    uint64_t exp_end = pm_start(&p, now, (float)(60.0 * D2R), 0.0f);
    run_t r = run(&p, &s, &now, 3 * S);
    CHECK(r.stalled == 1 && !r.done);   /* T1-4.4: 축을 막으면 걸림 */
    CHECK(p.state == PM_STALLED);
    /* 막힌 뒤 한 창 남짓 안에 끊는다(20° 도달 ≈ 67 ms + 창 + 이력 간격) */
    CHECK(r.t_end - t0 <= 67 * MS + (uint64_t)P_PTR_STALL_WINDOW_US + (uint64_t)P_PTR_STALL_WINDOW_US / (PM_HIST / 2) + 10 * MS);
    CHECK(r.t_end <= exp_end);
    CHECK(pm_start(&p, now, 0.0f, (float)(20.0 * D2R)) == 0);   /* 그 세션 동안 받지 않는다 */
}

/* 보정 펄스 뒤에 막힘: 진행 규칙이 보정 뒤 한 창을 기다려도 걸림을 잡는다(보정 직후 오판 방지의 대가 확인) */
static void test_block_after_correction(void) {
    pm_t p;
    pm_map_t m = map_nominal();
    pm_init(&p, &m);
    servo_t s;
    servo_init(&s, 0.0);
    s.map_err = -4.0;   /* 56°에 멈춰 보정이 필요하다 */
    s.block = 56.5;     /* 보정으로 더 가려 하면 막힌다 */
    uint64_t now = 10 * S;
    uint64_t t0 = now;
    uint64_t exp_end = pm_start(&p, now, (float)(60.0 * D2R), 0.0f);
    run_t r = run(&p, &s, &now, 3 * S);
    CHECK(r.stalled == 1 && !r.done && r.corrections == 1);
    /* 경사 0.2 s + 멈춤 창 + 보정 뒤 창 + 이력 간격 두 칸 안에 끊는다 */
    CHECK(r.t_end - t0 <= 200 * MS + 2u * (uint64_t)P_PTR_STALL_WINDOW_US + 2u * ((uint64_t)P_PTR_STALL_WINDOW_US / (PM_HIST / 2)) + 10 * MS);
    CHECK(r.t_end <= exp_end);
}

static void test_too_slow(void) {
    pm_t p;
    pm_map_t m = map_nominal();
    pm_init(&p, &m);
    servo_t s;
    servo_init(&s, -80.0);
    s.v = 40.0;   /* PTR.SPEED보다 한참 느림 */
    uint64_t now = 10 * S;
    uint64_t t0 = now;
    uint64_t exp_end = pm_start(&p, now, (float)(80.0 * D2R), (float)(-80.0 * D2R));
    run_t r = run(&p, &s, &now, 6 * S);
    CHECK(r.stalled == 1);
    double lim = 160.0 / P_PTR_SPEED * P_PTR_STALL_TIMEOUT_FACTOR + P_PTR_STALL_TIMEOUT_ADD;   /* [s] */
    CHECK((double)(r.t_end - t0) / 1e6 <= lim + 0.01);
    CHECK(r.t_end <= exp_end);
}

static void test_slip(void) {
    pm_t p;
    pm_map_t m = map_nominal();
    pm_init(&p, &m);
    servo_t s;
    servo_init(&s, 0.0);
    uint64_t now = 10 * S;
    pm_start(&p, now, (float)(30.0 * D2R), 0.0f);
    run_t r = run(&p, &s, &now, 2 * S);
    CHECK(r.done == 1 && p.state == PM_IDLE);
    /* 손가락이 6°씩 밀며 0.5 s 누름(엔코더가 계속 변함) → 맞서 돌지 않는다 */
    for (int i = 0; i < 5; i++) {
        s.push = 30.0 + 6.0 * (i + 1);
        r = run(&p, &s, &now, 100 * MS);
        CHECK(r.resend == 0 && !s.pulse);
    }
    CHECK(p.state == PM_SLIP_WAIT);
    s.push = NAN;   /* 뗌(그 자리 60°에 머묾) */
    r = run(&p, &s, &now, (uint64_t)P_PTR_SLIP_SETTLE_US + 50 * MS);
    CHECK(r.resend == 1 && p.n_slip == 1);   /* T1-4.6: 떼면 다시 맞춤 */
    pm_start(&p, now, p.target, (float)(s.ang * D2R));
    r = run(&p, &s, &now, 2 * S);
    CHECK(r.done == 1 && fabs(r.final_ang - 30.0) <= P_PTR_ARRIVE_TOL);

    /* 밀었다가 제자리로 돌아오면 다시 보내지 않는다 */
    s.push = 30.0 + 2.0 * P_PTR_HOLD_SLIP;
    r = run(&p, &s, &now, 100 * MS);
    CHECK(p.state == PM_SLIP_WAIT);
    s.push = 30.0;
    r = run(&p, &s, &now, 100 * MS);
    s.push = NAN;
    r = run(&p, &s, &now, (uint64_t)P_PTR_SLIP_SETTLE_US * 2u);
    CHECK(r.resend == 0 && p.state == PM_IDLE);
}

static void test_abort(void) {
    pm_t p;
    pm_map_t m = map_nominal();
    pm_init(&p, &m);
    servo_t s;
    servo_init(&s, 0.0);
    uint64_t now = 10 * S;
    pm_start(&p, now, (float)(80.0 * D2R), 0.0f);
    run(&p, &s, &now, 100 * MS);
    CHECK(pm_active(&p));
    CHECK(pm_abort(&p, (float)(s.ang * D2R)) == 1);   /* I17 보류 시작: 구동 중이면 1 */
    pm_out_t o;
    pm_step(&p, now + MS, (float)(s.ang * D2R), &o);
    CHECK(!o.pulse_on && o.power && p.state == PM_IDLE);   /* 쉬는 동안: 펄스 없음, 전원 켬(I17 전원 끊기는 ptr_drv 몫) */
    CHECK(pm_abort(&p, 0.0f) == 0);
    CHECK(pm_fault(&p) == 0 && p.state == PM_FAULT && pm_start(&p, now, 0.0f, 0.0f) == 0);
}

/* ── act_span: ACT_END는 줄이기만(T3-0.4 포인터 ACT_SPAN 깨뜨리는 시험) ── */
static void test_act_span(void) {
    as_tab_t t;
    as_init(&t);
    const uint64_t keep = 2ull * (uint64_t)P_STILL_WIN_US;
    as_open(&t, 1, 100 * MS, 900 * MS, 100 * MS, keep);       /* 포인터: 예상 끝 900 ms */
    as_open(&t, 2, 200 * MS, 400 * MS, 200 * MS, keep);       /* 진동 */
    CHECK(as_in(&t, 500 * MS) && as_in(&t, 300 * MS) && !as_in(&t, 50 * MS));
    CHECK(as_end(&t, 1, 450 * MS) == AS_END_SHRUNK);          /* 실제 끝으로 줄인다 */
    CHECK(!as_in(&t, 500 * MS) && as_in(&t, 450 * MS));
    CHECK(as_end(&t, 1, 800 * MS) == AS_END_IGNORED);         /* 늘리려는 ACT_END는 무시 */
    CHECK(!as_in(&t, 600 * MS));
    CHECK(as_end(&t, 9, 10 * MS) == AS_END_NONE);
    CHECK(as_end(&t, 2, 400 * MS) == AS_END_SHRUNK);          /* 같은 끝도 줄인 것으로 */
    CHECK(as_end(&t, 2, 150 * MS) == AS_END_SHRUNK);   /* t_on보다 앞이면 t_on으로(구간 1이 300 ms를 덮으니 칸을 직접 본다) */
    for (int i = 0; i < AS_MAX; i++)
        if (t.s[i].used && t.s[i].id == 2) CHECK(t.s[i].t_on == 200 * MS && t.s[i].t_off == 200 * MS);
    /* 칸 재사용: 창이 지난 구간만 덮는다 */
    for (uint16_t id = 10; id < 10 + AS_MAX; id++) as_open(&t, id, 1 * S, 2 * S, 1 * S, keep);
    int n = 0;
    for (int i = 0; i < AS_MAX; i++) n += t.s[i].used && t.s[i].id >= 10;
    CHECK(n == AS_MAX);   /* 가득하면 끝이 가장 이른 칸을 덮는다 */
}

int main(void) {
    test_map_and_encoder();
    test_arrive();
    test_map_error(0.0, 60.0, -4.0);   /* 큰 구동, 4° 덜 감 */
    test_map_error(0.0, 60.0, 4.0);    /* 4° 더 감 */
    test_map_error(10.0, 16.0, -3.0);  /* 작은 구동(6°)에 보정: 걸림 타임아웃에 걸리지 않는다 */
    test_block();
    test_block_after_correction();
    test_too_slow();
    test_slip();
    test_abort();
    test_act_span();
    if (fails) {
        printf("ptr_map: %d개 실패\n", fails);
        return 1;
    }
    printf("ptr_map: 통과\n");
    return 0;
}

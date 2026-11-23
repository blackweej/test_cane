/* F1 시험 (명세 §6.1, 식 6-1–6-3a). 정답을 아는 입력으로 표본 양성, 유지 시간, 상태기계, 채널 무효를 본다. */
#include <math.h>
#include <stdio.h>

#include "f1_alarm.h"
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

static cl_out_t near_at(float z, float x, float r, float sin_eps) {
    cl_out_t o = {0};
    o.cls = CL_NEAR;
    o.z = z;
    o.x = x;
    o.r = r;
    o.sin_eps = sin_eps;
    return o;
}

static void test_positive(void) {
    float w = f1_half_width(2.0f, 0.0f, (float)(10.0 * 3.14159265358979 / 180.0), 0.0f);
    CHECK(fabsf(w - 2.0f * (float)sin(10.0 * 3.14159265358979 / 180.0)) < 1e-6f);
    CHECK(fabsf(f1_half_width(1.0f, 0.6f, 0.0f, 0.01f) - 0.02f) < 1e-7f);   /* 2·r·σ_θ 항 */
    cl_out_t o = near_at(1.0f, 1.0f, 1.2f, 0.0f);
    CHECK(f1_sample_positive(&o, F1_TOF, 0.0f, 0, 0));
    CHECK(!f1_sample_positive(&o, F1_TOF, 0.0f, 0, 1));          /* ASC 열은 뺀다(ToF) */
    CHECK(f1_sample_positive(&o, F1_US, 0.0f, 0, 1));            /* 초음파에는 ASC가 없다 */
    o.x = P_F1_BAND_X_MAX_SI + 0.01f;
    CHECK(!f1_sample_positive(&o, F1_TOF, 0.0f, 0, 0));          /* x > x_max */
    CHECK(f1_sample_positive(&o, F1_USU, 0.0f, 0, 0));           /* 위 채널 x_max = USU.X_MAX */
    o = near_at(P_F1_BAND_Z_HI_SI + 0.5f, 1.0f, 1.0f, 0.0f);     /* 대역 위 0.5 m, 반폭은 작음 */
    CHECK(!f1_sample_positive(&o, F1_TOF, 0.0f, 0, 0));
    CHECK(f1_sample_positive(&o, F1_TOF, 0.0f, 1, 0));           /* COLD: 대역 없이 */
    o = near_at(P_F1_BAND_Z_LO_SI - 0.05f, 1.0f, 1.0f, 0.0f);   /* 대역 아래 5 cm: 반폭이 넘으면 양성 */
    CHECK(!f1_sample_positive(&o, F1_TOF, 0.0f, 0, 0) == (f1_half_width(1.0f, 0.0f, f1_beta(F1_TOF), 0.0f) < 0.05f));
    o.cls = CL_GROUND;
    CHECK(!f1_sample_positive(&o, F1_TOF, 0.0f, 1, 0));          /* NEAR만 */
    CHECK(f1_imu_fail_positive(F1_USU, P_USU_IMU_FAIL_R_SI - 0.1f));
    CHECK(!f1_imu_fail_positive(F1_USU, P_USU_IMU_FAIL_R_SI + 0.1f));
    CHECK(!f1_imu_fail_positive(F1_US, 0.5f) || P_F1_IMU_FAIL_R_ENABLED);
}

static void test_hold(void) {
    CHECK(f1_t_hold(0, 1.0f) == P_F1_HOLD_STILL_SI);
    CHECK(f1_t_hold(1, 0.0f) == P_F1_HOLD_STILL_SI);
    CHECK(f1_t_hold(1, 0.1f) == P_F1_HOLD_WALK_MIN_SI);
    CHECK(f1_t_hold(1, 10.0f) == P_F1_HOLD_WALK_MAX_SI);
    float mid = (P_F1_HOLD_WALK_MIN_SI + P_F1_HOLD_WALK_MAX_SI) / 2.0f / P_F1_HOLD_WALK_FACTOR_SI;
    CHECK(fabsf(f1_t_hold(1, mid) - P_F1_HOLD_WALK_FACTOR_SI * mid) < 1e-6f);
    CHECK(fabsf(f1_t_hold_up(0.5f, 2.0f) - 2.0f / P_F1_HOLD_UP_V_MIN_SI) < 1e-6f);
    CHECK(f1_t_hold_up(1.5f, 0.1f) == 1.5f);
}

static void test_state_machine(void) {
    f1_t f;
    f1_out_t o;
    f1_init(&f);
    f1_update(&f, 1 * S, 0, 0.0f, 0, &o);
    CHECK(!o.active && !o.ev_start);
    f1_event(&f, F1_TOF, 1 * S, 3, 1.4f);
    f1_event(&f, F1_US, 1 * S, 1, 1.1f);
    f1_update(&f, 1 * S, 0, 0.0f, 0, &o);
    CHECK(o.active && o.ev_start && o.state == F1_ALERT && o.ch_bits == ((1u << F1_TOF) | (1u << F1_US)));
    CHECK(fabsf(o.x_alarm - 1.1f) < 1e-6f);
    f1_update(&f, 1 * S + 200 * MS, 0, 0.0f, 0, &o);             /* 한 측정 주기 넘게 양성 없음 → HOLD */
    CHECK(o.active && !o.ev_start && o.state == F1_HOLD);
    uint64_t hold = (uint64_t)(P_F1_HOLD_STILL_SI * 1e6);
    f1_update(&f, 1 * S + hold, 0, 0.0f, 0, &o);                 /* 경계: t − t_last = T_hold면 아직 켜짐 */
    CHECK(o.active);
    f1_update(&f, 1 * S + hold + 1, 0, 0.0f, 0, &o);
    CHECK(!o.active && o.ev_clear && o.x_alarm == 0.0f);
    /* 위 채널은 거리로 유지(식 6-3a): x_last,up 2.0 m → 2.0/v_min s */
    f1_event(&f, F1_USU, 5 * S, 1, 2.0f);
    f1_update(&f, 5 * S, 0, 0.0f, 0, &o);
    CHECK(o.ev_start && o.ch_bits == (1u << F1_USU));
    uint64_t up = (uint64_t)(2.0f / P_F1_HOLD_UP_V_MIN_SI * 1e6f);
    f1_update(&f, 5 * S + up - 10 * MS, 0, 0.0f, 0, &o);
    CHECK(o.active && fabsf(o.x_alarm - 2.0f) < 1e-6f);
    f1_update(&f, 5 * S + up + 10 * MS, 0, 0.0f, 0, &o);
    CHECK(!o.active && o.ev_clear);
}

static void test_remind(void) {
    f1_t f;
    f1_out_t o;
    f1_init(&f);
    uint64_t t = 10 * S;
    int pulses = 0, reminded = 0;
    for (int k = 0; k < 400; k++, t += 20 * MS) {                /* 정지 중 같은 거리에 물체가 8 s */
        if (k % 5 == 0) f1_event(&f, F1_TOF, t, 1, 1.5f);
        f1_update(&f, t, 0, 0.0f, 1, &o);
        if (o.remind) reminded = 1;
        pulses += o.pulse;
    }
    CHECK(reminded);
    int want = (int)((8.0f - P_F1_REMIND_AFTER_SI) / P_F1_REMIND_PERIOD_SI) + 1;
    CHECK(pulses >= want - 1 && pulses <= want + 1);
    f1_event(&f, F1_TOF, t, 1, 1.5f - P_F1_REMIND_APPROACH_SI - 0.01f);   /* 다가감 → ALERT */
    f1_update(&f, t, 0, 0.0f, 1, &o);
    CHECK(o.state == F1_ALERT && !o.remind);
    f1_event(&f, F1_TOF, t + 20 * MS, 1, 1.2f);
    f1_update(&f, t + 20 * MS, 1, 1.0f, 0, &o);                   /* 걸으면 REMIND로 가지 않는다 */
    CHECK(o.state == F1_ALERT);
}

static void test_health(void) {
    f1_health_t h;
    f1_health_ev_t ev;
    f1h_init(&h, 0);
    uint64_t t = 0;
    int us_on = 0, usu_on = 0, tof_on = 0, all_on = 0;
    /* 걷는 중 아래 초음파 무에코가 FLT.US_NOECHO_INVALID 넘게, 위 초음파는 무응답, ToF는 프레임 없음 */
    for (int k = 0; k < 400; k++, t += 20 * MS) {
        if (k % 5 == 0) {
            f1h_judged(&h, F1_US, t);
            f1h_judged(&h, F1_USU, t);
            f1h_us_ping(&h, t, 1, 0.0f, 1, 1.0f);
            f1h_usu_ping(&h, t, 1, 1, 0.0f, 1.0f);
        }
        f1h_tick(&h, t, &ev);
        us_on += ev.us_on;
        usu_on += ev.usu_on;
        tof_on += ev.tof_on;
        all_on += ev.all_on;
        if (ev.all_on) CHECK(t >= (uint64_t)P_FLT_US_NOECHO_INVALID_US + (uint64_t)P_F1_BOTH_INVALID_T_US - 100 * MS);
    }
    CHECK(us_on == 1 && usu_on == 1 && tof_on == 1 && all_on == 1);
    /* 한 채널이라도 돌아오면 해제 */
    f1h_tof_frame(&h, t, 10);
    f1h_judged(&h, F1_TOF, t);
    f1h_tick(&h, t, &ev);
    CHECK(ev.tof_off && ev.all_off);
    /* 위 초음파 무에코는 고장이 아니다 */
    f1h_init(&h, t);
    for (int k = 0; k < 50; k++, t += 95 * MS) f1h_usu_ping(&h, t, 0, 1, 0.0f, 1.0f);
    f1h_tick(&h, t, &ev);
    CHECK(!h.usu_invalid);
    /* 고착: 돌고 있는데 같은 거리가 FLT.US_STUCK.hold 동안 */
    f1h_init(&h, t);
    for (int k = 0; k < 80; k++, t += 95 * MS) f1h_us_ping(&h, t, 0, 1.000f + (k % 2) * 0.002f, 1, 1.0f);
    CHECK(h.us_invalid);
    f1h_us_ping(&h, t, 0, 1.5f, 1, 1.0f);
    CHECK(!h.us_invalid);
    /* 돌지 않을 때는 같은 거리가 정상이다 */
    f1h_init(&h, t);
    for (int k = 0; k < 80; k++, t += 95 * MS) f1h_us_ping(&h, t, 0, 1.0f, 0, 0.0f);
    CHECK(!h.us_invalid);
}

int main(void) {
    test_positive();
    test_hold();
    test_state_machine();
    test_remind();
    test_health();
    printf("%s\n", fails ? "실패" : "통과");
    return fails ? 1 : 0;
}

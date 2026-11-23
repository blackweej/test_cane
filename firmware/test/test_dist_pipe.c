/* 거리 사건 처리(algo/dist_pipe.c)·진행 방위(algo/theta_ctr.c)·핑 없음(f1_alarm.c FLT.DIST_EVENT_T) 시험.
 * 경계: 방위 359° ↔ 1°, u16 epoch 차이, IDLE 동안 판정 멈춤. 반례: 오래된 epoch 표본은 추정기를 되돌리지 않고 자세를 올린다.
 * 전체 흐름(합성 보행, 재생 비트 일치)은 host/replay/test_replay.c. */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "dist_pipe.h"
#include "mathx.h"
#include "mode_rules.h"
#include "params.h"
#include "theta_ctr.h"

static int fails;
#define CHECK(c)                                                         \
    do {                                                                 \
        if (!(c)) {                                                      \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c);          \
            fails++;                                                     \
        }                                                                \
    } while (0)

#define S 1000000ull
#define MS 1000ull
#define DEG (3.14159265358979f / 180.0f)

static float ang_diff(float a, float b) { return fabsf(mx_wrap_pi(a - b)); }

static void test_theta(void) {
    thc_t h;
    thc_init(&h);
    thc_update(&h, 1 * S, 30.0f * DEG, 1, 0);
    CHECK(h.have && ang_diff(h.theta, 30.0f * DEG) < 1e-5f);   /* 첫 관측 = 그 값 */
    /* WALK, 반환점 둘(359°, 1°) → 원형 평균 0° (산술 평균 180°가 아님) */
    thc_turn(&h, 2 * S, 359.0f * DEG);
    thc_turn(&h, 2 * S + 600 * MS, 1.0f * DEG);
    thc_update(&h, 2 * S + 700 * MS, 90.0f * DEG, 1, 0);
    CHECK(ang_diff(h.theta, 0.0f) < 1e-4f);
    CHECK(h.theta >= 0.0f && h.theta < 2.0f * 3.14159275f);
    /* IDLE: 마지막 값 유지 */
    float keep = h.theta;
    thc_update(&h, 3 * S, 90.0f * DEG, 0, 1);
    CHECK(h.theta == keep);
    /* 반환점이 F3.NO_TP_T보다 오래되면 저역통과(walk_no_tp)로: ψ = 90°를 오래 주면 90°로 */
    uint64_t t = 2 * S + 600 * MS + (uint64_t)P_F3_NO_TP_T_US + 10 * MS;
    for (int i = 0; i < 200; i++, t += 67 * MS) thc_update(&h, t, 90.0f * DEG, 1, 0);
    CHECK(ang_diff(h.theta, 90.0f * DEG) < 1e-3f);
    /* STOP의 저역통과도 같은 값으로 모인다. 반환점 초기화 뒤에는 원형 평균을 쓰지 않는다 */
    thc_turn(&h, t, 200.0f * DEG);
    thc_turn(&h, t + 600 * MS, 220.0f * DEG);
    thc_reset_tp(&h);
    thc_update(&h, t + 700 * MS, 90.0f * DEG, 1, 0);
    CHECK(ang_diff(h.theta, 90.0f * DEG) < 1e-3f);
    for (int i = 0; i < 200; i++, t += 67 * MS) thc_update(&h, t + S, 180.0f * DEG, 0, 0);
    CHECK(ang_diff(h.theta, 180.0f * DEG) < 1e-3f);
}

static void test_stall(void) {
    f1_health_t h;
    f1_health_ev_t ev;
    f1h_init(&h, 0);
    f1h_tick(&h, 500 * MS, &ev);
    CHECK(!ev.us_on && !ev.usu_on);
    f1h_tick(&h, (uint64_t)P_FLT_DIST_EVENT_T_US + 20 * MS, &ev);   /* 핑이 아예 없다(I6) → 두 초음파 무효 */
    CHECK(ev.us_on && ev.usu_on);
    f1h_judged(&h, F1_US, (uint64_t)P_FLT_DIST_EVENT_T_US + 30 * MS);
    f1h_us_ping(&h, (uint64_t)P_FLT_DIST_EVENT_T_US + 30 * MS, 0, 1.2f, 1, 0.0f);
    f1h_tick(&h, (uint64_t)P_FLT_DIST_EVENT_T_US + 40 * MS, &ev);
    CHECK(ev.us_off && !ev.usu_off);   /* 아래만 돌아왔다 */
    /* IDLE(suspend를 틱마다): 핑이 없어도 무효가 아니다 */
    f1h_init(&h, 0);
    for (uint64_t t = 20 * MS; t < 3 * S; t += 20 * MS) {
        f1h_suspend(&h, t);
        f1h_tick(&h, t, &ev);
        CHECK(!ev.us_on && !ev.usu_on && !ev.tof_on);
    }
}

static dp_t s_p;   /* 큰 구조체(작업 공간 포함): 스택에 두지 않는다 */

static dp_us_in_t us_in(uint64_t t, uint16_t epoch, float r) {
    dp_us_in_t in;
    memset(&in, 0, sizeof in);
    in.t_s = t;
    in.have_pose = 1;
    in.pose.q = QUATF_IDENTITY;
    in.pose.epoch = epoch;
    in.r = r;
    return in;
}

/* 핑은 오는데 자세를 못 얻어 모두 버린다(2026-11-23 실측): FLT.DIST_EVENT_T 뒤 세 채널 무효, 모두 무효까지. 자세가 돌아오면 해제 */
static void test_all_dropped(void) {
    dp_t *p = &s_p;
    dp_out_t o;
    f1_health_ev_t ev;
    static dp_tof_in_t tf;
    for (int fail = 0; fail <= 1; fail++) {
        dp_init(p, 0);
        dp_imu_fault(p, fail);   /* 1이면 비상 경로가 판정한다: 채널 무효로 보지 않는다 */
        int on[4] = {0, 0, 0, 0};
        uint64_t t = 0;
        for (int k = 0; k < 400; k++, t += 20 * MS) {
            if (k % 5 == 0) {
                dp_us_in_t in = us_in(t, 0, 1.0f);
                in.have_pose = 0;
                dp_us_down(p, &in, MD_STOP, &o);
                dp_us_up(p, &in, MD_STOP, &o);
                CHECK(o.pos[0] == (fail ? 1 : 0));
            }
            if (k % 3 == 0) {
                memset(&tf, 0, sizeof tf);
                tf.t_s = t;
                for (int z = 0; z < TC_ZONES; z++) {
                    static const uint8_t ok[P_TOF_VALID_STATUS_LEN] = P_TOF_VALID_STATUS;
                    tf.dist_mm[z] = 1000;
                    tf.status[z] = ok[0];
                }
                dp_tof(p, &tf, MD_STOP, &o);
            }
            dp_health_tick(p, t, MD_STOP, &ev);
            on[0] += ev.us_on;
            on[1] += ev.usu_on;
            on[2] += ev.tof_on;
            on[3] += ev.all_on;
            if (ev.us_on) CHECK(t > (uint64_t)P_FLT_DIST_EVENT_T_US && t <= (uint64_t)P_FLT_DIST_EVENT_T_US + 40 * MS);
        }
        for (int i = 0; i < 4; i++) CHECK(on[i] == (fail ? 0 : 1));
        if (!fail) {
            dp_us_in_t in = us_in(t, 0, 1.0f);
            dp_us_down(p, &in, MD_STOP, &o);
            dp_health_tick(p, t, MD_STOP, &ev);
            CHECK(ev.us_off && ev.all_off && !ev.usu_off);
        }
    }
}

static void test_epoch(void) {
    dp_t *p = &s_p;
    dp_init(p, 0);
    dp_out_t o;
    float qc[4] = {mx_cosf(5.0f * DEG), mx_sinf(5.0f * DEG), 0.0f, 0.0f};   /* x축 10° */
    dp_epoch(p, 1, qc);
    double m0 = p->us.est.m[2];
    dp_us_in_t in = us_in(1 * S, 1, 1.3f);
    dp_us_down(p, &in, MD_WALK, &o);
    CHECK(p->ep_us == 1 && o.epoch_gap == 0);
    CHECK(fabs(p->us.est.m[1]) > 1e-3 * fabs(m0));   /* 돌았다: m이 y 성분을 얻는다(아래 m = −e_z/h를 x축으로 돌림) */
    /* 오래된 epoch 표본: 추정기는 그대로 1, 표본 자세를 올린다(간격 0) */
    in = us_in(1 * S + 100 * MS, 0, 1.3f);
    dp_us_down(p, &in, MD_WALK, &o);
    CHECK(p->ep_us == 1 && o.epoch_gap == 0);
    /* q_C가 없는 epoch(2, 3)는 돌리지 못하고 센다 */
    in = us_in(2 * S, 3, 1.3f);
    dp_us_down(p, &in, MD_WALK, &o);
    CHECK(p->ep_us == 3 && o.epoch_gap == 2);
    /* 위 초음파는 ToF 추정기를 빌리므로 ToF 쪽 epoch를 맞춘다(1은 있음, 2·3은 없음) */
    in = us_in(2 * S + 50 * MS, 3, 1.0f);
    dp_us_up(p, &in, MD_WALK, &o);
    CHECK(p->ep_tof == 3 && o.epoch_gap == 2);
    /* u16 돌아감: 65535 → 0은 한 칸 앞 */
    dp_init(p, 0);
    p->ep_us = 65535;
    in = us_in(3 * S, 0, 1.3f);
    dp_us_down(p, &in, MD_WALK, &o);
    CHECK(p->ep_us == 0 && o.epoch_gap == 1);
}

static void test_imu_fail(void) {
    dp_t *p = &s_p;
    dp_init(p, 0);
    dp_still(p);
    dp_imu_fault(p, 1);
    CHECK(p->imu_fail && p->us.warm == 0 && p->tof.warm == 0);   /* 지면 모델을 버림(다음 STILL까지 COLD) */
    dp_out_t o;
    dp_us_in_t in = us_in(1 * S, 0, P_USU_IMU_FAIL_R_SI * 0.5f);
    in.have_pose = 0;
    dp_us_up(p, &in, MD_WALK, &o);
    CHECK(o.pos[0] == 1);   /* 위 초음파 r < USU.IMU_FAIL_R → 양성(§6.1) */
    in.r = P_USU_IMU_FAIL_R_SI * 1.5f;
    dp_us_up(p, &in, MD_WALK, &o);
    CHECK(o.pos[0] == 0);
    in.r = 0.3f;
    dp_us_down(p, &in, MD_WALK, &o);
    CHECK(o.pos[0] == P_F1_IMU_FAIL_R_ENABLED);   /* 아래 고정 문턱은 enabled false(M10 전) */
    dp_imu_fault(p, 0);
    CHECK(!p->imu_fail && p->us.warm == 0);       /* 복귀해도 STILL 전에는 COLD */
    dp_still(p);
    CHECK(p->us.warm == 1 && p->tof.warm == 1);
}

static void test_health_idle(void) {
    dp_t *p = &s_p;
    dp_init(p, 0);
    f1_health_ev_t ev;
    int any = 0;
    for (uint64_t t = 20 * MS; t < 5 * S; t += 20 * MS) {
        dp_health_tick(p, t, MD_IDLE, &ev);
        any |= ev.us_on | ev.usu_on | ev.tof_on | ev.all_on;
    }
    CHECK(!any);   /* IDLE: 센서를 끄므로 핑·프레임 없음이 고장이 아니다 */
    dp_health_tick(p, 5 * S + (uint64_t)P_FLT_DIST_EVENT_T_US + 20 * MS, MD_WALK, &ev);
    CHECK(ev.us_on && ev.usu_on);   /* 나오면 다시 본다 */
}

int main(void) {
    test_theta();
    test_stall();
    test_all_dropped();
    test_epoch();
    test_imu_fail();
    test_health_idle();
    printf("%s\n", fails ? "실패" : "통과");
    return fails ? 1 : 0;
}

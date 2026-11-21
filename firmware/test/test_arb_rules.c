/* 촉각 중재 규칙 시험 (명세 §6.7). 우선·선점·1회 재표시(유효성 재확인)·간격·F1 리듬·REMIND·I17 포인터 보류. */
#include <stdio.h>

#include "arb_rules.h"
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

static int g_valid = 1;
static int valid_cb(int id, int32_t param, void *ctx) {
    (void)id;
    (void)param;
    (void)ctx;
    return g_valid;
}

/* step을 돌리고 play면 길이 len으로 시작했다고 알린다 */
static arb_cmd_t step(arb_t *a, uint64_t now, uint32_t len) {
    arb_cmd_t c;
    arb_step(a, now, valid_cb, 0, &c);
    if (c.play) arb_started(a, now, c.id == HP_F1_ALERT ? 0u : len);
    return c;
}

static void test_rhythm(void) {
    uint32_t on, off_near, off_mid, off_far, off_close;
    arb_f1_rhythm(P_VIB_F1_RHYTHM_X_NEAR_SI, &on, &off_near);
    arb_f1_rhythm(P_VIB_F1_RHYTHM_X_FAR_SI, &on, &off_far);
    arb_f1_rhythm((P_VIB_F1_RHYTHM_X_NEAR_SI + P_VIB_F1_RHYTHM_X_FAR_SI) / 2.0f, &on, &off_mid);
    arb_f1_rhythm(0.1f, &on, &off_close);
    CHECK(on == P_VIB_F1_RHYTHM_ON_US && off_near == P_VIB_F1_RHYTHM_OFF_NEAR_US && off_far == P_VIB_F1_RHYTHM_OFF_FAR_US);
    CHECK(off_close == off_near);                                     /* x_near 안은 가장 빠름 */
    CHECK(off_mid > off_near && off_mid < off_far);                   /* 가까울수록 빨라짐 */
}

static void test_priority_and_preempt(void) {
    arb_t a;
    arb_init(&a);
    uint64_t t = 1000 * MS;
    arb_post_ev(&a, HP_F2_UNAVAIL_ON, 0);
    arb_post_ev(&a, HP_F2_DOWN, 1500);
    arb_cmd_t c = step(&a, t, 1500 * MS);
    CHECK(c.play && c.id == HP_F2_DOWN);                              /* 우선이 높은 것부터 */
    arb_post_ev(&a, HP_FAULT, 0x02);
    c = step(&a, t += 100 * MS, 1500 * MS);
    CHECK(c.stop && c.cut_id == HP_F2_DOWN && !c.play);               /* FAULT가 하강 예고를 끊는다 */
    c = step(&a, t += 100 * MS, 1000 * MS);
    CHECK(!c.play);                                                   /* F4.GAP 전 */
    c = step(&a, t += P_F4_GAP_US, 1000 * MS);
    CHECK(c.play && c.id == HP_FAULT);
    c = step(&a, t += 1000 * MS + P_F4_GAP_US, 1500 * MS);
    CHECK(c.play && c.id == HP_F2_DOWN && c.replay);                  /* 끊긴 사건을 한 번 다시 */
    c = step(&a, t += 1500 * MS + P_F4_GAP_US, 800 * MS);
    CHECK(c.play && c.id == HP_F2_UNAVAIL_ON);
    /* 재표시 직전 유효성: 더는 유효하지 않으면 버린다 */
    arb_init(&a);
    t = 1000 * MS;
    arb_post_ev(&a, HP_F2_UP, 1200);
    c = step(&a, t, 1500 * MS);
    arb_post_ev(&a, HP_F2_DOWN, 1300);
    c = step(&a, t += 10 * MS, 1500 * MS);
    CHECK(c.stop && c.cut_id == HP_F2_UP);
    g_valid = 0;
    c = step(&a, t += P_F4_GAP_US, 1500 * MS);
    CHECK(c.play && c.id == HP_F2_DOWN);
    c = step(&a, t += 1500 * MS + P_F4_GAP_US, 1500 * MS);
    CHECK(!c.play && a.nq == 0);                                      /* 끊긴 상승 예고는 유효성 실패로 버림 */
    g_valid = 1;
    /* 측정 결과 → 기준 단계 사이는 F4.F2_RESULT_GAP */
    arb_init(&a);
    t = 1000 * MS;
    arb_post_ev(&a, HP_F2_RESULT, 3);
    arb_post_ev(&a, HP_F2_LEVEL, -1);
    c = step(&a, t, 1000 * MS);
    CHECK(c.play && c.id == HP_F2_RESULT);
    c = step(&a, t += 1000 * MS + P_F4_GAP_US, 1000 * MS);
    CHECK(P_F4_F2_RESULT_GAP_US > P_F4_GAP_US ? !c.play : 1);
    c = step(&a, t += P_F4_F2_RESULT_GAP_US, 1000 * MS);
    CHECK(c.play && c.id == HP_F2_LEVEL);
}

static void test_f1(void) {
    arb_t a;
    arb_init(&a);
    uint64_t t = 1000 * MS;
    arb_post_ev(&a, HP_F2_UNAVAIL_ON, 0);
    arb_cmd_t c = step(&a, t, 2000 * MS);
    CHECK(c.play && c.id == HP_F2_UNAVAIL_ON);
    arb_set_f1(&a, 1, 1.2f, 0, 0);                                    /* F1 시작: 간격 없이 끊고 바로 */
    arb_step(&a, t += 20 * MS, valid_cb, 0, &c);
    CHECK(c.stop && c.cut_id == HP_F2_UNAVAIL_ON && c.play && c.id == HP_F1_ALERT && c.param == 1200);
    uint32_t on, off;
    arb_f1_rhythm(1.2f, &on, &off);
    arb_started(&a, t, on + off);
    arb_post_ev(&a, HP_FAULT, 0x0C);                                  /* 연속 경보 중 사건은 기다린다 */
    arb_step(&a, t += 50 * MS, valid_cb, 0, &c);
    CHECK(!c.play && !c.stop);
    arb_set_f1(&a, 1, 0.8f, 0, 0);                                    /* 리듬 한 번이 끝나면 최신 x로 다시 */
    arb_step(&a, t += on + off, valid_cb, 0, &c);
    CHECK(c.play && c.id == HP_F1_ALERT && c.param == 800);
    arb_started(&a, t, on + off);
    arb_set_f1(&a, 0, 0.0f, 0, 0);                                    /* 해제: 즉시 끊는다 */
    arb_step(&a, t += 30 * MS, valid_cb, 0, &c);
    CHECK(c.stop && c.cut_id == HP_F1_ALERT);
    arb_step(&a, t += P_F4_GAP_US, valid_cb, 0, &c);
    CHECK(c.play && c.id == HP_FAULT && !c.replay);                   /* 기다리던 사건은 그다음 */
    arb_started(&a, t, 500 * MS);
    /* REMIND: 펄스 사이에는 사건이 나가고, 펄스가 오면 사건을 끊는다 */
    arb_set_f1(&a, 1, 1.0f, 1, 1);
    arb_step(&a, t += 10 * MS, valid_cb, 0, &c);
    CHECK(c.stop && c.cut_id == HP_FAULT && c.play && c.id == HP_F1_REMIND);
    arb_started(&a, t, (uint32_t)P_VIB_F1_RHYTHM_ON_US);
    arb_set_f1(&a, 1, 1.0f, 1, 0);
    arb_step(&a, t += P_VIB_F1_RHYTHM_ON_US + P_F4_GAP_US, valid_cb, 0, &c);
    CHECK(c.play && c.id == HP_FAULT && c.replay);
}

/* I17: MEAS 중 포인터 요청 → 서보 전원 꺼진 채 보류, 끝나면 마지막 명령 1회 */
static void test_ptr_defer(void) {
    arb_ptr_t p;
    arb_ptr_init(&p);
    CHECK(arb_ptr_request(&p, 10.0f, 0, 0) == 1);
    CHECK(arb_ptr_request(&p, 20.0f, 0, 1) == 0 && p.deferred);
    CHECK(arb_ptr_request(&p, 30.0f, 0, 1) == 0 && p.n_deferred == 2);
    float th;
    uint8_t ne;
    CHECK(arb_ptr_poll(&p, 1, &th, &ne) == 0 && p.deferred);
    CHECK(arb_ptr_poll(&p, 0, &th, &ne) == 1 && th == 30.0f && !p.deferred);   /* 마지막 명령 한 번 */
    CHECK(arb_ptr_poll(&p, 0, &th, &ne) == 0);
}

int main(void) {
    test_rhythm();
    test_priority_and_preempt();
    test_f1();
    test_ptr_defer();
    printf("%s\n", fails ? "실패" : "통과");
    return fails ? 1 : 0;
}

/* 시스템 모드 전이 시험 (명세 §5.2 표의 모든 행) */
#include <stdio.h>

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

#define S 1000000ull

static md_out_t ev(md_state_t *s, int e, uint64_t now, int bat, int acc) {
    md_out_t o;
    md_event(s, e, now, bat, acc, &o);
    md_apply(s, &o, now);
    return o;
}

static md_out_t tick(md_state_t *s, uint64_t now) {
    md_out_t o;
    md_tick(s, now, 1, &o);
    md_apply(s, &o, now);
    return o;
}

int main(void) {
    md_state_t s = {MD_BOOT, 0, 0};
    md_out_t o = ev(&s, MDE_MOVING, 1 * S, 1, 0);
    CHECK(!o.changed && s.mode == MD_BOOT);                           /* BOOT은 초기화 끝만 기다린다 */
    o = ev(&s, MDE_INIT_DONE, 1 * S, 1, 0);
    CHECK(s.mode == MD_STOP && (o.actions & MDA_HINT_STILL));
    o = ev(&s, MDE_MOVING, 2 * S, 1, 0);
    CHECK(s.mode == MD_WALK && (o.actions & MDA_TP_RESET));
    o = ev(&s, MDE_STILL, 3 * S, 1, 0);
    CHECK(s.mode == MD_STOP);
    o = tick(&s, 3 * S + P_SYS_STOP_TO_IDLE_US - 1);
    CHECK(s.mode == MD_STOP);
    o = tick(&s, 3 * S + P_SYS_STOP_TO_IDLE_US);
    CHECK(s.mode == MD_IDLE && (o.actions & MDA_ENTER_IDLE));
    o = ev(&s, MDE_IDLE_WAKE, 20 * S, 1, 0);
    CHECK(s.mode == MD_STOP && (o.actions & MDA_LEAVE_IDLE));
    o = tick(&s, 20 * S + P_SYS_STOP_TO_IDLE_US);
    o = ev(&s, MDE_MOVING, 40 * S, 1, 0);                             /* IDLE + MOVING → WALK */
    CHECK(s.mode == MD_WALK && (o.actions & MDA_LEAVE_IDLE));
    /* WALK + 버튼 → ARM → 마감 안 STILL → MEAS */
    o = ev(&s, MDE_BTN_SHORT, 41 * S, 1, 0);
    CHECK(s.mode == MD_ARM && (o.actions & MDA_ARM_STATUS));
    o = ev(&s, MDE_STILL, 42 * S, 1, 0);
    CHECK(s.mode == MD_MEAS && (o.actions & MDA_MEAS_START));
    o = ev(&s, MDE_MOVING, 43 * S, 1, 1);                             /* 촬영 수용 뒤 움직임: 그대로 */
    CHECK(s.mode == MD_MEAS && !o.changed);
    o = ev(&s, MDE_MEAS_DONE, 44 * S, 1, 0);
    CHECK(s.mode == MD_STOP && (o.actions & MDA_PI_TLAST));
    /* STOP + 버튼 → MEAS, 촬영 수용 전 움직임 → WALK(실패 0x81, f3_coord 중단) */
    o = ev(&s, MDE_BTN_SHORT, 45 * S, 1, 0);
    CHECK(s.mode == MD_MEAS);
    o = ev(&s, MDE_MOVING, 46 * S, 1, 0);
    CHECK(s.mode == MD_WALK && (o.actions & MDA_MEAS_ABORT) && (o.actions & MDA_FAIL_MOVED));
    /* ARM 마감 초과 → WALK(0x85) */
    o = ev(&s, MDE_BTN_SHORT, 50 * S, 1, 0);
    o = tick(&s, 50 * S + P_F2_MEAS_ARM_T_US - 1);
    CHECK(s.mode == MD_ARM);
    o = tick(&s, 50 * S + P_F2_MEAS_ARM_T_US);
    CHECK(s.mode == MD_WALK && (o.actions & MDA_FAIL_ARM_TIMEOUT));
    /* 배터리가 meas_off 이하: 측정으로 가지 않고 실패 0x84 */
    o = ev(&s, MDE_BTN_SHORT, 60 * S, 0, 0);
    CHECK(s.mode == MD_WALK && (o.actions & MDA_FAIL_BATTERY));
    /* IDLE + 버튼 → MEAS(센서 재개) */
    md_state_t t = {MD_IDLE, 0, 0};
    o = ev(&t, MDE_BTN_SHORT, 70 * S, 1, 0);
    CHECK(t.mode == MD_MEAS && (o.actions & MDA_LEAVE_IDLE) && (o.actions & MDA_MEAS_START));
    /* IDLE이 꺼져 있으면(idle_mon 전) STOP에 머문다 */
    md_state_t u = {MD_STOP, 0, 0};
    md_out_t q;
    md_tick(&u, 100 * S, 0, &q);
    CHECK(!q.changed);
    /* 배터리 shutdown은 모든 모드에서 종료 절차 */
    o = ev(&t, MDE_BAT_SHUTDOWN, 71 * S, 1, 0);
    CHECK(o.actions == MDA_SHUTDOWN && t.mode == MD_MEAS);
    printf("%s\n", fails ? "실패" : "통과");
    return fails ? 1 : 0;
}

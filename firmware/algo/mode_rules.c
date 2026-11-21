#include "mode_rules.h"

#include <string.h>

#include "params.h"

static void go(md_out_t *o, int next, uint32_t act) {
    o->next = (uint8_t)next;
    o->changed = 1;
    o->actions |= act;
}

void md_event(const md_state_t *s, int ev, uint64_t now, int meas_ok_battery, int capture_accepted, md_out_t *o) {
    (void)now;
    memset(o, 0, sizeof *o);
    o->next = s->mode;
    if (ev == MDE_BAT_SHUTDOWN) {   /* 모든 모드: 종료 절차. 모드는 그대로 두고 동작만 낸다 */
        o->actions = MDA_SHUTDOWN;
        return;
    }
    switch (s->mode) {
        case MD_BOOT:
            if (ev == MDE_INIT_DONE) go(o, MD_STOP, MDA_HINT_STILL);
            break;
        case MD_STOP:
            if (ev == MDE_MOVING) go(o, MD_WALK, MDA_TP_RESET);
            else if (ev == MDE_BTN_SHORT) {
                if (meas_ok_battery) go(o, MD_MEAS, MDA_MEAS_START);
                else o->actions = MDA_FAIL_BATTERY;
            }
            break;
        case MD_WALK:
            if (ev == MDE_STILL) go(o, MD_STOP, 0);
            else if (ev == MDE_BTN_SHORT) {
                if (meas_ok_battery) go(o, MD_ARM, MDA_ARM_STATUS);
                else o->actions = MDA_FAIL_BATTERY;
            }
            break;
        case MD_IDLE:
            if (ev == MDE_MOVING) go(o, MD_WALK, MDA_LEAVE_IDLE | MDA_TP_RESET);
            else if (ev == MDE_IDLE_WAKE) go(o, MD_STOP, MDA_LEAVE_IDLE);
            else if (ev == MDE_BTN_SHORT) {
                if (meas_ok_battery) go(o, MD_MEAS, MDA_LEAVE_IDLE | MDA_MEAS_START);
                else o->actions = MDA_FAIL_BATTERY;
            }
            break;
        case MD_ARM:
            if (ev == MDE_STILL) go(o, MD_MEAS, MDA_MEAS_START);
            break;
        case MD_MEAS:
            if (ev == MDE_MEAS_DONE) go(o, MD_STOP, MDA_PI_TLAST);
            else if (ev == MDE_MOVING && !capture_accepted) go(o, MD_WALK, MDA_MEAS_ABORT | MDA_FAIL_MOVED | MDA_TP_RESET);
            break;
        default:
            break;
    }
}

void md_tick(const md_state_t *s, uint64_t now, int idle_enabled, md_out_t *o) {
    memset(o, 0, sizeof *o);
    o->next = s->mode;
    if (s->mode == MD_STOP && idle_enabled && now - s->t_entered >= (uint64_t)P_SYS_STOP_TO_IDLE_US)
        go(o, MD_IDLE, MDA_ENTER_IDLE);
    else if (s->mode == MD_ARM && now >= s->arm_until) go(o, MD_WALK, MDA_FAIL_ARM_TIMEOUT);
}

void md_apply(md_state_t *s, const md_out_t *o, uint64_t now) {
    if (!o->changed) return;
    s->mode = o->next;
    s->t_entered = now;
    if (o->next == MD_ARM) s->arm_until = now + (uint64_t)P_F2_MEAS_ARM_T_US;
}

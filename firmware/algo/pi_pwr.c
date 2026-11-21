#include "pi_pwr.h"

#include <string.h>

#include "mode_rules.h"
#include "params.h"

#define FAIL_LOCK 2u   /* 두 번째 실패에서 세션 고정(명세 §6.5 표 "두 번째 실패") */

static uint64_t boot_limit_us(void) {
    return (uint64_t)((float)P_PI_T_BOOT_US * P_F2_MEAS_TIMEOUT_READY_FACTOR);
}

static void clear(pp_out_t *o) { memset(o, 0, sizeof *o); }

static void go(pp_t *p, uint8_t next, uint64_t now, pp_out_t *o) {
    if (p->state == next) return;
    o->changed = 1;
    o->prev = p->state;
    o->next = next;
    p->state = next;
    p->t_state = now;
}

static void fin(const pp_t *p, pp_out_t *o) { o->en = (uint8_t)pp_en(p); }

static void boot(pp_t *p, uint64_t now, pp_out_t *o) {
    p->ready_seen = 0;
    p->want = 0;
    p->boots++;
    go(p, PP_BOOT, now, o);
}

static void fail(pp_t *p, uint64_t now, pp_out_t *o) {
    p->fails++;
    p->faults++;
    go(p, PP_FAULT, now, o);
    if (p->fails >= FAIL_LOCK && !p->locked) {
        p->locked = 1;
        o->raise_fault = 1;
    }
}

void pp_init(pp_t *p, uint64_t now) {
    memset(p, 0, sizeof *p);
    p->state = PP_OFF;
    p->t_state = now;
}

int pp_en(const pp_t *p) { return p->state == PP_BOOT || p->state == PP_READY || p->state == PP_BUSY || p->state == PP_HALT; }

int pp_defer(const pp_t *p) { return p->state == PP_BOOT || p->state == PP_BUSY; }

int pp_request(pp_t *p, uint64_t now, pp_out_t *o) {
    clear(o);
    int r = 0;
    if (p->locked) {
        r = -1;
    } else if (p->state == PP_READY || p->state == PP_BUSY) {
        r = 1;
    } else if (p->state == PP_OFF) {
        boot(p, now, o);
    } else if (p->state == PP_HALT) {
        p->want = 1;   /* 꺼진 뒤 다시 켠다 */
    }
    /* BOOT: 이미 켜는 중, FAULT(재시도 대기): 재시도가 켠다 */
    fin(p, o);
    return r;
}

static void to_ready(pp_t *p, uint64_t now, pp_out_t *o) {
    p->ready_n++;
    p->fails = 0;   /* [해석] 기동에 성공하면 실패 수를 다시 센다 */
    p->t_last = now;
    go(p, PP_READY, now, o);
}

void pp_alive(pp_t *p, int level, uint64_t now, pp_out_t *o) {
    clear(o);
    p->alive = (uint8_t)(level != 0);
    if (p->state == PP_BOOT && p->alive && p->ready_seen) {
        to_ready(p, now, o);
    } else if (p->state == PP_HALT && !p->alive) {
        p->halts++;
        go(p, PP_OFF, now, o);   /* 보관한 요청은 다음 틱이 BOOT로(전이마다 EVT 하나) */
    } else if ((p->state == PP_READY || p->state == PP_BUSY) && !p->alive) {
        fail(p, now, o);   /* [해석] Pi가 스스로 꺼짐·멈춤 */
    }
    fin(p, o);
}

void pp_ready(pp_t *p, uint16_t sw, uint32_t calib_id, uint16_t params_version, uint64_t now, pp_out_t *o) {
    clear(o);
    p->sw_version = sw;
    p->calib_id = calib_id;
    p->params_version = params_version;
    if (p->state == PP_BOOT) {
        p->ready_seen = 1;
        if (p->alive) to_ready(p, now, o);
    }
    fin(p, o);
}

int pp_busy(pp_t *p, uint64_t now, pp_out_t *o) {
    clear(o);
    int ok = p->state == PP_READY;
    if (ok) go(p, PP_BUSY, now, o);
    fin(p, o);
    return ok;
}

void pp_idle(pp_t *p, uint64_t now, pp_out_t *o) {
    clear(o);
    if (p->state == PP_BUSY) go(p, PP_READY, now, o);
    if (p->state == PP_READY) p->t_last = now;
    fin(p, o);
}

void pp_note(pp_t *p, uint64_t now) {
    if (now > p->t_last) p->t_last = now;
}

void pp_tick(pp_t *p, uint64_t now, int mode, pp_out_t *o) {
    clear(o);
    uint64_t in = now > p->t_state ? now - p->t_state : 0u;
    switch (p->state) {
        case PP_OFF:
            if (p->want && !p->locked) boot(p, now, o);
            break;
        case PP_BOOT:
            if (in > boot_limit_us()) fail(p, now, o);
            break;
        case PP_FAULT:
            if (!p->locked && in >= (uint64_t)P_PI_FAULT_RETRY_US) boot(p, now, o);
            break;
        case PP_READY: {
            uint64_t idle = now > p->t_last ? now - p->t_last : 0u;
            int halt = (mode == MD_WALK && idle > (uint64_t)P_PI_T_BE_US) ||
                       ((mode == MD_STOP || mode == MD_IDLE) && idle > (uint64_t)P_PI_IDLE_HALT_US);
            if (halt) {
                go(p, PP_HALT, now, o);
                o->send_halt = 1;
            }
            break;
        }
        case PP_HALT:
            if (in > (uint64_t)P_PI_HALT_TIMEOUT_US) {
                p->halts++;
                p->forced_off++;
                o->forced = 1;
                go(p, PP_OFF, now, o);
            }
            break;
        default:
            break;
    }
    fin(p, o);
}

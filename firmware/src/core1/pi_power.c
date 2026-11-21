/* pi_power (명세 §6.5). 설명은 pi_power.h. 코어1. */
#include "pi_power.h"

#include <string.h>

#include "events.h"
#include "f2_pipe.h"
#include "f3_coord.h"
#include "fault_mgr.h"
#include "log_frame.h"
#include "mode_mgr.h"
#include "params.h"
#include "pi_hw.h"
#include "pi_pwr.h"
#include "rec.h"
#include "uart_link.h"

static pp_t s_pp;
static uint8_t s_alive;
static uint32_t s_note_seq;
static uint8_t s_meas_since_boot;
static uint32_t s_false;

static void log_evt(uint64_t t, uint8_t prev, uint8_t next, int32_t arg) {
    uint8_t p[LOG_EVT_PAYLOAD_LEN];
    size_t n = log_evt_payload(p, EVT_SRC_PI_POWER, prev, next, arg);
    rec_put(t, LK_EVT, p, n);
}

static void apply(const pp_out_t *o, uint64_t now) {
    pi_hw_en(o->en);
    if (o->changed) {
        log_evt(now, o->prev, o->next, s_pp.fails);
        if (o->next == PP_BOOT) s_meas_since_boot = 0;
        if (o->next == PP_OFF || o->next == PP_FAULT) {
            if (o->next == PP_OFF && !s_meas_since_boot) s_false++;
            uart_link_reset();
            f3_coord_pi_down(now);
        }
        if (o->next == PP_READY && o->prev == PP_BOOT) f3_coord_pi_ready(now);
    }
    if (o->send_halt) {
        uart_link_send(UT_HALT, 0, 0, now);
    }
    if (o->forced) log_evt(now, PP_HALT, PP_OFF, -1);   /* 인자 −1 = HALT_TIMEOUT 강제 차단 */
    if (o->raise_fault) fault_raise(FAULT_PI, now);
}

void pi_power_init(uint64_t now) {
    pp_init(&s_pp, now);
    s_alive = (uint8_t)pi_hw_alive();
    pp_out_t o;
    pp_alive(&s_pp, s_alive, now, &o);
    apply(&o, now);
    s_note_seq = 0;
    s_meas_since_boot = 0;
    s_false = 0;
}

void pi_power_poll(uint64_t now) {
    uint8_t a = (uint8_t)pi_hw_alive();
    if (a == s_alive) return;
    s_alive = a;
    uint8_t p[LOG_GPIO_IN_PAYLOAD_LEN];
    size_t n = log_gpio_in_payload(p, (uint8_t)P_PI_PINS_ALIVE_GPIO, a);
    rec_put(now, LK_GPIO_IN, p, n);   /* 재생 입력 */
    pp_out_t o;
    pp_alive(&s_pp, a, now, &o);
    apply(&o, now);
}

void pi_power_tick(uint64_t t_tick) {
    f2_note_t nt;
    if (f2_pipe_last_note(&nt) && nt.seq != s_note_seq) {   /* halt 규칙의 t_last = max(측정, F2 예고) */
        s_note_seq = nt.seq;
        pp_note(&s_pp, t_tick);
    }
    pp_out_t o;
    pp_tick(&s_pp, t_tick, mode_mgr_mode(), &o);
    apply(&o, t_tick);
}

int pi_power_request(uint64_t now) {
    pp_out_t o;
    int r = pp_request(&s_pp, now, &o);
    apply(&o, now);
    return r;
}

void pi_power_on_ready(const ready_t *r, uint64_t now) {
    pp_out_t o;
    pp_ready(&s_pp, r->sw_version, r->calib_id, r->params_version, now, &o);
    apply(&o, now);
}

int pi_power_busy(uint64_t now) {
    pp_out_t o;
    int ok = pp_busy(&s_pp, now, &o);
    apply(&o, now);
    if (ok) s_meas_since_boot = 1;
    return ok;
}

void pi_power_idle(uint64_t now) {
    pp_out_t o;
    pp_idle(&s_pp, now, &o);
    apply(&o, now);
}

void pi_power_note(uint64_t now) { pp_note(&s_pp, now); }

int pi_power_defer(void) { return pp_defer(&s_pp); }

int pi_power_state(void) { return s_pp.state; }

uint8_t pi_power_calib_id8(void) { return (uint8_t)(s_pp.calib_id & 0xFFu); }

void pi_power_get_stats(pi_power_stats_t *out) {
    memset(out, 0, sizeof *out);
    out->state = s_pp.state;
    out->en = (uint8_t)pp_en(&s_pp);
    out->locked = s_pp.locked;
    out->boots = s_pp.boots;
    out->false_boots = s_false;
    out->ready_n = s_pp.ready_n;
    out->halts = s_pp.halts;
    out->forced_off = s_pp.forced_off;
    out->faults = s_pp.faults;
    out->sw_version = s_pp.sw_version;
    out->params_version = s_pp.params_version;
    out->calib_id = s_pp.calib_id;
}

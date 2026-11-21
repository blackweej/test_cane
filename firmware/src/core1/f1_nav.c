/* f1_nav (명세 §6.4). 설명은 f1_nav.h. 코어1. */
#include "f1_nav.h"

#include <math.h>   /* NAN(무효 방위, 매크로만) */
#include <string.h>

#include "f3_nav.h"
#include "f4_pipe.h"
#include "log_frame.h"
#include "mode_mgr.h"
#include "out_arb.h"
#include "params.h"
#include "proto_conv.h"
#include "rec.h"

#define DECIDEG_PER_DEG 10.0f   /* EVT 16 인자: 0.1° */
#define PERMILLE 1000.0f        /* EVT 16 듀티 인자: ‰ */
#define DEG_PER_RAD 57.29577951308232f   /* 180/π */
enum { PTR_EVT_REQ = 0, PTR_EVT_BACKOFF = 1 };   /* EVT 16 이전 상태 칸: 요청 / 듀티 배수 바뀜 */

static f3n_t s_f;
static uint8_t s_conn, s_ptr_cfg;
static uint8_t s_last_gate;
static uint32_t s_rx_bad;

static void log_evt(uint64_t t, uint8_t src, uint8_t prev, uint8_t next, int32_t arg) {
    uint8_t p[LOG_EVT_PAYLOAD_LEN];
    size_t n = log_evt_payload(p, src, prev, next, arg);
    rec_put(t, LK_EVT, p, n);
}

void f1_nav_init(uint64_t now) {
    (void)now;
    f3n_init(&s_f);
    s_conn = 0;
    s_ptr_cfg = 1;
    s_last_gate = 0;
    s_rx_bad = 0;
}

void f1_nav_rx(const uint8_t *data, size_t len, uint64_t now) {
    nav_input_t ni;
    if (nav_input_decode(data, len, &ni) != 0) {   /* 범위 밖은 무효, 모르는 nav_state는 0(코덱, §9.3) */
        s_rx_bad++;
        return;
    }
    /* accuracy(바이트 10)는 판정에 쓰지 않는다(§9.5, 원 바이트는 BLE_IN 레코드에) */
    f3n_input_t in = {ni.theta_target_x10, ni.theta_valid, ni.remaining_m, ni.remaining_valid, ni.nav_state,
                      ni.chi_x10,          ni.chi_valid,   ni.speed_cmps,  ni.speed_valid,     ni.sigma_chi_deg,
                      ni.sigma_valid,      ni.seq};
    f3n_rx(&s_f, now, &in);
}

void f1_nav_conn(int connected, uint64_t now) {
    (void)now;
    s_conn = (uint8_t)(connected != 0);
}

void f1_nav_config_ptr(int on) { s_ptr_cfg = (uint8_t)(on != 0); }

int f1_nav_config_ptr_get(void) { return s_ptr_cfg; }

void f1_nav_tick(uint64_t t_tick) {
    f3n_ctx_t c;
    memset(&c, 0, sizeof c);
    c.mode = mode_mgr_mode();
    c.cold = (uint8_t)f4_pipe_cold();
    float th = 0.0f;
    c.have_theta = (uint8_t)f4_pipe_theta_center(&th);
    c.theta_center = th;
    c.connected = s_conn;
    c.ptr_ok = (uint8_t)(s_ptr_cfg && out_arb_ptr_usable());
    f3n_out_t o;
    f3n_tick(&s_f, t_tick, &c, &o);
    if (o.obs) {   /* NAV 레코드: T3-2.11 오프셋 정확도(ô, √P, θ_center, z) */
        s_last_gate = o.gate;
        uint8_t p[LOG_NAV_PAYLOAD_LEN];
        size_t n = log_nav_payload(p, c.have_theta ? th * DEG_PER_RAD : NAN,
                                   c.have_theta && s_f.in.chi_valid ? o.z * DEG_PER_RAD : NAN,
                                   s_f.have_off ? s_f.off * DEG_PER_RAD : NAN, s_f.have_off ? s_f.sd * DEG_PER_RAD : NAN,
                                   s_f.in.seq, o.gate, o.obs_used, o.state);
        rec_put(t_tick, LK_NAV, p, n);
    }
    if (o.state_changed) log_evt(t_tick, EVT_SRC_F3_NAV, o.prev_state, o.state, s_last_gate);
    if (o.backoff_changed)
        log_evt(t_tick, EVT_SRC_F3_PTR, PTR_EVT_BACKOFF, s_f.backoff,
                cv_scale_round_sat(f3n_duty(&s_f), PERMILLE, 0, (int32_t)PERMILLE, 0));
    if (o.ptr_req) {
        arb_pointer(o.ptr_deg, o.ptr_neutral);
        log_evt(t_tick, EVT_SRC_F3_PTR, PTR_EVT_REQ, o.ptr_neutral,
                cv_scale_round_sat(o.ptr_deg, DECIDEG_PER_DEG, (int32_t)(P_PTR_RANGE_MIN * DECIDEG_PER_DEG),
                                   (int32_t)(P_PTR_RANGE_MAX * DECIDEG_PER_DEG), 0));
    }
}

size_t f1_nav_status(uint8_t out[NAV_STATUS_LEN]) {
    f3n_ctx_t c;
    memset(&c, 0, sizeof c);
    float th = 0.0f;
    c.have_theta = (uint8_t)f4_pipe_theta_center(&th);
    c.theta_center = th;
    float deg = 0.0f;
    float h = f3n_heading_deg(&s_f, &c, &deg) ? deg : NAN;   /* 없으면 0xFFFF(코덱) */
    return nav_status_encode(out, h, (uint8_t)f3n_offset_valid(&s_f), s_f.state, s_f.last_seq, 0);
}

void f1_nav_get_stats(f1_nav_stats_t *out) {
    memset(out, 0, sizeof *out);
    out->rx = s_f.received;
    out->rx_bad_len = s_rx_bad;
    out->missed = s_f.missed;
    out->dup = s_f.dup;
    out->obs_used = s_f.n_obs_used;
    out->obs_gated = s_f.n_obs_gated;
    out->ptr_req = s_f.n_ptr_req;
    out->state = s_f.state;
    out->duty = f3n_duty(&s_f);
}

/* f5_ref (명세 §6.6, §9.3). 설명은 f5_ref.h. 코어1. */
#include "f5_ref.h"

#include <string.h>

#include "ble_codec.h"
#include "ble_svc.h"
#include "f5_refdoc.h"
#include "log_frame.h"
#include "params.h"
#include "proto_conv.h"
#include "rec.h"

/* algo 값 = 계약 값 */
#define SAME(a, b) ((int)(a) == (int)(b))
_Static_assert(SAME(F5R_ACK_APPLIED, SYNC_ACK_APPLIED) && SAME(F5R_ACK_MISSING, SYNC_ACK_MISSING) &&
                   SAME(F5R_ACK_JSON, SYNC_ACK_JSON) && SAME(F5R_ACK_TOO_BIG, SYNC_ACK_TOO_BIG) &&
                   SAME(F5R_ACK_SAME, SYNC_ACK_SAME),
               "sync_ack 상태(§9.3)");
_Static_assert(SAME(F5_WARN_SD, REG_WARN_SD) && SAME(F5_WARN_FIRST_FROM_IMU, REG_WARN_FIRST_FROM_IMU) &&
                   SAME(F5_WARN_SEVERE, REG_WARN_SEVERE),
               "reg_candidate 경고 비트(§6.6)");
_Static_assert(SAME(F5R_ID_MAX, REF_ID_MAX), "기준 id 상한(§9.3)");
_Static_assert(SAME(REG_CAND_N_MAX, P_F2_STEPS_MAX), "reg_candidate 단 수 상한");

#define US_PER_S 1000000ull
#define M_TO_0P1MM 1e4f   /* m → 0.1 mm (reg_candidate 단위) */

static f5r_t s_r;
static uint8_t s_reg_on;
static uint64_t s_reg_until;
static uint8_t s_ack[SYNC_ACK_LEN];
static uint8_t s_have_ack;
static f5_ref_stats_t s_st;

static void log_evt(uint64_t t, uint8_t kind, uint8_t next, int32_t arg) {
    uint8_t p[LOG_EVT_PAYLOAD_LEN];
    size_t n = log_evt_payload(p, EVT_SRC_F5REF, kind, next, arg);
    rec_put(t, LK_EVT, p, n);
}

void f5_ref_init(void) {
    f5r_init(&s_r);
    s_reg_on = 0;
    s_reg_until = 0;
    s_have_ack = 0;
    memset(&s_st, 0, sizeof s_st);
    s_st.active = -1;
}

static void send_ack(uint16_t ver, uint8_t st, uint64_t now) {
    log_evt(now, F5E_SYNC, st, ver);
    if (st == SYNC_ACK_APPLIED) s_st.sync_applied++;
    else if (st == SYNC_ACK_SAME) s_st.sync_same++;
    else s_st.sync_err++;
    uint8_t b[SYNC_ACK_LEN];
    size_t n = sync_ack_encode(b, ver, st);   /* CANE_CONTRACT_SYNC_ACK_PENDING이 0이면 상태 0은 0 B */
    if (!n) return;
    memcpy(s_ack, b, n);
    s_have_ack = 1;
    ble_svc_sync_ack(b, n);
}

void f5_ref_rx(uint16_t ch, const uint8_t *d, size_t n, uint64_t now) {
    if (ble_ref_write_check(ch, d, n) != BLE_CFG_OK) return;   /* 콜백이 이미 거절했다(재생 입력을 위한 같은 검사) */
    if (ch == BLE_CH_REG_ARM) {
        uint32_t s = d[0] ? d[0] : (uint32_t)P_F2_REG_WINDOW;
        s_reg_on = 1;
        s_reg_until = now + (uint64_t)s * US_PER_S;
        s_st.reg_arms++;
        log_evt(now, F5E_REG_ARM, 1, (int32_t)s);
    } else if (ch == BLE_CH_REF_SYNC) {
        ref_sync_chunk_t c;
        if (ref_sync_decode(d, n, &c)) return;
        uint16_t av;
        uint8_t as;
        if (f5r_chunk(&s_r, c.version, c.offset, c.total, c.data, c.len, &av, &as)) send_ack(av, as, now);
    } else if (ch == BLE_CH_REF_SELECT) {
        f5r_select(&s_r, d, n);
        int a = f5r_active(&s_r);
        s_st.selects++;
        log_evt(now, F5E_SELECT, a >= 0, a);
    }
}

void f5_ref_conn(uint8_t on, uint64_t now) {
    (void)now;
    if (!on) f5r_drop_assembly(&s_r);
}

int f5_ref_reg_armed(uint64_t now) {
    if (s_reg_on && now >= s_reg_until) {
        s_reg_on = 0;
        s_st.reg_expired++;
        log_evt(now, F5E_REG_OFF, F5E_OFF_EXPIRED, 0);
    }
    return s_reg_on;
}

static uint16_t to_0p1mm(float m) { return (uint16_t)cv_scale_round_sat(m, M_TO_0P1MM, 0, UINT16_MAX, 0); }

int f5_ref_register(const f5_step_t *steps, int n_steps, const f5_unif_t *u, uint64_t now) {
    f5_cand_t c;
    if (!f5_reg_candidate(steps, n_steps, u, &c)) {   /* 단 수 부족: 후보를 보내지 않고 플래그 유지(§6.6 [제안]) */
        s_st.reg_few++;
        log_evt(now, F5E_REG_FEW, 0, c.n);
        return 0;
    }
    reg_candidate_t r;
    memset(&r, 0, sizeof r);
    r.median_0p1mm = to_0p1mm(c.med);
    r.sd_0p1mm = to_0p1mm(c.sd);
    r.n = c.n;
    for (uint8_t i = 0; i < c.n; i++) r.risers_0p1mm[i] = to_0p1mm(c.h[i]);
    r.warn = c.warn;
    uint8_t b[REG_CANDIDATE_MAX_LEN];
    size_t len = reg_candidate_encode(b, sizeof b, &r);
    if (len) ble_svc_reg_candidate(b, len);   /* 연결이 없으면 ble_svc가 버린다. 플래그는 그래도 내린다 [해석] */
    s_reg_on = 0;
    s_st.reg_sent++;
    log_evt(now, F5E_REG_OFF, F5E_OFF_SENT, c.n);
    return 1;
}

int f5_ref_active(f5_ref_t *out) {
    int a = f5r_active(&s_r);
    if (a < 0) return 0;
    f5r_entry_ref(&s_r.cur.e[a], out);
    return 1;
}

size_t f5_ref_sync_ack_read(uint8_t *out, size_t cap) {
    if (!s_have_ack || cap < SYNC_ACK_LEN) return 0;
    memcpy(out, s_ack, SYNC_ACK_LEN);
    return SYNC_ACK_LEN;
}

void f5_ref_get_stats(f5_ref_stats_t *out) {
    s_st.have_doc = s_r.cur.have;
    s_st.doc_version = s_r.cur.version;
    s_st.n_refs = s_r.cur.n;
    s_st.active = (int8_t)f5r_active(&s_r);
    *out = s_st;
}

#include "ble_codec.h"

#include "proto_bytes.h"
#include "proto_conv.h"

static uint16_t u16_field(float x, float scale, int32_t hi, uint32_t *sat) {
    if (x != x) return BLE_U16_INVALID;  /* NaN */
    return (uint16_t)cv_scale_round_sat(x, scale, 0, hi, sat);
}

static uint8_t u8_capped(float x, uint32_t *sat) {
    if (x != x) return BLE_U8_INVALID;
    return (uint8_t)cv_scale_round_sat(x, 1.0f, 0, BLE_U8_CAPPED_MAX, sat);
}

size_t nav_input_encode(uint8_t out[NAV_INPUT_LEN], float theta_target_deg, float remaining_m, uint8_t nav_state,
                        float chi_deg, float speed_mps, float sigma_chi_deg, float accuracy_m, uint8_t seq,
                        uint32_t *sat) {
    pb_put_u16(out + 0, u16_field(theta_target_deg, 10.0f, BLE_DECI_DEG_MAX, sat));
    pb_put_u16(out + 2, u16_field(remaining_m, 1.0f, BLE_U16_INVALID - 1, sat));
    out[4] = nav_state;
    pb_put_u16(out + 5, u16_field(chi_deg, 10.0f, BLE_DECI_DEG_MAX, sat));
    pb_put_u16(out + 7, u16_field(speed_mps, 100.0f, BLE_U16_INVALID - 1, sat));
    out[9] = u8_capped(sigma_chi_deg, sat);
    out[10] = u8_capped(accuracy_m, sat);
    out[11] = seq;
    return NAV_INPUT_LEN;
}

int nav_input_decode(const uint8_t *in, size_t len, nav_input_t *o) {
    if (len != NAV_INPUT_LEN) return -1;
    uint16_t th = pb_get_u16(in + 0), rem = pb_get_u16(in + 2), chi = pb_get_u16(in + 5), spd = pb_get_u16(in + 7);
    o->theta_valid = th <= BLE_DECI_DEG_MAX;
    o->theta_target_x10 = o->theta_valid ? th : 0;
    o->remaining_valid = rem != BLE_U16_INVALID;
    o->remaining_m = o->remaining_valid ? rem : 0;
    uint8_t st = in[4];
#if CANE_CONTRACT_NAV_OFF_ROUTE
    o->nav_state = st <= NAV_STATE_OFF_ROUTE ? st : NAV_STATE_IDLE;
#else
    o->nav_state = st < NAV_STATE_OFF_ROUTE ? st : NAV_STATE_IDLE;
#endif
    o->chi_valid = chi <= BLE_DECI_DEG_MAX;
    o->chi_x10 = o->chi_valid ? chi : 0;
    o->speed_valid = spd != BLE_U16_INVALID;
    o->speed_cmps = o->speed_valid ? spd : 0;
    o->sigma_valid = in[9] != BLE_U8_INVALID;
    o->sigma_chi_deg = o->sigma_valid ? in[9] : 0;
    o->accuracy_valid = in[10] != BLE_U8_INVALID;
    o->accuracy_m = o->accuracy_valid ? in[10] : 0;
    o->seq = in[11];
    return 0;
}

size_t nav_status_encode(uint8_t out[NAV_STATUS_LEN], float cane_heading_deg, uint8_t offset_valid,
                         uint8_t f3_state, uint8_t last_nav_input_seq, uint32_t *sat) {
    pb_put_u16(out + 0, u16_field(cane_heading_deg, 10.0f, BLE_DECI_DEG_MAX, sat));
    out[2] = offset_valid;
    out[3] = f3_state;
#if CANE_CONTRACT_NAV_STATUS_SEQ_ECHO
    out[4] = last_nav_input_seq;
#else
    (void)last_nav_input_seq;
#endif
    return NAV_STATUS_LEN;
}

static int f3_fields_ok(const f3_result_t *r) {
    if (r->status > F3_STATUS_MAX) return 0;
    if (r->direction < -1 || r->direction > 1) return 0;
    if (r->uniformity > 2) return 0;
    if (!((r->level >= -2 && r->level <= 2) || r->level == F3_LEVEL_NONE)) return 0;
    return 1;
}

size_t f3_result_encode(uint8_t out[F3_RESULT_LEN], const f3_result_t *r) {
    f3_result_t v = *r;
    if (v.status != F3_STATUS_OK) {
        v.direction = 0; v.uniformity = 0; v.level = F3_LEVEL_NONE; v.n = 0;
    }
    if (!f3_fields_ok(&v)) return 0;
    out[0] = v.req_id; out[1] = v.status; out[2] = (uint8_t)v.direction; out[3] = v.uniformity;
    out[4] = (uint8_t)v.level; out[5] = v.n; out[6] = v.calib_id;
    return F3_RESULT_LEN;
}

int f3_result_decode(const uint8_t *in, size_t len, f3_result_t *o) {
    if (len != F3_RESULT_LEN) return -1;
    o->req_id = in[0]; o->status = in[1]; o->direction = (int8_t)in[2]; o->uniformity = in[3];
    o->level = (int8_t)in[4]; o->n = in[5]; o->calib_id = in[6];
    if (!f3_fields_ok(o)) return -2;
    if (o->status != F3_STATUS_OK &&
        (o->direction != 0 || o->uniformity != 0 || o->level != F3_LEVEL_NONE || o->n != 0)) return -3;
    return 0;
}

size_t ble_tlv_put(uint8_t *out, size_t cap, size_t pos, uint8_t type, const uint8_t *value, uint8_t len) {
    if (pos + BLE_TLV_HEADER_LEN + len > cap) return pos;
    out[pos] = type;
    out[pos + 1] = len;
    for (uint8_t i = 0; i < len; i++) out[pos + BLE_TLV_HEADER_LEN + i] = value[i];
    return pos + BLE_TLV_HEADER_LEN + len;
}

int ble_tlv_find(const uint8_t *b, size_t n, uint8_t type, const uint8_t **value, uint8_t *len) {
    size_t i = 0;
    while (i + BLE_TLV_HEADER_LEN <= n) {
        uint8_t t = b[i], l = b[i + 1];
        if (i + BLE_TLV_HEADER_LEN + l > n) return 0;
        if (t == type) {
            *value = b + i + BLE_TLV_HEADER_LEN;
            *len = l;
            return 1;
        }
        i += BLE_TLV_HEADER_LEN + l;
    }
    return 0;
}

int ble_config_check(const uint8_t *b, size_t n) {
    size_t i = 0;
    while (i < n) {
        if (i + BLE_TLV_HEADER_LEN > n) return BLE_CFG_ERR_LEN;
        uint8_t t = b[i], l = b[i + 1];
        if (i + BLE_TLV_HEADER_LEN + l > n) return BLE_CFG_ERR_LEN;
        switch (t) {
            case BLE_CFG_H0:
                if (l != sizeof(uint16_t)) return BLE_CFG_ERR_LEN;
                break;
            case BLE_CFG_POINTER:
                if (l != sizeof(uint8_t)) return BLE_CFG_ERR_LEN;
                break;
            default:   /* 0x03 읽기 전용, 0x10 재정의(키 해시 정의 없음), 모르는 종류 */
                return BLE_CFG_ERR_NOT_ALLOWED;
        }
        i += BLE_TLV_HEADER_LEN + l;
    }
    return BLE_CFG_OK;
}

size_t ble_config_encode(uint8_t *out, size_t cap, const ble_config_t *c) {
    size_t p = 0;
    uint8_t v[2];
    if (c->h0_mm) {
        pb_put_u16(v, c->h0_mm);
        p = ble_tlv_put(out, cap, p, BLE_CFG_H0, v, 2);
    }
    v[0] = c->pointer_on ? 1u : 0u;
    p = ble_tlv_put(out, cap, p, BLE_CFG_POINTER, v, 1);
#if CANE_CONTRACT_CODEBOOK_VERSION
    pb_put_u16(v, c->codebook_version);
    p = ble_tlv_put(out, cap, p, BLE_CFG_CODEBOOK, v, 2);
#endif
    return p;
}

static int met_has(const ble_metrics_t *m, int t) { return (m->present >> t) & 1u; }

static size_t met_u16(uint8_t *out, size_t cap, size_t p, const ble_metrics_t *m, uint8_t t, uint16_t x) {
    if (!met_has(m, t)) return p;
    uint8_t v[2];
    pb_put_u16(v, x);
    return ble_tlv_put(out, cap, p, t, v, 2);
}

static size_t met_u16x2(uint8_t *out, size_t cap, size_t p, const ble_metrics_t *m, uint8_t t, uint16_t a,
                        uint16_t b) {
    if (!met_has(m, t)) return p;
    uint8_t v[4];
    pb_put_u16(v, a);
    pb_put_u16(v + 2, b);
    return ble_tlv_put(out, cap, p, t, v, 4);
}

size_t ble_metrics_encode(uint8_t *out, size_t cap, const ble_metrics_t *m) {
    size_t p = 0;
    uint8_t v[1 + BLE_MET_F2_STATES];
    p = met_u16(out, cap, p, m, BLE_MET_POSE_DROP, m->pose_drop_pm);
    p = met_u16(out, cap, p, m, BLE_MET_CLK_RMS, m->clk_rms_us);
    if (met_has(m, BLE_MET_NORMAL)) {
        v[0] = m->normal_us_pct;
        v[1] = m->normal_tof_pct;
        p = ble_tlv_put(out, cap, p, BLE_MET_NORMAL, v, 2);
    }
    p = met_u16x2(out, cap, p, m, BLE_MET_F1, m->f1_count, m->f1_mean_ms);
    if (met_has(m, BLE_MET_F2_UNAVAIL)) {
        v[0] = m->f2_unavail_pct;
        pb_put_u16(v + 1, m->f2_unavail_alerts);
        p = ble_tlv_put(out, cap, p, BLE_MET_F2_UNAVAIL, v, 3);
    }
    p = met_u16x2(out, cap, p, m, BLE_MET_PI_BOOT, m->pi_boots, m->pi_false_boots);
    p = met_u16(out, cap, p, m, BLE_MET_SERVO_DUTY, m->servo_duty_pm);
    p = met_u16(out, cap, p, m, BLE_MET_NAV_MISSED, m->nav_missed);
    p = met_u16(out, cap, p, m, BLE_MET_PTR_STALL, m->ptr_stall);
    p = met_u16(out, cap, p, m, BLE_MET_PTR_SLIP, m->ptr_slip);
#if CANE_CONTRACT_METRICS_EXT
    if (met_has(m, BLE_MET_USU_ECHO)) {
        v[0] = m->usu_echo_pct;
        p = ble_tlv_put(out, cap, p, BLE_MET_USU_ECHO, v, 1);
    }
    if (met_has(m, BLE_MET_F2_STATUS)) {
        for (int d = 0; d < BLE_MET_F2_DIRS; d++) {
            if (!((m->f2_dir_present >> d) & 1u)) continue;
            v[0] = (uint8_t)(int8_t)(d - 1);
            for (int s = 0; s < BLE_MET_F2_STATES; s++) v[1 + s] = m->f2_status_n[d][s];
            p = ble_tlv_put(out, cap, p, BLE_MET_F2_STATUS, v, (uint8_t)sizeof v);
        }
    }
    p = met_u16(out, cap, p, m, BLE_MET_RESETS, m->resets);
    if (met_has(m, BLE_MET_PI_POWER)) {
        v[0] = m->pi_power;
        p = ble_tlv_put(out, cap, p, BLE_MET_PI_POWER, v, 1);
    }
    p = met_u16(out, cap, p, m, BLE_MET_PTR_DEFER, m->ptr_defer);
#endif
    return p;
}

/* ── Reference 서비스 (§9.3 [합의]) ── */

size_t reg_candidate_encode(uint8_t *out, size_t cap, const reg_candidate_t *c) {
    if (c->n > REG_CAND_N_MAX) return 0;
    size_t len = (size_t)(2 + 2 + 1 + 2 * c->n + 1);
    if (cap < len) return 0;
    pb_put_u16(out + 0, c->median_0p1mm);
    pb_put_u16(out + 2, c->sd_0p1mm);
    out[4] = c->n;
    for (uint8_t i = 0; i < c->n; i++) pb_put_u16(out + 5 + 2 * i, c->risers_0p1mm[i]);
    out[len - 1] = c->warn;
    return len;
}

size_t sync_ack_encode(uint8_t out[SYNC_ACK_LEN], uint16_t version, uint8_t status) {
#if !CANE_CONTRACT_SYNC_ACK_PENDING
    if (status == SYNC_ACK_APPLIED) return 0;   /* 합의 끔: 저장 뒤(상태 1)에만 알린다 */
#endif
    pb_put_u16(out, version);
    out[2] = status;
    return SYNC_ACK_LEN;
}

int ref_sync_decode(const uint8_t *in, size_t len, ref_sync_chunk_t *o) {
    if (len < REF_SYNC_HEADER_LEN) return -1;
    o->version = pb_get_u16(in + 0);
    o->offset = pb_get_u16(in + 2);
    o->total = pb_get_u16(in + 4);
    o->data = in + REF_SYNC_HEADER_LEN;
    o->len = len - REF_SYNC_HEADER_LEN;
    return 0;
}

int ble_ref_write_check(uint16_t ch, const uint8_t *b, size_t n) {
    (void)b;
    switch (ch) {
        case BLE_CH_REG_ARM:
            return n == REG_ARM_LEN ? BLE_CFG_OK : BLE_CFG_ERR_LEN;
        case BLE_CH_REF_SYNC:
            return n >= REF_SYNC_HEADER_LEN ? BLE_CFG_OK : BLE_CFG_ERR_LEN;
        case BLE_CH_REF_SELECT:
            return n >= 1 && n <= REF_ID_MAX ? BLE_CFG_OK : BLE_CFG_ERR_LEN;
        default:
            return BLE_CFG_OK;
    }
}

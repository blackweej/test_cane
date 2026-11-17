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

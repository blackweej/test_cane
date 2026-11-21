#include "log_frame.h"

#include <string.h>

#include "crc16.h"
#include "proto_bytes.h"

size_t log_frame_encode(uint8_t out[LOG_FRAME_MAX], uint64_t t_us, uint8_t kind, const uint8_t *payload, size_t len) {
    if (len > LOG_PAYLOAD_MAX) return 0;
    out[0] = 0xA5; out[1] = 0x5A;
    pb_put_u64(out + 2, t_us);
    out[10] = kind;
    out[11] = (uint8_t)len;
    if (len) memcpy(out + 2 + LOG_RECORD_HEADER_LEN, payload, len);
    size_t rec = LOG_RECORD_HEADER_LEN + len;
    pb_put_u16(out + 2 + rec, crc16_ccitt_false(out + 2, rec));  /* t부터 payload 끝까지 */
    return 2 + rec + 2;
}

size_t log_imu_payload(uint8_t out[LOG_IMU_PAYLOAD_LEN], const int16_t omega_raw[3], const int16_t f_raw[3],
                       uint32_t chip_ts, uint8_t flags) {
    for (int i = 0; i < 3; i++) pb_put_u16(out + 2 * i, (uint16_t)omega_raw[i]);
    for (int i = 0; i < 3; i++) pb_put_u16(out + 6 + 2 * i, (uint16_t)f_raw[i]);
    pb_put_u32(out + 12, chip_ts);
    out[16] = flags;
    return LOG_IMU_PAYLOAD_LEN;
}

size_t log_us_payload(uint8_t out[LOG_US_PAYLOAD_LEN], uint8_t ch, uint64_t t_tx, uint64_t t_rx, uint16_t r_mm,
                      uint8_t status) {
    out[0] = ch;
    pb_put_u64(out + 1, t_tx);
    pb_put_u64(out + 9, t_rx);
    pb_put_u16(out + 17, r_mm);
    out[19] = status;
    return LOG_US_PAYLOAD_LEN;
}

size_t log_tof_payload(uint8_t out[LOG_TOF_PAYLOAD_LEN], uint16_t frame_seq, uint8_t half, uint64_t t_int_start,
                       uint64_t t_int_end, const log_tof_zone_t zones[LOG_TOF_ZONES_PER_HALF]) {
    pb_put_u16(out, frame_seq);
    out[2] = half;
    pb_put_u64(out + 3, t_int_start);
    pb_put_u64(out + 11, t_int_end);
    uint8_t *p = out + 19;
    for (int i = 0; i < LOG_TOF_ZONES_PER_HALF; i++, p += LOG_TOF_ZONE_LEN) {
        pb_put_u16(p, zones[i].dist_mm);
        pb_put_u16(p + 2, zones[i].sigma_mm);
        p[4] = zones[i].status;
    }
    return LOG_TOF_PAYLOAD_LEN;
}

size_t log_act_payload(uint8_t out[LOG_ACT_PAYLOAD_LEN], uint8_t actuator, uint16_t id, uint64_t t_on, uint64_t t_off) {
    out[0] = actuator;
    pb_put_u16(out + 1, id);
    pb_put_u64(out + 3, t_on);
    pb_put_u64(out + 11, t_off);
    return LOG_ACT_PAYLOAD_LEN;
}

size_t log_ptr_payload(uint8_t out[LOG_PTR_PAYLOAD_LEN], float cmd_deg, uint16_t pulse_us, float enc_deg, uint8_t state,
                       uint8_t servo_power) {
    pb_put_f32(out, cmd_deg);
    pb_put_u16(out + 4, pulse_us);
    pb_put_f32(out + 6, enc_deg);
    out[10] = state;
    out[11] = servo_power;
    return LOG_PTR_PAYLOAD_LEN;
}

size_t log_evt_payload(uint8_t out[LOG_EVT_PAYLOAD_LEN], uint8_t src, uint8_t prev, uint8_t next, int32_t arg) {
    out[0] = src; out[1] = prev; out[2] = next;
    pb_put_u32(out + 3, (uint32_t)arg);
    return LOG_EVT_PAYLOAD_LEN;
}

size_t log_cfg_payload(uint8_t out[LOG_PAYLOAD_MAX], const log_cfg_t *c, uint8_t part, uint8_t nparts, const char *text,
                       size_t text_len) {
    if (text_len > LOG_CFG_TEXT_MAX) return 0;
    pb_put_u16(out, c->registry_version);
    pb_put_u16(out + 2, c->pi_params_version);
    pb_put_u16(out + 4, c->codebook_version);
    out[6] = LOG_FORMAT_CURRENT;
    pb_put_u16(out + 7, c->build_opts);
    out[9] = c->fw_stage;
    out[10] = c->reboot_cause;
    pb_put_u32(out + 11, c->chip_reset_raw);
    pb_put_u32(out + 15, c->registry_sha32);
    out[19] = c->cal_summary;
    out[20] = part;
    out[21] = nparts;
    if (text_len) memcpy(out + LOG_CFG_FIXED_LEN, text, text_len);
    return LOG_CFG_FIXED_LEN + text_len;
}

size_t log_ble_in_payload(uint8_t out[LOG_PAYLOAD_MAX], uint16_t char_uuid16, const uint8_t *data, size_t len) {
    if (len > LOG_BLE_IN_DATA_MAX) return 0;
    pb_put_u16(out, char_uuid16);
    if (len) memcpy(out + 2, data, len);
    return 2 + len;
}

size_t log_btn_payload(uint8_t out[LOG_BTN_PAYLOAD_LEN], uint8_t button, uint8_t pressed) {
    out[0] = button;
    out[1] = pressed;
    return LOG_BTN_PAYLOAD_LEN;
}

size_t log_align_payload(uint8_t out[LOG_ALIGN_PAYLOAD_LEN], uint32_t ev_id, uint8_t result, uint16_t wait_us,
                         const float q[4], uint16_t epoch) {
    pb_put_u32(out, ev_id);
    out[4] = result;
    pb_put_u16(out + 5, wait_us);
    for (int i = 0; i < 4; i++) pb_put_f32(out + 7 + 4 * i, q[i]);
    pb_put_u16(out + 23, epoch);
    return LOG_ALIGN_PAYLOAD_LEN;
}

size_t log_decision_payload(uint8_t out[LOG_DECISION_PAYLOAD_LEN], uint32_t ev_id, uint8_t sample, uint8_t cls,
                            uint8_t f1_pos) {
    pb_put_u32(out, ev_id);
    out[4] = sample;
    out[5] = cls;
    out[6] = f1_pos;
    return LOG_DECISION_PAYLOAD_LEN;
}

size_t log_vibw_payload(uint8_t out[LOG_VIBW_PAYLOAD_LEN], uint8_t hp_id, int32_t param, uint8_t cut) {
    out[0] = hp_id;
    pb_put_u32(out + 1, (uint32_t)param);
    out[5] = cut;
    return LOG_VIBW_PAYLOAD_LEN;
}

static size_t put_f32s(uint8_t *out, const float *v, int n) {
    for (int i = 0; i < n; i++) pb_put_f32(out + 4 * i, v[i]);
    return (size_t)(4 * n);
}

size_t log_core_still(uint8_t out[LOG_CORE_STILL_LEN], uint16_t epoch, uint64_t t_c, const float qc[4], const float bg[3],
                      const float f[3], float len_s) {
    out[0] = LOG_CORE_STILL;
    pb_put_u16(out + 1, epoch);
    pb_put_u64(out + 3, t_c);
    size_t o = 11;
    o += put_f32s(out + o, qc, 4);
    o += put_f32s(out + o, bg, 3);
    o += put_f32s(out + o, f, 3);
    pb_put_f32(out + o, len_s);
    return LOG_CORE_STILL_LEN;
}

size_t log_core_epoch(uint8_t out[LOG_CORE_EPOCH_LEN], uint16_t epoch, uint64_t t, const float qc[4]) {
    out[0] = LOG_CORE_EPOCH;
    pb_put_u16(out + 1, epoch);
    pb_put_u64(out + 3, t);
    put_f32s(out + 11, qc, 4);
    return LOG_CORE_EPOCH_LEN;
}

size_t log_core_moving(uint8_t out[LOG_CORE_MOVING_LEN], uint64_t t) {
    out[0] = LOG_CORE_MOVING;
    pb_put_u64(out + 1, t);
    return LOG_CORE_MOVING_LEN;
}

size_t log_core_turn(uint8_t out[LOG_CORE_TURN_LEN], uint64_t t, float psi, float T_sw, float Psi) {
    out[0] = LOG_CORE_TURN;
    pb_put_u64(out + 1, t);
    pb_put_f32(out + 9, psi);
    pb_put_f32(out + 13, T_sw);
    pb_put_f32(out + 17, Psi);
    return LOG_CORE_TURN_LEN;
}

size_t log_core_imu_fault(uint8_t out[LOG_CORE_IMU_FAULT_LEN], uint64_t t, uint8_t code) {
    out[0] = LOG_CORE_IMU_FAULT;
    pb_put_u64(out + 1, t);
    out[9] = code;
    return LOG_CORE_IMU_FAULT_LEN;
}

size_t log_nav_payload(uint8_t out[LOG_NAV_PAYLOAD_LEN], float theta_center_deg, float z_deg, float off_deg, float sd_deg,
                       uint8_t seq, uint8_t gate, uint8_t used, uint8_t state) {
    pb_put_f32(out + 0, theta_center_deg);
    pb_put_f32(out + 4, z_deg);
    pb_put_f32(out + 8, off_deg);
    pb_put_f32(out + 12, sd_deg);
    out[16] = seq;
    out[17] = gate;
    out[18] = used;
    out[19] = state;
    return LOG_NAV_PAYLOAD_LEN;
}

static size_t put_part(uint8_t *out, size_t pos, const uint8_t *p, size_t n) {
    out[pos++] = (uint8_t)n;
    for (size_t i = 0; i < n; i++) out[pos++] = p[i];
    return pos;
}

size_t log_meas_payload(uint8_t out[LOG_PAYLOAD_MAX], const uint8_t *req, size_t req_len, const uint8_t *poses,
                        size_t poses_len, const uint8_t *result, size_t result_len, uint8_t unif, int8_t level) {
    if (3u + req_len + poses_len + result_len + 2u > LOG_PAYLOAD_MAX) return 0;
    size_t p = put_part(out, 0, req, req_len);
    p = put_part(out, p, poses, poses_len);
    p = put_part(out, p, result, result_len);
    out[p++] = unif;
    out[p++] = (uint8_t)level;
    return p;
}

size_t log_gpio_in_payload(uint8_t out[LOG_GPIO_IN_PAYLOAD_LEN], uint8_t pin, uint8_t level) {
    out[0] = pin;
    out[1] = level;
    return LOG_GPIO_IN_PAYLOAD_LEN;
}

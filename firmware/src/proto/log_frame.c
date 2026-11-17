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

#include "uart_frame.h"

#include <string.h>

#include "crc16.h"
#include "proto_bytes.h"

#define UART_MAGIC0 0xA5u
#define UART_MAGIC1 0x5Au

size_t uart_frame_encode(uint8_t *out, size_t cap, uint8_t type, uint8_t seq, const uint8_t *payload, size_t len) {
    if (len > P_UART_LINK_PAYLOAD_MAX || cap < UART_HEADER_LEN + len + UART_CRC_LEN) return 0;
    out[0] = UART_MAGIC0; out[1] = UART_MAGIC1; out[2] = type; out[3] = seq;
    pb_put_u16(out + 4, (uint16_t)len);
    if (len) memcpy(out + UART_HEADER_LEN, payload, len);
    pb_put_u16(out + UART_HEADER_LEN + len, crc16_ccitt_false(out + 2, UART_HEADER_LEN - 2 + len));
    return UART_HEADER_LEN + len + UART_CRC_LEN;
}

int uart_frame_decode(const uint8_t *in, size_t len, uint8_t *type, uint8_t *seq, const uint8_t **payload,
                      size_t *plen) {
    if (len < UART_HEADER_LEN + UART_CRC_LEN) return UF_ERR_SHORT;
    if (in[0] != UART_MAGIC0 || in[1] != UART_MAGIC1) return UF_ERR_MAGIC;
    uint16_t n = pb_get_u16(in + 4);
    if (n > P_UART_LINK_PAYLOAD_MAX || len != (size_t)UART_HEADER_LEN + n + UART_CRC_LEN) return UF_ERR_LEN;
    if (pb_get_u16(in + UART_HEADER_LEN + n) != crc16_ccitt_false(in + 2, UART_HEADER_LEN - 2 + n)) return UF_ERR_CRC;
    *type = in[2]; *seq = in[3]; *payload = in + UART_HEADER_LEN; *plen = n;
    return UF_OK;
}

static int dir_ok(int8_t d) { return d >= -1 && d <= 1; }

size_t capture_req_encode(uint8_t out[CAPTURE_REQ_LEN], const capture_req_t *r) {
    if (r->m_src > M_SRC_MAX || !dir_ok(r->stair_hint)) return 0;
    out[0] = r->req_id;
    for (int i = 0; i < 3; i++) pb_put_f32(out + 1 + 4 * i, r->g_body[i]);
    for (int i = 0; i < 3; i++) pb_put_f32(out + 13 + 4 * i, r->m_body[i]);
    out[25] = r->m_src; out[26] = r->quality; out[27] = (uint8_t)r->stair_hint;
    return CAPTURE_REQ_LEN;
}

int capture_req_decode(const uint8_t *in, size_t len, capture_req_t *r) {
    if (len != CAPTURE_REQ_LEN) return UF_ERR_LEN;
    r->req_id = in[0];
    for (int i = 0; i < 3; i++) r->g_body[i] = pb_get_f32(in + 1 + 4 * i);
    for (int i = 0; i < 3; i++) r->m_body[i] = pb_get_f32(in + 13 + 4 * i);
    r->m_src = in[25]; r->quality = in[26]; r->stair_hint = (int8_t)in[27];
    if (r->m_src > M_SRC_MAX || !dir_ok(r->stair_hint)) return UF_ERR_FIELD;
    return UF_OK;
}

size_t poses_encode(uint8_t out[POSES_MAX_LEN], uint8_t req_id, const pose_t *p, uint8_t n) {
    if (n < POSES_N_MIN || n > POSES_N_MAX) return 0;
    out[0] = req_id; out[1] = n;
    for (uint8_t i = 0; i < n; i++) {
        uint8_t *q = out + 2 + POSE_LEN * i;
        pb_put_u32(q, p[i].t_rel_us);
        for (int k = 0; k < 4; k++) pb_put_f32(q + 4 + 4 * k, p[i].q_wxyz[k]);
    }
    return (size_t)2 + POSE_LEN * n;
}

int poses_decode(const uint8_t *in, size_t len, uint8_t *req_id, pose_t p[POSES_N_MAX], uint8_t *n) {
    if (len < 2) return UF_ERR_LEN;
    uint8_t cnt = in[1];
    if (cnt < POSES_N_MIN || cnt > POSES_N_MAX || len != (size_t)2 + POSE_LEN * cnt) return UF_ERR_LEN;
    *req_id = in[0]; *n = cnt;
    for (uint8_t i = 0; i < cnt; i++) {
        const uint8_t *q = in + 2 + POSE_LEN * i;
        p[i].t_rel_us = pb_get_u32(q);
        for (int k = 0; k < 4; k++) p[i].q_wxyz[k] = pb_get_f32(q + 4 + 4 * k);
    }
    return UF_OK;
}

size_t result_encode(uint8_t out[RESULT_MAX_LEN], const result_t *r) {
    if (r->status > RESULT_STATUS_MAX || !dir_ok(r->direction)) return 0;
    uint8_t n = (r->status == RESULT_STATUS_OK) ? r->n : 0;  /* I15 */
    if (n > P_F2_STEPS_MAX) return 0;
    out[0] = r->req_id; out[1] = r->status; out[2] = (uint8_t)r->direction; out[3] = n;
    pb_put_u16(out + 4, (uint16_t)r->psi_0p01deg);
    pb_put_u16(out + 6, r->first_nosing_mm);
    pb_put_u16(out + 8, r->params_version);
    for (uint8_t i = 0; i < n; i++) {
        uint8_t *s = out + RESULT_HEADER_LEN + RESULT_STEP_LEN * i;
        pb_put_u16(s, (uint16_t)r->steps[i].h_0p1mm);
        pb_put_u16(s + 2, r->steps[i].w_mm);
        pb_put_u16(s + 4, r->steps[i].sigma_h_0p01mm);
        s[6] = r->steps[i].flags;
    }
    return (size_t)RESULT_HEADER_LEN + RESULT_STEP_LEN * n;
}

int result_decode(const uint8_t *in, size_t len, result_t *r) {
    if (len < RESULT_HEADER_LEN) return UF_ERR_LEN;
    r->req_id = in[0]; r->status = in[1]; r->direction = (int8_t)in[2]; r->n = in[3];
    r->psi_0p01deg = (int16_t)pb_get_u16(in + 4);
    r->first_nosing_mm = pb_get_u16(in + 6);
    r->params_version = pb_get_u16(in + 8);
    if (r->status > RESULT_STATUS_MAX || !dir_ok(r->direction) || r->n > P_F2_STEPS_MAX) return UF_ERR_FIELD;
    if (len != (size_t)RESULT_HEADER_LEN + RESULT_STEP_LEN * r->n) return UF_ERR_LEN;
    if (r->status != RESULT_STATUS_OK && r->n != 0) return UF_ERR_FIELD;  /* I15 */
    for (uint8_t i = 0; i < r->n; i++) {
        const uint8_t *s = in + RESULT_HEADER_LEN + RESULT_STEP_LEN * i;
        r->steps[i].h_0p1mm = (int16_t)pb_get_u16(s);
        r->steps[i].w_mm = pb_get_u16(s + 2);
        r->steps[i].sigma_h_0p01mm = pb_get_u16(s + 4);
        r->steps[i].flags = s[6];
    }
    return UF_OK;
}

size_t ready_encode(uint8_t out[READY_LEN], const ready_t *r) {
    pb_put_u16(out, r->sw_version);
    pb_put_u32(out + 2, r->calib_id);
    pb_put_u16(out + 6, r->params_version);
    return READY_LEN;
}

int ready_decode(const uint8_t *in, size_t len, ready_t *r) {
    if (len != READY_LEN) return UF_ERR_LEN;
    r->sw_version = pb_get_u16(in);
    r->calib_id = pb_get_u32(in + 2);
    r->params_version = pb_get_u16(in + 6);
    return UF_OK;
}

int req_id_decode(const uint8_t *in, size_t len, size_t want, uint8_t *req_id, uint8_t *reason) {
    if (len != want || want < 1u) return UF_ERR_LEN;
    *req_id = in[0];
    if (reason) *reason = want > 1u ? in[1] : 0u;
    return UF_OK;
}

#include "events.h"

#include <string.h>

#include "proto_bytes.h"

size_t event_encode(uint8_t out[EVENT_MAX_LEN], uint8_t code, uint32_t pico_ms, const uint8_t *content, size_t len) {
    if (len > EVENT_CONTENT_MAX) return 0;
    out[0] = code;
    out[1] = (uint8_t)len;
    pb_put_u32(out + 2, pico_ms);
    if (len) memcpy(out + EVENT_HEADER_LEN, content, len);
    return EVENT_HEADER_LEN + len;
}

size_t event_encode_f1_on(uint8_t out[EVENT_MAX_LEN], uint32_t pico_ms, uint16_t distance_mm, uint8_t channel_bits) {
    uint8_t c[3];
    pb_put_u16(c, distance_mm);
    c[2] = channel_bits;
#if CANE_CONTRACT_F1_CHANNEL_BITS
    return event_encode(out, EVT_F1_ON, pico_ms, c, 3);
#else
    (void)channel_bits;
    return event_encode(out, EVT_F1_ON, pico_ms, c, 2);
#endif
}

size_t event_encode_f2_status(uint8_t out[EVENT_MAX_LEN], uint32_t pico_ms, uint8_t stage) {
#if !CANE_CONTRACT_F2_FAIL_CODES
    if (stage >= F2ST_FAIL_AMBIGUOUS && stage <= F2ST_FAIL_OFF_AXIS) stage = F2ST_FAIL_NO_STAIR;
#endif
#if !CANE_CONTRACT_HINT
    if (stage == F2ST_ARM) return 0;
#endif
    return event_encode(out, EVT_F2_STATUS, pico_ms, &stage, 1);
}

size_t event_encode_fault(uint8_t out[EVENT_MAX_LEN], uint32_t pico_ms, uint8_t fault) {
#if !CANE_CONTRACT_FAULT_USU_VIB
    if (fault == FAULT_US_UP) fault = FAULT_US_LOW;
    if (fault == FAULT_VIB) return 0;
#endif
    return event_encode(out, EVT_FAULT, pico_ms, &fault, 1);
}

size_t event_encode_f2_preview(uint8_t out[EVENT_MAX_LEN], uint32_t pico_ms, uint8_t kind, uint16_t edge_mm,
                               int16_t depth_mm) {
    uint8_t c[5];
    c[0] = kind;
    pb_put_u16(c + 1, edge_mm);
    pb_put_u16(c + 3, (uint16_t)depth_mm);
    return event_encode(out, EVT_F2_PREVIEW, pico_ms, c, sizeof c);
}

size_t event_encode_mode(uint8_t out[EVENT_MAX_LEN], uint32_t pico_ms, uint8_t mode) {
    return event_encode(out, EVT_MODE, pico_ms, &mode, 1);
}

size_t event_encode_hint(uint8_t out[EVENT_MAX_LEN], uint32_t pico_ms, uint8_t hint) {
#if CANE_CONTRACT_HINT
    return event_encode(out, EVT_HINT, pico_ms, &hint, 1);
#else
    (void)out;
    (void)pico_ms;
    (void)hint;
    return 0;
#endif
}

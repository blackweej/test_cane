/* 사건 특성 0201 (명세 §9.3, §9.4): 종류 u8 · 내용 길이 u8 · Pico 시각 ms u32 · 내용 ≤ 12 B */
#ifndef CANE_PROTO_EVENTS_H
#define CANE_PROTO_EVENTS_H

#include <stddef.h>
#include <stdint.h>

#include "contract.h"

#define EVENT_HEADER_LEN 6
#define EVENT_CONTENT_MAX 12
#define EVENT_MAX_LEN (EVENT_HEADER_LEN + EVENT_CONTENT_MAX)

enum {
    EVT_F1_ON = 0x01, EVT_F1_OFF = 0x02, EVT_F2_PREVIEW = 0x10, EVT_F2_UNAVAIL = 0x11, EVT_F2_AVAIL = 0x12,
    EVT_F2_STATUS = 0x13, EVT_FAULT = 0x20, EVT_BATTERY = 0x30, EVT_MODE = 0x40, EVT_HINT = 0x41,
};

/* F2 측정 상태 (§9.4 0x13) */
enum {
    F2ST_ARM = 0x01, F2ST_PI_BOOT = 0x02, F2ST_CAPTURE = 0x03, F2ST_COMPUTE = 0x04,
    F2ST_FAIL_MOTION = 0x80, F2ST_FAIL_WALKED = 0x81, F2ST_FAIL_NO_STAIR = 0x82, F2ST_FAIL_DEVICE = 0x83,
    F2ST_FAIL_BATTERY = 0x84, F2ST_FAIL_ARM_TIMEOUT = 0x85, F2ST_FAIL_FEW_STEPS = 0x86,
    F2ST_FAIL_AMBIGUOUS = 0x87, F2ST_FAIL_FEW_BACK = 0x88, F2ST_FAIL_FEW_FWD = 0x89, F2ST_FAIL_CAM = 0x8A,
    F2ST_FAIL_OFF_AXIS = 0x8B,
};

/* FAULT 코드 (§9.4 0x20) */
enum {
    FAULT_IMU = 0x01, FAULT_US_LOW = 0x02, FAULT_TOF = 0x03, FAULT_ALL_DIST = 0x04, FAULT_PI = 0x05,
    FAULT_MOUNT = 0x06, FAULT_STORE = 0x07, FAULT_PARAM_MISSING = 0x08, FAULT_REBOOT = 0x09, FAULT_CLOCK = 0x0A,
    FAULT_POINTER = 0x0B, FAULT_US_UP = 0x0C, FAULT_VIB = 0x0D,
};

/* 반환: 쓴 바이트 수. 0이면 보내지 않음(합의 매크로로 꺼졌거나 내용 초과) */
size_t event_encode(uint8_t out[EVENT_MAX_LEN], uint8_t code, uint32_t pico_ms, const uint8_t *content, size_t len);
size_t event_encode_f1_on(uint8_t out[EVENT_MAX_LEN], uint32_t pico_ms, uint16_t distance_mm, uint8_t channel_bits);
size_t event_encode_f2_status(uint8_t out[EVENT_MAX_LEN], uint32_t pico_ms, uint8_t stage);
size_t event_encode_fault(uint8_t out[EVENT_MAX_LEN], uint32_t pico_ms, uint8_t fault);
/* 0x10 F2 예고: 분류 u8 (1 상승, 2 하강, 3 낙차) · 가장자리 거리 mm u16 · 깊이 mm i16 */
size_t event_encode_f2_preview(uint8_t out[EVENT_MAX_LEN], uint32_t pico_ms, uint8_t kind, uint16_t edge_mm,
                               int16_t depth_mm);
/* 0x40 MODE: 0 BOOT, 1 STOP, 2 WALK, 3 IDLE, 4 ARM, 5 MEAS */
size_t event_encode_mode(uint8_t out[EVENT_MAX_LEN], uint32_t pico_ms, uint8_t mode);
/* 0x41 HINT: 1 잠시 멈춰 주세요(COLD), 2 페어링 창 열림. CANE_CONTRACT_HINT가 0이면 0(보내지 않음) */
enum { HINT_COLD = 1, HINT_PAIR_WINDOW = 2 };
size_t event_encode_hint(uint8_t out[EVENT_MAX_LEN], uint32_t pico_ms, uint8_t hint);

#endif

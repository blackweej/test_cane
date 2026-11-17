/* BLE GATT 페이로드 (명세 §9.3). 호스트 Python host/cane_log/ble.py와 같은 바이트. */
#ifndef CANE_PROTO_BLE_CODEC_H
#define CANE_PROTO_BLE_CODEC_H

#include <stddef.h>
#include <stdint.h>

#include "contract.h"

#define BLE_U16_INVALID 0xFFFFu
#define BLE_U8_INVALID 0xFFu
#define BLE_DECI_DEG_MAX 3599     /* 0.1° 방위: 0–3599 */
#define BLE_U8_CAPPED_MAX 254     /* σ_χ, accuracy 상한 */

#define NAV_INPUT_LEN 12
#if CANE_CONTRACT_NAV_STATUS_SEQ_ECHO
#define NAV_STATUS_LEN 5
#else
#define NAV_STATUS_LEN 4
#endif
#define F3_RESULT_LEN 7

enum { NAV_STATE_IDLE = 0, NAV_STATE_NAV = 1, NAV_STATE_GPS_POOR = 2, NAV_STATE_ARRIVING = 3, NAV_STATE_OFF_ROUTE = 4 };

#define F3_LEVEL_NONE (-128)
#define F3_STATUS_OK 0
#define F3_STATUS_MAX 7

typedef struct {
    /* 무효 필드는 valid 비트가 0. 정수 원값을 그대로 둔다(SI 변환은 f1_nav가 한다). */
    uint16_t theta_target_x10; uint8_t theta_valid;
    uint16_t remaining_m;      uint8_t remaining_valid;
    uint8_t  nav_state;
    uint16_t chi_x10;          uint8_t chi_valid;
    uint16_t speed_cmps;       uint8_t speed_valid;
    uint8_t  sigma_chi_deg;    uint8_t sigma_valid;
    uint8_t  accuracy_m;       uint8_t accuracy_valid;
    uint8_t  seq;
} nav_input_t;

typedef struct {
    uint8_t req_id, status;
    int8_t direction;
    uint8_t uniformity;
    int8_t level;
    uint8_t n, calib_id;
} f3_result_t;

/* 앱 쪽 인코더(시험용). NaN은 무효 코드. 반환: 쓴 바이트 수 */
size_t nav_input_encode(uint8_t out[NAV_INPUT_LEN], float theta_target_deg, float remaining_m, uint8_t nav_state,
                        float chi_deg, float speed_mps, float sigma_chi_deg, float accuracy_m, uint8_t seq,
                        uint32_t *sat);
/* 펌웨어 규칙(§9.3): 범위 밖은 무효, 모르는 nav_state는 0. 반환 0 성공, <0 길이 오류 */
int nav_input_decode(const uint8_t *in, size_t len, nav_input_t *out);

/* cane_heading_deg가 NaN이면 0xFFFF. 반환: 쓴 바이트 수 */
size_t nav_status_encode(uint8_t out[NAV_STATUS_LEN], float cane_heading_deg, uint8_t offset_valid,
                         uint8_t f3_state, uint8_t last_nav_input_seq, uint32_t *sat);

/* 상태 ≠ OK면 나머지는 0, 비교 단계 −128로 강제한다. 반환: 7, 범위 오류면 0 */
size_t f3_result_encode(uint8_t out[F3_RESULT_LEN], const f3_result_t *r);
/* 반환 0 성공, <0 형식 오류(길이·범위·상태 규칙) */
int f3_result_decode(const uint8_t *in, size_t len, f3_result_t *out);

#endif

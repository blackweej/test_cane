/* Pico–Pi UART 프레임과 페이로드 v3 (명세 §9.2). 호스트 Python host/cane_log/uart.py와 같은 바이트.
 * 프레임: A5 5A | type u8 | seq u8 | len u16 | payload ≤ UART.LINK.payload_max | crc16 (CRC는 type부터 payload 끝). */
#ifndef CANE_PROTO_UART_FRAME_H
#define CANE_PROTO_UART_FRAME_H

#include <stddef.h>
#include <stdint.h>

#include "params.h"

#define UART_HEADER_LEN 6
#define UART_CRC_LEN 2
#define UART_FRAME_MAX (UART_HEADER_LEN + P_UART_LINK_PAYLOAD_MAX + UART_CRC_LEN)

enum {
    UT_PING = 0x01, UT_CAPTURE_REQ = 0x10, UT_RETRY = 0x12, UT_ABORT = 0x13, UT_POSES = 0x14, UT_HALT = 0x20,
    UT_ACK = 0x7F, UT_READY = 0x81, UT_PONG = 0x82, UT_CAPTURE_DONE = 0x90, UT_RESULT = 0x91, UT_FAIL = 0x92,
};

#define CAPTURE_REQ_LEN 28
#define POSE_LEN 20
#define POSES_N_MIN 2           /* CAP.SEQ의 노출 수: 2 또는 3 */
#define POSES_N_MAX 3
#define POSES_MAX_LEN (2 + POSE_LEN * POSES_N_MAX)
#define RESULT_HEADER_LEN 10
#define RESULT_STEP_LEN 7
#define RESULT_MAX_LEN (RESULT_HEADER_LEN + RESULT_STEP_LEN * P_F2_STEPS_MAX)
#define RESULT_STATUS_OK 0
#define RESULT_STATUS_MAX 7     /* 0 OK … 7 OFF_AXIS */
#define M_SRC_MAX 2             /* 0 아래 초음파, 1 ToF, 2 h_ref */

enum { UF_OK = 0, UF_ERR_SHORT = -1, UF_ERR_MAGIC = -2, UF_ERR_LEN = -3, UF_ERR_CRC = -4, UF_ERR_FIELD = -5 };

/* 반환: 프레임 길이, 페이로드가 너무 크면 0 */
size_t uart_frame_encode(uint8_t *out, size_t cap, uint8_t type, uint8_t seq, const uint8_t *payload, size_t len);
/* 프레임 하나 전체를 검사한다. payload는 in 안을 가리킨다 */
int uart_frame_decode(const uint8_t *in, size_t len, uint8_t *type, uint8_t *seq, const uint8_t **payload,
                      size_t *plen);

typedef struct {
    uint8_t req_id;
    float g_body[3];
    float m_body[3];
    uint8_t m_src, quality;
    int8_t stair_hint;
} capture_req_t;

typedef struct {
    uint32_t t_rel_us;
    float q_wxyz[4];
} pose_t;

typedef struct {
    int16_t h_0p1mm;
    uint16_t w_mm, sigma_h_0p01mm;
    uint8_t flags;
} result_step_t;

typedef struct {
    uint8_t req_id, status;
    int8_t direction;
    uint8_t n;
    int16_t psi_0p01deg;
    uint16_t first_nosing_mm, params_version;
    result_step_t steps[P_F2_STEPS_MAX];
} result_t;

size_t capture_req_encode(uint8_t out[CAPTURE_REQ_LEN], const capture_req_t *r);
int capture_req_decode(const uint8_t *in, size_t len, capture_req_t *r);

size_t poses_encode(uint8_t out[POSES_MAX_LEN], uint8_t req_id, const pose_t *p, uint8_t n);
int poses_decode(const uint8_t *in, size_t len, uint8_t *req_id, pose_t p[POSES_N_MAX], uint8_t *n);

/* 짧은 페이로드(§9.2): RETRY req_id u8, ABORT req_id u8 · 사유 u8, READY 소프트웨어 버전 u16 · calib_id u32 · 파라미터 파일 버전 u16,
 * CAPTURE_DONE req_id u8, FAIL req_id u8 · 사유 u8. PING·PONG·HALT·ACK는 빈 페이로드.
 * ABORT 사유 [제안, 세션 3]: 1 움직임, 2 흔들림(수용 실패), 3 시간 초과(algo/f3_meas.h F3M_AB_*). FAIL 사유 3 = 내부 오류. */
#define RETRY_LEN 1
#define ABORT_LEN 2
#define READY_LEN 8
#define CAPTURE_DONE_LEN 1
#define FAIL_LEN 2
enum { UART_FAIL_INTERNAL = 3 };
typedef struct {
    uint16_t sw_version;
    uint32_t calib_id;
    uint16_t params_version;
} ready_t;
size_t ready_encode(uint8_t out[READY_LEN], const ready_t *r);
int ready_decode(const uint8_t *in, size_t len, ready_t *r);
/* 반환 0 성공, <0 길이 오류 */
int req_id_decode(const uint8_t *in, size_t len, size_t want, uint8_t *req_id, uint8_t *reason);

/* I15: 상태 ≠ OK면 n = 0으로 단별 필드를 비운다. 반환: 페이로드 길이, 범위 오류면 0 */
size_t result_encode(uint8_t out[RESULT_MAX_LEN], const result_t *r);
/* I15: 상태 ≠ OK인데 n ≠ 0이면 거부 */
int result_decode(const uint8_t *in, size_t len, result_t *r);

#endif

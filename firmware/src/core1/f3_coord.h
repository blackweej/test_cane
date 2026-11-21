/* f3_coord — F2 측정(명세 §6.5·§6.6)의 코어1 접착층. 순서는 algo/f3_meas.c, 균일성·비교는 algo/f5_compare.c(재생에서 같은 결정).
 * 입력
 *   f3_coord_start/abort   mode_mgr(MDA_MEAS_START / MDA_MEAS_ABORT)
 *   f3_coord_still         코어0 STILL(g_B = f̄/‖f̄‖)
 *   f3_coord_pi_ready/down pi_power
 *   f3_coord_frame         uart_link(RESULT·FAIL·CAPTURE_DONE)
 *   f3_coord_link_fail     uart_link(ACK 없음)
 *   f3_coord_poll          루프마다: 촬영 펄스(pi_hw) → 그 즉시 자세 조회(al_pose_at, NOT_READY면 TIME.ALIGN_WAIT까지 기다림, I4)
 *                          → ALIGN 레코드(채널 3, t_src = 펄스 시각, 재생 입력) → f3_coord_pose_done
 *   f3_coord_tick          20 ms 틱: 시간 초과, 비교 단계 부호(F4.F2_RESULT_GAP 뒤)
 * 출력
 *   UART CAPTURE_REQ·POSES·RETRY·ABORT(uart_link), pi_power BUSY·READY, F2_STATUS(EVT 출처 10 인자 = 단계, BLE 사건 0x13),
 *   상태 전이 EVT 출처 10(이전·새 상태, 인자 = req_id), f3_result(BLE, 상태 OK 또는 RESULT 상태가 있는 실패),
 *   촉각 HP_F2_RESULT(방향 × 3 + 균일성)와 HP_F2_LEVEL(활성 기준이 있을 때, 세션 3 뒷부분 f5_ref 전에는 없음),
 *   MEAS 레코드(측정마다 한 번), mode_mgr MDE_MEAS_DONE.
 * [해석] 기준 비교: Reference 서비스(f5_ref)는 세션 3 뒷부분이라 활성 기준이 없다 → 비교 단계 −128, HP_F2_LEVEL 없음.
 * [해석] 시간 초과·링크 실패·Pi 꺼짐처럼 RESULT가 없는 실패는 f3_result를 보내지 않는다(F2_STATUS 0x83이 알린다). */
#ifndef CANE_CORE1_F3_COORD_H
#define CANE_CORE1_F3_COORD_H

#include <stddef.h>
#include <stdint.h>

#include "core_shared.h"

#define EVT_SRC_F3COORD 10   /* EVT 출처 10 f3_coord (§10.2) */
#define F3C_DIRS 3           /* metrics 0x0C 방향 −1, 0, +1 */
#define F3C_STATES 8         /* RESULT 상태 0–7 */

typedef struct {
    uint32_t n_start, n_ok, n_fail, n_retake, n_timeout, n_stale, n_pulse, n_pulse_extra, n_pose_drop, n_link_fail;
    uint8_t state;
    uint8_t status_n[F3C_DIRS][F3C_STATES];   /* metrics 0x0C: 방향별 RESULT 상태 횟수(255에서 멈춤) */
    uint8_t dir_seen;                         /* 비트 d = 방향 d − 1 결과가 있었다 */
} f3_coord_stats_t;

void f3_coord_init(void);
void f3_coord_start(uint64_t now);
void f3_coord_abort(uint64_t now);
int f3_coord_accepted(void);
void f3_coord_still(const c0_msg_t *m);
void f3_coord_pi_ready(uint64_t now);
void f3_coord_pi_down(uint64_t now);
void f3_coord_frame(uint8_t type, const uint8_t *payload, size_t len, uint64_t now);
void f3_coord_link_fail(uint8_t type, uint64_t now);
void f3_coord_poll(uint64_t now);
/* 촬영 펄스 하나의 자세 조회 결과(res = LOG_ALIGN_OK·DROPPED). 재생은 ALIGN 채널 3 레코드로 이것을 부른다 */
void f3_coord_pose_done(uint64_t t_pulse, uint8_t res, const float q[4], uint64_t now);
void f3_coord_tick(uint64_t t_tick);
/* 마지막 f3_result 7 B(BLE read). 없으면 0 */
size_t f3_coord_last_result(uint8_t out[7]);
void f3_coord_get_stats(f3_coord_stats_t *out);

#endif

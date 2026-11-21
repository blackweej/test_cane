/* pi_power — Pi 전원(명세 §6.5 pi_power 표)의 코어1 접착층. 상태기계는 algo/pi_pwr.c(재생에서 같은 결정, §12.3). 코어1.
 * 입력: 살아있음 GP14(루프마다 읽어 바뀌면 GPIO_IN 레코드 → pp_alive), UART READY(uart_link), 측정 요청·BUSY·끝(f3_coord),
 *   F2 예고(f2_pipe의 마지막 예고 순번을 틱마다 읽어 t_last), 20 ms 틱(모드).
 * 출력: EN GP13(pi_hw), UART HALT, EVT 출처 9(이전·새 상태, 인자 = 실패 수), FAULT(PI 0x05, 세션 고정),
 *   f3_coord_pi_ready·f3_coord_pi_down, out_arb의 포인터 보류(I17: BOOT·BUSY).
 * 투기적 기동은 하지 않는다(algo/pi_pwr.h [미결]). 헛기동 수(metrics 0x06) = 측정 없이 꺼진 기동. */
#ifndef CANE_CORE1_PI_POWER_H
#define CANE_CORE1_PI_POWER_H

#include <stdint.h>

#include "uart_frame.h"

#define EVT_SRC_PI_POWER 9   /* EVT 출처 9 Pi 전원 (§10.2) */

typedef struct {
    uint8_t state, en, locked;
    uint32_t boots, false_boots, ready_n, halts, forced_off, faults;
    uint16_t sw_version, params_version;
    uint32_t calib_id;
} pi_power_stats_t;

void pi_power_init(uint64_t now);
void pi_power_poll(uint64_t now);
void pi_power_tick(uint64_t t_tick);
/* 측정 기동 요청. 반환: pp_request(1 READY, 0 기다림, −1 비가용) */
int pi_power_request(uint64_t now);
void pi_power_on_ready(const ready_t *r, uint64_t now);
int pi_power_busy(uint64_t now);
void pi_power_idle(uint64_t now);
/* 측정이 끝났다(halt 규칙의 t_last, 헛기동 판정) */
void pi_power_note(uint64_t now);
/* I17: BOOT·BUSY */
int pi_power_defer(void);
int pi_power_state(void);
uint8_t pi_power_calib_id8(void);
void pi_power_get_stats(pi_power_stats_t *out);

#endif

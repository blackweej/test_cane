/* Pi UART 수신 원시 기록 (명세 §9.2, §10.2 UART_IN). S1은 받기만 하고 해석·ACK는 S5(uart_link).
 * 프레임(A5 5A | type | seq | len u16 | payload | crc16)의 길이 필드로 끊어 원 바이트를 UART_IN 레코드로 남긴다.
 * 프레임 밖 바이트는 모아서 다음 A5 앞에서(또는 버퍼가 차면) 한 레코드로 남긴다. 255 B를 넘는 프레임은 나눠 남긴다. */
#ifndef CANE_CORE1_UART_IN_H
#define CANE_CORE1_UART_IN_H

#include <stdint.h>

typedef struct {
    uint32_t bytes, frames, junk_records, overflows;
} uart_in_stats_t;

void uart_in_init(void);
void uart_in_poll(uint64_t now_us);
void uart_in_get_stats(uart_in_stats_t *out);

#endif

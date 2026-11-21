/* uart_link — Pico 쪽 Pico–Pi UART (명세 §9.2). 코어1. 옛 uart_in(받기만, S1)을 대신한다.
 * 받기: 루프마다 pi_hw_uart_read로 읽은 바이트를 그대로 UART_IN 레코드(t = 이 루프 시각, 255 B마다 나눔)로 남기고(재생 입력),
 *   프레임(A5 5A | type | seq | len u16 | payload | crc16)을 끊어 검사한다. ACK가 아닌 프레임에는 ACK(seq 반향)를 바로 보낸다.
 *   [해석] 같은 seq를 다시 받으면 ACK만 다시 보내고 처리하지 않는다(§9.2)를 "같은 seq이고 CRC도 같으면"으로 본다:
 *   Pi가 다시 켜지면 seq가 0부터 다시 시작해 우연히 같은 seq의 새 프레임을 버리지 않게. Pi가 꺼지면(uart_link_reset) 잊는다.
 *   READY → pi_power, RESULT·FAIL·CAPTURE_DONE → f3_coord, PONG·모르는 종류 → 셈만.
 * 보내기: 한 번에 하나만 ACK를 기다린다(정지-대기). 나머지는 칸(TXQ)에서 기다린다. UART.LINK.ack_timeout 안에 ACK가 없으면
 *   retries회 다시 보내고, 그래도 없으면 버리고 f3_coord_link_fail(종류)을 부른다. 시간 초과는 20 ms 틱에서 본다
 *   (재생이 같은 틱에 같은 판정을 내게, §12.3). seq는 보내는 쪽 u8 순환. ACK 프레임은 칸을 거치지 않는다. */
#ifndef CANE_CORE1_UART_LINK_H
#define CANE_CORE1_UART_LINK_H

#include <stddef.h>
#include <stdint.h>

typedef struct {
    uint32_t rx_bytes, rx_frames, rx_crc, rx_junk, rx_dup, rx_unknown;
    uint32_t tx_frames, tx_resend, tx_fail, tx_full, acks;
} uart_link_stats_t;

void uart_link_init(void);
void uart_link_poll(uint64_t now);
void uart_link_tick(uint64_t t_tick);
/* 프레임 하나를 보낼 칸에 넣는다. 반환 1 = 넣음, 0 = 칸이 참(셈) */
int uart_link_send(uint8_t type, const uint8_t *payload, size_t len, uint64_t now);
/* Pi가 꺼졌다: 기다리는 프레임을 버리고(실패로 알리지 않는다) 받은 seq를 잊는다 */
void uart_link_reset(void);
void uart_link_get_stats(uart_link_stats_t *out);

#endif

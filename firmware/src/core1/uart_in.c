#include "uart_in.h"

#include "hardware/gpio.h"
#include "hardware/uart.h"
#include "log_frame.h"
#include "params.h"
#include "rec.h"
#include "uart_frame.h"

#if P_UART_PINS_UART_INST == 0
#define PI_UART uart0
#else
#define PI_UART uart1
#endif
#define MAGIC0 0xA5u
#define MAGIC1 0x5Au
#define LEN_LO 4
#define LEN_HI 5

static uint8_t s_buf[UART_FRAME_MAX];
static uint32_t s_n;
static uint64_t s_t0;
static uint8_t s_in_frame;
static uart_in_stats_t s_st;

static void flush(uint64_t t) {
    for (uint32_t off = 0; off < s_n; off += LOG_PAYLOAD_MAX) {
        uint32_t k = s_n - off > LOG_PAYLOAD_MAX ? LOG_PAYLOAD_MAX : s_n - off;
        rec_put(t, LK_UART_IN, s_buf + off, k);
    }
    s_n = 0;
}

void uart_in_init(void) {
    uart_init(PI_UART, P_UART_LINK_BAUD);
    uart_set_format(PI_UART, 8, 1, UART_PARITY_NONE);  /* 8N1 (UART.LINK) */
    gpio_set_function(P_UART_PINS_TX_GPIO, GPIO_FUNC_UART);
    gpio_set_function(P_UART_PINS_RX_GPIO, GPIO_FUNC_UART);
    gpio_pull_up(P_UART_PINS_RX_GPIO);  /* Pi가 꺼져 있을 때 RX가 떠서 쓰레기 바이트가 들어오지 않게(유휴 = 높음) */
}

void uart_in_poll(uint64_t now_us) {
    while (uart_is_readable(PI_UART)) {
        uint8_t b = (uint8_t)uart_getc(PI_UART);
        s_st.bytes++;
        if (!s_in_frame) {
            if (b == MAGIC0 && s_n) {  /* 프레임 밖 바이트를 먼저 남긴다 */
                flush(s_t0);
                s_st.junk_records++;
            }
            if (b == MAGIC0) {
                s_in_frame = 1;
                s_n = 0;
                s_t0 = now_us;
            } else if (s_n == 0) {
                s_t0 = now_us;
            }
        }
        if (s_n == sizeof s_buf) {
            flush(s_t0);
            s_st.overflows++;
            s_in_frame = 0;
            s_t0 = now_us;
        }
        s_buf[s_n++] = b;
        if (s_in_frame) {
            if (s_n == 2 && b != MAGIC1) {
                s_in_frame = 0;  /* 프레임이 아니었다: 쓰레기로 이어 모은다 */
                continue;
            }
            if (s_n >= UART_HEADER_LEN) {
                uint32_t plen = (uint32_t)s_buf[LEN_LO] | ((uint32_t)s_buf[LEN_HI] << 8);
                if (plen > P_UART_LINK_PAYLOAD_MAX) {
                    s_in_frame = 0;
                    continue;
                }
                if (s_n == UART_HEADER_LEN + plen + UART_CRC_LEN) {
                    flush(s_t0);
                    s_st.frames++;
                    s_in_frame = 0;
                }
            }
        }
    }
}

void uart_in_get_stats(uart_in_stats_t *out) { *out = s_st; }

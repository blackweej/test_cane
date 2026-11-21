#include "pi_hw.h"

#include "hardware/gpio.h"
#include "hardware/irq.h"
#include "hardware/uart.h"
#include "params.h"
#include "pico/time.h"

#if P_UART_PINS_UART_INST == 0
#define PI_UART uart0
#else
#define PI_UART uart1
#endif

#define PULSE_Q 8   /* 촬영 펄스 칸(배열 크기, 2의 거듭제곱): 측정당 2–3개 */
_Static_assert((PULSE_Q & (PULSE_Q - 1)) == 0, "PULSE_Q는 2의 거듭제곱");

static volatile uint64_t s_pulse[PULSE_Q];
static volatile uint32_t s_head, s_tail, s_drop;

static void pulse_irq(void) {   /* IRQ: 생산자 하나(이 처리기), 소비자 하나(코어1 루프) */
    if (gpio_get_irq_event_mask(P_PI_PINS_CAPTURE_GPIO) & GPIO_IRQ_EDGE_RISE) {
        gpio_acknowledge_irq(P_PI_PINS_CAPTURE_GPIO, GPIO_IRQ_EDGE_RISE);
        uint64_t t = time_us_64();
        uint32_t h = s_head;
        if (h - s_tail >= PULSE_Q) {
            s_drop++;
            return;
        }
        s_pulse[h & (PULSE_Q - 1)] = t;
        s_head = h + 1u;
    }
}

void pi_hw_init(void) {
    gpio_init(P_PI_PINS_ALIVE_GPIO);
    gpio_set_dir(P_PI_PINS_ALIVE_GPIO, GPIO_IN);
    gpio_pull_down(P_PI_PINS_ALIVE_GPIO);   /* Pi가 꺼져 있으면 낮음 */
    gpio_init(P_PI_PINS_CAPTURE_GPIO);
    gpio_set_dir(P_PI_PINS_CAPTURE_GPIO, GPIO_IN);
    gpio_pull_down(P_PI_PINS_CAPTURE_GPIO);
    gpio_add_raw_irq_handler_masked(1u << P_PI_PINS_CAPTURE_GPIO, pulse_irq);
    gpio_set_irq_enabled(P_PI_PINS_CAPTURE_GPIO, GPIO_IRQ_EDGE_RISE, true);
    irq_set_enabled(IO_IRQ_BANK0, true);
    uart_init(PI_UART, P_UART_LINK_BAUD);
    uart_set_format(PI_UART, 8, 1, UART_PARITY_NONE);   /* 8N1 (UART.LINK) */
    gpio_set_function(P_UART_PINS_TX_GPIO, GPIO_FUNC_UART);
    gpio_set_function(P_UART_PINS_RX_GPIO, GPIO_FUNC_UART);
    gpio_pull_up(P_UART_PINS_RX_GPIO);   /* Pi가 꺼져 있을 때 RX가 떠서 쓰레기 바이트가 들어오지 않게(유휴 = 높음) */
}

void pi_hw_en(int on) { gpio_put(P_PWR_PINS_PI_EN_GPIO, on ? 1 : 0); }

int pi_hw_alive(void) { return gpio_get(P_PI_PINS_ALIVE_GPIO) ? 1 : 0; }

int pi_hw_pulse_pop(uint64_t *t) {
    uint32_t tl = s_tail;
    if (tl == s_head) return 0;
    *t = s_pulse[tl & (PULSE_Q - 1)];
    s_tail = tl + 1u;
    return 1;
}

size_t pi_hw_uart_read(uint8_t *buf, size_t cap) {
    size_t n = 0;
    while (n < cap && uart_is_readable(PI_UART)) buf[n++] = (uint8_t)uart_getc(PI_UART);
    return n;
}

void pi_hw_uart_write(const uint8_t *buf, size_t n) { uart_write_blocking(PI_UART, buf, n); }

uint32_t pi_hw_pulse_dropped(void) { return s_drop; }

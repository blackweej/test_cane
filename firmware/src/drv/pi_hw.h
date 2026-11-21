/* Pi 쪽 하드웨어 (명세 §9.2 GPIO 셋·UART, 최종 v3 §2.2). 코어1. 이 파일 하나가 핀과 UART를 만진다.
 * 판정 접착층(uart_link, pi_power, f3_coord)은 이 함수만 부르므로 재생(host/replay/stubs.c)이 이것만 바꿔 소스 그대로 돈다.
 *   GP13 PWR.PINS.pi_en  출력: Pi 전원 스위치(AO3401 + AO3400). 초기화(낮음)는 pwr_sw_init이 한다.
 *   GP14 PI.PINS.alive   입력(풀다운): Pi GPIO24 살아있음. 높음 = 살아 있음(명세 문장. Pi 오버레이 극성 VERIFY, §11 종료)
 *   GP15 PI.PINS.capture 입력(풀다운): Pi GPIO23 촬영 펄스. 상승 엣지마다 IRQ에서 Pico 시각을 적는다
 *   UART UART.PINS       460800 8N1 (UART.LINK)
 * 촬영 펄스: 명세 §6.5 3은 "GP15 PIO 캡처"다. 세션 3은 GPIO 상승 엣지 IRQ(raw 처리기, 코어1)로 시각을 적는다 [임시: PIO 캡처].
 *   IRQ 지연(수 µs)은 노출 간격(CAP.SWITCH_T, 1 s 안팎)과 수용 조건(회전 0.1°)에 비해 작다. VERIFY(실기, T1-4.11): 펄스 폭과 누락.
 *   pico-sdk 2.3.1 hardware/gpio.h: gpio_add_raw_irq_handler_masked(725행, 기본 콜백과 따로 돈다. dist_tof의 콜백을 바꾸지 않는다),
 *   gpio_set_irq_enabled(477행), gpio_get_irq_event_mask(561행), gpio_acknowledge_irq(582행). hardware/irq.h irq_set_enabled(263행),
 *   intctrl.h IO_IRQ_BANK0 = 21. hardware/uart.h uart_is_readable(461행)·uart_write_blocking(478행). */
#ifndef CANE_DRV_PI_HW_H
#define CANE_DRV_PI_HW_H

#include <stddef.h>
#include <stdint.h>

void pi_hw_init(void);
void pi_hw_en(int on);
int pi_hw_alive(void);
/* 촬영 펄스 하나(가장 오래된 것). 반환 1 = 있음 */
int pi_hw_pulse_pop(uint64_t *t);
/* 받은 바이트를 cap까지 읽는다. 반환: 읽은 수 */
size_t pi_hw_uart_read(uint8_t *buf, size_t cap);
void pi_hw_uart_write(const uint8_t *buf, size_t n);
uint32_t pi_hw_pulse_dropped(void);

#endif

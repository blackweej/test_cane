/* algo 단언 실패 처리 (algo/algo_assert.h, CANE_FW). 코어0에서도 불리므로 RAM에 둔다(규칙 5).
 * S1: 실패한 줄을 남기고 그 코어를 RAM 안에서 멈춘다(BKPT는 디버거가 없으면 HardFault로 가고, 그 처리기는 플래시에 있다).
 * 코어1은 1 s 통계(TEXT)에 이 값을 싣는다. 워치독·FAULT 경로는 S3(hb0, fault_mgr)에서 붙인다. */
#include <stdint.h>

#include "pico.h"

volatile int g_algo_assert_line;
volatile uint32_t g_algo_assert_count;

void __noinline __not_in_flash_func(cane_algo_assert_fail)(int line) {
    g_algo_assert_line = line;
    g_algo_assert_count++;
    for (;;) __asm volatile("nop");
}

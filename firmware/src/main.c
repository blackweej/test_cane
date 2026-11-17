/* 지팡이 펌웨어 진입점 — 1단계(S1 로그 빌드). 판정 없이 원시 센서를 기록한다.
 * 코어0: IMU 설정(부팅, 플래시) → 코어1 시작 → core0_loop(RAM, 돌아오지 않음).
 * 코어1: 나머지 전부(core1_main). 코어1 스택은 SDK 기본(PICO_CORE1_STACK_SIZE 2 KB) 대신 정적 8 KB를 준다
 *   (ULD 호출 깊이와 snprintf 때문, 배열 크기). */
#include "core0_main.h"
#include "core1_main.h"
#include "imu_drv.h"
#include "pico/multicore.h"

#define CORE1_STACK_WORDS 2048

static uint32_t s_core1_stack[CORE1_STACK_WORDS];

int main(void) {
    (void)imu_drv_boot_init();  /* 결과는 g_core0_stats.imu_ok·spi_whoami로 코어1이 S1INIT에 남긴다 */
    multicore_launch_core1_with_stack(core1_main, s_core1_stack, sizeof s_core1_stack);
    core0_loop();
}

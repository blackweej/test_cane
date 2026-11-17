/* 코어0에서 부르는 algo 함수의 배치 (CLAUDE.md 규칙 5, 명세 §3.1).
 * 펌웨어 빌드(CANE_FW)에서는 pico-sdk의 __not_in_flash_func과 같은 섹션 ".time_critical.<이름>"으로 보낸다
 * (출처: pico-sdk 2.3.1 src/rp2_common/pico_platform_sections/include/pico/platform/sections.h 42행
 *  `#define __in_ram(group) __attribute__((section(".time_critical." group)))`, 273행 __not_in_flash_func).
 * algo는 pico-sdk 헤더를 포함하지 않으므로(규칙 13) 섹션 이름 규칙만 따른다. 호스트 빌드에서는 아무것도 하지 않는다.
 * ALGO_RAM을 붙인 함수는 firmware/ram_required.txt에도 적는다(check_ram이 인라인 여부까지 본다). */
#ifndef CANE_ALGO_RAM_H
#define CANE_ALGO_RAM_H

#if defined(CANE_FW)
#define ALGO_RAM(name) __attribute__((section(".time_critical." #name), noinline)) name
#else
#define ALGO_RAM(name) name
#endif

#endif

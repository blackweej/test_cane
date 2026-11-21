/* Pico 시각 u64 µs (명세 §2.3) — 코어0에서도 쓸 수 있는 레지스터 직접 판독.
 * pico-sdk의 time_us_64()는 hardware_timer의 플래시 함수라 코어0이 부를 수 없다(규칙 5).
 * 같은 순서(hi → lo → hi, hi가 바뀌면 다시)를 그대로 옮겼다.
 * 출처: pico-sdk 2.3.1 src/rp2_common/hardware_timer/timer.c 57–73행 timer_time_us_64(),
 *       기본 타이머는 TIMER0 (hardware/timer.h 164행 PICO_DEFAULT_TIMER 0). */
#ifndef CANE_SHARED_FW_TIME_H
#define CANE_SHARED_FW_TIME_H

#include <stdint.h>

#if defined(CANE_HOST_REPLAY)
/* 호스트 재생(host/replay): 시각은 로그 레코드에서 받으므로 fw_now_us는 쓰이지 않는다. 단일 스레드라 컴파일러 장벽이면 된다 */
static inline uint64_t fw_now_us(void) { return 0u; }
static inline void fw_dmb(void) { __asm__ volatile("" ::: "memory"); }
#else
#include "hardware/structs/timer.h"

static inline __attribute__((always_inline)) uint64_t fw_now_us(void) {
    uint32_t hi = timer0_hw->timerawh;
    uint32_t lo;
    for (;;) {
        lo = timer0_hw->timerawl;
        uint32_t next_hi = timer0_hw->timerawh;
        if (hi == next_hi) break;
        hi = next_hi;
    }
    return ((uint64_t)hi << 32) | lo;
}

/* 메모리 장벽 (명세 §3.2 "__dmb()"). SDK의 __dmb도 인라인 asm이지만 코어 간 공유 헤더는 SDK 함수에 기대지 않는다. */
static inline __attribute__((always_inline)) void fw_dmb(void) { __asm volatile("dmb" ::: "memory"); }
#endif

#endif

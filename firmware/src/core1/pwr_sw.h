/* pwr_sw — 전원 스위치와 킵얼라이브 (명세 §6.8, PWR.PINS, PWR.KEEPALIVE). 코어1.
 * S1: 초음파 LDO(GP22) 켬, Pi(GP13)·서보(GP8) 끔 고정, 킵얼라이브(GP7)는 모드와 상관없이 항상 [S1 임시].
 *   명세는 IDLE과 STOP(Pi OFF)에서만 켜라고 하지만 S1에는 mode_mgr가 없다. 1시간 셀 시험(M18 전 임시 킵얼라이브)을 위해 항상 돈다.
 *   S3에서 mode_mgr 사건으로 거른다.
 * 진동(GP27)은 건드리지 않는다: 구동은 out_arb만(I9). 리셋 기본 풀다운으로 게이트가 낮게 머문다(VERIFY: 회로의 게이트 풀다운). */
#ifndef CANE_CORE1_PWR_SW_H
#define CANE_CORE1_PWR_SW_H

#include <stdint.h>

typedef struct {
    uint32_t keepalive_pulses;
    uint64_t keepalive_on_us;
} pwr_sw_stats_t;

void pwr_sw_init(uint64_t now_us);
void pwr_sw_tick(uint64_t now_us);
void pwr_sw_get_stats(pwr_sw_stats_t *out);

#endif

/* haptic_patterns — 재생 엔진(명세 §6.7). hp_id → (켜짐, 꺼짐) 구간 열 → vib_gpio.
 *   HP_F1_ALERT: 부호 아닌 연속 리듬(VIB.F1_RHYTHM, param = x_alarm mm). 1회 길이 = 켜짐 + 꺼짐
 *   HP_F1_REMIND: 켜짐 한 번(VIB.F1_RHYTHM.on). 1회 길이 = 켜짐 + VIB.STOP
 *   그 밖(부호): haptic_table.c의 칸 열(패턴 담당 카탈로그) → VIB.SLOT 타이밍의 구간 열. 1회 길이 = 구간 합 + VIB.STOP.
 *     표에 없는 id·param은 길이 0, 진동 없음
 * 계약: 비차단, HP_F1_ALERT는 호출 즉시 GPIO를 켬, hp_stop은 즉시 끔(잔진동은 IMU.T_SETTLE이 처리), 호출자는 out_arb 하나(I9). */
#ifndef CANE_HAPTIC_HAPTIC_PATTERNS_H
#define CANE_HAPTIC_HAPTIC_PATTERNS_H

#include <stdint.h>

/* 재생 길이 [µs] (구동 전에 ACT_SPAN을 등록하려고 먼저 묻는다). 0 = 빈 패턴 */
uint32_t hp_length(int id, int32_t param);
/* 재생 시작. 길이를 돌려준다 */
uint32_t hp_play(int id, int32_t param);
void hp_stop(void);
/* 부호표 버전(CFG, config read). 표가 비어 있으면 0 */
uint16_t hp_codebook_version(void);

#endif

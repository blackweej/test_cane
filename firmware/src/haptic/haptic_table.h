/* 부호표 (명세 §6.7, VIB.CODEBOOK). 코드가 아니라 데이터다.
 * 출처: 패턴 담당 "진동 패턴 카탈로그"(2026-11-05). 부호는 칸 열 문자열('1' 진동, '0' 쉼)이고,
 * 칸을 켜짐·꺼짐 구간으로 옮기는 타이밍은 레지스트리 VIB.SLOT(임시값, 2026-11-19 사용자 지시)이 정한다. */
#ifndef CANE_HAPTIC_HAPTIC_TABLE_H
#define CANE_HAPTIC_HAPTIC_TABLE_H

#include <stdint.h>

#include "vib_gpio.h"

typedef struct {
    uint8_t id;          /* hp_id_t */
    uint8_t any_param;   /* 1 = param과 무관하게 이 부호(HP_FAULT의 고장 코드, HP_F2_DOWN의 분류 등) */
    int8_t param;        /* any_param이 0일 때 맞춰 볼 값(HP_F2_RESULT·HP_F2_LEVEL) */
    const char *bits;    /* 카탈로그 칸 열. '1'로 시작, 길이 ≤ VIB.CODE_LEN.max */
} hp_code_t;

/* 없으면 0 */
const hp_code_t *hp_table_find(int id, int32_t param);
/* 칸 열 → 구간 열 (켜짐, 꺼짐, 켜짐, …) [µs]. 칸 하나 = VIB.SLOT.on + VIB.SLOT.gap.
 *   '1' = 칸 앞 VIB.SLOT.on 동안 켜짐, 나머지 gap은 꺼짐. '0' = 칸 전체 꺼짐. 이웃한 꺼짐은 합치고, 끝의 꺼짐은 버린다.
 * 반환 구간 수. 형식이 틀리면(빈 문자열, '1'로 시작하지 않음, 0·1 밖 문자, 길이 초과, max 부족) 0 */
int hp_bits_segments(const char *bits, uint32_t *seg, int max);
uint16_t hp_table_version(void);
/* 시험용: 표 항목 수와 i번째 항목 */
int hp_table_count(void);
const hp_code_t *hp_table_at(int i);

#endif

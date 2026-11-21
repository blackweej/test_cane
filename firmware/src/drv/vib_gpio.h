/* vib_gpio — 1027 진동 모터 출력(명세 §6.7, VIB.PIN = GP27 → AO3400 저측 스위치). 켜기·끄기만, 세기는 바꿀 수 없다.
 * 구간 열(켜짐 µs, 꺼짐 µs, …)을 코어1 하드웨어 알람으로 엣지 시각에 바꾼다(20 ms 틱은 80 ms 펄스에 거칠다).
 * I9: 이 함수들은 haptic_patterns.c에서만, haptic_patterns는 out_arb.c에서만 부른다. 코어1. */
#ifndef CANE_DRV_VIB_GPIO_H
#define CANE_DRV_VIB_GPIO_H

#include <stdint.h>

#define VIB_SEG_MAX 24   /* 한 패턴의 구간 수 상한(배열 크기). 가장 긴 부호(VIB.CODE_LEN.max 칸 모두 1)의 2·max − 1 이상(haptic_table.c 정적 단언) */

/* GP27 출력 낮음, 코어1 알람 풀. 반환 1 = 성공 */
int vib_gpio_init(void);
/* seg = (켜짐, 꺼짐, 켜짐, …) [µs], 짝수 번째가 켜짐. 앞 패턴은 끊는다. 첫 켜짐은 호출 즉시 */
void vib_gpio_play(const uint32_t *seg, int n);
/* 즉시 끔, 남은 엣지 취소 */
void vib_gpio_stop(void);

#endif

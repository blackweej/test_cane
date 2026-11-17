/* 물리값 → 정수 필드 (명세 §9 머리말).
 * 배율 곱은 float, 반올림은 lroundf(가장 가까운 정수, 중간은 0에서 먼 쪽), 범위 밖은 끝값 고정 + 횟수.
 * 코어1·호스트 전용(lroundf는 libm). 코어0에서 부르지 않는다. */
#ifndef CANE_PROTO_CONV_H
#define CANE_PROTO_CONV_H

#include <stdint.h>

/* x는 유한해야 한다. 무효값(NaN 등)은 호출자가 무효 코드로 바꾼다. sat이 NULL이 아니면 고정할 때 1 올린다. */
int32_t cv_scale_round_sat(float x, float scale, int32_t lo, int32_t hi, uint32_t *sat);

#endif

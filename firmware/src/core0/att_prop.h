/* att_prop (명세 §4.3) — 자세 전파와 링버퍼. 코어0 RAM.
 * 바이어스 b̂_g는 stop_init이 정한 값을 다음 정지까지 그대로 쓴다(식 4-3). 중력 재정렬은 왼쪽 곱 q ← q_C ⊗ q, epoch++(식 4-6). */
#ifndef CANE_CORE0_ATT_PROP_H
#define CANE_CORE0_ATT_PROP_H

#include <stdint.h>

#include "quat.h"

/* 표본 하나로 q를 전파하고 링버퍼에 (t_pico, q, epoch, seq)를 쓴다. w = ω̃ [rad/s] */
void att_prop_sample(const float w[3], uint64_t t_pico_us, float dt_s);
quatf att_prop_q(void);
const float *att_prop_bias(void);
void att_prop_set_bias(const float b[3]);
/* q ← q_C ⊗ q, epoch++. 새 epoch를 돌려준다 */
uint16_t att_prop_realign(quatf qc);
uint16_t att_prop_epoch(void);

#endif

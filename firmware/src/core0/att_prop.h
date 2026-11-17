/* att_prop (명세 §4.3) — S1은 자세만: b̂_g = 0, 중력 재정렬 없음(stop_init은 S3). 코어0 RAM. */
#ifndef CANE_CORE0_ATT_PROP_H
#define CANE_CORE0_ATT_PROP_H

#include <stdint.h>

/* 표본 하나로 q를 전파하고 링버퍼에 (t_pico, q, epoch, seq)를 쓴다 */
void att_prop_sample(const int16_t gyro_raw[3], uint64_t t_pico_us, float dt_s);

#endif

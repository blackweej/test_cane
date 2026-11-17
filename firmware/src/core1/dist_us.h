/* dist_us (아래 초음파 SEN0388) · dist_usu (위 초음파 HC-SR04P) — 명세 §5.6. S1은 원시 수집: US 레코드만 남긴다.
 * 거리·상태 계산은 algo/us_decode.c(us_down_sample, us_up_sample). ptr_active는 S4(포인터)까지 0. */
#ifndef CANE_CORE1_DIST_US_H
#define CANE_CORE1_DIST_US_H

#include "us_seq.h"

void dist_us_log(const us_frame_t *f);
void dist_usu_log(const us_frame_t *f);

#endif

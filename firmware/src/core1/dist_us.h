/* dist_us (아래 초음파 SEN0388) · dist_usu (위 초음파 HC-SR04P) — 명세 §5.6. S1은 원시 수집: US 레코드만 남긴다.
 * 거리·상태 계산은 algo/us_decode.c(us_down_sample, us_up_sample). ptr_active는 S4(포인터)까지 0. */
#ifndef CANE_CORE1_DIST_US_H
#define CANE_CORE1_DIST_US_H

#include "us_decode.h"

/* t_trig = 그 채널 트리거 시각(레코드 t). 표본은 us_down_sample·us_up_sample 결과(판정 경로와 같은 값) */
void dist_us_log(uint64_t t_trig, const us_sample_t *s);
void dist_usu_log(uint64_t t_trig, const us_sample_t *s);

#endif

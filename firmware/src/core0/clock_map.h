/* clock_map (명세 §4.2) — DEN 표시 표본 ↔ DEN 펄스 Pico 시각, 식 4-1, 실제 ODR. 코어0 RAM. */
#ifndef CANE_CORE0_CLOCK_MAP_H
#define CANE_CORE0_CLOCK_MAP_H

#include <stdint.h>

/* 코어1이 보낸 DEN 펄스 시각을 받는다(den_q를 비울 때) */
void clock_map_pulse(uint64_t t_pico_us);
/* DEN 표시가 새로 선 표본(앞 표본은 표시 없음). t_read = 그 표본이 든 FIFO 판독 시작 */
void clock_map_den_sample(uint64_t t_imu_us, uint64_t t_read_us);
/* 실제 ODR 추정용 표본 계수 */
void clock_map_count_sample(void);
/* 식 4-1. 반환 0 = 아직 맞춘 모델이 없음 */
int clock_map_time(uint64_t t_imu_us, uint64_t *t_pico_us);
/* att_prop의 Δt [s]: 실제 ODR의 역수, 추정이 없거나 범위 밖이면 1/IMU.ODR */
float clock_map_dt(void);

#endif

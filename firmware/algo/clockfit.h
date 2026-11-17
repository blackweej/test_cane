/* 시계 대응 (명세 §4.2, 식 4-1). DEN 표시 표본마다 (t_imu, t_pico) 쌍 하나.
 *
 *   (식 4-1)  t_pico = a + (1 + β_clk) · t_imu
 *
 * 수치 안정: 창 첫 쌍을 원점(imu0, pico0)으로 빼고, 차 d = (t_pico − pico0) − (t_imu − imu0)를
 * x = t_imu − imu0에 대해 맞춘다(d = b + β·x). 1 + β를 float 하나로 들면 1 근처 간격 1.2e-7 때문에 10 s에 1.2 µs,
 * 1시간이면 수백 µs가 뭉개지므로 β만 float로 둔다. 원점 차는 정수로 더한다.
 * 코어0 전용 제약: 64비트 나눗셈·int64↔float 변환은 libgcc 함수(플래시)라 쓰지 않는다. 원점 차는 int32로 다루고
 * 넘으면(±2^31 µs ≈ 35분) 실패로 돌려준다. 실제 ODR 추정(같은 창의 표본 수 ÷ Pico 시간)도 여기서 낸다.
 * 순수 C11(규칙 13), ALGO_RAM(규칙 5). */
#ifndef CANE_ALGO_CLOCKFIT_H
#define CANE_ALGO_CLOCKFIT_H

#include <stdint.h>

typedef struct {
    uint64_t imu0_us, pico0_us;  /* 원점 */
    float b_us;                  /* x = 0에서의 차 */
    float beta;                  /* β_clk */
    float rms_us, max_us;        /* 잔차 RMS·최대(절댓값) */
    uint16_t n;                  /* 맞춘 쌍 수 */
    uint8_t valid;
} clk_model_t;

/* n ≥ 2 쌍으로 맞춘다. t_imu는 오름차순이고 서로 달라야 한다. 반환 1 = 성공, 0 = 쌍 부족·범위 초과(m은 그대로). */
int clk_fit(const uint64_t *t_imu_us, const uint64_t *t_pico_us, int n, clk_model_t *m);

/* 식 4-1 적용. 반환 1 = 성공, 0 = 모델 무효이거나 원점 차가 int32 밖 */
int clk_map(const clk_model_t *m, uint64_t t_imu_us, uint64_t *t_pico_us);

/* 실제 출력률 [Hz] = (표본 수 − 1) ÷ (마지막 − 첫 Pico 시각). span = 0이면 0 */
float clk_rate_hz(uint32_t samples, uint64_t t_first_pico_us, uint64_t t_last_pico_us);

#endif

/* 가속도 보정 적용 (명세 §4.1, 식 8-1의 역). 순수 C11(규칙 13). 코어0이 표본마다 부르므로 헤더 안에 펼친다(RAM 함수 안으로 들어간다).
 *   (식 8-1)  f̂ᵢ = (fᵢ − oᵢ)/kᵢ
 * 영점 o와 배율 k는 칩 축이고 이 장치(IMU 보드) 하나의 값이다. 지금은 레지스트리 CAL.ACC_O·CAL.ACC_K(임시)를 쓴다.
 * VERIFY: 보정 레코드(명세 §7.1)가 생기면 그 값이 이것을 대신하고 다음 STILL부터 적용한다(세션 4) */
#ifndef CANE_ALGO_ACC_CAL_H
#define CANE_ALGO_ACC_CAL_H

#include <stdint.h>

#include "params.h"

/* COMMIT 검사(명세 §8)와 같은 범위: |oᵢ| ≤ CAL.ACC_O_MAX, kᵢ ∈ CAL.ACC_K_RANGE */
#define ACC_O_OK(o) ((o) <= P_CAL_ACC_O_MAX * (float)G_STD && (o) >= -P_CAL_ACC_O_MAX * (float)G_STD)   /* CAL.ACC_O_MAX 단위 g */
#define ACC_K_OK(k) ((k) >= P_CAL_ACC_K_RANGE_MIN && (k) <= P_CAL_ACC_K_RANGE_MAX)
_Static_assert(ACC_O_OK(P_CAL_ACC_O_X_SI) && ACC_O_OK(P_CAL_ACC_O_Y_SI) && ACC_O_OK(P_CAL_ACC_O_Z_SI), "CAL.ACC_O ≤ CAL.ACC_O_MAX");
_Static_assert(ACC_K_OK(P_CAL_ACC_K_X) && ACC_K_OK(P_CAL_ACC_K_Y) && ACC_K_OK(P_CAL_ACC_K_Z), "CAL.ACC_K ∈ CAL.ACC_K_RANGE");

/* 원시값 → 보정한 비력 [m/s²]. 나눗셈 대신 배율을 미리 나눈다(상수식) */
static inline void acc_cal_apply(const int16_t raw[3], float f[3]) {
    f[0] = ((float)raw[0] * P_IMU_SENS_XL_SI - P_CAL_ACC_O_X_SI) * (1.0f / P_CAL_ACC_K_X);
    f[1] = ((float)raw[1] * P_IMU_SENS_XL_SI - P_CAL_ACC_O_Y_SI) * (1.0f / P_CAL_ACC_K_Y);
    f[2] = ((float)raw[2] * P_IMU_SENS_XL_SI - P_CAL_ACC_O_Z_SI) * (1.0f / P_CAL_ACC_K_Z);
}

#endif

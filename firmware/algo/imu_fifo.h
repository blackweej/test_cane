/* ISM330DHCX FIFO 낱말 해석 (명세 §4.1 imu_drv). 순수 C11(규칙 13), 코어0에서 돈다(ALGO_RAM).
 *
 * FIFO 낱말 하나 = 태그 1 B + 데이터 6 B (FIFO_DATA_OUT_TAG 0x78, X_L 0x79 … Z_H 0x7E).
 * 태그 바이트: bit0 tag_parity, bit2:1 tag_cnt, bit7:3 tag_sensor
 *   (출처: ST ism330dhcx-pid 7b99561 ism330dhcx_reg.h ism330dhcx_fifo_data_out_tag_t, 리틀 엔디언 비트필드 순서).
 * tag_sensor: 0x01 GYRO_NC, 0x02 XL_NC, 0x04 TIMESTAMP, 0x05 CFG_CHANGE (같은 헤더 ism330dhcx_fifo_tag_t).
 * 같은 tag_cnt의 자이로·가속도 낱말을 한 표본으로 묶는다. 타임스탬프 낱말의 데이터 앞 4 B를 칩 시각 u32로 읽는다
 * (ST AN5398 Rev 3 표 80: X_L…Y_H = TIMESTAMP[31:0]. 뒤 2 B는 BDR_SHUB·BDR_XL·BDR_GY 메타 정보라 쓰지 않는다).
 * DEN: CTRL9_XL den_z = 1, den_xl_g = STAMP_IN_GY_DATA이면 DEN 값이 자이로 Z의 LSB에 실린다
 *   (같은 헤더 ism330dhcx_den_mark_axis_z_set 주석 "DEN value stored in LSB of Z-axis"). 그 LSB를 flags bit0로 옮긴다.
 *   원시값은 그대로 남긴다(LSB가 DEN이므로 자이로 Z 분해능이 1 LSB 준다는 점은 S0 M7-0과 같이 볼 것).
 * 같은 tag_cnt 안에 타임스탬프 낱말이 없으면 직전 칩 시각을 쓰고 IMU_FIFO_TS_STALE을 단다. */
#ifndef CANE_ALGO_IMU_FIFO_H
#define CANE_ALGO_IMU_FIFO_H

#include <stdint.h>

#define IMU_FIFO_WORD_LEN 7
#define IMU_TAG_GYRO 0x01u
#define IMU_TAG_XL 0x02u
#define IMU_TAG_TS 0x04u
#define IMU_TAG_CFG_CHANGE 0x05u

#define IMU_FIFO_DEN 0x01u        /* = LOG_IMU_FLAG_DEN */
#define IMU_FIFO_TS_STALE 0x02u   /* [제안, S1] 이 표본의 tag_cnt에 타임스탬프 낱말이 없었다 */

typedef struct {
    int16_t gyro[3], accel[3];
    uint32_t chip_ts;
    uint8_t flags;
} imu_raw_t;

typedef struct {
    int16_t gyro[3], accel[3];
    uint32_t ts;
    uint8_t cnt, have_g, have_xl, have_ts, open;
    uint32_t last_ts;
    uint8_t have_last_ts;
    uint32_t n_cfg_change, n_unknown, n_orphan;   /* 짝이 맞지 않아 버린 낱말 수 */
} imu_fifo_state_t;

void imu_fifo_init(imu_fifo_state_t *s);
/* 낱말 하나를 넣는다. 표본이 하나 완성되면 *out을 채우고 1. */
int imu_fifo_push(imu_fifo_state_t *s, const uint8_t word[IMU_FIFO_WORD_LEN], imu_raw_t *out);

#endif

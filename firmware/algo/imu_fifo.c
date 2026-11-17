#include "imu_fifo.h"

#include "algo_ram.h"

#define TAG_SENSOR_SHIFT 3
#define TAG_CNT_SHIFT 1
#define TAG_CNT_MASK 0x3u

static int16_t ALGO_RAM(rd16)(const uint8_t *p) { return (int16_t)(uint16_t)(p[0] | (p[1] << 8)); }

void ALGO_RAM(imu_fifo_init)(imu_fifo_state_t *s) {
    uint8_t *p = (uint8_t *)s;
    for (unsigned i = 0; i < sizeof *s; i++) p[i] = 0;
}

static int ALGO_RAM(emit)(imu_fifo_state_t *s, imu_raw_t *out) {
    int ok = s->open && s->have_g && s->have_xl;
    if (s->have_ts) {  /* 짝이 맞지 않은 슬롯의 타임스탬프도 칩 시각으로는 유효하다 */
        s->last_ts = s->ts;
        s->have_last_ts = 1;
    }
    if (ok) {
        for (int i = 0; i < 3; i++) {
            out->gyro[i] = s->gyro[i];
            out->accel[i] = s->accel[i];
        }
        out->flags = (uint8_t)((uint16_t)s->gyro[2] & IMU_FIFO_DEN);
        out->chip_ts = s->last_ts;
        if (!s->have_ts) out->flags |= IMU_FIFO_TS_STALE;
    } else if (s->open && (s->have_g || s->have_xl)) {
        s->n_orphan++;
    }
    s->open = s->have_g = s->have_xl = s->have_ts = 0;
    return ok;
}

int ALGO_RAM(imu_fifo_push)(imu_fifo_state_t *s, const uint8_t word[IMU_FIFO_WORD_LEN], imu_raw_t *out) {
    const uint8_t sensor = (uint8_t)(word[0] >> TAG_SENSOR_SHIFT);
    const uint8_t cnt = (uint8_t)((word[0] >> TAG_CNT_SHIFT) & TAG_CNT_MASK);
    const uint8_t *d = word + 1;
    if (sensor == IMU_TAG_CFG_CHANGE) {
        s->n_cfg_change++;
        return 0;
    }
    if (sensor != IMU_TAG_GYRO && sensor != IMU_TAG_XL && sensor != IMU_TAG_TS) {
        s->n_unknown++;
        return 0;
    }
    int done = 0;
    if (s->open && cnt != s->cnt) done = emit(s, out);
    if (!s->open) {
        s->open = 1;
        s->cnt = cnt;
    }
    if (sensor == IMU_TAG_GYRO) {
        if (s->have_g) s->n_orphan++;
        for (int i = 0; i < 3; i++) s->gyro[i] = rd16(d + 2 * i);
        s->have_g = 1;
    } else if (sensor == IMU_TAG_XL) {
        if (s->have_xl) s->n_orphan++;
        for (int i = 0; i < 3; i++) s->accel[i] = rd16(d + 2 * i);
        s->have_xl = 1;
    } else {
        s->ts = (uint32_t)d[0] | ((uint32_t)d[1] << 8) | ((uint32_t)d[2] << 16) | ((uint32_t)d[3] << 24);
        s->have_ts = 1;
    }
    /* 셋(또는 타임스탬프 없는 둘)이 다 차면 다음 tag_cnt를 기다리지 않고 바로 낸다(지연을 줄임) */
    if (!done && s->have_g && s->have_xl && s->have_ts) done = emit(s, out);
    return done;
}

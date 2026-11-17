/* VL53L8CX ULD 플랫폼 구현 (코어1). I²C는 pico-sdk hardware_i2c.
 * 레지스터 주소는 16비트 빅 엔디언으로 먼저 보낸다(ULD 규약, X-CUBE-TOF1 BSP의 Write/Read와 같음).
 * WrMulti: ULD는 펌웨어를 0x8000 B 단위로 쓴다(vl53l8cx_api.c). 큰 임시 버퍼 없이 i2c_write_burst_blocking으로 주소 2 B를
 *   보낸 뒤(정지·재시작 없음, pico-sdk 2.3.1 hardware/i2c.h 352–364행) 같은 전송으로 데이터를 잇는다. VERIFY: 실기에서 첫 init 성공.
 * SwapBuffer: X-CUBE-TOF1 porting/platform.c의 구현 그대로(4 B씩 바이트 순서 뒤집기). */
#include "platform.h"

#include "hardware/i2c.h"
#include "params.h"
#include "pico/time.h"

#if P_TOF_PINS_I2C_INST == 0
#define TOF_I2C i2c0
#else
#define TOF_I2C i2c1
#endif
#define REG_LEN 2
#define BYTE_SHIFT 8
#define ADDR_7BIT(a) ((uint8_t)((a) >> 1))
#define I2C_FAIL 255u   /* ULD VL53L8CX_STATUS_ERROR */

static int put_reg(VL53L8CX_Platform *p, uint16_t reg, int burst) {
    uint8_t r[REG_LEN] = {(uint8_t)(reg >> BYTE_SHIFT), (uint8_t)reg};
    int n = burst ? i2c_write_burst_blocking(TOF_I2C, ADDR_7BIT(p->address), r, REG_LEN)
                  : i2c_write_blocking(TOF_I2C, ADDR_7BIT(p->address), r, REG_LEN, true);
    return n == REG_LEN;
}

uint8_t VL53L8CX_RdMulti(VL53L8CX_Platform *p, uint16_t reg, uint8_t *v, uint32_t size) {
    if (!put_reg(p, reg, 0)) return I2C_FAIL;
    int n = i2c_read_blocking(TOF_I2C, ADDR_7BIT(p->address), v, size, false);
    return n == (int)size ? 0 : I2C_FAIL;
}

uint8_t VL53L8CX_WrMulti(VL53L8CX_Platform *p, uint16_t reg, uint8_t *v, uint32_t size) {
    if (!put_reg(p, reg, 1)) return I2C_FAIL;
    int n = i2c_write_blocking(TOF_I2C, ADDR_7BIT(p->address), v, size, false);
    return n == (int)size ? 0 : I2C_FAIL;
}

uint8_t VL53L8CX_RdByte(VL53L8CX_Platform *p, uint16_t reg, uint8_t *v) { return VL53L8CX_RdMulti(p, reg, v, 1); }

uint8_t VL53L8CX_WrByte(VL53L8CX_Platform *p, uint16_t reg, uint8_t v) { return VL53L8CX_WrMulti(p, reg, &v, 1); }

void VL53L8CX_SwapBuffer(uint8_t *buffer, uint16_t size) {
    for (uint32_t i = 0; i + 3u < size; i += 4u) {
        uint32_t tmp = ((uint32_t)buffer[i] << 24) | ((uint32_t)buffer[i + 1] << 16) | ((uint32_t)buffer[i + 2] << 8) |
                       (uint32_t)buffer[i + 3];
        memcpy(&buffer[i], &tmp, 4);
    }
}

uint8_t VL53L8CX_WaitMs(VL53L8CX_Platform *p, uint32_t ms) {
    (void)p;
    sleep_ms(ms);  /* 기본 알람 풀을 껐으므로 바쁜 대기(pico_time time.c 500–515행) */
    return 0;
}

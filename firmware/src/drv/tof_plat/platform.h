/* VL53L8CX ULD 플랫폼 계층 (명세 §5.6). ULD 설계상 사용자가 채우는 파일이다(third_party/vl53l8cx_uld/VENDOR.md).
 * 함수 목록과 원형은 ULD 2.0.0이 부르는 것과 같다: VL53L8CX_RdByte, WrByte, RdMulti, WrMulti, SwapBuffer, WaitMs
 * (vl53l8cx_api.c가 부르는 플랫폼 함수를 grep으로 확인, X-CUBE-TOF1 porting/platform.h의 원형).
 * I²C1 1 MHz(TOF.I2C_HZ), 주소는 ULD 기본 VL53L8CX_DEFAULT_I2C_ADDRESS(0x52, 8비트 표기) → SDK에는 7비트(>> 1)로 준다
 * (VL53L8CX 데이터시트 I²C 절: "device 8-bit address of 0x52", 쓰기 0x52·읽기 0x53). */
#ifndef _PLATFORM_H_
#define _PLATFORM_H_
#pragma once

#include <stdint.h>
#include <string.h>

typedef struct {
    uint16_t address;  /* ULD가 p_dev->platform.address에 기본 주소를 넣는다(api.c) */
} VL53L8CX_Platform;

/* 목표물은 존마다 하나 */
#define VL53L8CX_NB_TARGET_PER_ZONE (1U)

/* 출력은 거리·sigma·상태만 (명세 §5.6 "나머지 출력은 ULD 매크로로 끔"). 매크로 이름은 ULD 2.0.0 vl53l8cx_api.h의
 * #ifndef 이름과 같다. 판독 바이트가 줄어 TOF.READ_T가 짧아진다. */
#define VL53L8CX_DISABLE_AMBIENT_PER_SPAD
#define VL53L8CX_DISABLE_NB_SPADS_ENABLED
#define VL53L8CX_DISABLE_NB_TARGET_DETECTED
#define VL53L8CX_DISABLE_SIGNAL_PER_SPAD
#define VL53L8CX_DISABLE_REFLECTANCE_PERCENT
#define VL53L8CX_DISABLE_MOTION_INDICATOR

uint8_t VL53L8CX_RdByte(VL53L8CX_Platform *p_platform, uint16_t RegisterAdress, uint8_t *p_value);
uint8_t VL53L8CX_WrByte(VL53L8CX_Platform *p_platform, uint16_t RegisterAdress, uint8_t value);
uint8_t VL53L8CX_RdMulti(VL53L8CX_Platform *p_platform, uint16_t RegisterAdress, uint8_t *p_values, uint32_t size);
uint8_t VL53L8CX_WrMulti(VL53L8CX_Platform *p_platform, uint16_t RegisterAdress, uint8_t *p_values, uint32_t size);
void VL53L8CX_SwapBuffer(uint8_t *buffer, uint16_t size);
uint8_t VL53L8CX_WaitMs(VL53L8CX_Platform *p_platform, uint32_t TimeMs);

#endif

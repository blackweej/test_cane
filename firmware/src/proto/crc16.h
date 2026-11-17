/* CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, 반사 없음, xorout 0 (명세 §9). "123456789" → 0x29B1. */
#ifndef CANE_PROTO_CRC16_H
#define CANE_PROTO_CRC16_H

#include <stddef.h>
#include <stdint.h>

#define CRC16_INIT 0xFFFFu

uint16_t crc16_ccitt_false(const uint8_t *data, size_t len);
uint16_t crc16_ccitt_false_update(uint16_t crc, const uint8_t *data, size_t len);

#endif

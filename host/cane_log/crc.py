"""CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, 반사 없음, xorout 0 (명세 §9, 기준 "123456789" → 0x29B1)."""
from __future__ import annotations

_POLY = 0x1021
_INIT = 0xFFFF


def _table():
    t = []
    for i in range(256):
        c = i << 8
        for _ in range(8):
            c = ((c << 1) ^ _POLY) if (c & 0x8000) else (c << 1)
            c &= 0xFFFF
        t.append(c)
    return t


_T = _table()


def crc16_ccitt_false(data: bytes, crc: int = _INIT) -> int:
    for b in data:
        crc = ((crc << 8) & 0xFFFF) ^ _T[((crc >> 8) ^ b) & 0xFF]
    return crc

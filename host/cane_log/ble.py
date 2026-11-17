"""BLE GATT 페이로드 (명세 §9.3, §9.4). 펌웨어 firmware/src/proto/ble_codec.c, events.c와 같은 바이트.

앱과 합의 항목(CANE_CONTRACT_*)은 기본값(켬)만 구현한다. 끈 경우의 동작은 C 쪽에만 있다.
"""
from __future__ import annotations

import math
import struct
from dataclasses import dataclass

from .conv import Saturation, scale_round_sat


class DecodeError(ValueError):
    pass


U16_INVALID = 0xFFFF
U8_INVALID = 0xFF
DECI_DEG_MAX = 3599          # 0.1° 방위 필드의 최댓값(§9.3: 0–3599)
U8_CAPPED_MAX = 254          # σ_χ, accuracy 상한(§9.3)

NAV_STATE_IDLE, NAV_STATE_NAV, NAV_STATE_GPS_POOR, NAV_STATE_ARRIVING, NAV_STATE_OFF_ROUTE = range(5)

NAV_INPUT_LEN = 12
NAV_STATUS_LEN = 5           # CANE_CONTRACT_NAV_STATUS_SEQ_ECHO 켬
F3_RESULT_LEN = 7
EVENT_HEADER_LEN = 6
EVENT_CONTENT_MAX = 12

# 사건 코드 (§9.4)
EVT_F1_ON = 0x01
EVT_F1_OFF = 0x02
EVT_F2_PREVIEW = 0x10
EVT_F2_UNAVAIL = 0x11
EVT_F2_AVAIL = 0x12
EVT_F2_STATUS = 0x13
EVT_FAULT = 0x20
EVT_BATTERY = 0x30
EVT_MODE = 0x40
EVT_HINT = 0x41

LEVEL_NONE = -128            # 기준 비교 없음 (0x80)
STATUS_OK = 0
STATUS_MAX = 7               # 0 OK … 7 OFF_AXIS (§9.2)


def _u16_field(x, scale, hi, sat):
    if x is None or (isinstance(x, float) and not math.isfinite(x)):
        return U16_INVALID
    return scale_round_sat(x, scale, 0, hi, sat)


def _u8_capped(x, sat):
    if x is None or (isinstance(x, float) and not math.isfinite(x)):
        return U8_INVALID
    return scale_round_sat(x, 1.0, 0, U8_CAPPED_MAX, sat)


# ───────────── nav_input (앱 → 지팡이, 12 B) ─────────────

@dataclass(frozen=True)
class NavInput:
    theta_target_x10: int | None
    remaining_m: int | None
    nav_state: int
    chi_x10: int | None
    speed_cmps: int | None
    sigma_chi_deg: int | None
    accuracy_m: int | None
    seq: int


def encode_nav_input(theta_target_deg, remaining_m, nav_state, chi_deg, speed_mps,
                     sigma_chi_deg, accuracy_m, seq, sat: Saturation | None = None) -> bytes:
    """앱 쪽 인코더(시험·시뮬레이션용). None은 무효 코드."""
    return struct.pack(
        "<HHBHHBBB",
        _u16_field(theta_target_deg, 10.0, DECI_DEG_MAX, sat),
        _u16_field(remaining_m, 1.0, U16_INVALID - 1, sat),
        nav_state,
        _u16_field(chi_deg, 10.0, DECI_DEG_MAX, sat),
        _u16_field(speed_mps, 100.0, U16_INVALID - 1, sat),
        _u8_capped(sigma_chi_deg, sat),
        _u8_capped(accuracy_m, sat),
        seq & 0xFF,
    )


def decode_nav_input(b: bytes) -> NavInput:
    """펌웨어 규칙(§9.3): 범위 밖은 무효, 모르는 nav_state는 0."""
    if len(b) != NAV_INPUT_LEN:
        raise DecodeError(f"nav_input 길이 {len(b)} ≠ {NAV_INPUT_LEN}")
    th, rem, st, chi, spd, sig, acc, seq = struct.unpack("<HHBHHBBB", b)
    return NavInput(
        theta_target_x10=None if th > DECI_DEG_MAX else th,
        remaining_m=None if rem == U16_INVALID else rem,
        nav_state=st if st <= NAV_STATE_OFF_ROUTE else NAV_STATE_IDLE,
        chi_x10=None if chi > DECI_DEG_MAX else chi,
        speed_cmps=None if spd == U16_INVALID else spd,
        sigma_chi_deg=None if sig == U8_INVALID else sig,
        accuracy_m=None if acc == U8_INVALID else acc,
        seq=seq,
    )


# ───────────── nav_status (지팡이 → 앱, 5 B) ─────────────

def encode_nav_status(cane_heading_deg, offset_valid, f3_state, last_nav_input_seq,
                      sat: Saturation | None = None) -> bytes:
    return struct.pack("<HBBB", _u16_field(cane_heading_deg, 10.0, DECI_DEG_MAX, sat),
                       offset_valid, f3_state, last_nav_input_seq & 0xFF)


# ───────────── event (지팡이 → 앱) ─────────────

def encode_event(code: int, pico_ms: int, content: bytes) -> bytes:
    if len(content) > EVENT_CONTENT_MAX:
        raise ValueError("사건 내용은 12 B 이하")
    return struct.pack("<BBI", code, len(content), pico_ms & 0xFFFFFFFF) + content


def encode_event_f1_on(pico_ms: int, distance_mm: int, channel_bits: int) -> bytes:
    return encode_event(EVT_F1_ON, pico_ms, struct.pack("<HB", distance_mm, channel_bits))


def encode_event_f2_status(pico_ms: int, stage: int) -> bytes:
    return encode_event(EVT_F2_STATUS, pico_ms, bytes([stage]))


def encode_event_fault(pico_ms: int, fault: int) -> bytes:
    return encode_event(EVT_FAULT, pico_ms, bytes([fault]))


# ───────────── f3_result v3 (7 B) ─────────────

@dataclass(frozen=True)
class F3Result:
    req_id: int
    status: int
    direction: int
    uniformity: int
    level: int
    n: int
    calib_id: int


def encode_f3_result(req_id, status, direction, uniformity, level, n, calib_id) -> bytes:
    """상태 ≠ OK면 상태만 의미 있고 나머지는 0, 비교 단계는 −128(§9.3)."""
    if not 0 <= status <= STATUS_MAX:
        raise ValueError("status 범위")
    if status != STATUS_OK:
        direction, uniformity, level, n = 0, 0, LEVEL_NONE, 0
    return struct.pack("<BBbBbBB", req_id & 0xFF, status, direction, uniformity, level, n, calib_id & 0xFF)


def decode_f3_result(b: bytes) -> F3Result:
    if len(b) != F3_RESULT_LEN:
        raise DecodeError(f"f3_result 길이 {len(b)} ≠ {F3_RESULT_LEN}")
    r = F3Result(*struct.unpack("<BBbBbBB", b))
    if r.status > STATUS_MAX:
        raise DecodeError("상태 범위 밖")
    if r.direction not in (-1, 0, 1):
        raise DecodeError("방향 범위 밖")
    if r.uniformity > 2:
        raise DecodeError("균일성 범위 밖")
    if not (-2 <= r.level <= 2 or r.level == LEVEL_NONE):
        raise DecodeError("비교 단계 범위 밖")
    if r.status != STATUS_OK and (r.direction, r.uniformity, r.level, r.n) != (0, 0, LEVEL_NONE, 0):
        raise DecodeError("상태 ≠ OK인데 나머지 필드가 비어 있지 않다")
    return r

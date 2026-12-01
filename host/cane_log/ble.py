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


def encode_event_f2_preview(pico_ms: int, kind: int, edge_mm: int, depth_mm: int) -> bytes:
    """0x10: 분류 u8 (1 상승, 2 하강, 3 낙차) · 가장자리 거리 mm u16 · 깊이 mm i16"""
    return encode_event(EVT_F2_PREVIEW, pico_ms, struct.pack("<BHh", kind, edge_mm, depth_mm))


def encode_event_mode(pico_ms: int, mode: int) -> bytes:
    """0x40: 0 BOOT, 1 STOP, 2 WALK, 3 IDLE, 4 ARM, 5 MEAS"""
    return encode_event(EVT_MODE, pico_ms, bytes([mode]))


HINT_COLD, HINT_PAIR_WINDOW = 1, 2


def encode_event_hint(pico_ms: int, hint: int) -> bytes:
    """0x41 (CANE_CONTRACT_HINT 켬): 1 잠시 멈춰 주세요(COLD), 2 페어링 창 열림"""
    return encode_event(EVT_HINT, pico_ms, bytes([hint]))


# ───────────── TLV (config 0401, metrics 0203) ─────────────

TLV_HEADER_LEN = 2


def tlv_put(t: int, value: bytes) -> bytes:
    if len(value) > 0xFF:
        raise ValueError("TLV 값 > 255 B")
    return bytes([t, len(value)]) + bytes(value)


def tlv_items(b: bytes) -> list[tuple[int, bytes]]:
    """TLV 열 → [(종류, 값)]. 길이가 넘치면 DecodeError"""
    out, i = [], 0
    while i < len(b):
        if i + TLV_HEADER_LEN > len(b) or i + TLV_HEADER_LEN + b[i + 1] > len(b):
            raise DecodeError("TLV 길이 넘침")
        out.append((b[i], bytes(b[i + 2:i + 2 + b[i + 1]])))
        i += TLV_HEADER_LEN + b[i + 1]
    return out


CFG_H0, CFG_POINTER, CFG_CODEBOOK, CFG_OVERRIDE = 0x01, 0x02, 0x03, 0x10
CFG_OK, CFG_ERR_LEN, CFG_ERR_NOT_ALLOWED = 0, 1, 2


def check_config(b: bytes) -> int:
    """config 쓰기 검사(펌웨어 ble_config_check와 같은 규칙): 0x01 len 2, 0x02 len 1만 받는다.
    0x03 읽기 전용, 0x10 재정의는 키 해시 정의가 없어([합의]) 거부, 모르는 종류 거부."""
    i = 0
    while i < len(b):
        if i + TLV_HEADER_LEN > len(b) or i + TLV_HEADER_LEN + b[i + 1] > len(b):
            return CFG_ERR_LEN
        t, n = b[i], b[i + 1]
        if t == CFG_H0:
            if n != 2:
                return CFG_ERR_LEN
        elif t == CFG_POINTER:
            if n != 1:
                return CFG_ERR_LEN
        else:
            return CFG_ERR_NOT_ALLOWED
        i += TLV_HEADER_LEN + n
    return CFG_OK


def encode_config(h0_mm: int, pointer_on: int, codebook_version: int) -> bytes:
    """config read(펌웨어 ble_config_encode): h0_mm = 0이면 0x01 없음, 0x03은 CANE_CONTRACT_CODEBOOK_VERSION 켬"""
    out = b""
    if h0_mm:
        out += tlv_put(CFG_H0, struct.pack("<H", h0_mm))
    out += tlv_put(CFG_POINTER, bytes([1 if pointer_on else 0]))
    out += tlv_put(CFG_CODEBOOK, struct.pack("<H", codebook_version))
    return out


MET_POSE_DROP, MET_CLK_RMS, MET_NORMAL, MET_F1, MET_F2_UNAVAIL, MET_PI_BOOT, MET_SERVO_DUTY = range(1, 8)
MET_NAV_MISSED, MET_PTR_STALL, MET_PTR_SLIP, MET_USU_ECHO, MET_F2_STATUS, MET_RESETS = range(8, 14)
MET_PI_POWER, MET_PTR_DEFER = 0x0E, 0x0F
MET_F2_DIRS = (-1, 0, 1)
MET_F2_STATES = STATUS_MAX + 1

# metrics 필드 순서(펌웨어 ble_metrics_t, 시험 하네스 인자 순서와 같다)
METRICS_FIELDS = ("pose_drop_pm", "clk_rms_us", "normal_us_pct", "normal_tof_pct", "f1_count", "f1_mean_ms",
                  "f2_unavail_pct", "f2_unavail_alerts", "pi_boots", "pi_false_boots", "servo_duty_pm",
                  "nav_missed", "ptr_stall", "ptr_slip", "usu_echo_pct")


def encode_metrics(m: dict) -> bytes:
    """metrics TLV(펌웨어 ble_metrics_encode, CANE_CONTRACT_METRICS_EXT 켬). m의 키가 있는 항목만 싣는다.
    m["f2_status"] = {방향: [상태 0–7 횟수 8개]}(방향 −1, 0, +1 순으로 싣는다), 값이 없는 키는 싣지 않는다."""
    def has(*ks):
        return all(k in m for k in ks)
    out = b""
    if has("pose_drop_pm"):
        out += tlv_put(MET_POSE_DROP, struct.pack("<H", m["pose_drop_pm"]))
    if has("clk_rms_us"):
        out += tlv_put(MET_CLK_RMS, struct.pack("<H", m["clk_rms_us"]))
    if has("normal_us_pct", "normal_tof_pct"):
        out += tlv_put(MET_NORMAL, bytes([m["normal_us_pct"], m["normal_tof_pct"]]))
    if has("f1_count", "f1_mean_ms"):
        out += tlv_put(MET_F1, struct.pack("<HH", m["f1_count"], m["f1_mean_ms"]))
    if has("f2_unavail_pct", "f2_unavail_alerts"):
        out += tlv_put(MET_F2_UNAVAIL, struct.pack("<BH", m["f2_unavail_pct"], m["f2_unavail_alerts"]))
    if has("pi_boots", "pi_false_boots"):
        out += tlv_put(MET_PI_BOOT, struct.pack("<HH", m["pi_boots"], m["pi_false_boots"]))
    for t, key in ((MET_SERVO_DUTY, "servo_duty_pm"), (MET_NAV_MISSED, "nav_missed"), (MET_PTR_STALL, "ptr_stall"),
                   (MET_PTR_SLIP, "ptr_slip")):
        if has(key):
            out += tlv_put(t, struct.pack("<H", m[key]))
    if has("usu_echo_pct"):
        out += tlv_put(MET_USU_ECHO, bytes([m["usu_echo_pct"]]))
    for d in MET_F2_DIRS:
        row = (m.get("f2_status") or {}).get(d)
        if row is not None:
            if len(row) != MET_F2_STATES:
                raise ValueError("0x0C 행은 상태 8개")
            out += tlv_put(MET_F2_STATUS, struct.pack("<b", d) + bytes(min(int(x), 0xFF) for x in row))
    if has("resets"):
        out += tlv_put(MET_RESETS, struct.pack("<H", m["resets"]))
    if has("pi_power"):
        out += tlv_put(MET_PI_POWER, bytes([m["pi_power"]]))
    if has("ptr_defer"):
        out += tlv_put(MET_PTR_DEFER, struct.pack("<H", m["ptr_defer"]))
    return out


# ───────────── Reference 서비스 0300 (§9.3 [합의], §6.6) ─────────────

REG_ARM_LEN = 1
REF_SYNC_HEADER_LEN = 6
REF_ID_MAX = 16
SYNC_ACK_LEN = 3
SYNC_ACK_APPLIED, SYNC_ACK_SAVED, SYNC_ACK_MISSING, SYNC_ACK_JSON, SYNC_ACK_TOO_BIG, SYNC_ACK_FLASH, SYNC_ACK_SAME = range(7)
REG_WARN_SD, REG_WARN_FIRST_FROM_IMU, REG_WARN_SEVERE = 1 << 0, 1 << 1, 1 << 2
CH_REG_ARM, CH_REF_SYNC, CH_REF_SELECT = 0x0301, 0x0303, 0x0304


def encode_reg_candidate(median_0p1mm: int, sd_0p1mm: int, risers_0p1mm, warn: int) -> bytes:
    """reg_candidate(펌웨어 reg_candidate_encode): 중앙값·표준편차 u16, n u8, 단차 u16 × n, 경고 비트 u8"""
    risers = list(risers_0p1mm)
    return (struct.pack("<HHB", median_0p1mm, sd_0p1mm, len(risers)) + b"".join(struct.pack("<H", h) for h in risers)
            + bytes([warn]))


def encode_sync_ack(version: int, status: int) -> bytes:
    """sync_ack(CANE_CONTRACT_SYNC_ACK_PENDING 켬): 적용 버전 u16 · 상태 u8"""
    return struct.pack("<HB", version & 0xFFFF, status)


@dataclass(frozen=True)
class RefSyncChunk:
    version: int
    offset: int
    total: int
    data: bytes


def encode_ref_sync_chunk(version: int, offset: int, total: int, data: bytes) -> bytes:
    """앱 쪽 인코더(시험·시뮬레이션용)"""
    return struct.pack("<HHH", version, offset, total) + bytes(data)


def decode_ref_sync_chunk(b: bytes) -> RefSyncChunk:
    if len(b) < REF_SYNC_HEADER_LEN:
        raise DecodeError(f"ref_sync 길이 {len(b)} < {REF_SYNC_HEADER_LEN}")
    v, off, tot = struct.unpack("<HHH", b[:REF_SYNC_HEADER_LEN])
    return RefSyncChunk(v, off, tot, bytes(b[REF_SYNC_HEADER_LEN:]))


def check_ref_write(ch: int, b: bytes) -> int:
    """Reference 쓰기 길이 검사(펌웨어 ble_ref_write_check): reg_arm 1 B, ref_sync ≥ 6 B, ref_select 1–16 B"""
    n = len(b)
    if ch == CH_REG_ARM:
        return CFG_OK if n == REG_ARM_LEN else CFG_ERR_LEN
    if ch == CH_REF_SYNC:
        return CFG_OK if n >= REF_SYNC_HEADER_LEN else CFG_ERR_LEN
    if ch == CH_REF_SELECT:
        return CFG_OK if 1 <= n <= REF_ID_MAX else CFG_ERR_LEN
    return CFG_OK

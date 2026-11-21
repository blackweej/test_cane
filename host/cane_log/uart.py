"""Pico–Pi UART 프레임과 페이로드 v3 (명세 §9.2). 펌웨어 firmware/src/proto/uart_frame.c와 같은 바이트.

프레임: A5 5A | type u8 | seq u8 | len u16 | payload | crc16 (CRC 범위는 type부터 payload 끝).
"""
from __future__ import annotations

import struct
from dataclasses import dataclass

from .crc import crc16_ccitt_false
from .params import params

MAGIC = b"\xA5\x5A"
HEADER_LEN = 6
CRC_LEN = 2

T_PING = 0x01
T_CAPTURE_REQ = 0x10
T_RETRY = 0x12
T_ABORT = 0x13
T_POSES = 0x14
T_HALT = 0x20
T_ACK = 0x7F
T_READY = 0x81
T_PONG = 0x82
T_CAPTURE_DONE = 0x90
T_RESULT = 0x91
T_FAIL = 0x92

SEQ_MOD = 256                  # seq u8 순환(§9.2)
CAPTURE_REQ_LEN = 28
POSE_LEN = 20
POSES_N_ALLOWED = (2, 3)       # CAP.SEQ의 노출 수(§9.2)
RESULT_HEADER_LEN = 10
STEP_LEN = 7
RESULT_STATUS_OK = 0
RESULT_STATUS_MAX = 7          # 0 OK … 7 OFF_AXIS
M_SRC_MAX = 2                  # 0 아래 초음파, 1 ToF, 2 h_ref
DIRECTIONS = (-1, 0, 1)


class FrameError(ValueError):
    pass


# ───────────── 프레임 ─────────────

def encode_frame(ftype: int, seq: int, payload: bytes) -> bytes:
    if len(payload) > params.UART_LINK_PAYLOAD_MAX:
        raise ValueError("페이로드가 UART.LINK.payload_max를 넘는다")
    body = struct.pack("<BBH", ftype, seq & 0xFF, len(payload)) + payload
    return MAGIC + body + struct.pack("<H", crc16_ccitt_false(body))


def decode_frame(b: bytes) -> tuple[int, int, bytes]:
    if len(b) < HEADER_LEN + CRC_LEN or b[:2] != MAGIC:
        raise FrameError("머리 A5 5A 없음 또는 너무 짧음")
    ftype, seq, n = struct.unpack_from("<BBH", b, 2)
    if n > params.UART_LINK_PAYLOAD_MAX:
        raise FrameError("길이가 payload_max를 넘는다")
    if len(b) != HEADER_LEN + n + CRC_LEN:
        raise FrameError(f"프레임 길이 {len(b)} ≠ {HEADER_LEN + n + CRC_LEN}")
    (crc,) = struct.unpack_from("<H", b, HEADER_LEN + n)
    if crc != crc16_ccitt_false(b[2:HEADER_LEN + n]):
        raise FrameError("CRC 불일치")
    return ftype, seq, b[HEADER_LEN:HEADER_LEN + n]


def encode_ping(seq: int) -> bytes:
    return encode_frame(T_PING, seq, b"")


def encode_ack(seq: int) -> bytes:
    return encode_frame(T_ACK, seq, b"")


# ───────────── CAPTURE_REQ v3 (P→R, 28 B) ─────────────

@dataclass(frozen=True)
class CaptureReq:
    req_id: int
    g_body: tuple[float, float, float]
    m_body: tuple[float, float, float]
    m_src: int
    quality: int
    stair_hint: int


def encode_capture_req(req_id, g_body, m_body, m_src, quality, stair_hint) -> bytes:
    if not 0 <= m_src <= M_SRC_MAX or stair_hint not in DIRECTIONS:
        raise ValueError("m_src 또는 계단 방향 힌트 범위")
    return struct.pack("<B3f3fBBb", req_id & 0xFF, *g_body, *m_body, m_src, quality, stair_hint)


def decode_capture_req(p: bytes) -> CaptureReq:
    if len(p) != CAPTURE_REQ_LEN:
        raise FrameError(f"CAPTURE_REQ 길이 {len(p)} ≠ {CAPTURE_REQ_LEN}")
    v = struct.unpack("<B3f3fBBb", p)
    r = CaptureReq(v[0], tuple(v[1:4]), tuple(v[4:7]), v[7], v[8], v[9])
    if r.m_src > M_SRC_MAX:
        raise FrameError("m_src 범위 밖")
    if r.stair_hint not in DIRECTIONS:
        raise FrameError("계단 방향 힌트 범위 밖")
    return r


# ───────────── POSES (P→R) ─────────────

def encode_poses(req_id: int, exposures: list[tuple[int, tuple[float, float, float, float]]]) -> bytes:
    if len(exposures) not in POSES_N_ALLOWED:
        raise ValueError("노출 수는 2 또는 3")
    out = struct.pack("<BB", req_id & 0xFF, len(exposures))
    for t_rel_us, q in exposures:
        out += struct.pack("<I4f", t_rel_us, *q)
    return out


def decode_poses(p: bytes):
    if len(p) < 2:
        raise FrameError("POSES 너무 짧음")
    req_id, n = p[0], p[1]
    if n not in POSES_N_ALLOWED or len(p) != 2 + POSE_LEN * n:
        raise FrameError("POSES 노출 수·길이 불일치")
    ex = []
    for i in range(n):
        t, *q = struct.unpack_from("<I4f", p, 2 + POSE_LEN * i)
        ex.append((t, tuple(q)))
    return req_id, ex


# ───────────── RESULT v3 (R→P, 10 + 7·n B) ─────────────

@dataclass(frozen=True)
class Step:
    h_0p1mm: int
    w_mm: int
    sigma_h_0p01mm: int
    flags: int


@dataclass(frozen=True)
class Result:
    req_id: int
    status: int
    direction: int
    psi_0p01deg: int
    first_nosing_mm: int
    params_version: int
    steps: tuple[Step, ...]


def encode_result(req_id, status, direction, psi_0p01deg, first_nosing_mm, params_version, steps) -> bytes:
    """I15: 상태 ≠ OK면 n = 0으로 단별 필드를 비운다. 측정값으로 바꿔 내보내는 경로는 없다."""
    if not 0 <= status <= RESULT_STATUS_MAX or direction not in DIRECTIONS:
        raise ValueError("상태 또는 방향 범위")
    if status != RESULT_STATUS_OK:
        steps = ()
    if len(steps) > params.F2_STEPS_MAX:
        raise ValueError("단 수가 F2.STEPS_MAX를 넘는다")
    out = struct.pack("<BBbBhHH", req_id & 0xFF, status, direction, len(steps),
                      psi_0p01deg, first_nosing_mm, params_version)
    for s in steps:
        out += struct.pack("<hHHB", s.h_0p1mm, s.w_mm, s.sigma_h_0p01mm, s.flags)
    return out


def decode_result(p: bytes) -> Result:
    if len(p) < RESULT_HEADER_LEN:
        raise FrameError("RESULT 너무 짧음")
    req_id, status, direction, n, psi, first, pver = struct.unpack_from("<BBbBhHH", p)
    if status > RESULT_STATUS_MAX:
        raise FrameError("상태 범위 밖")
    if direction not in DIRECTIONS:
        raise FrameError("방향 범위 밖")
    if n > params.F2_STEPS_MAX:
        raise FrameError("단 수가 F2.STEPS_MAX를 넘는다")
    if len(p) != RESULT_HEADER_LEN + STEP_LEN * n:
        raise FrameError("RESULT 길이 ≠ 10 + 7·n")
    if status != RESULT_STATUS_OK and n != 0:
        raise FrameError("I15: 상태 ≠ OK인데 단별 값이 있다")
    steps = tuple(Step(*struct.unpack_from("<hHHB", p, RESULT_HEADER_LEN + STEP_LEN * i)) for i in range(n))
    return Result(req_id, status, direction, psi, first, pver, steps)


# ───────────── 짧은 페이로드 (§9.2, 세션 3) ─────────────
# ABORT 사유 [제안]: 1 움직임, 2 흔들림(수용 실패), 3 시간 초과. FAIL 사유 3 = 내부 오류
ABORT_MOVING, ABORT_SHAKE, ABORT_TIMEOUT = 1, 2, 3
FAIL_INTERNAL = 3
READY_FMT = "<HIH"


@dataclass(frozen=True)
class Ready:
    sw_version: int
    calib_id: int
    params_version: int


def encode_ready(sw_version: int, calib_id: int, params_version: int) -> bytes:
    return struct.pack(READY_FMT, sw_version, calib_id & 0xFFFFFFFF, params_version)


def decode_ready(p: bytes) -> Ready:
    if len(p) != struct.calcsize(READY_FMT):
        raise FrameError(f"READY 길이 {len(p)} ≠ 8")
    return Ready(*struct.unpack(READY_FMT, p))


def encode_req_id(req_id: int, reason: int | None = None) -> bytes:
    """RETRY·CAPTURE_DONE(req_id), ABORT·FAIL(req_id, 사유)"""
    return bytes([req_id & 0xFF]) if reason is None else bytes([req_id & 0xFF, reason & 0xFF])


def decode_req_id(p: bytes, with_reason: bool) -> tuple[int, int | None]:
    want = 2 if with_reason else 1
    if len(p) != want:
        raise FrameError(f"길이 {len(p)} ≠ {want}")
    return p[0], (p[1] if with_reason else None)


# ───────────── SI → RESULT 필드 (Pi 서비스가 쓴다, 단위 정의는 §9.2) ─────────────
H_LSB_M = 1e-4         # h_k 0.1 mm
W_LSB_M = 1e-3         # w_k mm
SIG_LSB_M = 1e-5       # σ_h,k 0.01 mm
PSI_LSB_RAD = 1.7453292519943295e-4   # 0.01° (π/18000)
X_LSB_M = 1e-3         # 첫 노징 수평거리 mm
I16_MIN, I16_MAX, U16_MAX = -(1 << 15), (1 << 15) - 1, (1 << 16) - 1


def _sat(v: float, lo: int, hi: int) -> int:
    return max(lo, min(hi, int(round(v))))


def step_from_si(h_m: float, w_m: float, sigma_m: float, flags: int) -> Step:
    return Step(_sat(h_m / H_LSB_M, I16_MIN, I16_MAX), _sat(w_m / W_LSB_M, 0, U16_MAX),
                _sat(sigma_m / SIG_LSB_M, 0, U16_MAX), int(flags) & 0xFF)


def psi_from_si(psi_rad: float) -> int:
    return _sat(psi_rad / PSI_LSB_RAD, I16_MIN, I16_MAX)


def x_from_si(x_m: float) -> int:
    return _sat(x_m / X_LSB_M, 0, U16_MAX)

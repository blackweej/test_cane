"""로그 레코드 종류와 프레임 (명세 §10.1, §10.2). 펌웨어 firmware/src/proto/log_frame.c와 같은 바이트.

레코드: t u64 | kind u8 | len u8 | payload[len].  프레임: A5 5A | 레코드 | crc16.
CRC 범위는 레코드 전체(t부터 payload 끝까지).  로그 형식 버전 2 (§10.1, 2026-11-03 결정).
"""
from __future__ import annotations

import struct
from dataclasses import dataclass

from .crc import crc16_ccitt_false

MAGIC = b"\xA5\x5A"
RECORD_HEADER_LEN = 10       # t u64 + kind u8 + len u8
CRC_LEN = 2
PAYLOAD_MAX = 255            # len이 u8

LOG_FORMAT_S0 = 1            # 예약: S0 형식(CRC가 kind부터). 지금은 읽지 않는다
LOG_FORMAT_CURRENT = 2       # 현행: CRC가 시각 포함 레코드 전체

KINDS = {
    0x01: "IMU", 0x02: "US", 0x03: "TOF", 0x04: "ACT", 0x05: "TEMP", 0x06: "PTR",
    0x10: "EVT", 0x11: "CORE", 0x12: "LABEL", 0x13: "CFG",
    0x20: "BLE_IN", 0x21: "BTN", 0x22: "UART_IN", 0x23: "ALIGN", 0x24: "DECISION",
    0x25: "MEAS", 0x26: "VIBW",
    0x40: "BENCH", 0x41: "MARK", 0x42: "PWR", 0x43: "TEXT", 0x44: "HIST",
}
K_IMU = 0x01
K_CFG = 0x13

IMU_FMT = "<3h3hIB"          # ω raw i16×3, f raw i16×3, chip_ts u32, flags u8 (bit0 DEN) — 17 B
CFG_HEAD_FMT = "<HHHB"       # 레지스트리 버전, Pi 파라미터 파일 버전, 부호표 버전, 로그 형식 버전
CFG_HEAD_LEN = struct.calcsize(CFG_HEAD_FMT)


@dataclass(frozen=True)
class Record:
    t_us: int
    kind: int
    payload: bytes

    @property
    def name(self) -> str:
        return KINDS.get(self.kind, f"0x{self.kind:02X}")


def encode_record_frame(t_us: int, kind: int, payload: bytes) -> bytes:
    if len(payload) > PAYLOAD_MAX:
        raise ValueError("payload > 255 B")
    rec = struct.pack("<QBB", t_us, kind, len(payload)) + payload
    return MAGIC + rec + struct.pack("<H", crc16_ccitt_false(rec))


def encode_imu_payload(omega_raw, f_raw, chip_ts: int, flags: int) -> bytes:
    return struct.pack(IMU_FMT, *omega_raw, *f_raw, chip_ts, flags)


def decode_imu_payload(p: bytes):
    w0, w1, w2, f0, f1, f2, ts, fl = struct.unpack(IMU_FMT, p)
    return (w0, w1, w2), (f0, f1, f2), ts, fl


def encode_cfg_head(registry_version: int, pi_params_version: int, codebook_version: int,
                    log_format: int = LOG_FORMAT_CURRENT) -> bytes:
    """CFG 페이로드의 앞부분 7 B(§10.2 0x13). 리더는 여기서 로그 형식 버전을 본다."""
    return struct.pack(CFG_HEAD_FMT, registry_version, pi_params_version, codebook_version, log_format)


# ───────────── S1에서 더한 레코드 (firmware/src/proto/log_frame.h와 같은 배치) ─────────────
K_US, K_TOF, K_ACT, K_PTR = 0x02, 0x03, 0x04, 0x06
K_EVT, K_LABEL, K_BLE_IN, K_BTN, K_UART_IN, K_TEXT = 0x10, 0x12, 0x20, 0x21, 0x22, 0x43

IMU_FLAG_DEN = 0x01

# 0x02 US. 레코드 t = 그 채널 트리거 시각. 에코가 오르지 않았으면 t_tx = t_rx = 0, r_mm = 0xFFFF
US_FMT = "<BQQHB"
US_CH_DOWN, US_CH_UP = 0, 1
US_R_INVALID = 0xFFFF
US_ST_NOECHO, US_ST_PTR_ACTIVE, US_ST_NO_RESPONSE, US_ST_FALL_TIMEOUT = 0x01, 0x02, 0x04, 0x08


@dataclass(frozen=True)
class UsSample:
    ch: int
    t_tx: int
    t_rx: int
    r_mm: int
    status: int


def encode_us_payload(ch, t_tx, t_rx, r_mm, status) -> bytes:
    return struct.pack(US_FMT, ch, t_tx, t_rx, r_mm, status)


def decode_us_payload(p: bytes) -> UsSample:
    return UsSample(*struct.unpack(US_FMT, p))


# 0x03 TOF 반 프레임. 레코드 t = INT 엣지, t_int_start·t_int_end = 그 INT의 판독 시작·끝 [S1 해석]
TOF_ZONES_PER_HALF = 32
TOF_HEAD_FMT = "<HBQQ"
TOF_ZONE_FMT = "<HHB"
TOF_HEAD_LEN = struct.calcsize(TOF_HEAD_FMT)


def encode_tof_payload(frame_seq, half, t_int_start, t_int_end, zones) -> bytes:
    if len(zones) != TOF_ZONES_PER_HALF:
        raise ValueError("존 32개")
    return struct.pack(TOF_HEAD_FMT, frame_seq, half, t_int_start, t_int_end) + b"".join(
        struct.pack(TOF_ZONE_FMT, *z) for z in zones)


def decode_tof_payload(p: bytes):
    seq, half, t0, t1 = struct.unpack_from(TOF_HEAD_FMT, p)
    zones = [struct.unpack_from(TOF_ZONE_FMT, p, TOF_HEAD_LEN + 5 * i) for i in range(TOF_ZONES_PER_HALF)]
    return seq, half, t0, t1, zones


ACT_FMT = "<BHQQ"          # 0x04: 액추에이터(1 진동, 2 서보), id, t_on, t_off
PTR_FMT = "<fHfBB"         # 0x06: 명령각 °, 펄스 µs, 엔코더각 °, 상태, 서보 전원
EVT_FMT = "<BBBi"          # 0x10: 출처, 이전, 새, 인자
BTN_FMT = "<BB"            # 0x21: 버튼, 눌림 1 · 뗌 0


def encode_act_payload(actuator, ident, t_on, t_off) -> bytes:
    return struct.pack(ACT_FMT, actuator, ident, t_on, t_off)


def encode_ptr_payload(cmd_deg, pulse_us, enc_deg, state, servo_power) -> bytes:
    return struct.pack(PTR_FMT, cmd_deg, pulse_us, enc_deg, state, servo_power)


def encode_evt_payload(src, prev, new, arg) -> bytes:
    return struct.pack(EVT_FMT, src, prev, new, arg)


def encode_btn_payload(button, pressed) -> bytes:
    return struct.pack(BTN_FMT, button, pressed)


def encode_ble_in_payload(char_uuid16, data: bytes) -> bytes:
    if len(data) > PAYLOAD_MAX - 2:
        raise ValueError("BLE_IN 데이터 > 253 B")
    return struct.pack("<H", char_uuid16) + bytes(data)


# 0x13 CFG [제안, S1]: 앞 7 B(CFG_HEAD_FMT) 뒤에
#   빌드 옵션 u16, 펌웨어 단계 u8, 재부팅 원인 u8, CHIP_RESET 원값 u32, 레지스트리 SHA-256 앞 4 B u32(LE), 보정 요약 u8,
#   조각 번호 u8, 조각 수 u8, 임시값 키 목록 조각(UTF-8)
CFG_TAIL_FMT = "<HBBIIBBB"
CFG_FIXED_LEN = CFG_HEAD_LEN + struct.calcsize(CFG_TAIL_FMT)
CFG_TEXT_MAX = PAYLOAD_MAX - CFG_FIXED_LEN
BUILD_LOG_USB, BUILD_LOG_DECISION, BUILD_BLE_BACKGROUND = 1 << 0, 1 << 1, 1 << 2
BUILD_FLASH_STOP_IDLE, BUILD_CAL_SVC, BUILD_VIB_CHECK = 1 << 3, 1 << 4, 1 << 5
REBOOT_NAMES = {0: "UNKNOWN", 1: "POR", 2: "BOR", 3: "RUN_PIN", 4: "WATCHDOG", 5: "GLITCH", 6: "OTHER"}


@dataclass(frozen=True)
class Cfg:
    registry_version: int
    pi_params_version: int
    codebook_version: int
    log_format: int
    build_opts: int
    fw_stage: int
    reboot_cause: int
    chip_reset_raw: int
    registry_sha32: int
    cal_summary: int
    part: int
    nparts: int
    text: str


def encode_cfg_payload(registry_version, pi_params_version, codebook_version, build_opts, fw_stage, reboot_cause,
                       chip_reset_raw, registry_sha32, cal_summary, part, nparts, text: bytes) -> bytes:
    if len(text) > CFG_TEXT_MAX:
        raise ValueError("CFG 조각 > 233 B")
    return (encode_cfg_head(registry_version, pi_params_version, codebook_version)
            + struct.pack(CFG_TAIL_FMT, build_opts, fw_stage, reboot_cause, chip_reset_raw, registry_sha32,
                          cal_summary, part, nparts) + bytes(text))


def decode_cfg_payload(p: bytes) -> Cfg:
    if len(p) < CFG_FIXED_LEN:
        raise ValueError(f"CFG가 너무 짧다({len(p)} B)")
    head = struct.unpack_from(CFG_HEAD_FMT, p)
    tail = struct.unpack_from(CFG_TAIL_FMT, p, CFG_HEAD_LEN)
    return Cfg(*head, *tail, p[CFG_FIXED_LEN:].decode("utf-8", errors="replace"))


def sha32_of(sha256_hex: str) -> int:
    """레지스트리 SHA-256 16진 문자열의 앞 4 B를 CFG 필드 값으로(첫 바이트가 최하위)."""
    return int.from_bytes(bytes.fromhex(sha256_hex[:8]), "little")

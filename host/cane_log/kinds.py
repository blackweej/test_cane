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
    0x25: "MEAS", 0x26: "VIBW", 0x27: "NAV", 0x28: "GPIO_IN",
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


# 0x23 ALIGN (§10.2, 재생 결정성 §5.3, §13 #52): 거리 사건 id u32, 결과 u8 (0 OK, 1 DROPPED, 2 NOPOSE, 3 OVERFLOW),
#   대기 µs u16,
#   자세 q f32×4 (w, x, y, z), epoch u16. 사건 id = 채널 << 30 | (원 레코드 t mod 2³⁰), 채널 0 아래·1 위 초음파, 2 ToF.
#   레코드 t = 그 사건을 처리한 코어1 루프 시각(재생이 20 ms 틱을 이 시각 앞에 넣는다)
K_ALIGN, K_DECISION, K_VIBW, K_CORE = 0x23, 0x24, 0x26, 0x11
ALIGN_FMT = "<IBH4fH"
ALIGN_OK, ALIGN_DROPPED, ALIGN_NOPOSE, ALIGN_OVERFLOW = 0, 1, 2, 3
ALIGN_CH_US, ALIGN_CH_USU, ALIGN_CH_TOF = 0, 1, 2
ALIGN_CH_CAPTURE = 3   # [제안, 세션 3] 촬영 펄스(GP15), t_src = 펄스 시각
ALIGN_T_MASK = (1 << 30) - 1


def align_id(ch: int, t_src: int) -> int:
    return (ch << 30) | (t_src & ALIGN_T_MASK)
# 0x24 DECISION: 거리 사건 id u32, 표본 번호 u8, judge 분류 u8, F1 양성 u8
DECISION_FMT = "<IBBB"
# 0x26 VIBW: 재생한 hp_id u8, param i32, 끊김 여부 u8
VIBW_FMT = "<BiB"
# 0x11 CORE [제안: 앞 종류 바이트]: §9.1 STILL·EPOCH·MOVING·TURN·IMU_FAULT 메시지 원문
CORE_STILL, CORE_EPOCH, CORE_MOVING, CORE_TURN, CORE_IMU_FAULT = 1, 2, 3, 4, 5
CORE_FMT = {
    CORE_STILL: "<BHQ4f3f3ff",   # epoch u16, t_c u64, q_C f32×4, b̂_g f32×3, f̄ f32×3, 정지 길이 f32
    CORE_EPOCH: "<BHQ4f",        # epoch u16, t u64, q_C f32×4
    CORE_MOVING: "<BQ",          # t u64
    CORE_TURN: "<BQfff",         # t u64, ψ f32, T̂_sw f32, Ψ̂ f32
    CORE_IMU_FAULT: "<BQB",      # t u64, 코드 u8
}


def encode_align_payload(ev_id, result, wait_us, q=(0.0, 0.0, 0.0, 0.0), epoch=0) -> bytes:
    return struct.pack(ALIGN_FMT, ev_id, result, wait_us, *q, epoch)


def decode_align_payload(p: bytes) -> tuple:
    """(사건 id, 결과, 대기 µs, (w, x, y, z), epoch)"""
    ev, res, wait, w, x, y, z, ep = struct.unpack(ALIGN_FMT, p)
    return ev, res, wait, (w, x, y, z), ep


def encode_decision_payload(ev_id, sample, cls, f1_pos) -> bytes:
    return struct.pack(DECISION_FMT, ev_id, sample, cls, f1_pos)


def encode_vibw_payload(hp_id, param, cut) -> bytes:
    return struct.pack(VIBW_FMT, hp_id, param, cut)


# 0x27 NAV [제안, 세션 2]: F3 관측 하나(약 1 Hz). θ_center °, z °, 갱신 뒤 ô °, √P ° (없으면 NaN),
#   nav_input 순번 u8, 게이트 비트 u8 (0 = 열림), 갱신함 u8, 내비 상태 u8. 레코드 t = 틱 명목 시각
K_NAV = 0x27
NAV_FMT = "<4fBBBB"
NAV_NAN_BITS = 0x7FC00000   # 펌웨어 NAN의 비트 패턴(바이트 일치 검사용)


def _f32_or_nan(x) -> bytes:
    if x is None:
        return struct.pack("<I", NAV_NAN_BITS)
    return struct.pack("<f", x)


def encode_nav_payload(theta_center_deg, z_deg, off_deg, sd_deg, seq, gate, used, state) -> bytes:
    """None은 NaN(펌웨어 NAN과 같은 비트)"""
    return (b"".join(_f32_or_nan(x) for x in (theta_center_deg, z_deg, off_deg, sd_deg))
            + struct.pack("<BBBB", seq, gate, used, state))


@dataclass(frozen=True)
class Nav:
    theta_center_deg: float | None
    z_deg: float | None
    off_deg: float | None
    sd_deg: float | None
    seq: int
    gate: int
    used: int
    state: int


def decode_nav_payload(p: bytes) -> Nav:
    th, z, o, sd, seq, gate, used, st = struct.unpack(NAV_FMT, p)

    def n(x):
        return None if x != x else x
    return Nav(n(th), n(z), n(o), n(sd), seq, gate, used, st)


def encode_core_payload(kind, *fields) -> bytes:
    return struct.pack(CORE_FMT[kind], kind, *fields)


def decode_core_payload(p: bytes) -> tuple:
    """(종류, 필드…)"""
    return struct.unpack(CORE_FMT[p[0]], p)


# 0x13 CFG [제안, S1]: 앞 7 B(CFG_HEAD_FMT) 뒤에
#   빌드 옵션 u16, 펌웨어 단계 u8, 재부팅 원인 u8, CHIP_RESET 원값 u32, 레지스트리 SHA-256 앞 4 B u32(LE), 보정 요약 u8,
#   조각 번호 u8, 조각 수 u8, 임시값 키 목록 조각(UTF-8)
CFG_TAIL_FMT = "<HBBIIBBB"
CFG_FIXED_LEN = CFG_HEAD_LEN + struct.calcsize(CFG_TAIL_FMT)
CFG_TEXT_MAX = PAYLOAD_MAX - CFG_FIXED_LEN
BUILD_LOG_USB, BUILD_LOG_DECISION, BUILD_BLE_BACKGROUND = 1 << 0, 1 << 1, 1 << 2
BUILD_FLASH_STOP_IDLE, BUILD_CAL_SVC, BUILD_VIB_CHECK = 1 << 3, 1 << 4, 1 << 5
BUILD_LOG_WAIT_HOST = 1 << 6   # 판정 시작 전에 기록 포트를 기다림(재생 검증, 시험 3 층 4)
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



# 0x25 MEAS [제안, 세션 3 배치]: CAPTURE_REQ·POSES·RESULT 페이로드 원문(각각 길이 u8 앞에), 균일성 u8 (0xFF 판정 안 함), 비교 단계 i8
K_MEAS = 0x25
UNIF_NOT_JUDGED = 0xFF


def encode_meas_payload(req: bytes, poses: bytes, result: bytes, unif: int, level: int) -> bytes:
    out = b"".join(bytes([len(x)]) + bytes(x) for x in (req, poses, result)) + struct.pack("<Bb", unif, level)
    if len(out) > PAYLOAD_MAX:
        raise ValueError("MEAS > 255 B")
    return out


@dataclass(frozen=True)
class Meas:
    req: bytes
    poses: bytes
    result: bytes
    unif: int
    level: int


def decode_meas_payload(p: bytes) -> Meas:
    parts, i = [], 0
    for _ in range(3):
        n = p[i]
        parts.append(bytes(p[i + 1:i + 1 + n]))
        i += 1 + n
    unif, level = struct.unpack_from("<Bb", p, i)
    return Meas(*parts, unif, level)


# 0x28 GPIO_IN [제안, 세션 3]: 핀 u8, 값 u8 (Pi 살아있음 GP14가 바뀔 때). 레코드 t = 읽은 루프 시각
K_GPIO_IN = 0x28
GPIO_IN_FMT = "<BB"


def encode_gpio_in_payload(pin: int, level: int) -> bytes:
    return struct.pack(GPIO_IN_FMT, pin, level)

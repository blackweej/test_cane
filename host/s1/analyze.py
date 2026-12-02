"""S1 로그 하나를 분석한다 (시험 1·2의 측정값, docs/verification.md). 이름의 s1은 옛 단계 번호다.

  python -m s1.analyze <로그.bin> [--scene-down 0.8:1.2] [--scene-up none|1.5:2.5] [--json out.json]

내는 것 (부팅마다):
  - 무결성: 레코드 수, CRC 오류(첫 정상 레코드 뒤만 = 기록 시작 전 조각 제외), 건너뛴 바이트, 잘린 끝
  - 연속성: 부팅 경계(레코드 시각이 뒤로 감), 부팅 길이, 레코드 사이 최대 공백과 2 s 넘는 공백의 위치, CFG의 재부팅 원인
  - IMU: 레코드 수·율, 칩 타임스탬프로 추정한 빠진 표본, DEN 표시 수, 가속도 크기 평균, 펌웨어 계수기
    (S1STAT: 로그 버림·큐 버림·FIFO 넘침·I12 위반, 버림이 늘어난 때)
  - 초음파(채널마다): 핑 수, 평균 율, 1 s 창 최저 율, 핑 사이 최대 간격과 그 위치, 상태 비트 수, 바퀴 주기,
    장면 기준이 있으면 가짜 에코 의심 수와 그 때
  - ToF: 프레임 수(반 프레임 둘이 다 온 것), 1 s 창 최저 율, 판독 시간, 유효 상태 비율(TOF.VALID_STATUS 임시값),
    앞 프레임과 내용이 같은 프레임 수(같은 프레임을 두 번 읽음), 그것을 뺀 주기 중앙값과 설정 TOF.RATE
  - 시계 대응: DEN 표시 표본 ↔ 아래 초음파 트리거 시각(= DEN 펄스)으로 호스트에서 다시 맞춘 잔차(TIME.CLK_WIN 창)
  - 세션 2(포인터·BLE·F3, s2): PTR 레코드로 나눈 구동(경사 속도, 도착 오차, 끝난 상태), 걸림·밀림 구간, 상태와 서보 전원·펄스가
    어긋난 레코드, EVT 16 포인터 요청(끝 붙임 뒤집힘), BLE_IN nav_input(길이, 순번 누락), 모드 WALK 구간과 서보 ACT 구간(듀티),
    NAV 레코드(T3-2.11 입력)
  - 세션 3(Pi·F2 측정, s3): Pi 전원 전이(EVT 9)와 기동 시간, 강제 차단, 측정(MEAS 모드 구간)마다 시작·끝·F2_STATUS·결과 상태·
    Pi 준비 뒤 RESULT까지 시간, 촬영 펄스(ALIGN 채널 3) 간격, 포인터 보류 구간(MEAS ∪ Pi BOOT·BUSY)과 그 안의 서보 구동
문턱은 레지스트리 생성 상수(cane_log.params)에서만 읽는다(CLAUDE.md 규칙 2).

가짜 에코 판정: 이 저장소에 원문 규칙이 없다. 장면 기준(정지한 장면에서 채널마다 있어야 할 표적 거리 범위, 또는 'none' = 표적 없음)을
시험자가 주면, 그 범위 밖의 유효 거리를 '가짜 에코 의심'으로 센다. 기준이 없으면 판정하지 않는다(값을 지어내지 않는다).
"""
from __future__ import annotations

import argparse
import json
import re
import struct
import sys
from collections import Counter
from dataclasses import asdict, dataclass, field
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from cane_log import kinds as k  # noqa: E402
from cane_log.params import params as P  # noqa: E402
from cane_log.reader import ReadStats, iter_records  # noqa: E402

US_PER_S = 1_000_000          # 단위 정의
MM_PER_M = 1000.0             # 단위 정의
WINDOW_S = 1.0                # "주기 ≥ 10 Hz"를 1 s 창으로 본다 (Hz의 정의 단위)
STAT_RE = re.compile(r"(\w+)=(-?\d+)")
TS_WRAP = 1 << 32
I16_MIN, I16_MAX = -(1 << 15), (1 << 15) - 1   # 원시값 포화 = int16 끝값


@dataclass
class UsChannel:
    pings: int = 0
    rate_mean_hz: float = 0.0
    rate_min_window_hz: float = 0.0
    interval_max_ms: float = 0.0
    interval_max_at_s: float | None = None  # 가장 긴 핑 간격이 끝난 시각(부팅 뒤 s)
    noecho: int = 0
    no_response: int = 0
    fall_timeout: int = 0
    valid: int = 0
    r_median_m: float | None = None
    scene: str | None = None
    false_echo_suspect: int | None = None   # 장면 기준이 없으면 None
    missing_echo: int | None = None
    # 가짜 에코 의심이 난 때: 이웃한 핑끼리 묶은 구간 {t0_s, t1_s, n, r_min_m, r_max_m}. 장면 기준이 없으면 None
    false_echo_spans: list[dict] | None = None


@dataclass
class Boot:
    index: int
    t_first_us: int
    t_last_us: int
    duration_s: float
    records: int
    reboot_cause: str | None
    registry_version: int | None
    registry_sha32: int | None
    fw_stage: int | None
    provisional_keys: list[str]
    max_gap_ms: float
    stall_gaps: int
    stall_list: list[dict]      # 2 × SYS.LOG_STATS_T 넘는 공백마다 {t_s(공백 시작, 부팅 뒤 s), len_s}
    counts: dict[str, int]
    imu: dict
    us: dict[str, UsChannel]
    us_frame: dict
    tof: dict
    clock: dict
    stat: dict
    init: dict
    drop_spans: list[dict]      # S1STAT a의 imu_drop·oth_drop이 는 때를 이어진 초끼리 묶음 {t0_s, t1_s, imu, oth}
    s2: dict = field(default_factory=dict)   # 세션 2(포인터·BLE·F3) 요약, _session2
    s3: dict = field(default_factory=dict)   # 세션 3(Pi·F2 측정) 요약, _session3


@dataclass
class LogReport:
    path: str
    bytes: int
    records: int
    crc_errors: int
    crc_errors_after_sync: int
    skipped_bytes: int
    truncated_tail: int
    boots: list[Boot] = field(default_factory=list)

    @property
    def longest(self) -> Boot | None:
        return max(self.boots, key=lambda b: b.duration_s) if self.boots else None


def parse_scene(s: str | None):
    """'none' → 표적 없음, 'a:b' → [a, b] m, None → 기준 없음"""
    if s is None:
        return None
    if s.strip().lower() == "none":
        return "none"
    a, b = s.split(":")
    return (float(a), float(b))


def _min_window_rate(t_us: np.ndarray) -> float:
    """[t_i, t_i + 1 s) 창의 핑 수 최솟값(Hz). 기록 끝 1 s 안의 창은 빼고 본다."""
    if len(t_us) < 2:
        return 0.0
    w = int(WINDOW_S * US_PER_S)
    starts = t_us[t_us <= t_us[-1] - w]
    if len(starts) == 0:
        return float(len(t_us) - 1) * US_PER_S / float(t_us[-1] - t_us[0])
    ends = np.searchsorted(t_us, starts + w, side="left")
    idx = np.searchsorted(t_us, starts, side="left")
    return float(np.min(ends - idx)) / WINDOW_S


def _rate(t_us: np.ndarray) -> float:
    return float(len(t_us) - 1) * US_PER_S / float(t_us[-1] - t_us[0]) if len(t_us) > 1 else 0.0


def _us_channel(samples: list[tuple[int, k.UsSample]], scene) -> UsChannel:
    c = UsChannel(pings=len(samples))
    if not samples:
        return c
    t = np.array([s[0] for s in samples], dtype=np.int64)
    c.rate_mean_hz = _rate(t)
    c.rate_min_window_hz = _min_window_rate(t)
    if len(t) > 1:
        dt = np.diff(t)
        j = int(np.argmax(dt))
        c.interval_max_ms = float(dt[j]) / 1000.0
        c.interval_max_at_s = float(t[j + 1]) / US_PER_S
    valid = []   # (핑 순번, 시각 µs, 거리 m)
    for i, (t_us, s) in enumerate(samples):
        c.noecho += bool(s.status & k.US_ST_NOECHO)
        c.no_response += bool(s.status & k.US_ST_NO_RESPONSE)
        c.fall_timeout += bool(s.status & k.US_ST_FALL_TIMEOUT)
        if not (s.status & k.US_ST_NOECHO) and s.r_mm != k.US_R_INVALID:
            valid.append((i, t_us, s.r_mm / MM_PER_M))
    c.valid = len(valid)
    if valid:
        c.r_median_m = float(np.median([x[2] for x in valid]))
    if scene is not None:
        if scene == "none":
            c.scene = "none"
            bad = valid
            c.missing_echo = 0
        else:
            lo, hi = scene
            c.scene = f"{lo}:{hi}"
            bad = [x for x in valid if x[2] < lo or x[2] > hi]
            c.missing_echo = c.pings - c.valid
        c.false_echo_suspect = len(bad)
        c.false_echo_spans = _ping_spans(bad)
    return c


def _ping_spans(bad: list[tuple[int, int, float]]) -> list[dict]:
    """이웃한 핑(순번이 바로 다음)끼리 한 구간으로 묶는다. 드문 의심은 하나씩, 장면 기준이 틀렸으면 긴 구간 하나로 나온다."""
    spans = []
    for i, t_us, r in bad:
        if spans and i == spans[-1]["_last"] + 1:
            sp = spans[-1]
            sp.update(_last=i, t1_s=t_us / US_PER_S, n=sp["n"] + 1, r_min_m=min(sp["r_min_m"], r),
                      r_max_m=max(sp["r_max_m"], r))
        else:
            spans.append({"_last": i, "t0_s": t_us / US_PER_S, "t1_s": t_us / US_PER_S, "n": 1, "r_min_m": r, "r_max_m": r})
    for sp in spans:
        del sp["_last"]
    return spans


def _imu(recs) -> dict:
    out = {"records": len(recs), "rate_hz": 0.0, "missing_by_chip_ts": 0, "den_marks": 0, "den_rising": 0,
           "ts_stale": 0, "gyro_norm_max_dps": None, "gyro_over_review": 0, "gyro_sat": 0, "accel_sat": 0,
           "accel_norm_mean_mg": None}
    if not recs:
        return out
    # IMU.FS 반증 조건(사용자 결정 2026-11-03): |ω| > IMU.FS_G × IMU.FS_REVIEW 표본 수, 원시 포화 수
    g = np.array([k.decode_imu_payload(r.payload)[0] for r in recs], dtype=np.float64)
    a = np.array([k.decode_imu_payload(r.payload)[1] for r in recs], dtype=np.int64)
    # 가속도 크기 평균(보정 전 원시값 × IMU.SENS_XL). 정지 기록이면 약 1 g(1000 mg)여야 한다(시험 1 T1-1.4)
    out["accel_norm_mean_mg"] = float(np.mean(np.sqrt(np.sum((a * a).astype(np.float64), axis=1)))) * P.IMU_SENS_XL
    norm = np.sqrt(np.sum(g * g, axis=1)) * P.IMU_SENS_G_SI          # rad/s
    out["gyro_norm_max_dps"] = float(np.degrees(norm.max()))
    out["gyro_over_review"] = int(np.sum(norm > P.IMU_FS_G_SI * P.IMU_FS_REVIEW_FRAC))
    out["gyro_sat"] = int(np.sum(np.any((g <= I16_MIN) | (g >= I16_MAX), axis=1)))
    out["accel_sat"] = int(np.sum(np.any((a <= I16_MIN) | (a >= I16_MAX), axis=1)))
    ts = np.array([k.decode_imu_payload(r.payload)[2] for r in recs], dtype=np.int64)
    fl = np.array([r.payload[16] for r in recs], dtype=np.int64)
    t = np.array([r.t_us for r in recs], dtype=np.int64)
    out["rate_hz"] = _rate(t)
    den = (fl & k.IMU_FLAG_DEN) != 0
    out["den_marks"] = int(np.sum(den))
    out["den_rising"] = int(np.sum(den[1:] & ~den[:-1]) + (1 if den[0] else 0))
    out["ts_stale"] = int(np.sum((fl & 0x02) != 0))   # imu_fifo.h IMU_FIFO_TS_STALE [제안, S1]
    d = (np.diff(ts) % TS_WRAP)
    d = d[d > 0]
    if len(d):
        step = float(np.median(d))      # 칩 시계 한 표본(LSB). 명목값 대신 관측 중앙값을 쓴다(칩 ODR 편차)
        big = d[d > 1.5 * step]
        out["chip_ts_step_lsb"] = step
        out["missing_by_chip_ts"] = int(np.sum(np.rint(big / step) - 1))
        out["chip_ts_step_us"] = step * P.IMU_TS_LSB_US
    return out


def _clock(imu_recs, down_t: np.ndarray) -> dict:
    """펌웨어 clock_map과 같은 짝짓기로 호스트에서 다시 맞춘다: DEN 표시가 새로 선 표본 ↔ 그 판독 전 가장 최근 펄스
    (판독 − 펄스 ≤ US.FRAME/2). 쓴 펄스와 그 앞 펄스는 버린다(가짜 DEN 표시가 이미 쓴 펄스에 다시 붙지 않는다).
    못 지은 표시 수 = unpaired, 그 판독 시각 = unpaired_t_us(처음 20개). 창 TIME.CLK_WIN마다 1차 맞춤의 잔차 RMS·최대(창 중 최대)."""
    out = {"pairs": 0, "unpaired": 0, "unpaired_t_us": [], "rms_us_max": None, "max_us_max": None, "windows": 0}
    if not imu_recs or len(down_t) == 0:
        return out
    prev = False
    hi = 0
    last_ts = None
    used = -1          # 마지막으로 쓴 펄스 번호
    pairs = []
    for r in imu_recs:
        _, _, ts, fl = k.decode_imu_payload(r.payload)
        if last_ts is not None and ts < last_ts:
            hi += 1
        last_ts = ts
        den = bool(fl & k.IMU_FLAG_DEN)
        if den and not prev:
            i = int(np.searchsorted(down_t, r.t_us, side="right")) - 1
            if i > used and r.t_us - down_t[i] <= P.US_FRAME_US // 2:
                used = i
                pairs.append(((hi * TS_WRAP + ts) * P.IMU_TS_LSB_US, int(down_t[i])))
            else:
                out["unpaired"] += 1
                if len(out["unpaired_t_us"]) < 20:
                    out["unpaired_t_us"].append(int(r.t_us))
        prev = den
    out["pairs"] = len(pairs)
    if len(pairs) < 3:
        return out
    a = np.array(pairs, dtype=np.float64)
    win = P.TIME_CLK_WIN_SI * US_PER_S
    rms, mx, n = [], [], 0
    start = 0
    while start < len(a):
        end = int(np.searchsorted(a[:, 1], a[start, 1] + win, side="left"))
        seg = a[start:end]
        if len(seg) >= 3:
            x = seg[:, 0] - seg[0, 0]
            y = seg[:, 1] - seg[0, 1]
            coef = np.polyfit(x, y - x, 1)
            res = (y - x) - np.polyval(coef, x)
            rms.append(float(np.sqrt(np.mean(res ** 2))))
            mx.append(float(np.max(np.abs(res))))
            n += 1
        start = end if end > start else start + 1
    if n:
        out.update(rms_us_max=max(rms), max_us_max=max(mx), windows=n,
                   rms_limit_us=P.TIME_CLK_RESID_RMS_SI * US_PER_S, max_limit_us=P.TIME_CLK_RESID_MAX_SI * US_PER_S)
    return out


def _tof(recs) -> dict:
    halves = {}
    for r in recs:
        seq, half, t0, t1, zones = k.decode_tof_payload(r.payload)
        halves.setdefault((seq, r.t_us), {})[half] = (t0, t1, zones)
    full = [(key, v) for key, v in halves.items() if 0 in v and 1 in v]
    out = {"half_records": len(recs), "frames": len(full), "incomplete": len(halves) - len(full),
           "rate_hz": 0.0, "rate_min_window_hz": 0.0, "read_ms_max": None, "read_ms_p99": None,
           "int_to_read_ms_p99": None, "valid_zone_share": None,
           "dup_frames": 0, "period_ms_median": None, "rate_unique_hz": 0.0, "rate_cfg_hz": P.TOF_RATE_SI}
    if not full:
        return out
    full.sort(key=lambda kv: kv[0][1])
    t = np.array([key[1] for key, _ in full], dtype=np.int64)
    out["rate_hz"] = _rate(t)
    out["rate_min_window_hz"] = _min_window_rate(t)
    # 같은 프레임을 두 번 읽으면(S1 기동 2026-11-17: INT 내림 엣지가 프레임당 둘) 64존의 거리·sigma·상태가 앞 프레임과 똑같다.
    # 그런 프레임을 뺀 주기가 센서의 실제 주기다. 설정 TOF.RATE(rate_cfg_hz)와 다르면 ULD가 주기를 늘린 것이다.
    same = np.array([False] + [a[1][0][2] == b[1][0][2] and a[1][1][2] == b[1][1][2] for a, b in zip(full, full[1:])])
    out["dup_frames"] = int(np.sum(same))
    tu = t[~same]
    out["rate_unique_hz"] = _rate(tu)
    if len(tu) > 1:
        out["period_ms_median"] = float(np.median(np.diff(tu))) / 1000.0
    rd = np.array([v[0][1] - v[0][0] for _, v in full], dtype=np.float64) / 1000.0
    lat = np.array([v[0][0] - key[1] for key, v in full], dtype=np.float64) / 1000.0
    out["read_ms_max"] = float(np.max(rd))
    out["read_ms_p99"] = float(np.percentile(rd, 99))
    out["int_to_read_ms_p99"] = float(np.percentile(lat, 99))
    st = Counter(z[2] for _, v in full for h in (0, 1) for z in v[h][2])
    tot = sum(st.values())
    out["valid_zone_share"] = sum(st[s] for s in P.TOF_VALID_STATUS) / tot if tot else None
    out["status_hist"] = {str(s): n for s, n in sorted(st.items())}
    return out


def _stat(texts: list[tuple[int, str]]) -> tuple[dict, dict, list[dict]]:
    """S1STAT 줄을 합친 마지막 값, S1INIT, 그리고 버림이 늘어난 때.
    버림의 때: S1STAT a의 imu_drop·oth_drop이 앞 줄보다 는 초를 찾아 이어진 초끼리 한 구간으로 묶는다.
    계수는 부팅 뒤 누적이라(포트를 다시 열어도 0이 되지 않는다) 기록의 첫 줄은 기준으로만 쓴다."""
    stat, init, spans = {}, {}, []
    prev, prev_hit = None, False
    for t_us, s in texts:
        if s.startswith("S1STAT"):
            vals = {m.group(1): int(m.group(2)) for m in STAT_RE.finditer(s)}
            stat.update(vals)
            if s.startswith("S1STAT a") and "imu_drop" in vals:
                cur = (vals["imu_drop"], vals.get("oth_drop", 0))
                if prev is None:
                    prev = cur
                    continue
                di, do = max(cur[0] - prev[0], 0), max(cur[1] - prev[1], 0)
                if di or do:
                    if prev_hit:
                        sp = spans[-1]
                        sp.update(t1_s=t_us / US_PER_S, imu=sp["imu"] + di, oth=sp["oth"] + do)
                    else:
                        spans.append({"t0_s": t_us / US_PER_S, "t1_s": t_us / US_PER_S, "imu": di, "oth": do})
                prev_hit = bool(di or do)
                prev = cur
        elif s.startswith("S1INIT"):
            init = {kk: v for kk, v in (p.split("=", 1) for p in s.split()[1:] if "=" in p)}
    return stat, init, spans


# ---------------------------------------------------------------- 세션 2: 포인터·BLE·F3

PTR_IDLE, PTR_MOVING, PTR_HOLD, PTR_STALLED, PTR_SLIP_WAIT, PTR_FAULT, PTR_NO_ZERO = range(7)   # ptr_map·ptr_drv
PTR_DRIVING = (PTR_MOVING, PTR_HOLD)
# 서보 전원을 끊어야 하는 상태(걸림·피드백 고장). 영점·이득이 null인 펌웨어(ptr_drv NO_ZERO)는 피드백을 잃어도(상태 5)
# 전원을 켜 둔 채 다시 읽으므로 고장을 넣지 않는다. 기록은 레지스트리 SHA가 같은 펌웨어라야 하므로(s1.capture) Params로 가른다.
# getattr: 값이 채워지면 _MISSING 속성이 사라진다
_PTR_NO_ZERO_FW = getattr(P, "PTR_ENC_ZERO_MISSING", False) or getattr(P, "PTR_FB_GAIN_MISSING", False)
PTR_POWER_OFF = (PTR_STALLED,) if _PTR_NO_ZERO_FW else (PTR_STALLED, PTR_FAULT)
ACT_SERVO = 2
EVT_SRC_MODE, EVT_SRC_FAULT, EVT_SRC_F3_PTR = 1, 15, 16   # 명세 §10.2, §13 #53 ③
MODE_WALK = 2
FAULT_POINTER = 0x0B
BLE_CH_CONN, BLE_CH_NAV_INPUT = 0x0000, 0x0101
NAV_INPUT_LEN = 12
U8_WRAP = 256
SLEW_STILL_DEG = 1e-6        # 이 아래의 명령각 변화는 "경사 끝"(f32 반올림만 남음). 단위 정의
DECIDEG = 10.0               # EVT 16 인자 0.1°


def _wrap180(d: float) -> float:
    return (d + 180.0) % 360.0 - 180.0


def _ptr_moves(ptr: list[tuple]) -> tuple[list[dict], list[dict], list[dict], list[dict]]:
    """PTR (t, 명령각 °, 펄스 µs, 엔코더각 °, 상태, 전원) 열 → 구동, 걸림, 밀림, 상태·전원 불일치.
    불일치 = 구동 밖의 펄스, 또는 걸림·고장의 서보 전원. 쉬는 동안의 전원은 피드백 판독이라 정상이다
    (registry v23 안 (나), 2026-12-02. 옛 펌웨어는 쉬는 동안 전원을 끄므로 이 규칙에도 맞는다).
    구동 = MOVING·HOLD가 이어진 구간. 경사 속도는 구간 첫 MOVING부터 명령각이 처음 멈추는 곳까지의 이웃 레코드 사이.
    도착 오차 = 마지막 HOLD 레코드의 |wrap180(명령 − 엔코더)|(HOLD 없이 끝나면 None: 새 명령·보류·걸림으로 멈춤)."""
    moves, stalls, slips, viol = [], [], [], []
    i, n = 0, len(ptr)
    while i < n:
        t, cmd, pulse, enc, st, pw = ptr[i]
        if (st not in PTR_DRIVING and pulse) or (st in PTR_POWER_OFF and pw):
            viol.append({"t_s": t / US_PER_S, "state": st, "power": pw, "pulse_us": pulse})
        if st == PTR_STALLED and (i == 0 or ptr[i - 1][4] != PTR_STALLED):
            stalls.append({"t_s": t / US_PER_S, "power": pw, "pulse_us": pulse})
        if st == PTR_SLIP_WAIT and (i == 0 or ptr[i - 1][4] != PTR_SLIP_WAIT):
            j = i
            while j < n and ptr[j][4] == PTR_SLIP_WAIT:
                j += 1
            slips.append({"t0_s": t / US_PER_S, "t1_s": ptr[j - 1][0] / US_PER_S,
                          "fought": any(ptr[x][5] or ptr[x][2] for x in range(i, j)),
                          "next_state": ptr[j][4] if j < n else None, "move_index": len(moves) if j < n else None})
        if st != PTR_MOVING:
            i += 1
            continue
        j = i
        while j < n and ptr[j][4] in PTR_DRIVING:
            j += 1
        seg = ptr[i:j]
        rates, ramp = [], True
        for a, b in zip(seg, seg[1:]):
            if a[4] != PTR_MOVING or b[4] != PTR_MOVING or not ramp:
                break
            dc = abs(b[1] - a[1])
            if dc < SLEW_STILL_DEG:
                ramp = False
                continue
            if b[0] > a[0]:
                rates.append(dc * US_PER_S / (b[0] - a[0]))
        holds = [r for r in seg if r[4] == PTR_HOLD]
        moves.append({"t0_s": seg[0][0] / US_PER_S, "t1_s": seg[-1][0] / US_PER_S,
                      "from_deg": seg[0][3], "to_deg": seg[-1][1],
                      "slew_max_dps": max(rates) if rates else None,
                      "arrive_err_deg": abs(_wrap180(holds[-1][1] - holds[-1][3])) if holds else None,
                      "end_state": ptr[j][4] if j < n else None,
                      "unpowered": sum(1 for r in seg if not r[5])})
        i = j
    return moves, stalls, slips, viol


def _overlap(spans, iv) -> float:
    """구간 열 spans와 iv들의 겹친 길이 합 [µs]"""
    tot = 0
    for a, b in spans:
        for c, d in iv:
            lo, hi = max(a, c), min(b, d)
            if hi > lo:
                tot += hi - lo
    return float(tot)


def _session2(by: dict, t_end: int) -> dict:
    out = {"ptr_records": 0}
    ptr = []
    for r in by.get(k.K_PTR, []):
        cmd, pulse, enc, st, pw = struct.unpack(k.PTR_FMT, r.payload)
        ptr.append((r.t_us, cmd, pulse, enc, st, pw))
    ptr.sort(key=lambda x: x[0])
    out["ptr_records"] = len(ptr)
    out["moves"], out["stalls"], out["slips"], out["ptr_state_power_viol"] = _ptr_moves(ptr)
    evts = sorted((r.t_us, *struct.unpack(k.EVT_FMT, r.payload)) for r in by.get(k.K_EVT, []))
    out["ptr_fault_t_s"] = [t / US_PER_S for t, src, _p, new, arg in evts
                            if src == EVT_SRC_FAULT and new == 1 and arg == FAULT_POINTER]
    reqs = [(t, new, arg) for t, src, prev, new, arg in evts if src == EVT_SRC_F3_PTR and prev == 0]
    end = round(P.PTR_RANGE_MAX * DECIDEG)
    ends = [(t, arg) for t, neutral, arg in reqs if not neutral and abs(arg) >= end]
    flips = [t / US_PER_S for (t0, a0), (t, a) in zip(ends, ends[1:]) if a0 * a < 0]
    out["ptr_requests"] = len(reqs)
    out["ptr_end_requests"] = len(ends)
    out["ptr_end_flips_t_s"] = flips
    # BLE_IN nav_input
    nav_in, conn = [], []
    for r in by.get(k.K_BLE_IN, []):
        ch = struct.unpack_from("<H", r.payload)[0]
        d = r.payload[2:]
        if ch == BLE_CH_NAV_INPUT:
            nav_in.append((r.t_us, d))
        elif ch == BLE_CH_CONN and d:
            conn.append((r.t_us, d[0]))
    bad = sum(1 for _, d in nav_in if len(d) != NAV_INPUT_LEN)
    seqs = [d[NAV_INPUT_LEN - 1] for _, d in nav_in if len(d) == NAV_INPUT_LEN]
    missed = dup = 0
    for a, b in zip(seqs, seqs[1:]):
        g = (b - a) % U8_WRAP
        if g == 0:
            dup += 1
        else:
            missed += g - 1
    out["nav_input"] = {"n": len(nav_in), "bad_len": bad, "missed": missed, "dup": dup, "connects": sum(c for _, c in conn),
                        "rate_hz": _rate(np.array([t for t, _ in nav_in], dtype=np.int64))}
    # 모드 WALK 구간과 서보 ACT 구간(T2-4.5)
    walk, t_w = [], None
    for t, src, prev, new, arg in evts:
        if src != EVT_SRC_MODE:
            continue
        if new == MODE_WALK and t_w is None:
            t_w = t
        elif new != MODE_WALK and t_w is not None:
            walk.append((t_w, t))
            t_w = None
    if t_w is not None:
        walk.append((t_w, t_end))
    spans = {}
    for r in by.get(k.K_ACT, []):
        act, ident, t_on, t_off = struct.unpack(k.ACT_FMT, r.payload)
        if act == ACT_SERVO:
            spans[(ident, t_on)] = (t_on, t_off)   # 닫는 레코드(같은 id·t_on)가 예상 끝을 실제 끝으로 바꾼다
    sv = sorted(spans.values())
    walk_us = float(sum(b - a for a, b in walk))
    out["walk_s"] = walk_us / US_PER_S
    out["servo_spans"] = len(sv)
    out["servo_walk_s"] = _overlap(sv, walk) / US_PER_S
    out["duty_walk"] = out["servo_walk_s"] / out["walk_s"] if walk_us else None
    w = P.F3_SERVO_DUTY_WIN_WINDOW_US
    worst = None
    for a, b in walk:   # 창 하나 = F3.SERVO_DUTY_WIN.window, WINDOW_S 간격으로 민다
        for c in range(a, b - w + 1, int(WINDOW_S * US_PER_S)):
            v = _overlap(sv, [(c, c + w)]) / w
            worst = v if worst is None else max(worst, v)
    out["duty_window_max"] = worst
    # NAV 레코드(T3-2.11)
    out["nav"] = [(r.t_us, *k.decode_nav_payload(r.payload).__dict__.values()) for r in by.get(k.K_NAV, [])]
    return out


EVT_SRC_PI, EVT_SRC_F3C, EVT_SRC_PTR_DEFER = 9, 10, 14
PP_OFF, PP_BOOT, PP_READY, PP_BUSY, PP_HALT, PP_FAULT = range(6)          # algo/pi_pwr.h
F3M_IDLE, F3M_WAIT_PI, F3M_CAPTURE, F3M_RESULT = range(4)                 # algo/f3_meas.h
MODE_MEAS = 5
F2ST_FAIL_MIN = 0x80


def _meas_result_status(p: bytes):
    """MEAS 레코드의 RESULT 원문 → 상태(없으면 None)"""
    m = k.decode_meas_payload(p)
    return m.result[1] if len(m.result) > 1 else None


def _session3(by: dict, t_end: int) -> dict:
    evts = sorted((r.t_us, *struct.unpack(k.EVT_FMT, r.payload)) for r in by.get(k.K_EVT, []))
    pi = [(t, prev, new, arg) for t, src, prev, new, arg in evts if src == EVT_SRC_PI]
    boots, t_boot = [], None
    for t, prev, new, arg in pi:
        if new == PP_BOOT:
            t_boot = t
        elif t_boot is not None and prev == PP_BOOT:
            boots.append({"t_s": t_boot / US_PER_S, "s": (t - t_boot) / US_PER_S, "to": new})
            t_boot = None
    forced = sum(1 for t, prev, new, arg in pi if prev == PP_HALT and new == PP_OFF and arg < 0)
    f3 = [(t, prev, new, arg) for t, src, prev, new, arg in evts if src == EVT_SRC_F3C and (prev or new)]
    codes = [(t, arg) for t, src, prev, new, arg in evts if src == EVT_SRC_F3C and not prev and not new]
    # 측정 = MEAS 모드 구간
    meas, t_m = [], None
    for t, src, prev, new, arg in evts:
        if src != EVT_SRC_MODE:
            continue
        if new == MODE_MEAS and t_m is None:
            t_m = t
        elif prev == MODE_MEAS and t_m is not None:
            meas.append([t_m, t])
            t_m = None
    if t_m is not None:
        meas.append([t_m, None])
    mrec = sorted((r.t_us, _meas_result_status(r.payload)) for r in by.get(k.K_MEAS, []))
    out_m = []
    for a, b in meas:
        hi = b if b is not None else t_end + 1
        cs = [c for t, c in codes if a <= t <= hi]
        cap = [t for t, prev, new, arg in f3 if new == F3M_CAPTURE and a <= t <= hi]
        done = [t for t, prev, new, arg in f3 if prev == F3M_RESULT and new == F3M_IDLE and a <= t <= hi]
        rs = [s for t, s in mrec if a <= t <= hi + 1]
        out_m.append({"t0_s": a / US_PER_S, "t1_s": None if b is None else b / US_PER_S, "codes": cs,
                      "result_status": rs[-1] if rs else None,
                      "result_s": (done[-1] - cap[0]) / US_PER_S if cap and done else None})
    # 촬영 펄스(ALIGN 채널 3): 펄스 시각 = 레코드 t의 위 비트 + id 하위 30비트
    pulses = []
    for r in by.get(k.K_ALIGN, []):
        ev, res, wait, q, ep = k.decode_align_payload(r.payload)
        if ev >> 30 != k.ALIGN_CH_CAPTURE:
            continue
        ts = (r.t_us & ~k.ALIGN_T_MASK) | (ev & k.ALIGN_T_MASK)
        if ts > r.t_us:
            ts -= k.ALIGN_T_MASK + 1
        pulses.append((ts, res))
    pulses.sort()
    gaps = [(b[0] - a[0]) / US_PER_S for a, b in zip(pulses, pulses[1:]) if b[0] - a[0] < P.F2_MEAS_TIMEOUT_CAPTURE_US]
    # 포인터 보류 구간 = MEAS ∪ Pi BOOT·BUSY (I17)
    iv = [(a, b if b is not None else t_end) for a, b in meas]
    t_p, st = None, PP_OFF
    for t, prev, new, arg in pi:
        d_old, d_new = st in (PP_BOOT, PP_BUSY), new in (PP_BOOT, PP_BUSY)
        if d_new and not d_old:
            t_p = t
        elif d_old and not d_new and t_p is not None:
            iv.append((t_p, t))
            t_p = None
        st = new
    if t_p is not None:
        iv.append((t_p, t_end))
    iv.sort()
    merged = []
    for a, b in iv:
        if merged and a <= merged[-1][1]:
            merged[-1][1] = max(merged[-1][1], b)
        else:
            merged.append([a, b])
    spans = {}
    for r in by.get(k.K_ACT, []):
        act, ident, t_on, t_off = struct.unpack(k.ACT_FMT, r.payload)
        if act == ACT_SERVO:
            spans[(ident, t_on)] = (t_on, t_off)
    on_times = sorted(v[0] for v in spans.values())
    ptr_pw = [(r.t_us, struct.unpack(k.PTR_FMT, r.payload)[4]) for r in by.get(k.K_PTR, [])]
    reqs = [t for t, src, prev, new, arg in evts if src == EVT_SRC_F3_PTR and prev == 0]
    tick = P.SYS_TICK_US
    defer = []
    for a, b in merged:
        defer.append({"t0_s": a / US_PER_S, "t1_s": b / US_PER_S,
                      "requests": sum(1 for t in reqs if a <= t < b),
                      "drives": sum(1 for t in on_times if a + tick < t < b),
                      "powered": sum(1 for t, pw in ptr_pw if a + tick < t < b and pw),
                      "after": sum(1 for t in on_times if b <= t <= b + 2 * tick),
                      "closed": b < t_end})
    return {"pi": [{"t_s": t / US_PER_S, "prev": p_, "new": n_, "arg": a_} for t, p_, n_, a_ in pi],
            "boots": boots, "forced_off": forced, "meas": out_m, "pulses": len(pulses),
            "pulse_drop": sum(1 for _, r in pulses if r != k.ALIGN_OK), "pulse_gaps_s": gaps, "defer": defer,
            "defer_evt": sum(1 for t, src, prev, new, arg in evts if src == EVT_SRC_PTR_DEFER and new == 1)}


def _split_boots(recs):
    """새 부팅 = 레코드 시각이 그때까지의 최대보다 2 × SYS.LOG_STATS_T 넘게 뒤로 감(Pico 시각은 부팅마다 0부터).
    한 부팅 안에서도 종류마다 레코드 시각의 기준이 달라(IMU 판독 시각, 초음파 트리거, ToF INT) 로그 순서와
    시각 순서가 수십 ms 어긋나므로 작은 역행은 경계로 보지 않는다. 로그 버퍼(SYS.LOG_BUF)는 1 s 분량보다 작다."""
    boots, cur, tmax = [], [], None
    for r in recs:
        if cur and r.t_us + 2 * P.SYS_LOG_STATS_T_US < tmax:
            boots.append(cur)
            cur, tmax = [], None
        cur.append(r)
        tmax = r.t_us if tmax is None else max(tmax, r.t_us)
    if cur:
        boots.append(cur)
    return boots


def _boot(idx, recs, scene_down, scene_up) -> Boot:
    by = {}
    for r in recs:
        by.setdefault(r.kind, []).append(r)
    t = np.array([r.t_us for r in recs], dtype=np.int64)
    ts = np.sort(t)
    gaps = np.diff(ts) if len(ts) > 1 else np.array([0])
    big = np.nonzero(gaps > 2 * P.SYS_LOG_STATS_T_US)[0]   # 1 s 통계 두 줄이 빠질 만큼의 공백
    stall = int(len(big))
    stall_list = [{"t_s": float(ts[i]) / US_PER_S, "len_s": float(gaps[i]) / US_PER_S} for i in big]
    cfgs = [k.decode_cfg_payload(r.payload) for r in by.get(k.K_CFG, [])]
    prov = []
    if cfgs:  # 임시값 키 목록: 조각 0..n−1을 이어 붙인다(포트를 열 때마다 같은 묶음이 다시 온다)
        parts = {}
        for c in cfgs:
            parts.setdefault(c.part, c.text)
        n = cfgs[0].nparts
        if all(i in parts for i in range(n)):
            prov = [x for x in "".join(parts[i] for i in range(n)).split(",") if x]
    texts = [(r.t_us, r.payload.decode("utf-8", errors="replace")) for r in by.get(k.K_TEXT, [])]
    stat, init, drop_spans = _stat(texts)
    us = {"down": [], "up": []}
    for r in by.get(k.K_US, []):
        s = k.decode_us_payload(r.payload)
        us["down" if s.ch == k.US_CH_DOWN else "up"].append((r.t_us, s))
    down_t = np.array([x[0] for x in us["down"]], dtype=np.int64)
    up_t = np.array([x[0] for x in us["up"]], dtype=np.int64)
    frame = {"period_us_min": None, "period_us_max": None, "up_minus_down_us_max": None}
    if len(down_t) > 1:
        dp = np.diff(down_t)
        frame.update(period_us_min=int(dp.min()), period_us_max=int(dp.max()), nominal_us=P.US_FRAME_US)
    if len(down_t) and len(up_t):
        j = np.searchsorted(up_t, down_t, side="right")
        ok = j < len(up_t)
        if np.any(ok):
            frame["up_minus_down_us_max"] = int(np.max(up_t[j[ok]] - down_t[ok]))
    c = cfgs[0] if cfgs else None
    return Boot(
        index=idx, t_first_us=int(ts[0]), t_last_us=int(ts[-1]), duration_s=float(ts[-1] - ts[0]) / US_PER_S,
        records=len(recs), reboot_cause=k.REBOOT_NAMES.get(c.reboot_cause, str(c.reboot_cause)) if c else None,
        registry_version=c.registry_version if c else None, registry_sha32=c.registry_sha32 if c else None,
        fw_stage=c.fw_stage if c else None, provisional_keys=prov,
        max_gap_ms=float(gaps.max()) / 1000.0, stall_gaps=stall, stall_list=stall_list,
        counts={k.KINDS.get(kk, f"0x{kk:02X}"): len(v) for kk, v in sorted(by.items())},
        imu=_imu(by.get(k.K_IMU, [])),
        us={"down": _us_channel(us["down"], scene_down), "up": _us_channel(us["up"], scene_up)},
        us_frame=frame, tof=_tof(by.get(k.K_TOF, [])), clock=_clock(by.get(k.K_IMU, []), down_t),
        stat=stat, init=init, drop_spans=drop_spans, s2=_session2(by, int(ts[-1])), s3=_session3(by, int(ts[-1])))


def analyze_bytes(data: bytes, path: str = "<bytes>", scene_down=None, scene_up=None) -> LogReport:
    st = ReadStats()
    recs = list(iter_records(data, st))
    rep = LogReport(path=path, bytes=len(data), records=st.records, crc_errors=st.crc_errors,
                    crc_errors_after_sync=st.crc_errors_after_sync, skipped_bytes=st.skipped_bytes,
                    truncated_tail=st.truncated_tail)
    for i, b in enumerate(_split_boots(recs)):
        rep.boots.append(_boot(i, b, scene_down, scene_up))
    return rep


def analyze_file(path, scene_down=None, scene_up=None) -> LogReport:
    p = Path(path)
    return analyze_bytes(p.read_bytes(), str(p), scene_down, scene_up)


def to_dict(rep: LogReport) -> dict:
    return asdict(rep)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("log")
    ap.add_argument("--scene-down", help="아래 초음파 장면 기준: 'none' 또는 '최소:최대'(m)")
    ap.add_argument("--scene-up", help="위 초음파 장면 기준: 'none' 또는 '최소:최대'(m)")
    ap.add_argument("--json", type=Path)
    a = ap.parse_args(argv)
    rep = analyze_file(a.log, parse_scene(a.scene_down), parse_scene(a.scene_up))
    d = to_dict(rep)
    if a.json:
        a.json.write_text(json.dumps(d, ensure_ascii=False, indent=1), encoding="utf-8")
    print(json.dumps(d, ensure_ascii=False, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())

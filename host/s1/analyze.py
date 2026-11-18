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
문턱은 레지스트리 생성 상수(cane_log.params)에서만 읽는다(CLAUDE.md 규칙 2).

가짜 에코 판정: 이 저장소에 원문 규칙이 없다. 장면 기준(정지한 장면에서 채널마다 있어야 할 표적 거리 범위, 또는 'none' = 표적 없음)을
시험자가 주면, 그 범위 밖의 유효 거리를 '가짜 에코 의심'으로 센다. 기준이 없으면 판정하지 않는다(값을 지어내지 않는다).
"""
from __future__ import annotations

import argparse
import json
import re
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
    (판독 − 펄스 ≤ US.FRAME/2). 창 TIME.CLK_WIN마다 1차 맞춤의 잔차 RMS·최대(창 중 최대)."""
    out = {"pairs": 0, "rms_us_max": None, "max_us_max": None, "windows": 0}
    if not imu_recs or len(down_t) == 0:
        return out
    prev = False
    hi = 0
    last_ts = None
    pairs = []
    for r in imu_recs:
        _, _, ts, fl = k.decode_imu_payload(r.payload)
        if last_ts is not None and ts < last_ts:
            hi += 1
        last_ts = ts
        den = bool(fl & k.IMU_FLAG_DEN)
        if den and not prev:
            i = int(np.searchsorted(down_t, r.t_us, side="right")) - 1
            if i >= 0 and r.t_us - down_t[i] <= P.US_FRAME_US // 2:
                pairs.append(((hi * TS_WRAP + ts) * P.IMU_TS_LSB_US, int(down_t[i])))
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
        stat=stat, init=init, drop_spans=drop_spans)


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

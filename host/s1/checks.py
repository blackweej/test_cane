"""시험 1(센서 벤치)·시험 2(지팡이 장착)에서 로그로 판정하는 항목 (docs/verification.md). 이름의 s1은 옛 단계 번호다.

항목마다 번호(T1-2.3 = 시험 1·층 2·셋째), 확인할 것, 기준, 실패하면 볼 곳, 옛 번호를 둔다.
s1.report(매니페스트 전체)와 s1.capture(기록 끝 요약)가 같은 정의를 쓴다. 측정·세션 뒤 항목처럼 로그 도구가 없는
항목은 docs/verification.md에만 있다.

결과:
  PASS / FAIL   기준이 있는 판정
  판정 불가      근거가 모자람(장면 기준 없음, 표본 부족 등)
  보고          원문에 문턱이 없어 값만 보인다(문턱을 지어내지 않는다, CLAUDE.md 규칙 11)
  해당 없음      이 로그에는 묻지 않는다
진단: 한 로그 안에서 층 0부터 위로 본다. 가장 아래 실패 층이 첫 의심 위치이고, 그보다 위의 실패에는
"아래 층 실패의 영향일 수 있음"을 붙인다.
문턱은 레지스트리 생성 상수(cane_log.params)와 원문 수치에서만 온다(CLAUDE.md 규칙 2).
"""
from __future__ import annotations

import math
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from cane_log.kinds import sha32_of  # noqa: E402
from cane_log.params import REGISTRY_SHA256, REGISTRY_VERSION  # noqa: E402
from cane_log.params import params as P  # noqa: E402

from s1.analyze import US_PER_S, Boot, LogReport  # noqa: E402

PASS, FAIL, UNDECIDED, REPORT, NA = "PASS", "FAIL", "판정 불가", "보고", "해당 없음"
JUDGE = "판정"
DEFAULT_DURATION_S = 3600     # 시험 1 "1시간 기록"(옛 C1·C2)의 값이라 레지스트리 키가 아니다
LONG_PURPOSES = ("crc1h", "seq1h")
SHOW_MAX = 5                  # 값 칸에 늘어놓을 사례 수(표시용, 판정에 쓰지 않음)
POSE_DROP_MAX = 0.01          # T1-2.11 자세 지연 폐기율 < 1 %(옛 S3 통과 조건, docs/verification.md)라 레지스트리 키가 아니다
FW_STAGE_SESSION1 = 11        # CFG 펌웨어 판: 1 = S1 로그 빌드(판정 없음), 11–14 = 개발 세션 1–4(firmware/src/core1/cfg_stat.c)
FW_STAGE_SESSION2 = 12
US_LAG_MAX = 3                # 시작했지만 아직 안 끝난 바퀴: 도는 것 1 + PIO RX FIFO 2바퀴분(구조 값, us_seq.c). 넘으면 거리와 시각의 짝이 밀림(§13 #55)
FW_STAGE_SESSION3 = 13
RESULT_P99_MAX_S = 3.0        # T1-4.11 "Pi 준비 뒤 RESULT 99 백분위 ≤ 3 s"(최종 v3 요구, docs/verification.md)라 레지스트리 키가 아니다
P99 = 99
F2ST_FAIL_MIN = 0x80          # F2_STATUS 실패 사유의 시작(§9.4)
SLEW_F32_TOL = 1e-3           # 경사 속도 비교의 f32 반올림 여유(상대). 설계 문턱이 아니라 수치 여유다
# 세션 2 벤치 기록의 목적(s1.capture --purpose). 시험 1은 1시간 기록 말고도 이 기록들을 세션 2 항목에만 쓴다
S2_PURPOSES = ("ptr", "ptr_stall", "ptr_slip", "ptr_behind", "ble", "i17", "meas", "tmo")   # i17·meas·tmo는 세션 3
MS_PER_S = 1000.0             # 단위 정의
US_PER_MS = 1000.0            # 단위 정의
MILLI = 1000.0                # odr_mhz(mHz) → Hz
V0_SCENES = {"indoor": "실내", "sidewalk": "보도", "slope": "경사", "curb": "연석", "sunlight": "직사광",
             "oblique_sweep": "비스듬한 스윕"}
TESTS = {1: "시험 1 — 센서 벤치(지팡이 없음)", 2: "시험 2 — 지팡이 장착"}
LAYERS = {
    1: {0: "기록·판", 1: "센서 하나씩", 2: "시각·순서", 3: "전원", 4: "기능 동작"},
    2: {0: "장착 기하", 1: "기구 결합", 2: "환경", 3: "보행 기록", 4: "기능 종단", 5: "사람 시험"},
}


def purposes(entry: dict) -> list[str]:
    return list(entry.get("purpose") or [])


def is_long(entry: dict) -> bool:
    return any(p in LONG_PURPOSES for p in purposes(entry))


def is_s2(entry: dict) -> bool:
    return any(p in S2_PURPOSES for p in purposes(entry))


def _has(*ps):
    def f(entry: dict) -> bool:
        return any(p in purposes(entry) for p in ps)
    return f


@dataclass
class Ctx:
    entry: dict
    rep: LogReport
    dur_min: float

    @property
    def boot(self) -> Boot | None:
        return self.rep.longest


Judge = Callable[[Ctx], "tuple[str, str]"]


def _always(entry: dict) -> bool:
    return True


@dataclass(frozen=True)
class Item:
    id: str
    title: str
    kind: str                                   # 판정 | 보고
    criterion: str
    suspect: str
    origin: str
    judge: Judge | None = None                  # 로그 하나를 본다
    applies: Callable[[dict], bool] = _always   # 이 로그(매니페스트 항목)에 묻는가
    gate: bool = True                           # 판정 항목 중 시험 판정·종료 코드에 넣는가
    agg: str = "any"                            # 여러 로그: any = 하나라도 PASS, all = 모두 PASS
    cross: Callable[[list, float], "tuple[str, str]"] | None = None   # 로그 묶음 전체를 한 번에 본다
    short_ok: bool = False                      # 시험 1에서 1시간 기록이 아닌 세션 2 벤치 기록에도 묻는다

    @property
    def test(self) -> int:
        return int(self.id[1])

    @property
    def layer(self) -> int:
        return int(self.id.split("-")[1].split(".")[0])


# ---------------------------------------------------------------- 표시 도우미

def _more(xs) -> str:
    return f" 외 {len(xs) - SHOW_MAX}개" if len(xs) > SHOW_MAX else ""


def _span_txt(s: dict) -> str:
    t = f"{s['t0_s']:.0f} s" if s["t0_s"] == s["t1_s"] else f"{s['t0_s']:.0f}–{s['t1_s']:.0f} s"
    return f"{t} IMU +{s['imu']}·기타 +{s['oth']}"


def _echo_txt(s: dict) -> str:
    if s["n"] == 1:
        return f"{s['t0_s']:.2f} s {s['r_min_m']:.3f} m"
    return f"{s['t0_s']:.1f}–{s['t1_s']:.1f} s {s['n']}번 {s['r_min_m']:.2f}–{s['r_max_m']:.2f} m"


def _need_boot(fn):
    def wrapped(c: Ctx):
        b = c.boot
        if b is None:
            return FAIL, "레코드 없음"
        return fn(c, b)
    return wrapped


# ---------------------------------------------------------------- 시험 1 층 0: 기록·판

@_need_boot
def _fw(c, b):
    if "unconn" in b.stat:
        if b.fw_stage is not None and b.fw_stage >= FW_STAGE_SESSION2 and "us_hold" not in b.stat:
            return FAIL, "S1STAT에 us_hold 없음: 초음파 시각이 6바퀴 밀리는 펌웨어(세션 2–2026-11-22). IMU 자료만 쓴다"
        return PASS, f"S1STAT unconn={b.stat['unconn']}(포트가 닫혀 넣지 않은 레코드)"
    if not b.stat:
        return FAIL, "S1STAT 없음"
    return FAIL, "S1STAT에 unconn 없음: 묵은 버퍼 수정(2026-11-17) 전 펌웨어"


@_need_boot
def _registry(c, b):
    if b.registry_sha32 is None:
        return FAIL, "CFG 없음"
    host = sha32_of(REGISTRY_SHA256)
    if b.registry_sha32 == host:
        return PASS, f"레지스트리 v{b.registry_version}, SHA 앞 4 B 일치"
    return FAIL, f"펌웨어 v{b.registry_version}·{b.registry_sha32:08x} ≠ 호스트 v{REGISTRY_VERSION}·{host:08x}"


def _crc(c):
    r = c.rep
    if r.records == 0:
        return FAIL, "레코드 없음"
    return (PASS if r.crc_errors_after_sync == 0 else FAIL,
            f"첫 정상 레코드 뒤 {r.crc_errors_after_sync}, 전체 {r.crc_errors}, 건너뛴 바이트 {r.skipped_bytes}")


def _one_boot(c):
    bs = c.rep.boots
    if not bs:
        return FAIL, "레코드 없음"
    causes = ", ".join(str(b.reboot_cause) for b in bs)
    return (PASS if len(bs) == 1 else FAIL), f"부팅 {len(bs)}번(CFG 재부팅 원인: {causes})"


@_need_boot
def _gaps(c, b):
    if not b.stall_list:
        return PASS, f"최대 공백 {b.max_gap_ms / MS_PER_S:.2f} s"
    parts = []
    for g in b.stall_list[:SHOW_MAX]:
        # 공백 동안의 버림은 공백 뒤 첫 S1STAT a 줄에 나온다(공백 중의 통계 줄도 함께 버려지므로)
        end = g["t_s"] + g["len_s"] + P.SYS_LOG_STATS_T_SI
        drop = sum(s["imu"] for s in b.drop_spans if s["t0_s"] <= end and s["t1_s"] >= g["t_s"])
        parts.append(f"{g['t_s']:.1f} s부터 {g['len_s']:.1f} s" + (f"(그사이 IMU 버림 +{drop})" if drop else "(버림 없음)"))
    return FAIL, f"공백 {len(b.stall_list)}번: " + ", ".join(parts) + _more(b.stall_list)


def _length(c):
    b = c.boot
    if b is None:
        return FAIL, "레코드 없음"
    return (PASS if b.duration_s >= c.dur_min else FAIL), f"{b.duration_s:.0f} s(기준 ≥ {c.dur_min:.0f} s)"


@_need_boot
def _drops(c, b):
    st = b.stat
    keys = ("imu_drop", "oth_drop", "q0_drop", "boot_skip", "free_min", "unconn")
    v = ", ".join(f"{k}={st[k]}" for k in keys if k in st) or "S1STAT 없음"
    if b.drop_spans:
        v += "; 버린 때: " + ", ".join(_span_txt(s) for s in b.drop_spans[:SHOW_MAX]) + _more(b.drop_spans)
    return REPORT, v


# ---------------------------------------------------------------- 시험 1 층 1: 센서 하나씩

def _init_flag(key, want, also=None):
    @_need_boot
    def j(c, b):
        i = b.init
        if not i:
            return FAIL, "S1INIT 없음"
        ok = i.get(key) == want and (also is None or i.get(also[0]) == also[1])
        shown = [key] + ([also[0]] if also else []) + (["whoami"] if key == "imu" else [])
        return (PASS if ok else FAIL), ", ".join(f"{x}={i.get(x)}" for x in shown)
    return j


@_need_boot
def _imu_rate(c, b):
    v = f"{b.imu['rate_hz']:.0f} Hz(설정 IMU.ODR {P.IMU_ODR} Hz"
    if "odr_mhz" in b.stat:
        v += f", 펌웨어 추정 {b.stat['odr_mhz'] / MILLI:.0f} Hz"
    return REPORT, v + ")"


@_need_boot
def _ts_stale(c, b):
    if b.imu["records"] == 0:
        return FAIL, "IMU 레코드 없음"
    n = b.imu["ts_stale"]
    return (PASS if n == 0 else FAIL), f"ts_stale {n}"


@_need_boot
def _accel_norm(c, b):
    m = b.imu.get("accel_norm_mean_mg")
    return REPORT, "IMU 레코드 없음" if m is None else f"평균 {m:.0f} mg"


@_need_boot
def _imu_sat(c, b):
    i = b.imu
    if i["records"] == 0:
        return REPORT, "IMU 레코드 없음"
    return REPORT, f"자이로 포화 {i['gyro_sat']}, 가속도 포화 {i['accel_sat']}, |ω| 최대 {i['gyro_norm_max_dps']:.0f} dps"


def _us_resp(ch):
    @_need_boot
    def j(c, b):
        u = b.us[ch]
        if u.pings == 0:
            return FAIL, "핑 없음"
        return (PASS if u.no_response == 0 else FAIL), f"no_response {u.no_response} / 핑 {u.pings}"
    return j


@_need_boot
def _up_hold(c, b):
    u = b.us["up"]
    return REPORT, f"fall_timeout {u.fall_timeout} / 핑 {u.pings}, 무에코 {u.noecho}"


@_need_boot
def _distance(c, b):
    parts = []
    for ch, name in (("down", "아래"), ("up", "위")):
        u = b.us[ch]
        r = "—" if u.r_median_m is None else f"{u.r_median_m:.3f} m"
        parts.append(f"{name} 중앙값 {r}(유효 {u.valid}/{u.pings}, 장면 {u.scene or '없음'})")
    return REPORT, ", ".join(parts)


@_need_boot
def _tof_read(c, b):
    t = b.tof
    if not t["frames"]:
        return FAIL, "ToF 프레임 없음"
    lim = P.TOF_READ_T_US / MS_PER_S
    return (PASS if t["read_ms_max"] <= lim else FAIL,
            f"최대 {t['read_ms_max']:.1f} ms, 99 백분위 {t['read_ms_p99']:.1f} ms(TOF.READ_T {lim:g} ms)")


@_need_boot
def _tof_poll(c, b):
    if "tof_poll" not in b.stat:
        return UNDECIDED, "S1STAT에 tof_poll 없음"
    n = b.stat["tof_poll"]
    return (PASS if n == 0 else FAIL), f"tof_poll {n}, tof_int {b.stat.get('tof_int', '—')}"


@_need_boot
def _tof_dup(c, b):
    t = b.tof
    if not t["frames"]:
        return FAIL, "ToF 프레임 없음"
    n = t.get("dup_frames", 0)
    return (PASS if n == 0 else FAIL), f"같은 프레임을 두 번 읽은 수 {n} / 프레임 {t['frames']}"


@_need_boot
def _tof_period(c, b):
    t = b.tof
    if not t["frames"]:
        return REPORT, "ToF 프레임 없음"
    per = t.get("period_ms_median")
    v = (f"중복 뺀 주기 중앙값 {'—' if per is None else f'{per:.1f} ms'}(TOF.RATE {P.TOF_RATE} Hz = "
         f"{MS_PER_S / P.TOF_RATE_SI:.1f} ms), 1 s 창 최저 {t['rate_min_window_hz']:g} Hz")
    if "tof_err" in b.stat:
        v += f", 판독 오류 tof_err {b.stat['tof_err']}"
    return REPORT, v


@_need_boot
def _tof_valid(c, b):
    t = b.tof
    if not t["frames"] or t.get("valid_zone_share") is None:
        return REPORT, "ToF 프레임 없음"
    hist = sorted((t.get("status_hist") or {}).items(), key=lambda kv: -kv[1])
    top = ", ".join(f"{s}:{n}" for s, n in hist[:SHOW_MAX]) + _more(hist)
    return REPORT, f"유효 존 비율 {t['valid_zone_share']:.3f}(TOF.VALID_STATUS {list(P.TOF_VALID_STATUS)}), 상태 분포 {top}"


# ---------------------------------------------------------------- 시험 1 층 2: 시각·순서

@_need_boot
def _fifo(c, b):
    st = b.stat
    if "gap_viol" not in st or "fifo_ovr" not in st:
        return UNDECIDED, "S1STAT에 gap_viol·fifo_ovr 없음"
    ok = st["gap_viol"] == 0 and st["fifo_ovr"] == 0
    return (PASS if ok else FAIL, f"gap_viol {st['gap_viol']}, fifo_ovr {st['fifo_ovr']}, 최대 판독 간격 "
            f"{st.get('gap_max', '—')} µs(IMU.FIFO_READ_MAX {P.IMU_FIFO_READ_MAX_US} µs)")


@_need_boot
def _missing(c, b):
    return REPORT, (f"칩 타임스탬프로 빠진 표본 {b.imu['missing_by_chip_ts']}, 로그 버퍼 버림 imu_drop "
                    f"{b.stat.get('imu_drop', '—')}, 큐 버림 q0_drop {b.stat.get('q0_drop', '—')}")


@_need_boot
def _den(c, b):
    p = b.us["down"].pings
    if p == 0:
        return UNDECIDED, "아래 초음파 핑 없음"
    rise, marks = b.imu["den_rising"], b.imu["den_marks"]
    v = f"DEN 표시 {rise} / 아래 핑 {p} = {rise / p:.3f}"
    if rise:
        v += f", 표시 표본 ÷ 오름 {marks / rise:.2f}"
    return (PASS if rise > 0 else FAIL), v


@_need_boot
def _clock(c, b):
    k = b.clock
    if k.get("rms_us_max") is None:
        return UNDECIDED, f"DEN ↔ 펄스 짝 {k.get('pairs', 0)}개로는 맞출 수 없다"
    ok = k["rms_us_max"] <= P.TIME_CLK_RESID_RMS_US and k["max_us_max"] <= P.TIME_CLK_RESID_MAX_US
    return (PASS if ok else FAIL, f"창별 RMS 최대 {k['rms_us_max']:.0f} µs, 최대 {k['max_us_max']:.0f} µs"
            f"(TIME.CLK_RESID {P.TIME_CLK_RESID_RMS_US}·{P.TIME_CLK_RESID_MAX_US} µs), 창 {k['windows']}개"
            + (f", 짝 없는 DEN 표시 {k['unpaired']}개(펌웨어처럼 버림)" if k.get("unpaired") else ""))


@_need_boot
def _frame(c, b):
    st = b.stat
    if "us_ovr" not in st or "us_rst" not in st:
        return UNDECIDED, "S1STAT에 us_ovr·us_rst 없음"
    v = f"us_ovr {st['us_ovr']}, us_rst {st['us_rst']}"
    f = b.us_frame
    if f.get("period_us_min") is not None:
        v += (f", 바퀴 {f['period_us_min'] / MS_PER_S:.2f}–{f['period_us_max'] / MS_PER_S:.2f} ms"
              f"(US.FRAME {P.US_FRAME} ms)")
    ok = st["us_ovr"] == 0 and st["us_rst"] == 0
    if "us_hold" in st:
        v += f", us_hold {st['us_hold']}, us_sync {st.get('us_sync', 0)}"
        ok = ok and st["us_hold"] == 0 and st.get("us_sync", 0) == 0
    if "us_start" in st and "us_done" in st:
        lag = st["us_start"] - st["us_done"]
        v += f", 시작 − 끝 {lag}바퀴"
        ok = ok and lag <= US_LAG_MAX
    return (PASS if ok else FAIL), v


def _ping_gap_limit_ms(ch: str) -> float:
    """핑 간격 상한. 아래: 1/USU.RATE_MIN. 위: US.FRAME + US.NOECHO_MAX(2026-12-01 사용자 결정).
    위 트리거는 아래 에코가 끝난 뒤 US.GUARD에 나가고(명세 §5.6 us_seq 2–3단계), 아래 듣기는 US.NOECHO_MAX에서 끊기므로
    (us_seq.c down_wait) 바퀴 안의 위 핑 자리가 최대 US.NOECHO_MAX만큼 움직인다. 정상 순차기에서 위 핑 간격 < FRAME + NOECHO_MAX,
    바퀴 하나를 놓치면 ≥ 2·FRAME − NOECHO_MAX라 여전히 FAIL이다. 1 s 창 최저 ≥ USU.RATE_MIN은 두 채널 같다."""
    if ch == "up":
        return (P.US_FRAME_US + P.US_NOECHO_MAX_US) / US_PER_MS
    return MS_PER_S / P.USU_RATE_MIN_SI


def _us_rate(ch):
    @_need_boot
    def j(c, b):
        u = b.us[ch]
        if u.pings < 2:
            return FAIL, f"핑 {u.pings}개"
        lim_ms = _ping_gap_limit_ms(ch)
        ok = u.rate_min_window_hz >= P.USU_RATE_MIN_SI and 0 < u.interval_max_ms <= lim_ms
        v = f"1 s 창 최저 {u.rate_min_window_hz:g} Hz, 평균 {u.rate_mean_hz:.2f} Hz, 핑 간격 최대 {u.interval_max_ms:.1f} ms"
        if u.interval_max_at_s is not None:
            v += f"({u.interval_max_at_s:.1f} s에 끝남)"
        return (PASS if ok else FAIL), v
    return j


@_need_boot
def _false_echo(c, b):
    d, u = b.us["down"], b.us["up"]
    if d.false_echo_suspect is None or u.false_echo_suspect is None:
        return UNDECIDED, "장면 기준(capture --scene-down·--scene-up)이 없다"
    n = d.false_echo_suspect + u.false_echo_suspect
    parts = [f"아래({d.scene}) {d.false_echo_suspect}, 위({u.scene}) {u.false_echo_suspect}"]
    ex = sorted([("아래", s) for s in d.false_echo_spans or []] + [("위", s) for s in u.false_echo_spans or []],
                key=lambda x: x[1]["t0_s"])
    if ex:
        parts.append("때: " + ", ".join(f"{ch} {_echo_txt(s)}" for ch, s in ex[:SHOW_MAX]) + _more(ex))
    return (PASS if n == 0 else FAIL), "; ".join(parts)


@_need_boot
def _pose_drop(c, b):
    """S1STAT d(세션 1 펌웨어): 거리 사건 중 자세 조회가 TIME.ALIGN_WAIT 안에 안 돼 버린 비율(명세 §5.3).
    판정 경로가 없는 펌웨어(S1 로그 빌드)의 기록에는 이 항목이 없다: 해당 없음(시험 판정을 막지 않는다)."""
    st = b.stat
    if b.fw_stage is not None and b.fw_stage < FW_STAGE_SESSION1:
        return NA, f"펌웨어 판 {b.fw_stage}: 판정 경로가 없는 S1 로그 빌드(세션 1 펌웨어부터 판정)"
    if any(key not in st for key in ("ev_us", "ev_usu", "ev_tof", "al_drop")):
        return UNDECIDED, "S1STAT d 없음(세션 1 펌웨어인데 통계 줄이 없다: 기록 경로·펌웨어 판 확인)"
    n = st["ev_us"] + st["ev_usu"] + st["ev_tof"]
    if n == 0:
        return UNDECIDED, "거리 사건 0"
    r = st["al_drop"] / n
    v = (f"버림 {st['al_drop']} / 사건 {n} = {100 * r:.3f} %, 기다린 사건 {st.get('al_wait', 0)}, "
         f"최대 대기 {st.get('al_wait_max', 0)} µs(TIME.ALIGN_WAIT {P.TIME_ALIGN_WAIT} ms), "
         f"자세 없음(IMU 무효) {st.get('al_nopose', 0)}, 대기 칸 넘침 {st.get('pend_full', 0)}")
    return (PASS if r < POSE_DROP_MAX and st.get("pend_full", 0) == 0 else FAIL), v


@_need_boot
def _tof_latency(c, b):
    p = b.tof.get("int_to_read_ms_p99")
    return REPORT, "ToF 프레임 없음" if p is None else f"INT → 판독 시작 99 백분위 {p:.2f} ms"


# ---------------------------------------------------------------- 시험 1 층 3: 전원

@_need_boot
def _keepalive(c, b):
    if "ka" not in b.stat:
        return REPORT, "S1STAT에 ka 없음"
    expect = int((b.t_last_us / US_PER_S) // P.PWR_KEEPALIVE_PERIOD_SI)
    return REPORT, f"ka {b.stat['ka']}(부팅 뒤 시간 ÷ PWR.KEEPALIVE 주기 {P.PWR_KEEPALIVE_PERIOD} s ≈ {expect})"


# ---------------------------------------------------------------- 시험 2

def _fs_review(c):
    boots = c.rep.boots
    if not boots or all(b.imu["records"] == 0 for b in boots):
        return REPORT, "IMU 레코드 없음"
    over = sum(b.imu["gyro_over_review"] for b in boots)
    mx = max(b.imu["gyro_norm_max_dps"] or 0.0 for b in boots)
    lim = math.degrees(P.IMU_FS_G_SI * P.IMU_FS_REVIEW_FRAC)
    v = (f"|ω| 최대 {mx:.0f} dps, {lim:.0f} dps 넘는 표본 {over}, 자이로 포화 {sum(b.imu['gyro_sat'] for b in boots)}, "
         f"가속도 포화 {sum(b.imu['accel_sat'] for b in boots)}")
    return REPORT, ("재검토 필요: " + v) if over else v


def v0_usable(rep: LogReport) -> bool:
    """옛 C3의 '쓸 수 있는 로그': 한 부팅, 첫 정상 레코드 뒤 CRC 오류 0, IMU·US·TOF 레코드가 모두 있음."""
    b = rep.longest
    return (b is not None and len(rep.boots) == 1 and rep.crc_errors_after_sync == 0
            and all(b.counts.get(x, 0) > 0 for x in ("IMU", "US", "TOF")))


def _v0_set(pairs, dur_min):
    have: dict = {}
    for e, r in pairs:
        if "v0" in purposes(e):
            have.setdefault(e.get("scene"), []).append(v0_usable(r))
    missing = [name for sid, name in V0_SCENES.items() if not any(have.get(sid, []))]
    v = "쓸 수 있는 기록/전체: " + ", ".join(
        f"{name} {sum(have.get(sid, []))}/{len(have.get(sid, []))}" for sid, name in V0_SCENES.items())
    if missing:
        v += "; 빠짐: " + ", ".join(missing)
    return (PASS if not missing else FAIL), v


def _hour(c):
    e, r, b = c.entry, c.rep, c.boot
    if e.get("power") != "cell":
        return UNDECIDED, "셀 전원 기록이 아니다(capture --power cell)"
    if b is None:
        return FAIL, "레코드 없음"
    if len(r.boots) > 1:
        return FAIL, f"부팅 {len(r.boots)}번: 도중에 꺼졌다(원인 {', '.join(str(x.reboot_cause) for x in r.boots)})"
    start_s = b.t_first_us / US_PER_S
    if start_s >= c.dur_min:
        return PASS, f"늦게 연결: 부팅 뒤 {start_s:.0f} s에 첫 레코드(재부팅 없음)"
    if b.duration_s >= c.dur_min:
        if b.stall_gaps:
            return FAIL, f"연속 기록인데 공백 {b.stall_gaps}번"
        if e.get("vbus") != "cut":
            return UNDECIDED, "VBUS가 이어진 케이블로 연속 기록: 노트북이 Pico를 먹였을 수 있다"
        return PASS, f"연속 기록 {b.duration_s:.0f} s, 공백 없음"
    return FAIL, f"부팅 뒤 {b.t_last_us / US_PER_S:.0f} s까지만 기록(기준 ≥ {c.dur_min:.0f} s)"


# ---------------------------------------------------------------- 항목 표

def _rate_item(n, ch, name):
    gap = "US.FRAME + US.NOECHO_MAX(위 핑은 아래 에코 끝에 매여 바퀴 안에서 움직인다)" if ch == "up" else "1/USU.RATE_MIN"
    return Item(f"T1-2.{n}", f"{name} 초음파 주기", JUDGE,
                f"1 s 창 최저 ≥ USU.RATE_MIN, 핑 간격 최대 ≤ {gap}",
                "같은 때 T1-0.5 공백이나 oth_drop이 있으면 기록 경로, 아니면 순차기(us_seq)·바퀴(T1-2.5)", "C2",
                _us_rate(ch))


# ---------------------------------------------------------------- 시험 1 층 4: 기능 동작(세션 2 포인터·BLE)

def _need_s2(fn):
    @_need_boot
    def wrapped(c, b):
        if b.fw_stage is None or b.fw_stage < FW_STAGE_SESSION2:
            return NA, f"펌웨어 판 {b.fw_stage}: 세션 2 펌웨어(판 ≥ {FW_STAGE_SESSION2})가 아니다"
        return fn(c, b, b.s2)
    return wrapped


def _t(x) -> str:
    return f"{x:.1f} s"


@_need_s2
def _ptr_power_slew(c, b, s):
    mv = s.get("moves", [])
    if not mv:
        return UNDECIDED, f"구동 없음(PTR 레코드 {s.get('ptr_records', 0)}): 포인터 요청을 낸 기록이 필요하다"
    rates = [m["slew_max_dps"] for m in mv if m["slew_max_dps"] is not None]
    top = max(rates) if rates else None
    lim = P.PTR_SLEW * (1.0 + SLEW_F32_TOL)
    over = [m for m in mv if m["slew_max_dps"] is not None and m["slew_max_dps"] > lim]
    viol = s.get("ptr_state_power_viol", [])
    unpow = [m for m in mv if m["unpowered"]]
    v = (f"구동 {len(mv)}번, 경사 최대 {top:.1f} °/s(PTR.SLEW {P.PTR_SLEW} °/s)" if top is not None
         else f"구동 {len(mv)}번, 경사 표본 없음")
    v += f", 쉬는 중 펄스·걸림 중 전원 {len(viol)}, 구동 중 전원 꺼짐 {len(unpow)}"
    bad = over or viol or unpow
    if bad:
        v += "; " + ", ".join([f"{_t(m['t0_s'])} {m['slew_max_dps']:.0f} °/s" for m in over[:SHOW_MAX]]
                              + [f"{_t(x['t_s'])} 상태 {x['state']} 전원 {x['power']} 펄스 {x['pulse_us']}"
                                 for x in viol[:SHOW_MAX]])
        return FAIL, v
    return (PASS if top is not None else UNDECIDED), v


@_need_s2
def _ptr_arrive(c, b, s):
    done = [m for m in s.get("moves", []) if m["arrive_err_deg"] is not None]
    if not done:
        return UNDECIDED, "HOLD까지 간 구동 없음"
    far = [m for m in done if m["arrive_err_deg"] > P.PTR_ARRIVE_TOL]
    worst = max(m["arrive_err_deg"] for m in done)
    v = f"도착 {len(done)}번, 최대 오차 {worst:.2f}°(± PTR.ARRIVE_TOL {P.PTR_ARRIVE_TOL}°)"
    if far:
        return FAIL, v + "; " + ", ".join(f"{_t(m['t0_s'])} → {m['to_deg']:.1f}° 오차 {m['arrive_err_deg']:.1f}°"
                                          for m in far[:SHOW_MAX]) + _more(far)
    return PASS, v


@_need_s2
def _ptr_stall(c, b, s):
    st = s.get("stalls", [])
    if not st:
        return FAIL, "걸림을 감지하지 못했다(축을 막은 기록인데 STALLED 없음)"
    bad = [x for x in st if x["power"] or x["pulse_us"]]
    faults = s.get("ptr_fault_t_s", [])
    v = f"걸림 {len(st)}번(첫 {_t(st[0]['t_s'])}), FAULT 0x0B {len(faults)}번"
    if bad:
        return FAIL, v + "; 걸린 순간 전원·펄스가 남음: " + ", ".join(_t(x["t_s"]) for x in bad[:SHOW_MAX])
    if not faults:
        return FAIL, v + "; FAULT 0x0B 없음"
    return PASS, v + ", 걸린 순간 펄스·서보 전원 0"


@_need_s2
def _ptr_slip(c, b, s):
    sl = s.get("slips", [])
    if not sl:
        return FAIL, "밀림 없음(손가락으로 민 기록인데 SLIP_WAIT 없음)"
    mv = s.get("moves", [])
    fought = [x for x in sl if x["fought"]]
    unresolved = []
    for x in sl:
        if x["next_state"] == 1:   # 다시 보냄 → 그 구동이 도착해야 한다
            m = mv[x["move_index"]] if x["move_index"] is not None and x["move_index"] < len(mv) else None
            if m is None or m["arrive_err_deg"] is None or m["arrive_err_deg"] > P.PTR_ARRIVE_TOL:
                unresolved.append(x)
        elif x["next_state"] is None:
            unresolved.append(x)
    v = f"밀림 {len(sl)}번, 누르는 동안 맞서 돈 것 {len(fought)}, 떼고 다시 맞추지 못한 것 {len(unresolved)}"
    if fought or unresolved:
        return FAIL, v + "; " + ", ".join(_t(x["t0_s"]) for x in (fought + unresolved)[:SHOW_MAX])
    return PASS, v


@_need_s2
def _ptr_behind(c, b, s):
    fl = s.get("ptr_end_flips_t_s", [])
    v = f"끝 요청 {s.get('ptr_end_requests', 0)}번(요청 {s.get('ptr_requests', 0)}), 반대 끝으로 뒤집힘 {len(fl)}"
    if not s.get("ptr_end_requests"):
        return UNDECIDED, v + ": 목표를 뒤쪽에 둔 기록이 필요하다"
    if fl:
        return FAIL, v + ": " + ", ".join(_t(t) for t in fl[:SHOW_MAX]) + _more(fl)
    return PASS, v


@_need_s2
def _ble_roundtrip(c, b, s):
    ni = s.get("nav_input", {})
    if not ni.get("n"):
        return FAIL, f"nav_input 0(연결 {ni.get('connects', 0)}번)"
    v = (f"nav_input {ni['n']}개 {ni['rate_hz']:.2f} Hz, 길이 오류 {ni['bad_len']}, 순번 누락 {ni['missed']}, "
         f"중복 {ni['dup']}, 연결 {ni['connects']}번. 순번 반향(nav_status 바이트 4)은 앱 기록으로 본다")
    return (FAIL if ni["bad_len"] or ni["missed"] else PASS), v


def _need_s3(fn):
    @_need_boot
    def wrapped(c, b):
        if b.fw_stage is None or b.fw_stage < FW_STAGE_SESSION3:
            return NA, f"펌웨어 판 {b.fw_stage}: 세션 3 펌웨어(판 ≥ {FW_STAGE_SESSION3})가 아니다"
        return fn(c, b, b.s3)
    return wrapped


@_need_s3
def _pi_boot(c, b, s):
    bs = s.get("boots", [])
    if not bs:
        return REPORT, "Pi 기동 없음"
    ok = [x["s"] for x in bs if x["to"] == 2]
    v = f"기동 {len(bs)}번, READY까지 {len(ok)}번"
    if ok:
        v += f" {min(ok):.1f}–{max(ok):.1f} s(PI.T_BOOT {P.PI_T_BOOT_SI:.0f} s)"
    v += f", 실패 {len(bs) - len(ok)}, 강제 차단 {s.get('forced_off', 0)}. 에너지(PI.E_BOOT·P_IDLE)는 측정"
    return REPORT, v


@_need_s3
def _i17(c, b, s):
    dv = [d for d in s.get("defer", []) if d["requests"]]
    if not dv:
        return UNDECIDED, f"보류 구간 {len(s.get('defer', []))}개 중 포인터 요청이 있던 구간 없음: 측정 중에 목표를 바꾼 기록이 필요하다"
    bad = [d for d in dv if d["drives"] or d["powered"] or (d["closed"] and d["after"] != 1)]
    v = (f"요청이 있던 보류 구간 {len(dv)}개: 안의 구동 {sum(d['drives'] for d in dv)}, 서보 전원 켜진 PTR "
         f"{sum(d['powered'] for d in dv)}, 풀린 뒤 구동 {[d['after'] for d in dv]}(기대 1)")
    if bad:
        return FAIL, v + "; " + ", ".join(f"{d['t0_s']:.1f}–{d['t1_s']:.1f} s" for d in bad[:SHOW_MAX])
    return PASS, v


@_need_s3
def _result_time(c, b, s):
    rt = [m["result_s"] for m in s.get("meas", []) if m["result_s"] is not None]
    g = s.get("pulse_gaps_s", [])
    gtxt = (f", 노출 간격 {min(g):.2f}–{max(g):.2f} s(CAP.SWITCH_T {P.CAP_SWITCH_T_SI:.1f} s)" if g else "")
    if not rt:
        return UNDECIDED, f"RESULT까지 간 측정 없음(측정 {len(s.get('meas', []))}번){gtxt}"
    p99 = float(np.percentile(rt, P99))
    v = f"측정 {len(rt)}번, Pi 준비(CAPTURE_REQ) 뒤 RESULT 99 백분위 {p99:.2f} s, 최대 {max(rt):.2f} s{gtxt}"
    return (PASS if p99 <= RESULT_P99_MAX_S else FAIL), v


def _meas_bound_s() -> float:
    """측정 하나가 가장 오래 걸릴 수 있는 시간: Pi 기동 대기 + (재촬영 + 1) × (촬영 + 결과) 상한 + 틱 둘"""
    ready = P.PI_T_BOOT_SI * P.F2_MEAS_TIMEOUT_READY_FACTOR
    per = P.F2_MEAS_TIMEOUT_CAPTURE_SI + P.F2_MEAS_TIMEOUT_RESULT_SI
    return ready + (P.F2_RETAKE_MOTION + 1) * per + 2 * P.SYS_TICK_SI


@_need_s3
def _timeouts(c, b, s):
    ms = s.get("meas", [])
    if not ms:
        return UNDECIDED, "측정 없음"
    bound = _meas_bound_s()
    hang = [m for m in ms if m["t1_s"] is None or m["t1_s"] - m["t0_s"] > bound]
    nores = [m for m in ms if m["t1_s"] is not None and m["result_status"] != 0 and
             not any(cd >= F2ST_FAIL_MIN for cd in m["codes"])]
    fails = {}
    for m in ms:
        for cd in m["codes"]:
            if cd >= F2ST_FAIL_MIN:
                fails[f"0x{cd:02X}"] = fails.get(f"0x{cd:02X}", 0) + 1
    ok = sum(1 for m in ms if m["result_status"] == 0)
    v = (f"측정 {len(ms)}번(OK {ok}), 실패 사유 {fails or '없음'}, 상한 {bound:.1f} s 넘거나 안 끝남 {len(hang)}, "
         f"끝 사유 없음 {len(nores)}")
    if hang or nores:
        return FAIL, v + "; " + ", ".join(f"{m['t0_s']:.1f} s" for m in (hang + nores)[:SHOW_MAX])
    return PASS, v


S3_T1_ITEMS: list[Item] = [
    Item("T1-3.3", "Pi 기동·에너지", REPORT, "보고: 기동마다 READY까지 시간(PI.T_BOOT). 에너지 PI.E_BOOT·PI.P_IDLE는 측정",
         "Pi OS 설정(서비스 시작 시각), READY ACK(S1STAT g ul_*)", "M13", _pi_boot, applies=_has("meas", "tmo"),
         short_ok=True),
    Item("T1-4.10", "I17 실기", JUDGE,
         "MEAS·Pi BOOT·BUSY 보류 구간 안에 서보 구동·서보 전원 0(한 틱 여유), 풀린 뒤 마지막 명령 1회",
         "out_arb ptr_defer, pi_power 상태(EVT 9), 서보 전원 GP8", "S5, I17", _i17, applies=_has("i17"), short_ok=True),
    Item("T1-4.11", "촬영 전환·결과 시간", JUDGE,
         "Pi 준비(CAPTURE_REQ) 뒤 RESULT 99 백분위 ≤ 3 s. 노출 간격은 CAP.SWITCH_T와 비교(보고)",
         "전환 방식(CAP.SEQ·CAP.SETTLE), Pi 계산 시간(측정 원본 timing), UART ACK", "M12, S5", _result_time,
         applies=_has("meas"), short_ok=True),
    Item("T1-4.12", "타임아웃 경로", JUDGE,
         "측정마다 상한(기동 대기 + 재촬영 × (촬영 + 결과)) 안에 끝나고, OK가 아니면 F2_STATUS 실패 사유가 있다",
         "f3_coord 시간 초과(algo/f3_meas.c), uart_link 재전송, pi_power 기동 상한. host/pisim.py --mode로 경로마다",
         "S5", _timeouts, applies=_has("meas", "tmo"), short_ok=True),
]


S2_T1_ITEMS: list[Item] = [
    Item("T1-4.2", "포인터 전원·속도", JUDGE,
         "펄스는 구동 중에만, 서보 전원(GP8)은 걸림·고장에서 꺼짐(쉬는 동안은 피드백용으로 켬, registry v23), "
         "명령각 경사 ≤ PTR.SLEW(로그의 명령 쪽. GP8 실제 전압은 측정)",
         "ptr_drv hw_out, ptr_map 경사(PTR.SLEW)", "S4", _ptr_power_slew, applies=_has("ptr", "ptr_stall", "ptr_slip",
                                                                                   "ptr_behind"), short_ok=True),
    Item("T1-4.3", "포인터 도착", JUDGE, "HOLD까지 간 구동마다 엔코더 기준 |명령 − 엔코더| ≤ PTR.ARRIVE_TOL",
         "PTR.MAP(펄스↔각), PTR.ENC_ZERO, 보정 횟수 PTR.CORR_MAX(식 6-11)", "S4", _ptr_arrive,
         applies=_has("ptr", "ptr_slip", "ptr_behind"), short_ok=True),
    Item("T1-4.4", "포인터 걸림", JUDGE, "축을 막으면 STALLED, 그 순간 펄스·서보 전원 0, FAULT 0x0B",
         "PTR.STALL(window·min_progress·timeout), out_arb 걸림 경로, 엔코더 판독", "S4", _ptr_stall,
         applies=_has("ptr_stall"), short_ok=True),
    Item("T1-4.6", "밀었다 떼기", JUDGE, "밀림(SLIP_WAIT) 동안 펄스·전원 0, 뗀 뒤 다시 보낸 구동이 도착",
         "PTR.HOLD_SLIP·PTR.SLIP_SETTLE, ptr_map 밀림 규칙", "S4", _ptr_slip, applies=_has("ptr_slip"), short_ok=True),
    Item("T1-4.7", "뒤쪽 끝 붙임", JUDGE, "목표가 뒤쪽일 때 끝(PTR.RANGE) 요청이 반대 끝으로 뒤집히지 않음",
         "식 6-10 이력(F3.BEHIND_HYST), θ_center 흔들림", "S4", _ptr_behind, applies=_has("ptr_behind"), short_ok=True),
    Item("T1-4.8", "BLE 왕복", JUDGE, "실기 앱의 nav_input이 BLE_IN으로 오고 길이 오류·순번 누락 0",
         "ble_svc 쓰기 콜백·링(ble_rxdrop), 앱 송신 주기, 연결·본딩(S1STAT e)", "S4", _ble_roundtrip,
         applies=_has("ble"), short_ok=True),
]


T1_ITEMS: list[Item] = [
    Item("T1-0.1", "펌웨어 판", JUDGE, "S1STAT에 unconn(묵은 버퍼 수정)과 us_hold(초음파 짝 수정, 2026-11-23)가 있다",
         "옛 펌웨어다: test_cane 최신 릴리스 UF2를 다시 굽는다", "새 항목(2026-11-17 기록)", _fw),
    Item("T1-0.2", "레지스트리 일치", JUDGE, "CFG의 레지스트리 SHA 앞 4 B = 호스트 레지스트리",
         "펌웨어와 분석 저장소의 판이 다르다: 같은 커밋으로 빌드·분석한다", "C1 리포트 메모", _registry),
    Item("T1-0.3", "CRC 오류 0", JUDGE, "첫 정상 레코드 뒤 CRC 오류 0",
         "USB 케이블·허브, 기록 PC, 펌웨어 프레임 인코더(log_frame)", "C1", _crc),
    Item("T1-0.4", "재부팅 없음", JUDGE, "기록 전체가 한 부팅",
         "전원(케이블·셀 출력), 워치독, assert(S1STAT assert). CFG 재부팅 원인을 본다", "C1, C4", _one_boot),
    Item("T1-0.5", "기록 공백 없음", JUDGE, "2 × SYS.LOG_STATS_T 넘는 레코드 공백 0",
         "공백 동안 IMU 버림이 늘었으면 펌웨어는 돌았고 호스트가 안 읽었다(PC 절전·허브·기록기). "
         "버림 없이 공백이면 펌웨어 멈춤이나 포트 닫힘(unconn)", "C2, C4", _gaps),
    Item("T1-0.6", "1시간 길이", JUDGE, "crc1h·seq1h 기록은 한 부팅 ≥ 3600 s",
         "기록 시간(--minutes), 또는 T1-0.4·0.5", "C1, C2", _length, applies=is_long),
    Item("T1-0.7", "버린 레코드 수", REPORT, "imu_drop·oth_drop·q0_drop·boot_skip·free_min·unconn과 버린 때",
         "imu_drop·oth_drop = 로그 버퍼가 찼다(USB 처리량·호스트 읽기), q0_drop = 코어1이 늦다, "
         "free_min이 작으면 버퍼 여유 부족(SYS.LOG_BUF)", "C1", _drops),
    Item("T1-1.1", "IMU 초기화", JUDGE, "S1INIT imu=1(WHO_AM_I 일치·설정 완료)",
         "whoami 0x00·0xff면 배선·CS·SPI 모드(docs/test1_bench.md 1단계)", "S1 기동 1단계", _init_flag("imu", "1")),
    Item("T1-1.2", "IMU 표본율", REPORT, "IMU.ODR 근처(첫 기동 실측 1713 Hz = 칩 시계 +2.7 %)",
         "약 12.5 Hz면 DEN 모드가 자이로를 솎아 낸다(IMU.DEN_MODE)", "S1 기동 1단계", _imu_rate),
    Item("T1-1.3", "IMU 타임스탬프 짝", JUDGE, "ts_stale 0",
         "타임스탬프 낱말이 표본마다 안 온다: imu_fifo.h 짝짓기, FIFO 배치 설정", "S1 기동 1단계", _ts_stale),
    Item("T1-1.4", "정지 가속도 크기", REPORT, "정지 기록이면 약 1000 mg",
         "축 배율·풀스케일(IMU.FS_XL·IMU.SENS_XL). 보정 전 값이라 몇 % 차이는 정상", "S1 기동 1단계", _accel_norm),
    Item("T1-1.5", "IMU 포화", REPORT, "정지 벤치 기록이면 포화 0",
         "풀스케일 설정(IMU.FS_G·IMU.FS_XL), 충격", "R1", _imu_sat),
    Item("T1-1.6", "초음파 초기화", JUDGE, "S1INIT us=1", "PIO 적재 실패(us_seq.pio)", "S1 기동 2단계",
         _init_flag("us", "1")),
    Item("T1-1.7", "아래 초음파 응답", JUDGE, "no_response 0", "신호선 GP10, 전원(GP22 AP2112K), 입력 풀",
         "S1 기동 2단계", _us_resp("down")),
    Item("T1-1.8", "위 초음파 응답", JUDGE, "no_response 0", "Trig GP28·Echo GP9 배선, 전원(GP22)",
         "S1 기동 2단계", _us_resp("up")),
    Item("T1-1.9", "위 초음파 무에코 유지", REPORT, "앞이 비어도 fall_timeout이 0에 가깝다",
         "많으면 HC-SR04P가 USU.NOECHO_HOLD보다 오래 핀을 붙잡는다", "M11", _up_hold),
    Item("T1-1.10", "거리", REPORT, "줄자·장면 기준과 비슷하다",
         "음속 고정이라 약간의 배율 오차는 정상(US.SCALE_ERR). 아래 유효율이 낮으면 빔 축과 표적 법선", "S1 기동 2단계",
         _distance),
    Item("T1-1.11", "ToF 초기화", JUDGE, "S1INIT tof=1, tof_st=0",
         "주소·풀업·전원, ULD 펌웨어 내려받기(tof_plat.c WrMulti)", "S1 기동 3단계",
         _init_flag("tof", "1", ("tof_st", "0"))),
    Item("T1-1.12", "ToF 판독 시간", JUDGE, "최대 ≤ TOF.READ_T", "I²C 속도·풀업", "M8", _tof_read),
    Item("T1-1.13", "ToF INT 판독", JUDGE, "tof_poll 0(모든 프레임을 INT로 읽음)", "INT 풀업·배선(GP21)", "M8",
         _tof_poll),
    Item("T1-1.14", "ToF 중복 판독", JUDGE, "dup_frames 0",
         "dist_tof의 새 프레임 확인(INT 내림 엣지가 프레임당 둘 잡힌다)", "S1 첫 기동", _tof_dup),
    Item("T1-1.15", "ToF 주기", REPORT, "중복 뺀 주기가 TOF.RATE 주기와 같다",
         "다르면 ULD가 주기를 늘린 것: TOF.RATE·TOF.INT_T·TOF.RANGING_MODE 재검토(첫 기동 90 ms)", "M8", _tof_period),
    Item("T1-1.16", "ToF 유효 존", REPORT, "평평한 벽 앞에서 높다",
         "상태 분포로 TOF.VALID_STATUS 재검토, 코앞 값(26–59 mm)을 내는 가장자리 존", "M8", _tof_valid),
    Item("T1-2.1", "FIFO 판독 간격", JUDGE, "gap_viol 0, fifo_ovr 0(I12, IMU.FIFO_READ_MAX)",
         "코어0 루프가 늦다(RAM 검사, 인터럽트)", "I12, C1", _fifo),
    Item("T1-2.2", "빠진 표본의 자리", REPORT, "칩 타임스탬프로 빠진 표본 = imu_drop이면 로그 버퍼에서만 빠졌다",
         "빠진 표본이 더 많으면 FIFO·큐(T1-2.1, q0_drop)", "C1", _missing),
    Item("T1-2.3", "DEN 표시", JUDGE, "DEN 표시가 찍힌다(정상은 표시 ÷ 아래 핑 ≈ 1.0, 표시 ÷ 오름 = 1)",
         "0이면 GP11 → 칩 INT2 배선, 그다음 IMU.DEN_MODE", "S0 M7-0", _den),
    Item("T1-2.4", "시계 대응 잔차", JUDGE, "창별 RMS·최대 ≤ TIME.CLK_RESID",
         "움직이는 기록에서만 크면 DEN 표시가 펄스 내림 뒤에 찍힌다(docs/test1_bench.md 2단계)", "M7", _clock),
    Item("T1-2.5", "순차 발사 바퀴", JUDGE, "us_ovr·us_rst·us_hold·us_sync 0, 시작 − 끝 ≤ 3바퀴",
         "us_ovr: 한 바퀴가 US.FRAME을 넘었다(USU.NOECHO_HOLD, 듣기 시간). us_hold: 코어1 바퀴가 길다. us_sync·시작 − 끝: 거리와 시각의 짝", "C2", _frame),
    _rate_item(6, "down", "아래"),
    _rate_item(7, "up", "위"),
    Item("T1-2.8", "장면 밖 거리 0", JUDGE, "정지 장면 기준 밖의 유효 거리 0(가짜 에코 의심)",
         "다른 채널이 쏜 직후면 듣는 구간 겹침(I13). 아니면 실제 반사인지(사람·물체·천장) 시험자 기록과 대조",
         "C2, I13", _false_echo),
    Item("T1-2.9", "ToF INT → 판독", REPORT, "99 백분위", "크면 코어1 바퀴가 늦다", "M8", _tof_latency),
    Item("T1-2.11", "자세 지연 폐기율", JUDGE, "< 1 %, 대기 칸 넘침 0(S1STAT d)",
         "코어0 판독이 늦다(T1-2.1, FIFO 문턱), 시계 대응(T1-2.4), 코어1 바퀴(T1-2.9)", "S3", _pose_drop),
    Item("T1-3.1", "킵얼라이브 펄스", REPORT, "부팅 뒤 시간 ÷ PWR.KEEPALIVE 주기와 비슷하다", "pwr_sw, GP7", "C4",
         _keepalive),
] + [S3_T1_ITEMS[0]] + S2_T1_ITEMS + S3_T1_ITEMS[1:]

# 시험 2 T2-3.2가 보행 기록에 다시 적용하는 시험 1 판정: 층 0–2에서 길이(T1-0.6)와 장면 기준(T1-2.8)을 뺀 것
PATH_IDS = tuple(i.id for i in T1_ITEMS if i.kind == JUDGE and i.layer <= 2 and i.id not in ("T1-0.6", "T1-2.8"))


def _v0_path(c):
    rows = [(it, *it.judge(c)) for it in T1_ITEMS if it.id in PATH_IDS]
    fails = [it for it, res, _ in rows if res == FAIL]
    if fails:
        low = min(it.layer for it in fails)
        return FAIL, f"시험 1 층 {low}({LAYERS[1][low]})부터 실패: " + ", ".join(it.id for it in fails)
    und = [it for it, res, _ in rows if res == UNDECIDED]
    if und:
        return UNDECIDED, "판정 불가: " + ", ".join(it.id for it in und)
    return PASS, f"시험 1 층 0–2 판정 {len(rows)}개 통과"


@_need_s2
def _duty(c, b, s):
    if not s.get("walk_s"):
        return NA, "WALK 구간 없음"
    d, w = s["duty_walk"], s.get("duty_window_max")
    v = (f"WALK {s['walk_s']:.0f} s 중 서보 {s['servo_walk_s']:.1f} s = {100 * d:.1f} %"
         f"(F3.SERVO_DUTY_MAX {P.F3_SERVO_DUTY_MAX} %), 구간 {s['servo_spans']}개")
    if w is not None:
        v += f", {P.F3_SERVO_DUTY_WIN_WINDOW:.0f} s 창 최대 {100 * w:.1f} %"
    return (PASS if d <= P.F3_SERVO_DUTY_MAX_FRAC else FAIL), v


T2_ITEMS: list[Item] = [
    # 모든 로그를 본다(보행 기록이 주 대상, 벤치 기록도 함께)
    Item("T2-2.4", "IMU 풀스케일 반증", REPORT, "|ω| > IMU.FS_G × IMU.FS_REVIEW 표본이 있으면 재검토",
         "있으면 IMU.FS_G를 4000 dps로 다시 본다(명세 §13 #40). 가속도 포화는 정지 창 안일 때만 문제", "R1",
         _fs_review),
    Item("T2-3.1", "V0 기록 세트", JUDGE, "장면 6개마다 쓸 수 있는 기록 ≥ 1(한 부팅, CRC 0, IMU·US·TOF 모두 있음)",
         "빠진 장면을 기록한다", "C3, V0", cross=_v0_set),
    Item("T2-3.2", "보행 기록의 기록 경로", JUDGE, "모든 V0 기록이 시험 1 층 0–2 판정(길이·장면 기준 제외)을 통과",
         "걸을 때만 실패하면 케이블·커넥터·셀 접점. 시험 1 벤치 결과와 비교한다", "새 항목", _v0_path,
         applies=lambda e: "v0" in purposes(e), agg="all"),
    Item("T2-4.5", "포인터 듀티", JUDGE, "보행(WALK) 중 서보 구간(ACT) ÷ WALK 시간 ≤ F3.SERVO_DUTY_MAX",
         "f1_nav 게이트(F3.SERVO_DEADBAND·SERVO_MIN_INT·듀티 배수), sweep_tp의 θ_center 흔들림", "S4", _duty),
    Item("T2-4.9", "전체 시험 1시간 동작", JUDGE,
         "셀 전원으로 한 부팅 ≥ 3600 s: 연속 기록(VBUS 끊음, 공백 0) 또는 늦게 연결(첫 레코드가 부팅 뒤 ≥ 3600 s, "
         "그동안 케이블을 꽂지 않음). 막는 조건이 아니다(2026-11-18 사용자 결정)",
         "꺼졌으면 셀 저부하 자동 꺼짐(PWR.KEEPALIVE, M18)이나 셀 접점", "C4, M18", _hour,
         applies=lambda e: "cell1h" in purposes(e), gate=False),
]

ITEMS: list[Item] = T1_ITEMS + T2_ITEMS
TEST_LOGS: dict[int, Callable[[dict], bool]] = {1: lambda e: is_long(e) or is_s2(e), 2: _always}


# ---------------------------------------------------------------- 평가

@dataclass
class Row:
    item: Item
    result: str
    value: str
    below: bool = False   # 같은 로그에서 더 아래 층이 실패했다(그 영향일 수 있음)


@dataclass
class LogEval:
    file: str
    purposes: list[str]
    rows: list[Row]
    lowest: int | None    # 판정 항목이 실패한 가장 아래 층


@dataclass
class ItemSummary:
    item: Item
    result: str
    values: list[tuple[str, str, str]] = field(default_factory=list)   # (파일, 결과, 값)


@dataclass
class TestEval:
    test: int
    items: list[ItemSummary]
    logs: list[LogEval]
    result: str
    lowest: int | None


def _mark_below(rows: list[Row]) -> int | None:
    fails = [r.item.layer for r in rows if r.result == FAIL]
    low = min(fails) if fails else None
    for r in rows:
        r.below = r.result == FAIL and low is not None and r.item.layer > low
    return low


def evaluate_log(items: list[Item], entry: dict, rep: LogReport, dur_min: float = DEFAULT_DURATION_S) -> LogEval:
    c = Ctx(entry, rep, dur_min)
    rows = []
    for it in items:
        if it.judge is None:
            continue
        if not it.applies(entry):
            rows.append(Row(it, NA, ""))
            continue
        res, val = it.judge(c)
        rows.append(Row(it, res, val))
    low = _mark_below(rows)
    return LogEval(entry.get("file", "?"), purposes(entry), rows, low)


def aggregate(results: list[str], agg: str) -> str:
    rs = [r for r in results if r != NA]
    if not rs:
        return UNDECIDED
    if all(r == REPORT for r in rs):
        return REPORT
    if agg == "all":
        return FAIL if FAIL in rs else (UNDECIDED if UNDECIDED in rs else PASS)
    return PASS if PASS in rs else (FAIL if FAIL in rs else UNDECIDED)


def evaluate_test(test: int, entries: list[dict], reps: list[LogReport], dur_min: float = DEFAULT_DURATION_S) -> TestEval:
    items = [i for i in ITEMS if i.test == test]
    logs = []
    for e, r in zip(entries, reps):
        if not TEST_LOGS[test](e):
            continue
        mine = [i for i in items if i.judge is not None and i.applies(e) and (test != 1 or is_long(e) or i.short_ok)]
        if mine:
            logs.append(evaluate_log(mine, e, r, dur_min))
    sums = []
    no_logs = set()   # 세션 2 벤치 기록이 하나도 없는 항목: 판정 불가로 보이되 시험 판정에 넣지 않는다
    for it in items:
        if it.cross is not None:
            res, val = it.cross(list(zip(entries, reps)), dur_min)
            sums.append(ItemSummary(it, res, [("(기록 전체)", res, val)]))
            continue
        vals = [(le.file, row.result, row.value) for le in logs for row in le.rows if row.item is it]
        if vals and all(v[1] == NA for v in vals):
            res = NA   # 모든 기록에 해당 없음(예: 그 기능이 없는 펌웨어 판): 시험 판정에 넣지 않는다
        elif vals:
            res = aggregate([v[1] for v in vals], it.agg)
        else:
            res = REPORT if it.kind == REPORT else UNDECIDED
            vals = [("—", res, "해당 기록 없음" + (f"(목적 {'·'.join(S2_PURPOSES)} 기록이 없다. 시험 판정에 넣지 않는다)"
                                                if it.short_ok else ""))]
            if it.short_ok:
                no_logs.add(it.id)
        sums.append(ItemSummary(it, res, vals))
    gated = [s for s in sums if s.item.kind == JUDGE and s.item.gate and s.result != NA and s.item.id not in no_logs]
    if gated and all(s.result == PASS for s in gated):
        result = PASS
    elif any(s.result == FAIL for s in gated):
        result = FAIL
    else:
        result = UNDECIDED
    fails = [s.item.layer for s in sums if s.item.kind == JUDGE and s.result == FAIL]
    return TestEval(test, sums, logs, result, min(fails) if fails else None)


# ---------------------------------------------------------------- 출력

def _shown(result: str, item: Item) -> str:
    return f"{result}(막지 않음)" if item.kind == JUDGE and not item.gate and result in (PASS, FAIL) else result


def _cell(s: str) -> str:
    return s.replace("|", "\\|").replace("\n", " ")


def render_test_md(te: TestEval) -> list[str]:
    L = LAYERS[te.test]
    out = [f"## {TESTS[te.test]} — {te.result}", ""]
    if te.lowest is not None:
        out.append(f"- **가장 아래 실패 층: {te.lowest}({L[te.lowest]}).** 거기서부터 본다. 그보다 위의 실패는 "
                   "이 층 실패의 영향일 수 있다.")
    out += ["- 로그 도구로 보는 항목만 있다. 나머지 항목과 기준은 `docs/verification.md`.", "",
            "| 번호 | 층 | 확인 | 판정 | 값 | 기준 | 실패하면 볼 곳 | 옛 번호 |",
            "| --- | --- | --- | --- | --- | --- | --- | --- |"]
    for s in te.items:
        res = _shown(s.result, s.item)
        if s.result == FAIL and te.lowest is not None and s.item.layer > te.lowest:
            res += "(아래 층 영향 가능)"
        if len(s.values) == 1:
            val = s.values[0][2]
        else:
            val = "<br>".join(f"{f}: {r} — {v}" if r not in (REPORT,) else f"{f}: {v}" for f, r, v in s.values)
        out.append(f"| {s.item.id} | {s.item.layer} {L[s.item.layer]} | {_cell(s.item.title)} | **{res}** | "
                   f"{_cell(val)} | {_cell(s.item.criterion)} | {_cell(s.item.suspect)} | {_cell(s.item.origin)} |")
    if te.logs:
        out += ["", "### 로그별 가장 아래 실패 층", ""]
        for le in te.logs:
            if le.lowest is None:
                out.append(f"- `{le.file}`: 판정 항목 실패 없음")
                continue
            low = [r.item.id for r in le.rows if r.result == FAIL and not r.below]
            up = [r.item.id for r in le.rows if r.below]
            line = f"- `{le.file}`: 층 {le.lowest}({L[le.lowest]}) — {', '.join(low)}"
            if up:
                line += f". 그 위 실패(영향 가능): {', '.join(up)}"
            out.append(line)
    return out


def render_log_text(le: LogEval, test: int = 1) -> str:
    """기록기 끝 요약: 로그 하나의 층 표(터미널)."""
    L = LAYERS[test]
    lines, layer = [], None
    for r in le.rows:
        if r.item.layer != layer:
            layer = r.item.layer
            lines.append(f"  [층 {layer} {L[layer]}]")
        flag = "  ← 아래 층 실패의 영향일 수 있음" if r.below else ""
        lines.append(f"    {r.item.id:8s} {_shown(r.result, r.item):8s} {r.item.title}: {r.value}{flag}")
    if le.lowest is None:
        lines.append("  판정 항목 실패 없음")
    else:
        first = next(r for r in le.rows if r.result == FAIL and not r.below)
        lines.append(f"  가장 아래 실패 층 {le.lowest}({L[le.lowest]}): {first.item.id} {first.item.title} → {first.item.suspect}")
    return "\n".join(lines)


def test_to_json(te: TestEval) -> dict:
    return {
        "test": te.test, "title": TESTS[te.test], "result": te.result, "lowest_fail_layer": te.lowest,
        "items": [{"id": s.item.id, "layer": s.item.layer, "title": s.item.title, "kind": s.item.kind,
                   "gate": s.item.gate, "result": s.result, "criterion": s.item.criterion, "suspect": s.item.suspect,
                   "origin": s.item.origin, "values": [{"file": f, "result": r, "value": v} for f, r, v in s.values]}
                  for s in te.items],
        "logs": [{"file": le.file, "purposes": le.purposes, "lowest_fail_layer": le.lowest,
                  "rows": [{"id": r.item.id, "result": r.result, "value": r.value, "below": r.below} for r in le.rows]}
                 for le in te.logs],
    }

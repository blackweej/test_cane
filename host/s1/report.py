"""S1 합격 판정 리포트 (CLAUDE.md 작업 순서 1단계 "통과").

  python -m s1.report --manifest data/s1/manifest.json --out results/s1/S1_report.md [--duration-min 3600]

매니페스트(s1.capture가 씀)의 로그마다 목적(purpose)을 보고 조건별로 판정한다. 판정은 PASS / FAIL / 판정 불가(근거 부족).
  C1 crc1h  1시간 기록에서 CRC 오류 0, 버린 IMU 레코드 수 보고
  C2 seq1h  순차 발사 1시간 동안 가짜 에코 0, 두 채널 주기 ≥ 10 Hz(USU.RATE_MIN)
  C3 v0     V0 로그 세트(실내, 보도, 경사, 연석, 직사광, 비스듬한 스윕) 수집
  C4 cell1h 셀 전원으로 1시간 동안 셀 출력 자동 꺼짐 0 (M18 전 임시 킵얼라이브)
판정은 평균이 아니라 최악값으로 본다(CLAUDE.md 테스트 원칙): 주기는 1 s 창 최저, 핑 간격은 최대.
1시간(--duration-min 3600 s)은 CLAUDE.md 1단계 통과 조건의 값이라 레지스트리 키가 아니다.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from cane_log.params import params as P  # noqa: E402
from cane_log.params import REGISTRY_SHA256, REGISTRY_VERSION  # noqa: E402
from cane_log.kinds import sha32_of  # noqa: E402

from s1.analyze import Boot, LogReport, analyze_file, parse_scene  # noqa: E402

DEFAULT_DURATION_S = 3600   # CLAUDE.md 1단계 "1시간"
V0_SCENES = {"indoor": "실내", "sidewalk": "보도", "slope": "경사", "curb": "연석", "sunlight": "직사광",
             "oblique_sweep": "비스듬한 스윕"}
PURPOSES = ("crc1h", "seq1h", "v0", "cell1h")
PASS, FAIL, UNDECIDED = "PASS", "FAIL", "판정 불가"


@dataclass
class Verdict:
    code: str
    title: str
    result: str = UNDECIDED
    lines: list[str] = field(default_factory=list)
    logs: list[dict] = field(default_factory=list)


def _single_boot_long_enough(rep: LogReport, dur_min: float) -> tuple[bool, Boot | None, str]:
    b = rep.longest
    if b is None:
        return False, None, "레코드 없음"
    if len(rep.boots) > 1:
        return False, b, f"부팅 {len(rep.boots)}번(재부팅 {len(rep.boots) - 1}번)"
    if b.duration_s < dur_min:
        return False, b, f"길이 {b.duration_s:.0f} s < {dur_min:.0f} s"
    return True, b, f"한 부팅 {b.duration_s:.0f} s"


def _registry_note(b: Boot | None) -> str:
    if b is None or b.registry_sha32 is None:
        return "CFG 없음"
    same = b.registry_sha32 == sha32_of(REGISTRY_SHA256)
    return (f"레지스트리 v{b.registry_version}, SHA 앞 4 B {'일치' if same else '불일치(다른 레지스트리로 빌드)'}, "
            f"펌웨어 단계 {b.fw_stage}")


def judge_c1(entries, reps, dur_min) -> Verdict:
    v = Verdict("C1", "1시간 기록에서 CRC 오류 0, 버린 IMU 레코드 수 보고")
    cand = [(e, r) for e, r in zip(entries, reps) if "crc1h" in e.get("purpose", [])]
    if not cand:
        v.lines.append("purpose crc1h 로그가 없다")
        return v
    results = []
    for e, r in cand:
        ok_len, b, why = _single_boot_long_enough(r, dur_min)
        crc_ok = r.crc_errors_after_sync == 0
        st = b.stat if b else {}
        drop = {
            "로그 버퍼에서 버린 IMU(imu_drop)": st.get("imu_drop"),
            "코어0→1 큐에서 버린 IMU(q0_drop)": st.get("q0_drop"),
            "칩 타임스탬프로 본 빠진 표본": b.imu.get("missing_by_chip_ts") if b else None,
            "FIFO 넘침(fifo_ovr)": st.get("fifo_ovr"),
            "I12 위반(판독 간격 > IMU.FIFO_READ_MAX, gap_viol)": st.get("gap_viol"),
            "부팅 초기 버린 표본(boot_skip, 코어1 초기화 중)": st.get("boot_skip"),
        }
        res = PASS if ok_len and crc_ok else FAIL
        results.append(res)
        v.logs.append({"file": e["file"], "result": res, "length": why,
                       "crc_errors_after_sync": r.crc_errors_after_sync, "crc_errors_total": r.crc_errors,
                       "skipped_bytes": r.skipped_bytes, "imu_records": b.imu["records"] if b else 0,
                       "imu_rate_hz": round(b.imu["rate_hz"], 1) if b else 0, "drops": drop,
                       "registry": _registry_note(b)})
    v.result = PASS if PASS in results else FAIL
    v.lines.append("CRC 오류는 첫 정상 레코드 뒤만 센다(기록을 레코드 중간에서 시작한 앞 조각은 뺀다). 전체 수도 함께 적는다.")
    return v


def judge_c2(entries, reps, dur_min) -> Verdict:
    v = Verdict("C2", f"순차 발사 1시간 동안 가짜 에코 0, 두 채널 주기 ≥ {P.USU_RATE_MIN_SI:g} Hz")
    cand = [(e, r) for e, r in zip(entries, reps) if "seq1h" in e.get("purpose", [])]
    if not cand:
        v.lines.append("purpose seq1h 로그가 없다")
        return v
    results = []
    interval_max_ms = 1000.0 / P.USU_RATE_MIN_SI
    for e, r in cand:
        ok_len, b, why = _single_boot_long_enough(r, dur_min)
        row = {"file": e["file"], "length": why}
        if b is None:
            row["result"] = FAIL
            results.append(FAIL)
            v.logs.append(row)
            continue
        rate_ok = True
        fe_known, fe_total = True, 0
        for ch in ("down", "up"):
            c = b.us[ch]
            ok = c.rate_min_window_hz >= P.USU_RATE_MIN_SI and 0 < c.interval_max_ms <= interval_max_ms
            rate_ok &= ok
            if c.false_echo_suspect is None:
                fe_known = False
            else:
                fe_total += c.false_echo_suspect
            row[ch] = {"pings": c.pings, "rate_mean_hz": round(c.rate_mean_hz, 2),
                       "rate_min_1s_hz": c.rate_min_window_hz, "interval_max_ms": round(c.interval_max_ms, 1),
                       "noecho": c.noecho, "no_response": c.no_response, "fall_timeout": c.fall_timeout,
                       "scene": c.scene, "false_echo_suspect": c.false_echo_suspect, "missing_echo": c.missing_echo,
                       "r_median_m": c.r_median_m}
        row["frame"] = b.us_frame
        row["tof_ref"] = {"rate_cfg_hz": b.tof.get("rate_cfg_hz"), "period_ms_median": b.tof.get("period_ms_median"),
                          "rate_unique_hz": round(b.tof.get("rate_unique_hz") or 0.0, 2),
                          "dup_frames": b.tof.get("dup_frames")}
        row["us_overrun"] = b.stat.get("us_ovr")
        row["us_restart"] = b.stat.get("us_rst")
        if not ok_len or not rate_ok:
            res = FAIL
        elif not fe_known:
            res = UNDECIDED
        else:
            res = PASS if fe_total == 0 else FAIL
        row["result"] = res
        results.append(res)
        v.logs.append(row)
    v.result = PASS if PASS in results else (FAIL if all(x == FAIL for x in results) else UNDECIDED)
    v.lines += [
        f"주기: 채널마다 1 s 창의 핑 수 최솟값 ≥ {P.USU_RATE_MIN_SI:g}, 핑 사이 최대 간격 ≤ {interval_max_ms:.0f} ms.",
        "가짜 에코: 정지 장면의 채널별 기준(표적 거리 범위 또는 'none')을 capture --scene-down/--scene-up으로 주어야 판정한다. "
        "기준 밖의 유효 거리 = 가짜 에코 의심. 기준이 없으면 판정 불가(원문에 판정 규칙이 없어 지어내지 않는다).",
        "us_overrun·us_restart가 0이 아니면 한 바퀴가 US.FRAME을 넘은 적이 있다(순차기가 첫 명령에 서 있지 않았다).",
        "tof_ref는 판정에 쓰지 않는 참고값이다: 중복 판독을 뺀 ToF 주기(period_ms_median)가 설정 TOF.RATE(rate_cfg_hz)의 "
        "주기와 다르면 TOF.RATE·TOF.INT_T를 다시 본다. dup_frames가 0이 아니면 같은 프레임을 두 번 읽은 것이다.",
    ]
    return v


def judge_c3(entries, reps) -> Verdict:
    v = Verdict("C3", "V0 로그 세트(" + ", ".join(V0_SCENES.values()) + ") 수집")
    have = {}
    for e, r in zip(entries, reps):
        if "v0" not in e.get("purpose", []):
            continue
        b = r.longest
        good = (b is not None and len(r.boots) == 1 and r.crc_errors_after_sync == 0
                and all(b.counts.get(x, 0) > 0 for x in ("IMU", "US", "TOF")))
        have.setdefault(e.get("scene"), []).append((e["file"], good, b.duration_s if b else 0.0))
    missing = []
    for sid, name in V0_SCENES.items():
        logs = have.get(sid, [])
        ok = any(g for _, g, _ in logs)
        if not ok:
            missing.append(name)
        v.logs.append({"scene": f"{name} ({sid})", "result": PASS if ok else FAIL,
                       "logs": [{"file": f, "usable": g, "duration_s": round(d, 1)} for f, g, d in logs]})
    v.result = PASS if not missing else FAIL
    v.lines.append("쓸 수 있는 로그 = 한 부팅, 첫 정상 레코드 뒤 CRC 오류 0, IMU·US·TOF 레코드가 모두 있음. 장면별 최소 길이는 원문에 없어 길이만 적는다.")
    if missing:
        v.lines.append("빠진 장면: " + ", ".join(missing))
    return v


def judge_c4(entries, reps, dur_min) -> Verdict:
    v = Verdict("C4", "셀 전원으로 1시간 동안 셀 출력 자동 꺼짐 0 (임시 킵얼라이브)")
    cand = [(e, r) for e, r in zip(entries, reps) if "cell1h" in e.get("purpose", [])]
    if not cand:
        v.lines.append("purpose cell1h 로그가 없다")
        return v
    results = []
    for e, r in cand:
        ok_len, b, why = _single_boot_long_enough(r, dur_min)
        power_cell = e.get("power") == "cell"
        vbus_cut = e.get("vbus") == "cut"
        stall = b.stall_gaps if b else None
        ka = b.stat.get("ka") if b else None
        ka_expect = int(b.duration_s // P.PWR_KEEPALIVE_PERIOD_SI) if b else None
        if not power_cell:
            res = UNDECIDED
        elif not ok_len or (stall or 0) > 0:
            res = FAIL
        elif not vbus_cut:
            res = UNDECIDED
        else:
            res = PASS
        results.append(res)
        v.logs.append({"file": e["file"], "result": res, "length": why, "power": e.get("power"),
                       "vbus": e.get("vbus"), "boots": len(r.boots),
                       "reboot_causes": [x.reboot_cause for x in r.boots], "stall_gaps": stall,
                       "max_gap_ms": round(b.max_gap_ms, 1) if b else None,
                       "keepalive_pulses": ka, "keepalive_expected": ka_expect})
    v.result = PASS if PASS in results else (FAIL if FAIL in results else UNDECIDED)
    v.lines += [
        "셀 출력이 꺼지면 Pico가 리셋된다 → 로그에 새 부팅(레코드 시각이 0 근처로 돌아감)과 CFG 재부팅 원인(POR·BOR)이 남는다.",
        "USB 케이블의 VBUS가 살아 있으면 노트북이 Pico를 먹여 셀이 꺼져도 리셋되지 않는다(명세 §10.3). "
        "그래서 vbus=cut(데이터 선만 잇는 케이블) 기록만 PASS로 본다. TinyUSB는 VBUS 감지를 강제로 켜 두므로"
        "(pico-sdk 2.3.1 lib/tinyusb dcd_rp2040.c 364행) VBUS 없이도 열거된다(VERIFY: 실기).",
        f"공백: 레코드 사이 {2 * P.SYS_LOG_STATS_T_SI:g} s 넘는 빈틈 수(1 s 통계 두 줄이 빠질 만큼). 0이어야 한다.",
        f"킵얼라이브: PWR.KEEPALIVE 임시값(주기 {P.PWR_KEEPALIVE_PERIOD_SI:g} s)으로 S1에서는 모드와 상관없이 항상 돈다.",
    ]
    return v


def review_r1(entries, reps) -> Verdict:
    """판정 조건이 아니다: IMU 풀스케일 반증 조건(사용자 결정 2026-11-03)을 모든 로그에서 본다."""
    v = Verdict("R1", f"IMU 풀스케일 반증 조건 (|ω| > {P.IMU_FS_REVIEW_FRAC:.0%} × {P.IMU_FS_G:g} dps, 가속도 포화)",
                result="해당 없음")
    need = False
    for e, r in zip(entries, reps):
        for b in r.boots:
            i = b.imu
            hit = i["gyro_over_review"] > 0
            need |= hit
            v.logs.append({"file": f"{e['file']} (부팅 {b.index})", "result": "재검토" if hit else "해당 없음",
                           "purpose": e.get("purpose"), "scene": e.get("scene"),
                           "gyro_norm_max_dps": i["gyro_norm_max_dps"], "gyro_over_review": i["gyro_over_review"],
                           "gyro_sat": i["gyro_sat"], "accel_sat": i["accel_sat"]})
    if need:
        v.result = "재검토 필요"
    v.lines += [
        f"|ω|가 IMU.FS_G × IMU.FS_REVIEW({math.degrees(P.IMU_FS_G_SI * P.IMU_FS_REVIEW_FRAC):.0f} dps)를 넘는 표본이 "
        "하나라도 있으면 IMU.FS_G를 4000 dps로 다시 본다. 보행 로그(V0)를 보라.",
        "가속도 포화는 정지 창 안에 들어올 때만 문제다. S1에는 정지 판정(S3)이 없어 포화 수만 센다.",
        "이 항목은 S1 통과 조건이 아니어서 리포트 종료 코드에 넣지 않는다.",
    ]
    return v


def _fmt(v) -> str:
    if isinstance(v, float):
        return f"{v:.3g}"
    if isinstance(v, dict):
        return ", ".join(f"{a}: {_fmt(b)}" for a, b in v.items())
    return "—" if v is None else str(v)


def render_md(verdicts: list[Verdict], manifest: Path, dur_min: float) -> str:
    out = [f"# S1 합격 판정 리포트", "",
           f"- 만든 시각: {datetime.now().isoformat(timespec='seconds')}",
           f"- 매니페스트: `{manifest.as_posix()}`",
           f"- 호스트 레지스트리: v{REGISTRY_VERSION}, SHA-256 앞 8자 `{REGISTRY_SHA256[:8]}`",
           f"- 1시간 기준: {dur_min:.0f} s", "",
           "| 조건 | 내용 | 판정 |", "| --- | --- | --- |"]
    for v in verdicts:
        out.append(f"| {v.code} | {v.title} | **{v.result}** |")
    for v in verdicts:
        out += ["", f"## {v.code} {v.title} — {v.result}", ""]
        out += [f"- {x}" for x in v.lines]
        for row in v.logs:
            out += ["", f"### {row.get('file') or row.get('scene')} — {row.get('result')}", ""]
            for key, val in row.items():
                if key in ("file", "result", "scene"):
                    continue
                if isinstance(val, dict) and key in ("down", "up", "drops", "frame"):
                    out.append(f"- **{key}**")
                    out += [f"  - {a}: {_fmt(b)}" for a, b in val.items()]
                elif isinstance(val, list) and val and isinstance(val[0], dict):
                    out.append(f"- **{key}**")
                    out += [f"  - {_fmt(x)}" for x in val]
                else:
                    out.append(f"- {key}: {_fmt(val)}")
    out += ["", "## 이 리포트가 확인하지 않는 것", "",
            "- 실기 동작 전부(이 저장소에서는 호스트 빌드·CRC·레코드 배치까지만 확인했다). 위 판정은 시험자가 잰 로그로만 나온다.",
            "- DEN이 FIFO에 남는지(S0 M7-0): C1 로그의 IMU DEN 표시 수 ÷ 아래 초음파 핑 수와 시계 대응 잔차를 보라(analyze 출력 imu·clock).",
            ""]
    return "\n".join(out)


def load_manifest(path: Path) -> list[dict]:
    data = json.loads(path.read_text(encoding="utf-8"))
    return data["logs"] if isinstance(data, dict) else data


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--manifest", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True, help="리포트 .md (같은 이름 .json도 쓴다)")
    ap.add_argument("--duration-min", type=float, default=DEFAULT_DURATION_S)
    a = ap.parse_args(argv)
    entries = load_manifest(a.manifest)
    base = a.manifest.parent
    reps = [analyze_file(base / e["file"], parse_scene(e.get("scene_down")), parse_scene(e.get("scene_up")))
            for e in entries]
    verdicts = [judge_c1(entries, reps, a.duration_min), judge_c2(entries, reps, a.duration_min),
                judge_c3(entries, reps), judge_c4(entries, reps, a.duration_min), review_r1(entries, reps)]
    a.out.parent.mkdir(parents=True, exist_ok=True)
    a.out.write_text(render_md(verdicts, a.manifest, a.duration_min), encoding="utf-8")
    a.out.with_suffix(".json").write_text(json.dumps(
        [{"code": v.code, "title": v.title, "result": v.result, "notes": v.lines, "logs": v.logs} for v in verdicts],
        ensure_ascii=False, indent=1, default=str), encoding="utf-8")
    for v in verdicts:
        print(f"{v.code} {v.result:8s} {v.title}")
    print(f"리포트: {a.out}")
    return 0 if all(v.result == PASS for v in verdicts if v.code.startswith("C")) else 1


if __name__ == "__main__":
    sys.exit(main())

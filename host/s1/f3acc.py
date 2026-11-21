"""T3-2.11 F3 정확도: 직진 구간의 오프셋 오차와 정규화 오차 (docs/verification.md 시험 3 층 2, 명세 §6.4 식 6-4·6-5).

  python -m s1.f3acc <로그.bin> --truth <정답.json> [--json out.json]

정답 파일: 실제 진행 방위를 아는 직진 구간(지도·측량으로 잰 보도 방위, 진북 기준 시계방향 °)과 그 구간의 Pico 시각.
  {"segments": [{"t0_s": 120.0, "t1_s": 185.0, "bearing_deg": 87.5, "note": "학교 앞 보도 동쪽"}]}
시각은 로그 레코드 시각(Pico 시각 s)이다. 구간 시작·끝은 LABEL·MARK 레코드나 시험자 기록에서 읽어 적는다.

입력은 세션 2 펌웨어의 NAV 레코드(관측마다 θ_center·ô·√P, kinds.decode_nav_payload). 구간 안의 레코드 중
오프셋이 유효한 것(√P ≤ F3.OFFSET_VALID_SD, 펌웨어가 포인터에 쓰는 것과 같은 조건)마다
  ô_true = wrap180(방위_true − θ_center)     (식 6-6: θ_cane = θ_center + ô)
  e = wrap180(ô − ô_true),  정규화 오차 = e / √P
기준(docs/verification.md, 옛 S4 통과 조건이라 레지스트리 키가 아니다): |e|의 95 백분위 ≤ 15°, 정규화 오차 표준편차 0.7–1.4.
표준편차가 1.4를 넘으면 명세 §6.4대로 R에 배율을 곱하는 것을 검토한다(F3.SIGMA_CHI_SCALE).
종료 코드: 0 PASS, 1 FAIL, 3 판정 불가(구간 안 유효 레코드 없음, NAV 레코드 없음).
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from cane_log import kinds as k  # noqa: E402
from cane_log.params import params as P  # noqa: E402
from cane_log.reader import ReadStats, iter_records  # noqa: E402

US_PER_S = 1_000_000                # 단위 정의
ERR_P95_MAX_DEG = 15.0              # T3-2.11 기준(docs/verification.md)
NORM_SD_RANGE = (0.7, 1.4)          # T3-2.11 기준(docs/verification.md, 명세 §6.4)
PCTL = 95
PASS, FAIL, UNDECIDED = "PASS", "FAIL", "판정 불가"
RC = {PASS: 0, FAIL: 1, UNDECIDED: 3}


def wrap180(d):
    return (np.asarray(d, dtype=np.float64) + 180.0) % 360.0 - 180.0


def nav_records(data: bytes) -> list[tuple[float, k.Nav]]:
    return [(r.t_us / US_PER_S, k.decode_nav_payload(r.payload)) for r in iter_records(data, ReadStats())
            if r.kind == k.K_NAV]


def evaluate(navs: list[tuple[float, k.Nav]], segments: list[dict]) -> dict:
    rows = []
    per_seg = []
    for i, sg in enumerate(segments):
        n0 = len(rows)
        for t, nv in navs:
            if not sg["t0_s"] <= t <= sg["t1_s"]:
                continue
            if nv.off_deg is None or nv.sd_deg is None or nv.theta_center_deg is None:
                continue
            if nv.sd_deg > P.F3_OFFSET_VALID_SD or nv.sd_deg <= 0.0:
                continue
            o_true = float(wrap180(sg["bearing_deg"] - nv.theta_center_deg))
            e = float(wrap180(nv.off_deg - o_true))
            rows.append({"seg": i, "t_s": t, "off_deg": nv.off_deg, "off_true_deg": o_true, "err_deg": e,
                         "sd_deg": nv.sd_deg, "norm": e / nv.sd_deg})
        per_seg.append({"seg": i, "n": len(rows) - n0, **{kk: sg[kk] for kk in ("t0_s", "t1_s", "bearing_deg")}})
    out = {"nav_records": len(navs), "used": len(rows), "segments": per_seg, "rows": rows,
           "err_p95_deg": None, "norm_sd": None, "result": UNDECIDED}
    if not navs:
        out["why"] = "NAV 레코드 없음(세션 2 펌웨어 기록이 아니다)"
        return out
    if len(rows) < 2:
        out["why"] = "구간 안에 오프셋이 유효한 NAV 레코드가 2개 미만"
        return out
    err = np.abs([r["err_deg"] for r in rows])
    norm = np.array([r["norm"] for r in rows])
    out["err_p95_deg"] = float(np.percentile(err, PCTL))
    out["err_max_deg"] = float(err.max())
    out["norm_sd"] = float(np.std(norm, ddof=1))
    out["norm_mean"] = float(np.mean(norm))
    ok = out["err_p95_deg"] <= ERR_P95_MAX_DEG and NORM_SD_RANGE[0] <= out["norm_sd"] <= NORM_SD_RANGE[1]
    out["result"] = PASS if ok else FAIL
    if out["norm_sd"] > NORM_SD_RANGE[1]:
        out["why"] = "정규화 오차가 크다: P 과소평가(GPS 방위 오차의 시간 상관) → R 배율(F3.SIGMA_CHI_SCALE) 검토"
    elif out["norm_sd"] < NORM_SD_RANGE[0]:
        out["why"] = "정규화 오차가 작다: P 과대평가(F3.OFFSET_Q 또는 R이 크다)"
    elif not ok:
        out["why"] = "오프셋 오차가 크다: 스윕 비대칭(θ_center 계통 편향) 또는 GPS 방위 편향"
    return out


def render(res: dict) -> str:
    lines = [f"T3-2.11 F3 정확도: {res['result']}",
             f"  NAV 레코드 {res['nav_records']}개, 구간 안 유효 {res['used']}개"]
    for sg in res["segments"]:
        lines.append(f"  구간 {sg['seg']}: {sg['t0_s']:.0f}–{sg['t1_s']:.0f} s 방위 {sg['bearing_deg']:.1f}° → {sg['n']}개")
    if res["err_p95_deg"] is not None:
        lines.append(f"  |e| 95 백분위 {res['err_p95_deg']:.1f}°(≤ {ERR_P95_MAX_DEG:.0f}°), 최대 {res['err_max_deg']:.1f}°")
        lines.append(f"  정규화 오차 SD {res['norm_sd']:.2f}({NORM_SD_RANGE[0]}–{NORM_SD_RANGE[1]}), 평균 {res['norm_mean']:+.2f}")
    if res.get("why"):
        lines.append(f"  {res['why']}")
    return "\n".join(lines)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("log", type=Path)
    ap.add_argument("--truth", type=Path, required=True)
    ap.add_argument("--json", type=Path)
    a = ap.parse_args(argv)
    segs = json.loads(a.truth.read_text(encoding="utf-8"))["segments"]
    res = evaluate(nav_records(a.log.read_bytes()), segs)
    if a.json:
        a.json.write_text(json.dumps(res, ensure_ascii=False, indent=1), encoding="utf-8")
    print(render(res))
    return RC[res["result"]]


if __name__ == "__main__":
    sys.exit(main())

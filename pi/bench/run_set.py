"""측정 원본 묶음에 F2 측정 파이프라인을 돌려 측정마다 결과 한 줄(JSON)을 쓴다. PC·Pi 공용. 선행, 실기 미검증.

  python pi/bench/run_set.py --set data/f2real/handheld --stage image --out results.jsonl
  python pi/bench/run_set.py --set data/f2real/jig --stage full --calib calib.json --floor-sigma-mm 3 --out results.jsonl

--stage image (단계 A, 손으로 든 촬영): 카메라마다 따로 에지 → ψ 투표 → 선 후보. R_c는 공칭 기울기(CAM.TILT_*, 롤 0).
    A2 선은 A1의 d로 찾고 A1–A2 Δβ(상호 최근접)를 남긴다. 절대 β는 뜻이 없다(자세를 모른다).
--stage full (단계 B, 고정 지그): calib.json의 내부·왜곡·외부·중력으로 영상 단계(두 카메라 공동 투표)와 대응·구조 단계,
    단별 출력까지. 상승(s = +1)만 푼다(하강 계단은 실험에서 뺐다, 10-31).
    바닥은 Pico의 m_B 대신 줄자로 잰 위 카메라 높이(meta info의 h_u_m, 없으면 CAM.H_U)를 z = 0 기준으로 쓴다
    (Floor kind FLOOR_IMU, σ = --floor-sigma-mm). 스테레오 바닥 선 경로(pick_floor)는 쓰지 않는다.
    광도 항(호모그래피 변환이 아직 없다)은 0, 공통 모드 공분산(식이 명세에 없다)은 0이다.
    A1–A2가 일치하면 평균한다는 §11 나 4는 문턱이 없어 하지 않고, A1 선만 쓴다.

판정·통계는 하지 않는다. host/f2real/report.py가 정답과 대조한다.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from f2meas import calib as fcalib  # noqa: E402
from f2meas import params as fparams  # noqa: E402
from f2meas import record  # noqa: E402
from f2meas.calib import Intrinsics  # noqa: E402
from f2meas.nosing import (detect_edges, find_lines, make_view, motion_pairs, point_betas, stair_direction,  # noqa: E402
                           vote_psi)
from f2meas.riser import FLOOR_IMU, steps  # noqa: E402
from f2meas.stereo import E_Z, Camera, Floor, Line, section_ex, solve  # noqa: E402
from f2meas.pipeline import (ASCENT, FWD, ZERO_COV, _lines, _ms, beta_range, dup_pairs,  # noqa: E402,F401
                            line_doc, solve_full)

stage_full = solve_full

TILT_KEY = {"U": "CAM.TILT_U", "L": "CAM.TILT_L"}


def find_records(root: Path) -> list:
    return sorted(p.parent for p in Path(root).rglob(record.META))


def nominal_rotation(tilt: float) -> np.ndarray:
    """하향 tilt, 롤 0인 카메라 → 세계 회전(열 = 카메라 x·y·z 축의 세계 방향)."""
    fwd = math.cos(tilt) * FWD - math.sin(tilt) * E_Z
    right = np.cross(FWD, E_Z)
    return np.column_stack([right, np.cross(fwd, right), fwd])


def nominal_intr(prm, shape) -> Intrinsics:
    """CAM.F_PX(전체 해상도)를 영상 폭에 맞춰 줄인 핀홀, 중심은 영상 가운데."""
    h, w = shape
    f = prm.raw("CAM.F_PX") * w / prm.raw("CAP.RES", "w")
    return Intrinsics(f, (w - 1) / 2, (h - 1) / 2)


def stage_image(frames, prm, cal) -> dict:
    fr = record.by_name(frames)
    out, timing = {"frames": {}}, {}
    d_a1 = None
    for name in ("A1", "B", "A2"):
        if name not in fr:
            continue
        f = fr[name]
        intr = (cal.upper if f.camera == "U" else cal.lower) if cal else nominal_intr(prm, f.image.shape)
        r_c = nominal_rotation(prm.si(TILT_KEY[f.camera]))
        t = time.perf_counter_ns()
        v = make_view(detect_edges(f.image, prm), intr, r_c)
        timing[f"{name}_edges_ms"] = _ms(prm, t)
        t = time.perf_counter_ns()
        psi, grid, score = vote_psi((v,), FWD, prm)
        timing[f"{name}_vote_ms"] = _ms(prm, t)
        d = stair_direction(psi, FWD) if name != "A2" or d_a1 is None else d_a1
        if name == "A1":
            d_a1 = d
        t = time.perf_counter_ns()
        cands = find_lines(f.image, v, intr, d, prm)
        timing[f"{name}_lines_ms"] = _ms(prm, t)
        out["frames"][name] = {"camera": f.camera, "psi": psi, "psi_grid": grid.tolist(), "psi_score": score.tolist(),
                               "n_edges": len(v.uv), "lines": [line_doc(c) for c in cands],
                               "dup_pairs": dup_pairs(cands, intr, prm)}
    if "A1" in out["frames"] and "A2" in out["frames"]:
        ls = {n: [Line(x["beta"], x["sigma"], x["lo"], x["hi"]) for x in out["frames"][n]["lines"]] for n in ("A1", "A2")}
        out["motion"] = [vars(p) for p in motion_pairs(ls["A1"], ls["A2"])]
    out["timing"] = timing
    return out


def _jsonable(o):
    if isinstance(o, dict):
        return {k: _jsonable(v) for k, v in o.items()}
    if isinstance(o, (list, tuple)):
        return [_jsonable(v) for v in o]
    if isinstance(o, np.generic):
        return o.item()
    return o


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--set", type=Path, required=True, help="측정 원본 폴더(하위 폴더를 모두 찾는다)")
    ap.add_argument("--stage", choices=("image", "full"), required=True)
    ap.add_argument("--calib", type=Path)
    ap.add_argument("--floor-sigma-mm", type=float, help="줄자로 잰 카메라 높이의 표준편차(full에서 필수)")
    ap.add_argument("--out", type=Path, required=True, help="결과 JSON Lines")
    ap.add_argument("--params", type=Path, default=fparams.DEFAULT_PATH)
    args = ap.parse_args(argv)
    if args.stage == "full" and (args.calib is None or args.floor_sigma_mm is None):
        ap.error("--stage full에는 --calib와 --floor-sigma-mm가 필요하다")

    prm = fparams.load(args.params)
    cal = fcalib.load(args.calib) if args.calib else None
    recs = find_records(args.set)
    if not recs:
        ap.error(f"{args.set}에 측정 원본(meta.json)이 없다")
    args.out.parent.mkdir(parents=True, exist_ok=True)
    with args.out.open("w", encoding="utf-8") as fo:
        for rec in recs:
            frames, meta = record.load(rec)
            t = time.perf_counter_ns()
            if args.stage == "image":
                res = stage_image(frames, prm, cal)
            else:
                res = stage_full(frames, meta.get("info", {}), prm, cal, args.floor_sigma_mm * prm.unit("mm"))
            res["timing"]["total_ms"] = _ms(prm, t)
            doc = {"record": rec.relative_to(args.set).as_posix(), "stage": args.stage, "meta": meta,
                   "params_version": prm.version, "calib_id": cal.calib_id if cal else None, **res}
            fo.write(json.dumps(_jsonable(doc), ensure_ascii=False) + "\n")
            print(f"{doc['record']}: {res.get('status', '')} {res['timing']['total_ms']:.0f} ms")
    return 0


if __name__ == "__main__":
    sys.exit(main())

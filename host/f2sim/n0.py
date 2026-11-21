"""N0 재실행: τ 15 mm, 단별 σ, n = 2 규칙, 검출 누락 훑기 (시험 3 T3-1.7, docs/verification.md). 선행, 실기 미검증.

단면 시뮬레이션이라 영상 단계와 좌우 범위가 없다. 어떤 단계의 통과도 아니다. 원래 run_sim.py가 없어 이 하네스는 새로 쓴 것이고,
시나리오는 옛 결과와 같다는 보장이 없다.

    cd host && python -m f2sim.n0 --trials 100 --out ../results/f2sim/n0
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import time
from collections import Counter
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent.parent
sys.path.insert(0, str(ROOT / "pi"))
from f2meas.stereo import Ray, triangulate  # noqa: E402

from cane_log.params import Params  # noqa: E402
from cane_log.provenance import write_provenance  # noqa: E402

from . import nosing_sim as sim  # noqa: E402
from .uniformity import SEVERE, UNDECIDED, UNIFORM, judge, judge_median_n2  # noqa: E402

RISE, TREAD, N_STEPS = 0.17, 0.28, 8
DISTANCES = (0.7, 0.85, 1.0)
MISS = (0.0, 0.05, 0.10, 0.20)
BUMPS_MM = (0, 20, 30)
BUMP_STEP = 1
SIGMA_BETA_DEG = 0.005      # nosing_sim.trial 기본값
MM = 1000.0


def step_sigmas_mm(sel, up):
    """단별 σ_h(공통 모드 없음: calib 값이 없다). 상승 첫 단은 바닥 불확실도를 모르므로 첫 노징의 σ_z만 넣는다(과소 추정)."""
    sb = math.radians(SIGMA_BETA_DEG)
    pts = []
    for q in sel:
        pts.append(triangulate(Ray(0.0, sim.HU, math.atan2(sim.HU - q["z"], q["x"]), sb),
                               Ray(0.0, sim.HL, math.atan2(sim.HL - q["z"], q["x"]), sb)))
    out = [math.sqrt(a.cov_zz + b.cov_zz) * MM for a, b in zip(pts, pts[1:])]
    if up:
        out.insert(0, math.sqrt(pts[0].cov_zz) * MM)
    return out


def usable(rise_mm, sigma_mm, sel, up, sig_max_mm):
    """균일성에 쓸 단(명세 §6.5 단별 플래그): GAP2·FAR는 뺀다. 돌려주는 값은 (h, σ, 뺀 GAP2 수, 뺀 FAR 수).

    EDGE_MIX는 뺄 수 없다. 이 시뮬레이션의 파이프라인은 선 종류를 모르고, 정답 종류를 쓰면 Pi가 못 하는 일을 하게 된다.
    상승의 첫 값은 바닥에서 첫 노징까지라 이웃 짝이 없다.
    """
    s = 1 if up else -1
    gap = [False] * len(rise_mm)
    first = 1 if up else 0
    for i, (q, p) in enumerate(zip(sel, sel[1:])):
        gap[first + i] = not sim.step_ok(q, p, s)
    h, sg, n_far = [], [], 0
    for hk, sk, gk in zip(rise_mm, sigma_mm, gap):
        if gk:
            continue
        if sk > sig_max_mm:
            n_far += 1
            continue
        h.append(float(hk))
        sg.append(sk)
    return h, sg, sum(gap), n_far


def cell(rng, up, dist, bump_mm, miss, trials, slip, tau):
    c = Counter()
    errs = []
    bump = (BUMP_STEP, bump_mm / MM) if bump_mm else None
    for _ in range(trials):
        r = sim.trial(rng, up, dist, RISE, TREAD, N_STEPS, bump=bump, sb=SIGMA_BETA_DEG, pmiss=miss, slip=slip)
        c[r["status"]] += 1
        if r["status"] != "ok":
            continue
        if not r["correct"]:
            c["wrong"] += 1
        h, s, n_gap, n_far = usable(r["rise_mm"], step_sigmas_mm(r["sel"], up), r["sel"], up,
                                    sim.PRM["NOS.SIG_MAX"] * MM)
        c["steps_gap2"] += n_gap
        c["steps_far"] += n_far
        c[f"n{min(len(h), 4)}"] += 1
        c["u_" + judge(h, s, tau)] += 1
        if len(h) == 2:
            c["n2_new_" + judge(h, s, tau)] += 1
            c["n2_old_" + judge_median_n2(h, s, tau)] += 1
        if r["correct"]:
            errs.extend(np.abs(r["err_mm"]).tolist())
    c["err_p99_mm"] = float(np.percentile(errs, 99)) if errs else float("nan")
    return dict(c)


def run(trials, seed, tau):
    rows = []
    for up in (True, False):
        for slip in (False, True):
            for dist in DISTANCES:
                for bump in BUMPS_MM:
                    for miss in MISS:
                        rng = np.random.default_rng([seed, up, slip, int(dist * 100), bump, int(miss * 100)])
                        rows.append(dict(up=up, slip=slip, dist=dist, bump_mm=bump, miss=miss, trials=trials,
                                         **cell(rng, up, dist, bump, miss, trials, slip, tau)))
    return rows


def _rate(rows, key):
    tot = sum(r.get("ok", 0) for r in rows)
    return sum(r.get(key, 0) for r in rows) / tot if tot else float("nan")


def summary(rows):
    lines = ["# N0 재실행 (선행, 실기 미검증)", "",
             "단면 시뮬레이션. 영상 단계·좌우 범위 없음. 공통 모드 σ 없음. 어떤 단계의 통과도 아니다.",
             "균일성은 GAP2·FAR 단을 뺀 값이다. EDGE_MIX는 시뮬레이션이 선 종류를 몰라 빼지 못했다.", "",
             "| 방향 | 논슬립 | 판 mm | 누락 | 받아들임 % | 모호 % | 실패 % | 틀림/받아들임 % | 심함 % | 판정 불가 % | n=2 비율 % |",
             "| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |"]
    for up in (True, False):
        for slip in (False, True):
            for bump in BUMPS_MM:
                for miss in MISS:
                    g = [r for r in rows if r["up"] == up and r["slip"] == slip and r["bump_mm"] == bump and r["miss"] == miss]
                    t = sum(r["trials"] for r in g)
                    ok = sum(r.get("ok", 0) for r in g)
                    lines.append(
                        f"| {'상승' if up else '하강'} | {'있음' if slip else '없음'} | {bump} | {miss:.2f} | "
                        f"{100 * ok / t:.1f} | {100 * sum(r.get('ambiguous', 0) for r in g) / t:.1f} | "
                        f"{100 * sum(r.get('fail', 0) for r in g) / t:.1f} | {100 * _rate(g, 'wrong'):.1f} | "
                        f"{100 * _rate(g, 'u_' + SEVERE):.1f} | {100 * _rate(g, 'u_' + UNDECIDED):.1f} | "
                        f"{100 * _rate(g, 'n2'):.1f} |")
    n2 = [r for r in rows if r["bump_mm"] == 0]
    n2b = [r for r in rows if r["bump_mm"] == 20]
    lines += ["", "## n = 2 규칙 (단이 2개인 측정만)", "",
              "| 조건 | 차이 규칙 심함 수 | 중앙값 편차 규칙 심함 수 | n = 2 측정 수 |", "| --- | --- | --- | --- |"]
    for name, g in (("평탄", n2), ("판 20 mm", n2b)):
        tot = sum(r.get("n2", 0) for r in g)
        lines.append(f"| {name} | {sum(r.get('n2_new_' + SEVERE, 0) for r in g)} | "
                     f"{sum(r.get('n2_old_' + SEVERE, 0) for r in g)} | {tot} |")
    return "\n".join(lines) + "\n"


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--trials", type=int, default=100)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--out", type=Path, default=Path("n0"))
    a = ap.parse_args(argv)
    tau = Params().F2_UNIF_SEVERE
    t0 = time.time()
    rows = run(a.trials, a.seed, tau)
    a.out.mkdir(parents=True, exist_ok=True)
    write_provenance(a.out, "f2sim.n0", vars(a))
    (a.out / "n0.json").write_text(json.dumps(rows, ensure_ascii=False, indent=1), encoding="utf-8")
    (a.out / "n0.md").write_text(summary(rows), encoding="utf-8")
    print(f"N0: {len(rows)}칸, {time.time() - t0:.0f} s → {a.out}")


if __name__ == "__main__":
    main()

"""biassim.run 뒤의 상세: 실측 드리프트, 장면 칸별 규칙 실패율, A안이 뚫리는 사건열 (합성 선행, 실기 미검증).

    cd host && python -m biassim.detail --log ../data/s1/<1시간 정지 기록>.bin --out ../results/biassim [--seeds 60]
"""
from __future__ import annotations

import argparse
import math
import sys
from collections import defaultdict
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from biassim import engine as E  # noqa: E402
from biassim import scenarios as S  # noqa: E402
from biassim.build import ROOT, build  # noqa: E402
from biassim.run import md_table  # noqa: E402

BLOCK_S = 10.0                                  # 드리프트 블록 평균 길이 [s]
LAGS_S = (10, 60, 300, 600, 1800)               # 보고 간격
TRACE = {"w": 2.0, "dur": 30, "dt": 10, "prof": "calm3"}   # 사건열을 보일 S1 칸


def job(a):
    sc, cid, cell, seeds, cache, dll = a
    nz = E.open_noise(Path(cache))
    rs = [S.run_cell(sc, cell, s, nz, dll, None, cid) for s in range(seeds)]
    return sc, cell, {n: sum(r[n]["rule"] for r in rs) for n in rs[0]}


def drift_rows(nz) -> list:
    L = int(BLOCK_S * nz.fs)
    bm = np.degrees(np.array([np.asarray(nz.w[i * L:(i + 1) * L], np.float64).mean(0) for i in range(len(nz.w) // L)]))
    rows = []
    for lag in LAGS_S:
        k = int(lag / BLOCK_S)
        d = np.abs(bm[k:] - bm[:-k]).max(1)
        rows.append([lag, f"{np.median(d):.4f}", f"{np.percentile(d, 99):.4f}", f"{d.max():.4f}"])
    return rows


def trace_rows(nz, dll) -> list:
    cid, cell = next((i, c) for i, c in enumerate(S.cells("S1")) if c == TRACE)
    got = []
    orig = E.run

    def spy(*a, **k):
        r = orig(*a, **k)
        got.append(r.ev)
        return r
    E.run = spy
    try:
        S.run_cell("S1", cell, 0, nz, dll, None, cid, configs=[E.Config("A gap5", E.V_A, gap_min=5)])
    finally:
        E.run = orig
    kind = {E.ENTER: "진입", E.REAPPLY: "재적용", E.MOVING: "MOVING"}
    res = {E.ACCEPT: "수용", E.FIRST: "첫 정지", E.AGREE: "**일치 교체**", E.REJECT: "거부", 0: ""}
    rows, seen = [], False
    for e in got[0]:
        if e["t"] < 15 * E.US:
            continue
        rows.append([f"{e['t'] / E.US:.1f}", kind[int(e["type"])], res.get(int(e["flags"]), str(int(e["flags"]))),
                     f"{math.degrees(e['bc'][2]):+.3f}" if e["type"] != E.MOVING else "", f"{math.degrees(e['b'][2]):+.3f}"])
        if seen:
            break
        seen = bool(e["flags"] & E.AGREE)
    return rows


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--log", type=Path, required=True)
    ap.add_argument("--out", type=Path, default=Path("biassim_out"))
    ap.add_argument("--seeds", type=int, default=60)
    ap.add_argument("--procs", type=int, default=16)
    a = ap.parse_args(argv)
    cache = E.load_log(a.log, ROOT / "build" / "biassim" / "noise")
    nz = E.open_noise(cache)
    dll = str(build(11.02))
    names = [c.name for c in E.CONFIGS]
    jobs = [(sc, i, c, a.seeds, str(cache), dll) for sc in ("S2", "S3") for i, c in enumerate(S.cells(sc))]
    jobs += [("S1", i, c, a.seeds, str(cache), dll) for i, c in enumerate(S.cells("S1")) if c["w"] >= 1.4]
    with ProcessPoolExecutor(a.procs) as pool:
        res = list(pool.map(job, jobs))

    def tab(sc, keys, flt=lambda c: True):
        agg = defaultdict(lambda: dict.fromkeys(names, 0))
        cnt = defaultdict(int)
        for s, c, r in res:
            if s == sc and flt(c):
                k = tuple(c[x] for x in keys)
                cnt[k] += a.seeds
                for n in names:
                    agg[k][n] += r[n]
        return md_table(list(keys) + names, [list(k) + [f"{100 * v[n] / cnt[k]:.0f}" for n in names] for k, v in agg.items()])

    L = ["# 상세 (biassim.detail)", "", f"시드 {a.seeds}개, 잡음 `{a.log.as_posix()}`. 표의 수는 규칙 실패율 %(report.md §1과 같은 뜻).", "",
         "## 실측 바이어스 변화", "", f"1시간 정지 기록의 {BLOCK_S:.0f} s 평균(축 최대 차) °/s. 실내 책상, 온도 변화 없음.", "",
         *md_table(["간격 s", "중앙값", "99 %", "최대"], drift_rows(nz)),
         "## S2 (첫 ω × 비율)", "", *tab("S2", ("w", "r")), "### 사이 보행 시간별", "", *tab("S2", ("gap",)),
         "## S3", "", *tab("S3", ("w", "fl", "n")), "## S1 ω 2.0 °/s", "", *tab("S1", ("prof", "dur"), lambda c: c["w"] == 2.0),
         "## S1 ω 1.4 °/s", "", *tab("S1", ("prof", "dur"), lambda c: c["w"] == 1.4),
         "## A gap5가 뚫리는 사건열", "", f"S1 {TRACE}, 시드 0, z축 °/s. 3 s 조용한 뒤 회전, 끝나고 조용함.", "",
         *md_table(["t s", "사건", "결과", "누적 창 후보", "b̂"], trace_rows(nz, dll))]
    a.out.mkdir(parents=True, exist_ok=True)
    (a.out / "detail.md").write_text("\n".join(L), encoding="utf-8")
    print(a.out / "detail.md")
    return 0


if __name__ == "__main__":
    sys.exit(main())

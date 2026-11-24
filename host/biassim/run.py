"""정지 바이어스 일치 규칙 수정안 비교 (시험 3 T3-1.5 V5의 합성 선행, 실기 미검증). 어떤 시험 번호의 통과도 아니다.

    cd host && python -m biassim.run --log ../data/s1/<1시간 정지 기록>.bin --out ../results/biassim [--seeds 200]

안·장면·판정 기준은 report.md 머리와 variants.h, scenarios.py에 있다. 로그가 없으면(--log 생략) 백색 잡음으로 돈다.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import time
from collections import defaultdict
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from cane_log.params import G_STD, params as P  # noqa: E402
from cane_log.provenance import write_provenance  # noqa: E402

from biassim import engine as E  # noqa: E402
from biassim import scenarios as S  # noqa: E402
from biassim.build import ROOT, build  # noqa: E402

WALK_T = 60.0                       # 방위 오차를 보고할 보행 시간 [s]. 시험 입력
S7 = [("TH 11.02 · N 0.003", 11.02, 0.003, 1.0), ("TH 11.02 · N 0.008", 11.02, 0.008, 1.0),
      ("TH 3 · 가속도 크기 보정", 3.0, None, None)]   # 마지막 칸 None = 기록의 |f̄|로 1 g에 맞춤
S7_SC = ("S1", "S2", "S3", "S6")


def task(a):
    sc, cid, cell, seeds, cache, dll, nd, fscale = a
    noise = E.open_noise(Path(cache) if cache else None, fscale)
    nd_si = math.radians(nd) if nd is not None else None
    return sc, cid, [S.run_cell(sc, cell, s, noise, dll, nd_si, cid) for s in seeds]


def task_s0(a):
    ts, tg, mode, cache, dll = a
    return (ts, tg, mode), S.s0(E.open_noise(Path(cache) if cache else None), dll, ts, tg, mode)


def run_set(pool, scs, small, seeds, cache, dll, nd=None, fscale=1.0, log=print):
    """{장면: [(칸, [시드별 결과])]}"""
    jobs, t0 = [], time.time()
    chunk = 10
    for sc in scs:
        for cid, cell in enumerate(S.cells(sc, small)):
            for i in range(0, seeds, chunk):
                jobs.append((sc, cid, cell, list(range(i, min(seeds, i + chunk))), cache, dll, nd, fscale))
    out = {sc: defaultdict(list) for sc in scs}
    for k, (sc, cid, res) in enumerate(pool.map(task, jobs, chunksize=1)):
        out[sc][cid] += res
        if k % 500 == 0:
            log(f"  {k}/{len(jobs)} ({time.time() - t0:.0f} s)")
    return {sc: [(S.cells(sc, small)[c], r) for c, r in sorted(d.items())] for sc, d in out.items()}


def rot_summary(cellsres, name, dll, dt) -> dict:
    """S1–S3: 안 하나의 요약"""
    n = rule = gate = 0
    mx, ex, be, first, rule_cells = 0.0, -1.0, None, None, 0
    for cell, res in cellsres:
        c = 0
        for s, r in enumerate(res):
            m = r[name]
            n += 1
            rule += m["rule"]
            gate += m["gate"]
            c += m["rule"]
            if m["rule"] and first is None:
                first = {"cell": cell, "seed": s}
            if m["max"] > mx:
                mx, be = m["max"], m["be"]
            ex = max(ex, m["excess"])
        rule_cells += c > 0
    yaw = E.walk_yaw_err_deg(dll, be, WALK_T, dt) if be is not None else 0.0
    return {"n": n, "rule": rule, "gate": gate, "cells": len(cellsres), "rule_cells": rule_cells, "max_dps": math.degrees(mx),
            "excess_dps": math.degrees(ex), "yaw60_deg": yaw, "first_fail": first}


def rec_summary(cellsres, name) -> list[dict]:
    out = []
    for cell, res in cellsres:
        rt = np.array([r[name]["rt"] for r in res])
        rn = np.array([r[name]["rn"] for r in res])
        ok = np.isfinite(rt)
        out.append({"cell": cell, "fail": float(np.mean(~ok)), "t50": float(np.median(rt[ok])) if ok.any() else None,
                    "t99": float(np.percentile(rt[ok], 99)) if ok.any() else None,
                    "n50": float(np.median(rn[ok])) if ok.any() else None})
    return out


def fmt_rec(x) -> str:
    if x["t50"] is None:
        return "못 함"
    s = f"{x['t50']:.0f} / {x['t99']:.0f} s ({x['n50']:.0f}회)"
    return s + (f", 못 함 {100 * x['fail']:.0f} %" if x["fail"] else "")


def cell_txt(c: dict) -> str:
    return ", ".join(f"{k} {v}" for k, v in c.items())


def md_table(head, rows) -> list[str]:
    return ["| " + " | ".join(map(str, head)) + " |", "|" + " --- |" * len(head)] + ["| " + " | ".join(map(str, r)) + " |" for r in rows] + [""]


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--log", type=Path)
    ap.add_argument("--out", type=Path, default=Path("biassim_out"))
    ap.add_argument("--seeds", type=int, default=200)
    ap.add_argument("--s7-seeds", type=int, default=60)
    ap.add_argument("--procs", type=int, default=16)
    ap.add_argument("--quick", action="store_true", help="작은 칸만(이상 확인용)")
    a = ap.parse_args(argv)
    cache = str(E.load_log(a.log, ROOT / "build" / "biassim" / "noise")) if a.log else None
    noise = E.open_noise(Path(cache) if cache else None)
    dt = 1.0 / noise.fs
    dll = str(build(11.02))
    names = [c.name for c in E.CONFIGS]
    fm = float(np.linalg.norm(np.asarray(noise.f[::50], np.float64).mean(0))) if noise.f is not None else 0.9704 * G_STD
    out: dict = {"fs": noise.fs, "noise": str(a.log) if a.log else "white", "seeds": a.seeds, "f_norm_g": fm / G_STD}
    with ProcessPoolExecutor(a.procs) as pool:
        print("S0")
        g = [(ts, tg, m, cache, dll) for m in ("reset", "walk") for ts in (1.2, 2, 5) for tg in (0.5, 2, 10, 60)]
        s0 = dict(pool.map(task_s0, g))
        print("S1–S6")
        main_res = run_set(pool, S.ALL, a.quick, a.seeds, cache, dll)
        s7_res = {}
        for label, th, nd, fs_ in S7:
            print(label)
            d7 = str(build(th, nd))
            s7_res[label] = (run_set(pool, S7_SC, True, a.s7_seeds, cache, d7, nd, fs_ if fs_ is not None else G_STD / fm), d7)
    # ── 요약
    out["S0"] = [{"ts": k[0], "tg": k[1], "mode": k[2], **{n: v[n] for n in names}} for k, v in s0.items()]
    rot = {sc: {n: rot_summary(main_res[sc], n, dll, dt) for n in names} for sc in ("S1", "S2", "S3")}
    rec = {sc: {n: rec_summary(main_res[sc], n) for n in names} for sc in ("S4a", "S4b", "S6")}
    s5 = {n: [{"cell": c, "max_dps": math.degrees(max(r[n]["max"] for r in res)),
               "end99_dps": math.degrees(float(np.percentile([r[n]["end"] for r in res], 99))),
               "rej": float(np.mean([r[n]["rej"] for r in res]))} for c, res in main_res["S5"]] for n in names}
    s7 = {lb: {"rot": {sc: {n: rot_summary(res[sc], n, d7, dt) for n in names} for sc in ("S1", "S2", "S3")},
               "rec": {n: rec_summary(res["S6"], n) for n in names}} for lb, (res, d7) in s7_res.items()}
    out.update(rot=rot, rec=rec, S5=s5, S7=s7)
    # S1을 회전 크기 × 길이로 (실패 비율)
    by = {n: defaultdict(lambda: [0, 0]) for n in names}
    e19 = {n: defaultdict(list) for n in names}
    for cell, res in main_res["S1"]:
        for r in res:
            for n in names:
                by[n][(cell["w"], cell["dur"])][0] += r[n]["rule"]
                by[n][(cell["w"], cell["dur"])][1] += 1
                e19[n][cell["w"]].append(r[n]["e19.5"])
    out["S1_by"] = {n: [{"w": k[0], "dur": k[1], "rule": v[0], "n": v[1]} for k, v in sorted(by[n].items())] for n in names}
    a.out.mkdir(parents=True, exist_ok=True)
    (a.out / "report.json").write_text(json.dumps(out, ensure_ascii=False, indent=1, default=str), encoding="utf-8")
    write_provenance(a.out, "biassim.run", vars(a))

    L = ["# 정지 바이어스 일치 규칙 수정안 비교 (합성 선행, 실기 미검증)", "",
         "시험 3 T3-1.5(V5)의 선행이다. **어떤 시험 번호의 통과도 아니다.** 회전은 각속도를 더해 만들었고 버스·보행의 실제 진동은 없다.",
         f"잡음: `{out['noise']}` ({noise.fs:.1f} Hz), 장면마다 시드 {a.seeds}개, `STILL.TH` 11.02(임시), 그 밖은 레지스트리 값.", "",
         "안: **0** 현재, **A gapN** 정지당 한 표(앞 정지가 끝나고 N초 안에 다시 시작하면 같은 정지), "
         "**B TN** 겹치지 않는 창이 N초 이어서 일치, **C** 일치 규칙 없음(D·Δt만).", "",
         "## 1. 오염 차단 (S1–S3)", "",
         "'규칙 실패' = 일치 교체가 일어났고 |b̂ − 참|이 게이트가 원래 허용하는 폭(식 4-5)을 넘음. '게이트' = 교체 없이 폭을 넘음(안과 무관한 게이트의 따라감).", ""]
    for sc, what in (("S1", "정지 중 회전 한 번"), ("S2", "이어진 두 정지에서 회전"), ("S3", "회전 중 STILL 깜빡임")):
        L += [f"### {sc} {what}", ""]
        L += md_table(["안", "규칙 실패 칸", "규칙 실패", "게이트", "최대 오차 °/s", "그때 60 s 보행 방위 오차 °"],
                      [[n, f"{r['rule_cells']}/{r['cells']}", f"{r['rule']}/{r['n']} ({100 * r['rule'] / r['n']:.2f} %)",
                        f"{r['gate']}", f"{r['max_dps']:.3f}", f"{r['yaw60_deg']:+.1f}"] for n, r in rot[sc].items()])
    L += ["### S1 규칙 실패 비율 [%] (회전 크기 × 길이)", ""]
    ws, ds = sorted({k[0] for k in by["0"]}), sorted({k[1] for k in by["0"]})
    for n in names:
        if rot["S1"][n]["rule"] == 0:
            continue
        L += [f"**{n}**", ""] + md_table(["ω °/s \\ 길이 s"] + ds,
                                        [[w] + [f"{100 * by[n][(w, d)][0] / max(by[n][(w, d)][1], 1):.0f}" for d in ds] for w in ws])
    L += ["### S1 회전이 끝나고 같은 정지에서 19.5 s 더 조용한 뒤 오차 99 % [°/s]", ""]
    L += md_table(["안"] + [f"ω {w}" for w in ws], [[n] + [f"{math.degrees(np.percentile(e19[n][w], 99)):.3f}" for w in ws] for n in names])
    L += ["## 2. 정상 동작 (S0)", "", "진입 후보 거부 / 진입 (재적용 거부 / 재적용, 일치 교체). mode walk = 정지 앞뒤에 보행 흉내.", ""]
    L += md_table(["mode", "정지 s", "보행 s"] + names,
                  [[x["mode"], x["ts"], x["tg"]] + [f"{x[n]['rej']}/{x[n]['enter']} ({x[n]['rej2']}/{x[n]['reapply']}, {x[n]['agree']})" for n in names]
                   for x in out["S0"]])
    L += ["## 3. 회복 (S4–S6)", "",
          "오차가 k·σ_b̂ + abs(T = 1 s) 안으로 들어와 끝까지 유지되기까지: 중앙값 / 99 % (그때까지 정지 수 중앙값).", ""]
    for sc, what in (("S4a", f"진짜 계단, 짧은 정지 {S.S4_CYCLES}번 반복"), ("S4b", f"진짜 계단, {S.S4B_LONG:.0f} s 긴 정지 하나"),
                     ("S6", f"첫 정지가 오염, 이후 정상 정지 {S.S4_CYCLES}번")):
        L += [f"### {sc} {what}", ""]
        L += md_table(["칸"] + names, [[cell_txt(rec[sc]["0"][i]["cell"])] + [fmt_rec(rec[sc][n][i]) for n in names]
                                       for i in range(len(rec[sc]["0"]))])
    L += ["### S5 느린 진짜 드리프트 10분 (정지 3 s 반복)", "", "최대 오차 / 마지막 오차 99 % [°/s], 거부율.", ""]
    L += md_table(["칸"] + names, [[cell_txt(s5["0"][i]["cell"])] + [f"{s5[n][i]['max_dps']:.3f} / {s5[n][i]['end99_dps']:.3f}, {100 * s5[n][i]['rej']:.0f} %" for n in names]
                                   for i in range(len(s5["0"]))])
    L += ["## 4. 민감도 (S7, 작은 칸)", ""]
    for lb, x in s7.items():
        L += [f"### {lb}", ""]
        L += md_table(["안", "S1 규칙 실패", "S2", "S3", "S1 최대 °/s", "S6 회복(ω 0.5, 보행 5 s)"],
                      [[n] + [f"{x['rot'][sc][n]['rule']}/{x['rot'][sc][n]['n']}" for sc in ("S1", "S2", "S3")]
                       + [f"{x['rot']['S1'][n]['max_dps']:.3f}", fmt_rec(x["rec"][n][2])] for n in names])
    (a.out / "report.md").write_text("\n".join(L), encoding="utf-8")
    print(f"보고서: {a.out / 'report.md'}")
    return 0


if __name__ == "__main__":
    sys.exit(main())

"""STILL.TH 훑기: 자세(6면 실측의 가속도 크기)마다 문턱별로 정지 검출, 정상 보행·정지 반복, 회전 오염, 회복을 본다. 규칙은 A gap5.

    cd host && python -m biassim.th --log ../data/s1/<1시간>.bin --faces ../data/s1_still6 --still-th ../results/still_th/report.json --out ../results/still_th

시험 3 T3-1.5·T3-2.3의 선행이다. 어떤 시험 번호의 통과도 아니다. 보행은 합성 파형(아래 PROFILES, 시험 입력)이고 실제 보행 기록이 없다.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from cane_log.params import G_STD, params as P  # noqa: E402
from cane_log.provenance import write_provenance  # noqa: E402

from biassim import engine as E  # noqa: E402
from biassim import scenarios as S  # noqa: E402
from biassim.build import ROOT, build  # noqa: E402
from s1.still_th import lam, load  # noqa: E402

THS = (2.0, 2.5, 3.0, 4.0, 5.0, 6.0, 8.0, 9.5, 10.0, 10.5, 11.02, 12.0, 14.0, 16.0, 18.0, 20.0, 22.6)
CFG = next(c for c in E.CONFIGS if c.name == "A gap5")
# (ω rad/s, f m/s², 멈추며 줄어드는 시간 s). 3.3 = 명세 §4.3의 190 °/s. 시험 입력
PROFILES = ((1.0, 2.0, 0.0), (1.0, 2.0, 0.5), (3.3, 2.0, 0.5), (0.3, 0.6, 1.0))
CYCLES, GAP_WALK = 20, 2.4      # 정지·보행 반복 수, 배열에 넣는 보행 길이 [s](나머지는 시각만 건너뛴다). 시험 입력
NORMAL = ((1.5, 5.0), (3.0, 5.0), (3.0, 30.0), (10.0, 30.0))   # (정지, 보행) [s]. 시험 입력
ROT = ([("S1", dict(w=w, dur=d, dt=10, prof=p)) for w in (0.3, 1.0, 2.0, 3.0, 4.0, 5.0) for d in (5, 20) for p in ("step", "calm3")]
       + [("S2", dict(w=w, r=r, gap=30)) for w in (0.3, 1.0, 3.0) for r in (1.0, 0.9)]
       + [("S3", dict(w=w, fl=fl, n=3)) for w in (0.3, 1.0, 3.0) for fl in (1.0, 3.0)])
REC = (("S4a", dict(step=0.3, ts=3, tg=5)), ("S4a", dict(step=0.3, ts=3, tg=30)), ("S6", dict(w=0.5, tg=5)))
DEG = 180.0 / math.pi


def cycles(noise, rng, ts: float, tg: float, prof):
    """첫 정지 5 s 뒤 (보행 tg, 정지 ts)를 CYCLES번. 보행은 시작 위상을 매번 바꾸고 끝에서 줄어든다"""
    wa, fa, dec = prof
    fs = noise.fs
    L = [5.0] + [x for _ in range(CYCLES) for x in (min(tg, GAP_WALK), ts)]
    ns = [int(round(x * fs)) for x in L]
    w, f, truth = noise.take(rng, sum(ns))
    w, f, t, i, clock, ends = w.copy(), f.copy(), np.empty(sum(ns)), 0, 1.0, []
    for k, m in enumerate(ns):
        tau = np.arange(m) / fs
        if k % 2:                       # 보행: 배열은 끝부분 GAP_WALK만. 그 앞은 시각만 흐른다
            clock += tg - L[k]
            env = np.clip((L[k] - tau) / dec, 0, 1) if dec else 1.0
            ph = rng.uniform(0, 2 * np.pi, 2)
            w[i:i + m, 2] += wa * env * np.sin(2 * np.pi * tau + ph[0])
            f[i:i + m, 0] += fa * env * np.sin(2 * np.pi * 1.8 * tau + ph[1])
        t[i:i + m] = clock + tau
        clock += L[k]
        if k % 2 == 0 and k:
            ends.append(clock)
        i += m
    return (np.ascontiguousarray(w, np.float32), np.ascontiguousarray(f, np.float32),
            np.ascontiguousarray(np.round(t * E.US), np.uint64), truth, ends)


def task(a):
    th, scale, cache, dll, seeds = a
    nz = E.open_noise(Path(cache), scale)
    dll = Path(dll)
    en, be, det, acts, rej, n = [], [], [0, 0], 0, 0, 0
    for prof in PROFILES:
        for ts, tg in NORMAL:
            for s in range(seeds):
                rng = np.random.default_rng([s, int(ts * 10), int(tg), int(prof[0] * 10), int(prof[2] * 10)])
                w, f, t, truth, ends = cycles(nz, rng, ts, tg, prof)
                ev = E.run(dll, CFG, w, f, t, 1.0 / nz.fs).ev
                q = ev["type"] != E.MOVING
                first = ev["t"] < 6.0 * E.US
                e = ev[(ev["type"] == E.ENTER) & ~first]
                if len(e):
                    en += list(np.abs(e["bc"] - truth).max(1))
                rej += int(np.sum(q & ~first & ((ev["flags"] & E.REJECT) != 0)))
                n += int(np.sum(q & ~first))
                acts += int(np.sum((ev["flags"] & E.AGREE) != 0))
                for x in ends:
                    be.append(np.abs(E.b_at(ev, x) - truth).max())
                    det[0] += E.still_between(ev, x - ts, x)
                    det[1] += 1
    rot = {}
    for sc, cell in ROT:
        for s in range(seeds):
            m = S.run_cell(sc, cell, s, nz, dll, configs=[CFG])[CFG.name]
            r = rot.setdefault(sc, [0, 0, 0, 0.0])
            r[0] += 1
            r[1] += bool(m["max"] * DEG > 0.1)
            r[2] += bool(m["rule"])
            r[3] = max(r[3], m["max"] * DEG)
    rec = []
    for sc, cell in REC:
        ms = [S.run_cell(sc, cell, s, nz, dll, configs=[CFG])[CFG.name] for s in range(seeds)]
        rt = np.array([m["rt"] for m in ms])
        ok = np.isfinite(rt)
        rec.append({"t50": float(np.median(rt[ok])) if ok.any() else None, "fail": float(np.mean(~ok))})

    def pct(x, p):
        return float(np.percentile(np.array(x) * DEG, p)) if len(x) else None
    return {"stop_found": det[0] / det[1], "entry_p50": pct(en, 50), "entry_p99": pct(en, 99), "entry_max": pct(en, 100),
            "b_p99": pct(be, 99), "b_max": pct(be, 100), "rej": rej / max(n, 1), "agree": acts, "rot": rot, "rec": rec}


def real(faces: Path, o, k, log: Path):
    """실측 기록(보정 안 함 / 함)의 문턱별 STILL 비율. o·k는 6면에서 푼 값이고 1시간 기록은 푸는 데 쓰지 않았다"""
    out, info = {}, []
    for p in [log] + sorted(faces.glob("*.bin")):
        w, f, fs = load(p)
        for nm, fc in (("raw", f), ("cal", (f / G_STD - o) / k * G_STD)):
            pose, mot, _ = lam(w, fc, fs)
            x = pose + mot
            out[f"{p.stem[-11:]}|{nm}"] = [float((x < th).mean()) for th in THS]
            info.append({"file": p.name, "mode": nm, "pose_p50": float(np.median(pose)), "lam_p50": float(np.median(x)),
                         "lam_p99": float(np.percentile(x, 99)), "lam_p999": float(np.percentile(x, 99.9)), "lam_max": float(x.max())})
    return out, info


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--log", type=Path, required=True)
    ap.add_argument("--faces", type=Path, required=True)
    ap.add_argument("--still-th", type=Path, required=True)
    ap.add_argument("--out", type=Path, default=Path("still_th"))
    ap.add_argument("--seeds", type=int, default=10)
    ap.add_argument("--procs", type=int, default=14)
    a = ap.parse_args(argv)
    rep = json.loads(a.still_th.read_text(encoding="utf-8"))
    cache = str(E.load_log(a.log, ROOT / "build" / "biassim" / "noise"))
    nz = E.open_noise(Path(cache))
    fm = float(np.linalg.norm(np.asarray(nz.f[::50], np.float64).mean(0)))
    poses = {"보정됨(자세 몫 0)": 1.0}
    for r in rep["faces"]:
        poses[r["notes"]] = float(np.linalg.norm(r["f_g"]))
    share, info = real(a.faces, np.array(rep["o_g"]), np.array(rep["k"]), a.log)
    dlls = {th: str(build(th)) for th in THS}
    jobs, keys = [], []
    for pn, g in poses.items():
        for th in THS:
            jobs.append((th, g * G_STD / fm, cache, dlls[th], a.seeds))
            keys.append((pn, g, th))
    res = []
    with ProcessPoolExecutor(a.procs) as pool:
        for key, r in zip(keys, pool.map(task, jobs, chunksize=1)):
            res.append({"pose": key[0], "f_g": key[1], "pose_term": ((key[1] - 1) * G_STD / P.STILL_SIG_F_SI) ** 2, "th": key[2], **r})
            print(f"{len(res)}/{len(jobs)}", flush=True)
    a.out.mkdir(parents=True, exist_ok=True)
    (a.out / "th_sweep.json").write_text(json.dumps({"ths": THS, "share": share, "info": info, "res": res}, ensure_ascii=False, indent=1),
                                         encoding="utf-8")
    write_provenance(a.out, "biassim.th", vars(a))

    def f3(x):
        return "—" if x is None else f"{x:.3f}"
    L = ["# STILL.TH 훑기 (A gap5, 합성 보행 + 실측 정지 잡음, 실기 미검증)", "", "## 실측 정지 기록의 STILL 비율 [%]", "",
         "| 기록 | 보정 | " + " | ".join(f"{t:g}" for t in THS) + " |", "|" + " --- |" * (len(THS) + 2)]
    for kk, v in share.items():
        nm, mode = kk.split("|")
        L.append(f"| {nm} | {mode} | " + " | ".join(f"{100 * x:.1f}" for x in v) + " |")
    L += ["", "| 기록 | 보정 | 자세 몫 중앙 | Λ 중앙 | Λ 99 % | Λ 99.9 % |", "| --- | --- | --- | --- | --- | --- |"]
    L += [f"| {i['file']} | {i['mode']} | {i['pose_p50']:.2f} | {i['lam_p50']:.2f} | {i['lam_p99']:.2f} | {i['lam_p999']:.2f} |" for i in info]
    for pn in poses:
        rs = [r for r in res if r["pose"] == pn]
        L += ["", f"## 자세 {pn} (자세 몫 {rs[0]['pose_term']:.2f})", "",
              "정지 발견 = 정지 구간 안에서 STILL이 된 비율. 오차 °/s. 회전은 (오차 0.1 초과 / 규칙 실패 / 시행). "
              "회복은 [0.3 계단 보행 5 s, 보행 30 s, 첫 정지 오염] 중앙 s(못 함 %).", "",
              "| TH | 정지 발견 | 진입 후보 오차 50 · 99 % · 최대 | 보행 시작 b̂ 오차 99 % · 최대 | 거부 % | S1 | S2 | S3 | 회전 최대 오차 | 회복 |",
              "|" + " --- |" * 10]
        for r in rs:
            rr = " | ".join(f"{r['rot'][s][1]} / {r['rot'][s][2]} / {r['rot'][s][0]}" for s in ("S1", "S2", "S3"))
            rc = ", ".join("못 함" if x["t50"] is None else f"{x['t50']:.0f} ({100 * x['fail']:.0f} %)" for x in r["rec"])
            L.append(f"| {r['th']:g} | {100 * r['stop_found']:.1f} % | {f3(r['entry_p50'])} · {f3(r['entry_p99'])} · {f3(r['entry_max'])} | "
                     f"{f3(r['b_p99'])} · {f3(r['b_max'])} | {100 * r['rej']:.1f} | {rr} | {max(v[3] for v in r['rot'].values()):.2f} | {rc} |")
    (a.out / "th_sweep.md").write_text("\n".join(L) + "\n", encoding="utf-8")
    print("done")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

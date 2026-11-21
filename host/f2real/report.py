"""F2 측정 실측 영상 시험 보고서 (선행, 실기 미검증). 어떤 단계의 통과도 아니다.

  cd host && python -m f2real.report --results ../results/f2real/jig/results.jsonl --truth ../data/f2real/truth.yaml \
      --out ../results/f2real/jig [--set ../data/f2real/jig --calib ../data/f2real/calib.json --overlay fail|all]

입력은 pi/bench/run_set.py의 JSON Lines. 측정마다 meta.tag로 묶는다.
--stage image 결과: 선 수, σ_β, 중복 후보([미결] 2), ψ, A1–A2 Δβ(MOTION 문턱 근거).
--stage full 결과: 상태 분포, 단높이 오차(정답 대조), 틀림, 정규화 오차, 노징 수, 균일성(식 6-8, host/f2sim/uniformity),
    단계별 시간 99 백분위.

정답 파일(truth.yaml):
    stairs:
      S1: {risers_mm: [172, 171, 170, 171], treads_mm: [281, 280, 280], note: "1층 계단"}
  risers_mm[0]은 바닥 → 첫 노징, 그다음은 노징 → 노징 연직 높이. treads_mm[k]는 노징 k → k+1 수평거리.
  측정마다 meta info에 stair(위 이름), D_m(카메라 바로 아래 바닥 점 → 첫 노징 선까지 수직 거리, 바닥을 따라)을 적는다.
정답 대조 [제안]: 측정 노징을 z가 가장 가까운 정답 노징에 붙이고, |z − Z| > NOS.AMBIG_DH 또는
  |x − X| > NOS.DX.min/2 이거나 정답 하나에 둘이 붙으면 그 측정은 "틀림"(OK인데 틀린 값을 낸 것)이다.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent.parent
sys.path.insert(0, str(ROOT / "pi"))
sys.path.insert(0, str(ROOT / "tools"))
sys.path.insert(0, str(ROOT / "host"))

from f2meas import params as fparams  # noqa: E402
from f2meas.riser import Flag  # noqa: E402
from cane_log.params import Params as RegParams  # noqa: E402
from cane_log.provenance import write_provenance  # noqa: E402
from f2sim.uniformity import SEVERE, UNIFORM, judge  # noqa: E402
from yaml12 import load_file  # noqa: E402

MM = 1000.0
PCT = 99


def load_results(paths) -> list:
    out = []
    for p in paths:
        out += [json.loads(line) for line in Path(p).read_text(encoding="utf-8").splitlines() if line.strip()]
    return out


def _deg(x):
    return math.degrees(x)


def _q(xs, q):
    return float(np.percentile(xs, q)) if len(xs) else float("nan")


def _fmt(x, nd=1):
    return "–" if x is None or (isinstance(x, float) and math.isnan(x)) else f"{x:.{nd}f}"


# ───────────── 정답 대조 ─────────────


def truth_nosings(stair: dict, d_m: float):
    """정답 노징 (X, Z) m, 첫 노징부터."""
    z = np.cumsum(stair["risers_mm"]) / MM
    x = d_m + np.concatenate([[0.0], np.cumsum(stair.get("treads_mm", []))]) / MM
    n = min(len(z), len(x))
    return x[:n], z[:n]


def match(doc, stair, prm):
    """측정 가장자리 → 정답 번호(바닥 = −1). 돌려주는 값 (번호 목록, 틀림 여부)."""
    d_m = doc["meta"].get("info", {}).get("D_m")
    if d_m is None:
        return None, None
    tx, tz = truth_nosings(stair, float(d_m))
    tol_z, tol_x = prm.si("NOS.AMBIG_DH"), prm.si("NOS.DX", "min") / 2
    idx, wrong = [], False
    for e in doc["edges"]:
        if e["kind"] != "nosing":
            idx.append(-1)
            continue
        k = int(np.argmin(np.abs(tz - e["z"])))
        if abs(tz[k] - e["z"]) > tol_z or abs(tx[k] - e["x"]) > tol_x:
            wrong = True
        idx.append(k)
    nos = [k for k in idx if k >= 0]
    if len(set(nos)) != len(nos):
        wrong = True
    return idx, wrong


def step_truth(idx, stair):
    """steps[k]는 edges[k] → edges[k+1]. 정답 h = Z_b − Z_a (바닥 Z = 0)."""
    z = np.concatenate([[0.0], np.cumsum(stair["risers_mm"]) / MM])
    return [float(z[b + 1] - z[a + 1]) for a, b in zip(idx, idx[1:])]


def usable(steps):
    """균일성에 쓸 단(명세 §6.6): 플래그 없음 또는 FIRST_FROM_IMU만."""
    return [s for s in steps if s["flags"] in (0, int(Flag.FIRST_FROM_IMU))]


# ───────────── 요약 ─────────────


def summarize_full(docs, truth, prm, tau_mm):
    st = Counter(d["status"] for d in docs)
    errs, norm, sig, nn, wrong, scored = [], [], [], [], 0, 0
    u_meas, u_pair = Counter(), Counter()
    for d in docs:
        if d["status"] != "OK":
            continue
        nn.append(sum(e["kind"] == "nosing" for e in d["edges"]))
        sig += [s["sigma_h"] * MM for s in d["steps"]]
        us = usable(d["steps"])
        lab = judge([s["h"] * MM for s in us], [s["sigma_h"] * MM for s in us], tau_mm)
        u_meas[lab] += 1
        stair = truth.get(d["meta"].get("info", {}).get("stair"))
        if stair is None:
            continue
        idx, bad = match(d, stair, prm)
        if idx is None:
            continue
        scored += 1
        wrong += bool(bad)
        ht = step_truth(idx, stair)
        for s, h in zip(d["steps"], ht):
            e = (s["h"] - h) * MM
            errs.append(e)
            if s["sigma_h"] > 0:
                norm.append(e / (s["sigma_h"] * MM))
        ht_us = [h for s, h in zip(d["steps"], ht) if s in us]
        lab_t = judge([h * MM for h in ht_us], [0.0] * len(ht_us), tau_mm)
        u_pair[(lab_t, lab)] += 1
    n = len(docs)
    ok = st.get("OK", 0)
    e = np.array(errs)
    sev_t = sum(v for (t, _), v in u_pair.items() if t == SEVERE)
    uni_t = sum(v for (t, _), v in u_pair.items() if t == UNIFORM)
    return {
        "n": n, "status": dict(st), "ok_pct": 100 * ok / n if n else float("nan"),
        "scored": scored, "wrong_pct": 100 * wrong / scored if scored else float("nan"),
        "err_bias": float(e.mean()) if len(e) else float("nan"), "err_sd": float(e.std(ddof=1)) if len(e) > 1 else float("nan"),
        "err_p95": _q(np.abs(e), 95), "err_max": float(np.abs(e).max()) if len(e) else float("nan"),
        "norm_sd": float(np.std(norm, ddof=1)) if len(norm) > 1 else float("nan"),
        "sigma_med": _q(sig, 50), "nosings_med": _q(nn, 50), "nosings_min": min(nn) if nn else None,
        "u_meas": dict(u_meas),
        "severe_hit_pct": 100 * u_pair[(SEVERE, SEVERE)] / sev_t if sev_t else float("nan"),
        "false_severe_pct": 100 * u_pair[(UNIFORM, SEVERE)] / uni_t if uni_t else float("nan"),
    }


def summarize_image(docs):
    per = defaultdict(lambda: {"lines": [], "sig": [], "dup": 0, "psi": [], "n": 0})
    dbeta, dnorm = [], []
    for d in docs:
        for name, f in d["frames"].items():
            p = per[name]
            p["n"] += 1
            p["lines"].append(len(f["lines"]))
            p["sig"] += [_deg(x["sigma"]) for x in f["lines"]]
            p["dup"] += f["dup_pairs"] > 0
            p["psi"].append(_deg(f["psi"]))
        for m in d.get("motion", []):
            dbeta.append(abs(_deg(m["dbeta"])))
            if m["sigma"] > 0:
                dnorm.append(abs(m["dbeta"]) / m["sigma"])
    return {"frames": {k: {"n": v["n"], "lines_med": _q(v["lines"], 50), "sigma_med": _q(v["sig"], 50),
                           "sigma_p95": _q(v["sig"], 95), "dup_pct": 100 * v["dup"] / v["n"],
                           "psi_med": _q(v["psi"], 50), "psi_spread": (max(v["psi"]) - min(v["psi"])) if v["psi"] else None}
                       for k, v in sorted(per.items())},
            "motion_n": len(dbeta), "dbeta_p50": _q(dbeta, 50), "dbeta_p95": _q(dbeta, 95),
            "dbeta_max": max(dbeta) if dbeta else float("nan"), "dnorm_p95": _q(dnorm, 95)}


def timing(docs):
    keys = sorted({k for d in docs for k in d["timing"]})
    return {k: (_q([d["timing"][k] for d in docs if k in d["timing"]], PCT),
                max(d["timing"][k] for d in docs if k in d["timing"])) for k in keys}


def capture_timing(docs, prm):
    """촬영 쪽 시간(shoot.py meta): 합, 측광, 노출별 전환. ms."""
    ms = prm.unit("ns") / prm.unit("ms")
    rows = defaultdict(list)
    for d in docs:
        m = d["meta"]
        if "total_ns" not in m:
            continue
        rows[f"capture_total[{m.get('switch')}]"].append(m["total_ns"] * ms)
        rows[f"meter[{m.get('switch')}]"].append(m["meter_ns"] * ms)
    return {k: (_q(v, PCT), max(v), len(v)) for k, v in rows.items()}


# ───────────── 겹쳐 그리기 ─────────────


def overlay(doc, set_root: Path, calib_path, out_dir: Path, prm):
    """A1·B에 선 후보(초록)와 고른 노징(빨강)을 그린다. 선은 β·좌우 범위·d로 다시 투영한다."""
    import cv2
    from bench.run_set import FWD, TILT_KEY, nominal_intr, nominal_rotation
    from f2meas import calib as fcalib
    from f2meas import record
    from f2meas.nosing import stair_direction
    from f2meas.stereo import E_Z, Camera, section_ex

    frames, _ = record.load(set_root / doc["record"])
    fr = record.by_name(frames)
    cal = fcalib.load(calib_path) if calib_path else None
    rots = cal.rotations() if cal else None
    out_dir.mkdir(parents=True, exist_ok=True)
    for name, key in (("A1", "U"), ("B", "L")):
        if name not in fr:
            continue
        img = cv2.cvtColor(fr[name].image, cv2.COLOR_GRAY2BGR)
        if doc["stage"] == "full":
            lines, psi = doc["lines_u" if key == "U" else "lines_l"], doc["psi"]
            r_c, intr = rots[0 if key == "U" else 1], (cal.upper if key == "U" else cal.lower)
            cam = Camera(**doc["cam_u" if key == "U" else "cam_l"])
            chosen = [cam.beta_to(e["x"], e["z"]) for e in doc["edges"] if e["kind"] == "nosing"]
        else:
            f = doc["frames"][name]
            lines, psi, chosen = f["lines"], f["psi"], []
            intr = (cal.upper if key == "U" else cal.lower) if cal else nominal_intr(prm, fr[name].image.shape)
            r_c = nominal_rotation(prm.si(TILT_KEY[key]))
        d = stair_direction(psi, FWD)
        ex = section_ex(d)
        k_mat, dist = intr.matrix(), (np.asarray(intr.dist) if intr.dist is not None else None)
        for ln in lines:
            hit = any(abs(ln["beta"] - b) < 4 * ln["sigma"] + 1e-9 for b in chosen)
            ray = math.cos(ln["beta"]) * ex - math.sin(ln["beta"]) * E_Z
            pts = np.array([ray + t * d for t in np.linspace(ln["lo"], ln["hi"], 16)]) @ r_c   # 세계 → 카메라 = R_cᵀ
            px = cv2.projectPoints(pts, np.zeros(3), np.zeros(3), k_mat, dist)[0].reshape(-1, 2)
            cv2.polylines(img, [np.round(px).astype(np.int32)], False, (0, 0, 255) if hit else (0, 200, 0),
                          3 if hit else 1)
        name_out = doc["record"].replace("/", "_") + f"_{name}.png"
        ok, buf = cv2.imencode(".png", img)
        if ok:
            (out_dir / name_out).write_bytes(buf.tobytes())


# ───────────── 보고서 ─────────────


def report(docs, truth, prm, tau_mm) -> str:
    groups = defaultdict(list)
    for d in docs:
        groups[d["meta"].get("tag", "?")].append(d)
    stage = {d["stage"] for d in docs}
    out = ["# F2 측정 실측 영상 시험 (선행, 실기 미검증)", "",
           "어떤 단계(S5 N2)의 통과도 아니다. Pico 연동 없음, 광도 항 0, 공통 모드 공분산 0, A1–A2 평균 없음(A1만).",
           f"params_version {sorted({d['params_version'] for d in docs})}, "
           f"calib_id {sorted({str(d['calib_id']) for d in docs})}, 측정 {len(docs)}회.", ""]
    if "image" in stage:
        out += ["## 영상 단계 (카메라별, 손으로 든 촬영)", "",
                "| 조건 | 노출 | n | 선 수 중앙 | σ_β 중앙 ° | σ_β 95 % ° | 중복 후보 있음 % | ψ 중앙 ° | ψ 폭 ° |",
                "| --- | --- | --- | --- | --- | --- | --- | --- | --- |"]
        motion = []
        for tag, ds in sorted(groups.items()):
            s = summarize_image([d for d in ds if d["stage"] == "image"])
            for name, f in s["frames"].items():
                out.append(f"| {tag} | {name} | {f['n']} | {_fmt(f['lines_med'], 0)} | {_fmt(f['sigma_med'], 4)} | "
                           f"{_fmt(f['sigma_p95'], 4)} | {_fmt(f['dup_pct'])} | {_fmt(f['psi_med'])} | {_fmt(f['psi_spread'])} |")
            motion.append(f"| {tag} | {s['motion_n']} | {_fmt(s['dbeta_p50'], 4)} | {_fmt(s['dbeta_p95'], 4)} | "
                          f"{_fmt(s['dbeta_max'], 4)} | {_fmt(s['dnorm_p95'])} |")
        out += ["", "### A1–A2 Δβ (MOTION 문턱 근거, 판정 없음)", "",
                "상호 최근접 짝. 손으로 든 촬영은 지팡이 장착보다 크게 흔들린다.", "",
                "| 조건 | 짝 수 | |Δβ| 중앙 ° | |Δβ| 95 % ° | |Δβ| 최대 ° | |Δβ|/σ 95 % |",
                "| --- | --- | --- | --- | --- | --- |", *motion, ""]
    if "full" in stage:
        out += ["## 측정 (고정 지그)", "",
                f"오차 = 측정 h − 줄자 h (mm). 틀림 = OK인데 정답 노징과 z > `NOS.AMBIG_DH` 또는 x > `NOS.DX`.min/2 어긋남. "
                f"균일성 τ = {tau_mm} mm(`F2.UNIF_SEVERE`), 정답 라벨은 같은 단의 줄자 값(σ 0)으로 판정.", "",
                "| 조건 | n | 상태 | OK % | 틀림 % | 치우침 | SD | |오차| 95 % | 최대 | 정규화 SD | σ_h 중앙 | 노징 중앙/최소 | 심함 검출 % | 거짓 심함 % |",
                "| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |"]
        for tag, ds in sorted(groups.items()):
            s = summarize_full([d for d in ds if d["stage"] == "full"], truth, prm, tau_mm)
            stx = ", ".join(f"{k} {v}" for k, v in sorted(s["status"].items()))
            out.append(f"| {tag} | {s['n']} | {stx} | {_fmt(s['ok_pct'])} | {_fmt(s['wrong_pct'])} | {_fmt(s['err_bias'])} | "
                       f"{_fmt(s['err_sd'])} | {_fmt(s['err_p95'])} | {_fmt(s['err_max'])} | {_fmt(s['norm_sd'], 2)} | "
                       f"{_fmt(s['sigma_med'], 2)} | {_fmt(s['nosings_med'], 0)}/{s['nosings_min']} | "
                       f"{_fmt(s['severe_hit_pct'])} | {_fmt(s['false_severe_pct'])} |")
        out.append("")
    out += ["## 시간 (ms)", "", f"| 항목 | {PCT} 백분위 | 최대 |", "| --- | --- | --- |"]
    out += [f"| {k} | {_fmt(p)} | {_fmt(m)} |" for k, (p, m) in timing(docs).items()]
    cap = capture_timing(docs, prm)
    if cap:
        out += ["", "촬영(shoot.py):", "", f"| 항목 | n | {PCT} 백분위 | 최대 |", "| --- | --- | --- | --- |"]
        out += [f"| {k} | {n} | {_fmt(p)} | {_fmt(m)} |" for k, (p, m, n) in cap.items()]
    return "\n".join(out) + "\n"


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--results", type=Path, nargs="+", required=True)
    ap.add_argument("--truth", type=Path)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--set", type=Path, help="측정 원본 폴더(겹쳐 그리기용)")
    ap.add_argument("--calib", type=Path)
    ap.add_argument("--overlay", choices=("fail", "all"))
    a = ap.parse_args(argv)
    prm = fparams.load()
    docs = load_results(a.results)
    truth = load_file(a.truth)["stairs"] if a.truth else {}
    tau_mm = RegParams().F2_UNIF_SEVERE
    a.out.mkdir(parents=True, exist_ok=True)
    write_provenance(a.out, "f2real.report", vars(a), {"params_version": prm.version})
    (a.out / "report.md").write_text(report(docs, truth, prm, tau_mm), encoding="utf-8")
    if a.overlay:
        if a.set is None:
            ap.error("--overlay에는 --set이 필요하다")
        for d in docs:
            failed = d["stage"] == "full" and (d["status"] != "OK" or (
                d["meta"].get("info", {}).get("stair") in truth and
                match(d, truth[d["meta"]["info"]["stair"]], prm)[1]))
            if a.overlay == "all" or failed:
                overlay(d, a.set, a.calib, a.out / "overlay", prm)
    print(f"→ {a.out / 'report.md'}")
    return 0


if __name__ == "__main__":
    sys.exit(main())

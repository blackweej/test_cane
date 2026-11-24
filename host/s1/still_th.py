"""T3-2.4 자료로 STILL.TH 계산: 6면 정지 기록 + 1시간 정지 기록.

    cd host && python -m s1.still_th --faces ../data/s1_still6 --log ../data/s1/<1시간>.bin --out ../results/still_th

식 4-4의 Λ를 두 몫으로 나눈다(still.c의 중심화 형태와 같다).
    자세 몫   (‖f̄‖ − g)²/σ_f²            가속도 영점·배율 때문에 자세마다 다르다. 6면에서 영점 o·배율 k(식 8-1)를 풀어 모든 방향의 최댓값을 쓴다
    움직임 몫 (M2/W′)/σ_f² + (S_ww/W′)/σ_ω²  b̂_g = 0(첫 정지)으로 둔다. 1시간 기록의 99.9 백분위를 쓴다
    STILL.TH = 자세 몫 최댓값 + 움직임 몫 99.9 백분위
2분 기록의 99.9 백분위는 0.1 s라 사실상 최댓값(건드린 충격)이므로 6면 기록의 꼬리는 문턱에 쓰지 않는다.
"""
from __future__ import annotations

import argparse
import json
import sys
from array import array
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from cane_log.params import G_STD, params as P  # noqa: E402
from cane_log.provenance import write_provenance  # noqa: E402
from cane_log.reader import iter_records  # noqa: E402

BLOCK = 17              # FIFO 묶음 표본 수(약 10 ms, 실측 1713 Hz). 창을 미는 간격일 뿐이다
QUIET = 0.10            # 자세를 읽을 때 쓰는 가장 조용한 창의 비율. 분석 선택
N_DIR = 400_000         # 방향 최댓값을 찾는 표본 수. 분석 선택


def load(path: Path):
    raw, t = array("h"), array("Q")
    for r in iter_records(path.read_bytes()):
        if r.name == "IMU":
            raw.frombytes(r.payload[:12])
            t.append(r.t_us)
    a = np.array(raw, np.int16).reshape(-1, 6).astype(np.float64)
    return a[:, :3] * P.IMU_SENS_G_SI, a[:, 3:] * P.IMU_SENS_XL_SI, (len(t) - 1) * 1e6 / (t[-1] - t[0])


def lam(w, f, fs: float):
    """미는 창(2·STILL.WIN)마다 (자세 몫, 움직임 몫, f̄). b̂_g = 0"""
    n = len(w) // BLOCK
    k = int(round(2.0 * P.STILL_WIN_SI * fs / BLOCK))
    f0 = f.mean(0)

    def win(x):
        c = np.vstack([np.zeros((1, x.shape[1])), np.cumsum(x[:n * BLOCK].reshape(n, BLOCK, -1).sum(1), 0)])
        return (c[k:] - c[:-k]) / (k * BLOCK)
    d = f - f0
    md = win(d)
    var = win((d ** 2).sum(1, keepdims=True))[:, 0] - (md ** 2).sum(1)
    ww = win((w ** 2).sum(1, keepdims=True))[:, 0]
    fm = f0 + md
    return (np.linalg.norm(fm, axis=1) - G_STD) ** 2 / P.STILL_SIG_F_SI ** 2, var / P.STILL_SIG_F_SI ** 2 + ww / P.STILL_SIG_W_SI ** 2, fm


def fit_ok(g):
    """(식 8-1) ‖(f − o)/k‖ = 1 g. 면 벡터 g[단위 g] 6개에서 o, k를 푼다(정확한 90°가 아니어도 된다)"""
    s = least_squares(lambda x: np.linalg.norm((g - x[:3]) / x[3:], axis=1) - 1.0, [0, 0, 0, 1, 1, 1], xtol=1e-14, ftol=1e-14)
    return s.x[:3], s.x[3:], float(np.linalg.cond(s.jac))


def worst_pose(o, k):
    u = np.random.default_rng(0).standard_normal((N_DIR, 3))
    u /= np.linalg.norm(u, axis=1)[:, None]
    t = ((np.linalg.norm(u * k + o, axis=1) - 1.0) * G_STD / P.STILL_SIG_F_SI) ** 2
    return float(t.max()), u[t.argmax()]


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--faces", type=Path, required=True)
    ap.add_argument("--log", type=Path, required=True)
    ap.add_argument("--out", type=Path, default=Path("still_th"))
    a = ap.parse_args(argv)
    notes = {e["file"]: e.get("notes") for e in json.loads((a.faces / "manifest.json").read_text(encoding="utf-8"))["logs"]}
    rows, g = [], []
    for p in sorted(a.faces.glob("*.bin")):
        w, f, fs = load(p)
        pose, mot, fm = lam(w, f, fs)
        q = np.argsort(mot)[:max(1, int(len(mot) * QUIET))]
        g.append(np.median(fm[q], 0) / G_STD)
        e = fm / np.linalg.norm(fm, axis=1)[:, None]
        tilt = float(np.degrees(np.arccos(np.clip(e @ e[0], -1, 1))).max())
        rows.append({"file": p.name, "notes": notes.get(p.name), "f_g": g[-1].tolist(), "pose": float(np.median(pose[q])),
                     "motion_p50": float(np.median(mot)), "motion_max": float(mot.max()), "tilt_deg": tilt, "lam": pose + mot})
    o, k, cond = fit_ok(np.array(g))
    wp, u = worst_pose(o, k)
    w, f, fs = load(a.log)
    pose, mot, _ = lam(w, f, fs)
    m999 = float(np.percentile(mot, 99.9))
    th = wp + m999
    for r in rows:
        r["still_share"] = float((r.pop("lam") < th).mean())
    out = {"o_g": o.tolist(), "k": k.tolist(), "cond": cond, "pose_max": wp, "pose_max_dir": u.tolist(), "log1h": a.log.name,
           "log1h_lambda_p999": float(np.percentile(pose + mot, 99.9)), "motion_p999": m999, "TH": th, "faces": rows}
    a.out.mkdir(parents=True, exist_ok=True)
    (a.out / "report.json").write_text(json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")
    write_provenance(a.out, "s1.still_th", vars(a))
    L = ["# STILL.TH 계산 (T3-2.4 자료, 장치 하나·책상, 장착 전)", "",
         f"`STILL.TH` = 자세 몫 최댓값 {wp:.2f} + 움직임 몫 99.9 백분위 {m999:.2f} = **{th:.2f}**", "",
         f"- 6면에서 푼 영점 o = {np.round(o * 1e3, 1).tolist()} mg, 배율 k = {np.round(k, 4).tolist()}(조건수 {cond:.1f}, 식 6개·미지수 6개라 남는 검산이 없다)",
         f"- 자세 몫이 가장 큰 위 방향 {np.round(u, 2).tolist()}(여섯 면에서 잰 값이 아니라 푼 o·k로 계산한 방향)",
         f"- 1시간 기록(`{a.log.name}`, 한 자세)의 Λ 99.9 백분위는 {out['log1h_lambda_p999']:.2f}", "",
         "| 기록 | 면 | 위 방향 f (g) | 자세 몫 | 움직임 몫 중앙·최대 | 기운 최대 ° | 이 문턱에서 STILL 비율 |", "| --- | --- | --- | --- | --- | --- | --- |"]
    L += [f"| {r['file']} | {r['notes']} | {np.round(r['f_g'], 3).tolist()} | {r['pose']:.2f} | {r['motion_p50']:.2f} · {r['motion_max']:.2f} | {r['tilt_deg']:.2f} | {100 * r['still_share']:.1f} % |" for r in rows]
    (a.out / "report.md").write_text("\n".join(L) + "\n", encoding="utf-8")
    print("\n".join(L))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

"""S2 사전 반증 진단 v3 — 검토 의견 반영. S2 선행, 실기 미검증. 명세·레지스트리 변경 없음.

판정 기준은 계획 "검토 의견 반영: US V3 재정의 반증 …"(2026-11-03)에서 결과를 보기 전에 등록했다.

stage alpha (반증 A): D1에서 아래 초음파 σ_θ가 커진 것이 기하(지면 에코점이 가까워짐) 때문인가.
  - A1: 사전을 뺀 데이터 정보 행렬 Φ_d로 낸 σ_θ의 비 d1/point가 α마다 예측비
        g(α+β)/g(α), g(δ) = sin²δ / cos δ 의 ±30 % 안.
  - A2: 지면 판정 광선 방향 투영 예측 거리 표준편차 r²·√(uᵀ Φ⁻¹ u)의 중앙값 비 d1/point가 0.7–1.4.
  - 둘 다 맞으면 "기하 설명 유지", 하나라도 벗어나면 다음 단계를 멈추고 보고한다.

stage lever (A 기각 원인 확인, 계획 "반증 A 원인 확인 + PRIOR에서 F1 평가" 2026-11-05에서 결과 전에 등록):
  가설: 피치가 내림각을 흔들어 전방 지렛대 ∂x/∂δ = h/sin²δ가 더해진다.
  모형 σ_θ,데이터(δ) = C·g(δ)/√(1 + κ²/(sin δ cos δ)²), κ ∝ 피치 진폭. C·κ는 피치 3°·스윕 ±30°에서 고정.
  - L1: 피치 0, bob 0, 축 회전 없음에서 σ_θ/g의 최대/최소 ≤ 1.15, 평균이 C의 ±15 % 안.
  - L2: 피치 1·2·5°(표본 밖)에서 κ(θ) = κ₃·θ/3 예측 대비 측정 비가 전 칸 0.85–1.15.
  어느 결론이든 A의 기각 판정을 바꾸지 않고 C–F를 열지 않는다.

stage b (11-03 등록 B, 2026-11-05 사용자 결정으로 A 기각 뒤에 돌림): 경사 −6…+6°, 아래 초음파 D1이 판정 대상.
  - (1) 빈 경사 지면 표본 d = r̂(m_사용) − r의 p99 < GND.M.
  - (2) 0.30 m 장애물 미탐 0/30. 미탐 = stop_dist 도착 전 벽에서 온 표본의 양성이 없는 시드.

사용: cd host && python -m ref.diag_v3 --stage alpha --seeds 30 --out ../results/s2_pre/diag_v3
      (stage lever, b도 같다)
"""
from __future__ import annotations

import argparse
import json
import math
from dataclasses import replace
from pathlib import Path

import numpy as np
from scipy.optimize import minimize_scalar

from cane_log.params import Params, params as P_DEFAULT
from cane_log.provenance import write_provenance

from . import diag as D
from . import f1_alarm as f1
from . import walk as W
from .geom import E_Z, unit
from .ground_est import Cls, height_z, u_star

I3 = np.eye(3)

# ── 사전 등록 기준 (시험 정의라 레지스트리 밖) ──
A1_TOL = 0.30                 # 예측비 대비 ±30 %
A2_RANGE = (0.7, 1.4)         # 투영 예측 거리 σ 비
ALPHAS_DEG = (15.0, 20.0, 25.0, 30.0)
ALPHA_SCENES = {               # 이름 → Walk (보행 여기 둘: 기본, 강한 여기)
    "피치 3°·스윕 ±30°": W.Walk(),
    "피치 5°·스윕 ±45°": W.Walk(pitch_amp_deg=5.0, yaw_amp_deg=45.0),
}
WARMUP = 5.0

# ── lever 사전 등록 (2026-11-05) ──
L1_SPREAD = 1.15              # σ_θ/g 최대/최소
L1_C_TOL = 0.15               # 평균 대 C
L2_RANGE = (0.85, 1.15)       # 측정/예측
LEVER_FIT = "피치 3°·스윕 ±30°"
LEVER_CLEAN = "피치 0°·흔들림 없음"
LEVER_OOS = {1.0: "피치 1°·스윕 ±30°", 2.0: "피치 2°·스윕 ±30°", 5.0: "피치 5°·스윕 ±30°"}
LEVER_REF = "피치 5°·스윕 ±45°"   # 참고만
LEVER_SCENES = {
    LEVER_FIT: W.Walk(),
    LEVER_CLEAN: W.Walk(pitch_amp_deg=0.0, bob_amp=0.0, pivot=False),
    **{name: W.Walk(pitch_amp_deg=th) for th, name in LEVER_OOS.items()},
    LEVER_REF: W.Walk(pitch_amp_deg=5.0, yaw_amp_deg=45.0),
}

# ── B 사전 등록 (2026-11-03, 장면 정의 2026-11-05) ──
B_SLOPES = tuple(float(s) for s in range(-6, 7))
B_DUR_EMPTY = 40.0
B_DUR_WALL = 22.0
B_WALL_Y = 20.0
B_WALL_H = 0.30               # F1.BAND.z_lo와 같은 값이어야 한다(단언)
B_LOW_H = (0.10, 0.20)        # 참고: 대역 아래 낮은 물체
B_E_DIST = (0.5, 1.0, 1.4, 2.0)
B_CHANNELS = ("us", "tof")


def g_geom(delta: float) -> float:
    """σ_θ의 기하 인자 g(δ) = sin²δ / cos δ. 거리 잡음 σ_r이 높이로 σ_r·sin δ, 수평 지렛대가 h/tan δ라서
    σ_θ ∝ σ_r·sin δ·tan δ / h = (σ_r/h)·sin²δ/cos δ."""
    return math.sin(delta) ** 2 / math.cos(delta)


def predicted_ratio(alpha: float, beta: float) -> float:
    """d1/point의 예측 σ_θ 비 = g(α + β) / g(α)."""
    return g_geom(alpha + beta) / g_geom(alpha)


def params_alpha(alpha_deg: float, P: Params = P_DEFAULT) -> Params:
    """아래 초음파 하향각만 바꾼 Params. 레지스트리 prov e_body = (0, cos 25°, −sin 25°)와 같은 꼴(몸체 +y 전방, +z 위)."""
    a = math.radians(alpha_deg)
    return replace(P, MNT_US_POSE_E_BODY=(0.0, math.cos(a), -math.sin(a)))


def sig_theta(m, Phi) -> float:
    """(식 5-9) σ_θ = ĥ·√λ_max(P⊥ Φ⁻¹ P⊥). Φ가 특이면 inf."""
    nm = float(np.linalg.norm(m))
    mh, hh = m / nm, 1.0 / nm
    try:
        cov = np.linalg.inv(Phi)
    except np.linalg.LinAlgError:
        return math.inf
    if not np.all(np.isfinite(cov)) or np.linalg.cond(Phi) > 1e12:
        return math.inf
    Pp = I3 - np.outer(mh, mh)
    return hh * math.sqrt(max(float(np.max(np.linalg.eigvalsh(Pp @ cov @ Pp))), 0.0))


def run_alpha(model: str, alpha_deg: float, walk: W.Walk, seed: int, n_seeds: int, duration: float) -> dict:
    """한 실행: ChannelSim(전체 Φ) + 바깥에서 Φ_d(사전 없이 같은 λ로 GROUND 토큰만) 병행 누적."""
    P = params_alpha(alpha_deg)
    w = W.seeded(walk, seed, n_seeds)
    kw = D.D1 if model == "d1" else {}
    events = D.simulate("us", duration, w, seed=seed, P=P, **kw)
    sim = W.ChannelSim("us", P)
    lam = sim.est.lam_event
    Phi_d = np.zeros((3, 3))
    sig_full, sig_data, proj, modes = [], [], [], []
    for ev in events:
        toks = sim.step(ev)
        if sim.mode != W.Mode.LOCKED:
            Phi_d = lam * Phi_d
            for tok in toks:
                if tok.cls == Cls.GROUND:
                    Phi_d = Phi_d + tok.w * np.outer(tok.p, tok.p)
        if ev.t <= WARMUP:
            continue
        m = sim.est.m
        modes.append(int(sim.mode))
        sig_full.append(sig_theta(m, sim.est.Phi))
        sig_data.append(sig_theta(m, Phi_d))
        cov = np.linalg.inv(sim.est.Phi)
        for s, tok in zip(ev.samples, toks):
            if s.r is None or tok.cls != Cls.GROUND:
                continue
            c = np.asarray(s.u, dtype=float)
            u = c if s.beta is None else u_star(m, c, s.beta)
            proj.append(s.r ** 2 * math.sqrt(max(float(u @ cov @ u), 0.0)))
    med = lambda xs: float(np.median(xs)) if xs else math.nan
    return {"model": model, "alpha": alpha_deg, "seed": seed,
            "sig_full_deg": math.degrees(med(sig_full)), "sig_data_deg": math.degrees(med(sig_data)),
            "proj_sigma_m": med(proj), "n_ground": len(proj),
            "normal_share": float(np.mean([x == int(W.Mode.NORMAL) for x in modes])) if modes else 0.0,
            "locked_share": float(np.mean([x == int(W.Mode.LOCKED) for x in modes])) if modes else 0.0}


def job_alpha(args):
    scene, model, alpha, seed, n_seeds, duration = args
    r = run_alpha(model, alpha, ALPHA_SCENES[scene], seed, n_seeds, duration)
    r["scene"] = scene
    return r


def judge_alpha(rows: list[dict], P: Params = P_DEFAULT) -> list[dict]:
    """장면 × α마다 시드 중앙값으로 A1·A2를 판정한다."""
    out = []
    for scene in ALPHA_SCENES:
        for a in ALPHAS_DEG:
            sel = {m: [r for r in rows if r["scene"] == scene and r["alpha"] == a and r["model"] == m]
                   for m in ("point", "d1")}
            med = lambda m, k: float(np.median([r[k] for r in sel[m]]))
            pred = predicted_ratio(math.radians(a), P.US_BETA_SI)
            r_data = med("d1", "sig_data_deg") / med("point", "sig_data_deg")
            r_full = med("d1", "sig_full_deg") / med("point", "sig_full_deg")
            r_proj = med("d1", "proj_sigma_m") / med("point", "proj_sigma_m")
            a1 = math.isfinite(r_data) and abs(r_data / pred - 1.0) <= A1_TOL
            a2 = A2_RANGE[0] <= r_proj <= A2_RANGE[1]
            out.append({"scene": scene, "alpha": a, "pred": pred,
                        "sig_data": (med("point", "sig_data_deg"), med("d1", "sig_data_deg")), "r_data": r_data,
                        "sig_full": (med("point", "sig_full_deg"), med("d1", "sig_full_deg")), "r_full": r_full,
                        "proj": (med("point", "proj_sigma_m"), med("d1", "proj_sigma_m")), "r_proj": r_proj,
                        "normal": (med("point", "normal_share"), med("d1", "normal_share")),
                        "a1": a1, "a2": a2})
    return out


def table_alpha(j: list[dict]) -> str:
    head = ("| 장면 | α ° | 예측비 g(α+β)/g(α) | σ_θ 데이터만 point → d1 ° | 비 | A1 | σ_θ 사전 포함 point → d1 ° | 비 | "
            "투영 예측 거리 σ point → d1 cm | 비 | A2 | NORMAL % point → d1 |\n|" + "---|" * 12 + "\n")
    rows = []
    for r in j:
        rows.append(f"| {r['scene']} | {r['alpha']:g} | {r['pred']:.2f} | {r['sig_data'][0]:.2f} → {r['sig_data'][1]:.2f} | "
                    f"{r['r_data']:.2f} | {'PASS' if r['a1'] else '**FAIL**'} | {r['sig_full'][0]:.2f} → {r['sig_full'][1]:.2f} | "
                    f"{r['r_full']:.2f} | {100 * r['proj'][0]:.2f} → {100 * r['proj'][1]:.2f} | {r['r_proj']:.2f} | "
                    f"{'PASS' if r['a2'] else '**FAIL**'} | {100 * r['normal'][0]:.0f} → {100 * r['normal'][1]:.0f} |")
    return head + "\n".join(rows) + "\n"


def stage_alpha(out: Path, seeds: int, duration: float) -> bool:
    jobs = [(sc, m, a, s, seeds, duration) for sc in ALPHA_SCENES for m in ("point", "d1") for a in ALPHAS_DEG
            for s in range(seeds)]
    rows = D.pool_map(job_alpha, jobs)
    j = judge_alpha(rows)
    ok = all(r["a1"] and r["a2"] for r in j)
    (out / "alpha.json").write_text(json.dumps({"rows": rows, "judge": j}, ensure_ascii=False, default=float),
                                    encoding="utf-8")
    md = ("# 반증 A — US σ_θ 증가의 기하 설명 (S2 선행, 실기 미검증)\n\n"
          f"시드 {seeds}개, 장면당 {duration:g} s, 측정 t > {WARMUP:g} s. 값은 시드 중앙값. β = US.BETA "
          f"{P_DEFAULT.US_BETA}°. α는 Params 주입으로만 바꿈(레지스트리 그대로).\n\n"
          f"- A1: 데이터만(Φ_d, 사전 없음) σ_θ 비 d1/point가 예측비 g(α+β)/g(α), g = sin²δ/cos δ 의 ±{100 * A1_TOL:.0f} % 안.\n"
          f"- A2: 투영 예측 거리 σ = r²√(uᵀΦ⁻¹u)(u = 지면 판정 광선) 비가 {A2_RANGE[0]}–{A2_RANGE[1]}.\n"
          "- 사전 포함 σ_θ는 참고(사전 상호작용의 크기).\n\n" + table_alpha(j) +
          f"\n**A 판정: {'기하 설명 유지' if ok else '기하 설명 기각 — 다음 단계 멈춤'}**\n")
    (out / "alpha.md").write_text(md, encoding="utf-8")
    print(out / "alpha.md")
    return ok


# ── lever ──

def lever_model(delta: float, C: float, k2: float) -> float:
    """σ_θ,데이터(δ) = C·g(δ)/√(1 + κ²/(sin δ cos δ)²)."""
    return C * g_geom(delta) / math.sqrt(1.0 + k2 / (math.sin(delta) * math.cos(delta)) ** 2)


def fit_lever(deltas, sig) -> tuple[float, float]:
    """log σ를 최소제곱으로 맞춘 (C, κ²). κ²를 정하면 log C는 잔차 평균이라 1차원 탐색이다."""
    d = np.asarray(deltas, dtype=float)
    y = np.log(np.asarray(sig, dtype=float))
    shape = lambda k2: np.array([math.log(lever_model(x, 1.0, k2)) for x in d])
    cost = lambda k2: float(np.var(y - shape(k2)))
    k2 = float(minimize_scalar(cost, bounds=(0.0, 50.0), method="bounded", options={"xatol": 1e-6}).x)
    return math.exp(float(np.mean(y - shape(k2)))), k2


def delta_of(model: str, alpha_deg: float, P: Params = P_DEFAULT) -> float:
    """그 모형의 지면 광선 내림각 [rad]: point = α, d1 = α + β."""
    return math.radians(alpha_deg) + (P.US_BETA_SI if model == "d1" else 0.0)


def job_lever(args):
    scene, model, alpha, seed, n_seeds, duration = args
    r = run_alpha(model, alpha, LEVER_SCENES[scene], seed, n_seeds, duration)
    r["scene"] = scene
    return r


def lever_points(rows: list[dict], scene: str) -> list[tuple[float, float]]:
    """(δ, 시드 중앙값 σ_θ 데이터만 [°]) 를 δ 순서로."""
    out = []
    for model in ("point", "d1"):
        for a in ALPHAS_DEG:
            v = [r["sig_data_deg"] for r in rows if r["scene"] == scene and r["model"] == model and r["alpha"] == a]
            out.append((delta_of(model, a), float(np.median(v))))
    return sorted(out)


def judge_lever(rows: list[dict]) -> dict:
    pts = lever_points(rows, LEVER_FIT)
    C, k2 = fit_lever([p[0] for p in pts], [p[1] for p in pts])
    clean = [(d, s / g_geom(d)) for d, s in lever_points(rows, LEVER_CLEAN)]
    vals = [v for _, v in clean]
    spread, mean = max(vals) / min(vals), float(np.mean(vals))
    l1 = spread <= L1_SPREAD and abs(mean / C - 1.0) <= L1_C_TOL
    oos = {}
    for th, name in LEVER_OOS.items():
        k2t = k2 * (th / 3.0) ** 2
        oos[name] = [(d, s, lever_model(d, C, k2t), s / lever_model(d, C, k2t)) for d, s in lever_points(rows, name)]
    l2 = all(L2_RANGE[0] <= c[3] <= L2_RANGE[1] for v in oos.values() for c in v)
    ref = lever_points(rows, LEVER_REF)
    Cr, k2r = fit_lever([p[0] for p in ref], [p[1] for p in ref])
    fit_err = max(abs(s / lever_model(d, C, k2) - 1.0) for d, s in pts)
    return {"C": C, "k2": k2, "fit_err": fit_err, "clean": clean, "spread": spread, "mean": mean, "l1": l1,
            "oos": oos, "l2": l2, "ref": {"C": Cr, "k2": k2r, "pts": ref}}


def table_lever(j: dict) -> str:
    deg = lambda d: f"{math.degrees(d):g}"
    ds = [d for d, _ in j["clean"]]
    head = "| 장면 | " + " | ".join(f"δ {deg(d)}" for d in ds) + " |\n|" + "---|" * (len(ds) + 1) + "\n"
    t = "측정 / 예측 (L2 범위 밖은 굵게)\n\n" + head
    fmt = lambda x: f"{x:.2f}" if L2_RANGE[0] <= x <= L2_RANGE[1] else f"**{x:.2f}**"
    for name, cells in j["oos"].items():
        t += f"| {name} | " + " | ".join(fmt(c[3]) for c in cells) + " |\n"
    t += "\nσ_θ/g (L1 장면)\n\n" + head
    t += f"| {LEVER_CLEAN} | " + " | ".join(f"{v:.2f}" for _, v in j["clean"]) + " |\n"
    return t


def stage_lever(out: Path, seeds: int, duration: float) -> bool:
    jobs = [(sc, m, a, s, seeds, duration) for sc in LEVER_SCENES for m in ("point", "d1") for a in ALPHAS_DEG
            for s in range(seeds)]
    rows = D.pool_map(job_lever, jobs)
    j = judge_lever(rows)
    ok = j["l1"] and j["l2"]
    (out / "lever.json").write_text(json.dumps({"rows": rows, "judge": j}, ensure_ascii=False, default=float),
                                    encoding="utf-8")
    md = ("# 반증 A 원인 확인 — 얕은 광선 지렛대 항 (S2 선행, 실기 미검증)\n\n"
          f"시드 {seeds}개, 장면당 {duration:g} s, 측정 t > {WARMUP:g} s. 값은 시드 중앙값. 데이터만(Φ_d) σ_θ. "
          "A의 기각 판정은 이 결과로 바뀌지 않는다.\n\n"
          f"맞춤({LEVER_FIT}): C = {j['C']:.3f}, κ² = {j['k2']:.3f}, 최대 오차 {100 * j['fit_err']:.1f} %.\n\n"
          f"- L1: 최대/최소 {j['spread']:.3f} (≤ {L1_SPREAD}), 평균/C {j['mean'] / j['C']:.3f} "
          f"(±{100 * L1_C_TOL:.0f} %) → **{'PASS' if j['l1'] else 'FAIL'}**\n"
          f"- L2: 전 칸 {L2_RANGE[0]}–{L2_RANGE[1]} → **{'PASS' if j['l2'] else 'FAIL'}**\n"
          f"- 참고 {LEVER_REF}: 자체 맞춤 C = {j['ref']['C']:.3f}, κ² = {j['ref']['k2']:.3f}\n\n" + table_lever(j) +
          f"\n**결론: {'얕은 광선 지렛대 항 확인' if ok else '원인 미확인'}**\n")
    (out / "lever.md").write_text(md, encoding="utf-8")
    print(out / "lever.md")
    return ok


# ── B ──

def e_at(m_used, m_true, c, dist: float) -> float:
    """F1 지점 지면 높이 오차: 광선 수평 방위로 수평 거리 dist인 참 지면점의 m_used 기준 높이(참이면 0)."""
    hd = unit([float(c[0]), float(c[1]), 0.0])
    z = (1.0 - dist * float(np.dot(m_true, hd))) / float(m_true[2])
    return height_z(m_used, dist * hd + z * E_Z)


def _b_kw(channel: str) -> dict:
    return D.D1 if channel == "us" else {}


def run_b_empty(channel: str, slope: float, seed: int, n_seeds: int, duration: float, P: Params = P_DEFAULT) -> dict:
    """빈 경사: 참 표본 전부가 지면이다. d는 판정 때의 m으로 낸 tok.d."""
    w = W.seeded(W.Walk(slope_deg=slope), seed, n_seeds)
    events = D.simulate(channel, duration, w, seed=seed, P=P, **_b_kw(channel))
    sim, hold = W.ChannelSim(channel, P), f1.F1Hold(P)
    T_sw = 1.0 / (2.0 * w.f_sweep)
    d = {int(m): [] for m in W.Mode}
    e = {x: [] for x in B_E_DIST}
    n_mode = {int(m): 0 for m in W.Mode}
    pos = {int(m): 0 for m in W.Mode}
    valid = {int(m): 0 for m in W.Mode}
    alarm = []
    for ev in events:
        m_u, mode = sim.m_used.copy(), int(sim.mode)
        toks = sim.step(ev)
        for tok in toks:
            if tok.cls != Cls.INVALID and f1.sample_positive(tok, channel, sim.sig_th, P=P):
                hold.positive(channel, ev.t, tok.x)
                if ev.t > WARMUP:
                    pos[mode] += 1
        if ev.t <= WARMUP:
            continue
        n_mode[mode] += 1
        alarm.append(hold.active(ev.t, True, T_sw))
        for tok in toks:
            if tok.cls != Cls.INVALID:
                valid[mode] += 1
                if tok.d is not None:
                    d[mode].append(tok.d)
        c = np.mean([s.u for s in ev.samples], axis=0)
        for x in B_E_DIST:
            e[x].append(e_at(m_u, ev.m_true, c, x))
    return {"kind": "empty", "channel": channel, "slope": slope, "seed": seed,
            "d": {k: np.asarray(v, dtype=np.float32) for k, v in d.items()},
            "e": {k: np.asarray(v, dtype=np.float32) for k, v in e.items()},
            "n_mode": n_mode, "pos": pos, "valid": valid, "duty": float(np.mean(alarm))}


def run_b_wall(channel: str, slope: float, wall_h: float, seed: int, n_seeds: int, duration: float,
               P: Params = P_DEFAULT) -> dict:
    """경사 위 장애물로 다가간다. 양성은 벽에서 온 표본만 센다(지면 헛양성으로 '찾음'이 되지 않게)."""
    terrain = D.Terrain(y0=-5.0, slope_deg=slope, wall_y=B_WALL_Y, wall_h=wall_h, wall_rel=True)
    w = W.seeded(W.Walk(), seed, n_seeds)
    events = D.simulate(channel, duration, w, terrain=terrain, seed=seed, P=P, **_b_kw(channel))
    sim = W.ChannelSim(channel, P)
    first, first_mode, n_wall, n_wall_pos, n_other_pos = None, None, 0, 0, 0
    seen_no_sig = False           # 참고: 식 6-2의 σ_θ 항을 뺀 양성(빔 폭 항과 PRIOR 비용을 가르려고)
    for ev in events:
        mode = int(sim.mode)
        toks = sim.step(ev)
        if not ev.walking:
            break
        for tok, n in zip(toks, ev.normals):
            if tok.cls == Cls.INVALID:
                continue
            is_wall = bool(n[1] < -0.5)
            n_wall += is_wall
            seen_no_sig = seen_no_sig or (is_wall and f1.sample_positive(tok, channel, 0.0, P=P))
            if f1.sample_positive(tok, channel, sim.sig_th, P=P):
                if is_wall:
                    n_wall_pos += 1
                    if first is None:
                        first, first_mode = B_WALL_Y - terrain.y_person(ev.t), mode
                else:
                    n_other_pos += 1
    return {"kind": "wall", "channel": channel, "slope": slope, "wall_h": wall_h, "seed": seed, "first": first,
            "first_mode": first_mode, "seen_no_sig": seen_no_sig, "n_wall": n_wall, "n_wall_pos": n_wall_pos, "n_other_pos": n_other_pos}


def job_b(args):
    kind, channel, slope, wall_h, seed, n_seeds = args
    if kind == "empty":
        return run_b_empty(channel, slope, seed, n_seeds, B_DUR_EMPTY)
    return run_b_wall(channel, slope, wall_h, seed, n_seeds, B_DUR_WALL)


def judge_b(rows: list[dict], P: Params = P_DEFAULT) -> list[dict]:
    """채널 × 경사마다 판정·참고 지표. p99는 그 경사의 시드 전체 표본을 합쳐서 낸다."""
    p = lambda x, q: float(np.percentile(x, q)) if len(x) else math.nan
    out = []
    for ch in B_CHANNELS:
        for s in B_SLOPES:
            em = [r for r in rows if r["kind"] == "empty" and r["channel"] == ch and r["slope"] == s]
            if not em:
                continue
            modes = [int(m) for m in W.Mode]
            d_all = np.concatenate([r["d"][m] for r in em for m in modes])
            d_mode = {W.Mode(m).name: np.concatenate([r["d"][m] for r in em]) for m in modes}
            n_tot = sum(r["n_mode"][m] for r in em for m in modes)
            res = {"channel": ch, "slope": s, "d_p99": p(d_all, 99), "d_absp99": p(np.abs(d_all), 99),
                   "d_p99_mode": {k: p(v, 99) for k, v in d_mode.items() if len(v)},
                   "mode_share": {W.Mode(m).name: sum(r["n_mode"][m] for r in em) / n_tot for m in modes},
                   "pos_share_mode": {W.Mode(m).name: (sum(r["pos"][m] for r in em) / sum(r["valid"][m] for r in em))
                                      for m in modes if sum(r["valid"][m] for r in em)},
                   "duty": float(np.mean([r["duty"] for r in em])), "e": {}}
            for x in B_E_DIST:
                ee = np.concatenate([r["e"][x] for r in em])
                res["e"][x] = {"bias": float(np.mean(ee)), "sd": float(np.std(ee)), "p99": p(np.abs(ee), 99)}
            res["walls"] = {}
            for h in (B_WALL_H, *B_LOW_H):
                wl = [r for r in rows if r["kind"] == "wall" and r["channel"] == ch and r["slope"] == s and r["wall_h"] == h]
                firsts = [r["first"] for r in wl if r["first"] is not None]
                res["walls"][h] = {"n": len(wl), "miss": len(wl) - len(firsts),
                                   "first_med": float(np.median(firsts)) if firsts else math.nan,
                                   "first_min": min(firsts) if firsts else math.nan,
                                   "pos_share": (sum(r["n_wall_pos"] for r in wl) / max(sum(r["n_wall"] for r in wl), 1)),
                                   "seen_no_sig": sum(r["seen_no_sig"] for r in wl),
                                   "other_pos": sum(r["n_other_pos"] for r in wl)}
            res["b1"] = bool(res["d_p99"] < P.GND_M_SI)
            res["b2"] = res["walls"][B_WALL_H]["miss"] == 0
            out.append(res)
    return out


def table_b(j: list[dict], ch: str) -> str:
    t = ("| 경사 ° | d p99 cm | (1) | 미탐 0.30 m | (2) | 첫 양성 거리 중앙값·최소 m | 양성 시드 0.20 m (σ_θ 항 없이) | 0.10 m (σ_θ 항 없이) | "
         "빈 경사 듀티 | NORMAL·PRIOR·LOCKED % | 1.4 m e 편향·SD·p99 cm |\n|" + "---|" * 11 + "\n")
    for r in j:
        if r["channel"] != ch:
            continue
        w3, w2, w1 = r["walls"][B_WALL_H], r["walls"][B_LOW_H[1]], r["walls"][B_LOW_H[0]]
        ms, e = r["mode_share"], r["e"][1.4]
        t += (f"| {r['slope']:+g} | {100 * r['d_p99']:.1f} | {'PASS' if r['b1'] else '**FAIL**'} | {w3['miss']}/{w3['n']} | "
              f"{'PASS' if r['b2'] else '**FAIL**'} | {w3['first_med']:.2f}·{w3['first_min']:.2f} | "
              f"{w2['n'] - w2['miss']} ({w2['seen_no_sig']})/{w2['n']} | {w1['n'] - w1['miss']} ({w1['seen_no_sig']})/{w1['n']} | {r['duty']:.2f} | "
              f"{100 * ms['NORMAL']:.0f}·{100 * ms['PRIOR']:.0f}·{100 * ms['LOCKED']:.0f} | "
              f"{100 * e['bias']:+.1f}·{100 * e['sd']:.1f}·{100 * e['p99']:.1f} |\n")
    return t


def stage_b(out: Path, seeds: int, channels=B_CHANNELS) -> bool:
    assert B_WALL_H == P_DEFAULT.F1_BAND_Z_LO_SI
    jobs = [("empty", ch, s, None, k, seeds) for ch in channels for s in B_SLOPES for k in range(seeds)]
    jobs += [("wall", ch, s, h, k, seeds) for ch in channels for s in B_SLOPES for h in (B_WALL_H, *B_LOW_H)
             for k in range(seeds)]
    rows = D.pool_map(job_b, jobs)
    j = judge_b(rows)
    ok = all(r["b1"] and r["b2"] for r in j if r["channel"] == "us")
    (out / "b.json").write_text(json.dumps({"judge": j}, ensure_ascii=False, default=float), encoding="utf-8")
    md = ("# B — PRIOR에서 F1 평가 (US V3′) (S2 선행, 실기 미검증)\n\n"
          "A 기각 뒤 2026-11-05 사용자 결정으로 돌렸다. 판정식은 2026-11-03 등록 그대로다. 판정 대상은 아래 초음파 D1, ToF는 비교.\n\n"
          f"시드 {seeds}개. 빈 경사 {B_DUR_EMPTY:g} s(측정 t > {WARMUP:g} s), 장애물 {B_DUR_WALL:g} s(벽 {B_WALL_Y:g} m, 1 m/s). "
          "d p99는 시드 전체 표본을 합쳐서 낸다.\n\n"
          f"- (1) d = r̂(m_사용) − r의 p99 < GND.M {100 * P_DEFAULT.GND_M_SI:.0f} cm\n"
          f"- (2) {B_WALL_H} m 장애물 미탐 0. 미탐 = stop_dist 도착 전 벽에서 온 표본의 양성이 없는 시드\n"
          "- 0.20·0.10 m는 대역 아래 물체. 양성이면 식 6-2 폭 때문이고 판정에 쓰지 않는다. 괄호는 σ_θ 항을 뺀 값으로, 차이만 PRIOR의 비용이다\n\n")
    for ch in channels:
        md += f"## {ch}\n\n" + table_b(j, ch) + "\n"
    md += f"**B 판정(아래 초음파): {'PASS' if ok else 'FAIL'}**\n"
    (out / "b.md").write_text(md, encoding="utf-8")
    print(out / "b.md")
    return ok


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="S2 사전 반증 진단 v3 (S2 선행, 실기 미검증)")
    ap.add_argument("--stage", choices=["alpha", "lever", "b"], required=True)
    ap.add_argument("--out", type=Path, default=Path("../results/s2_pre/diag_v3"))
    ap.add_argument("--seeds", type=int, default=30)
    ap.add_argument("--duration", type=float, default=40.0)
    ap.add_argument("--channels", nargs="+", default=list(B_CHANNELS), choices=list(B_CHANNELS), help="stage b만")
    a = ap.parse_args(argv)
    a.out.mkdir(parents=True, exist_ok=True)
    write_provenance(a.out, "ref.diag_v3", vars(a), name=f"ref.diag_v3:{a.stage}")
    if a.stage == "alpha":
        stage_alpha(a.out, a.seeds, a.duration)
    elif a.stage == "lever":
        stage_lever(a.out, a.seeds, a.duration)
    else:
        stage_b(a.out, a.seeds, tuple(a.channels))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

"""보행 합성 모형과 V1·V3 사전 반증 (명세 §12.4). S2 선행, 실기 미검증.

`synth.simulate`는 지팡이가 IMU를 중심으로 돌고 높이가 고정이다. 여기서는 실로그에 가까운 세 가지를 더한다.
1. 손잡이 축 회전: IMU는 손잡이에서 지팡이 축을 따라 MNT.D_PIVOT 아래에 있다. 자세가 바뀌면 IMU 높이 h가 바뀐다.
2. 걸음 상하 흔들림: 손잡이 높이 MNT.USER_GRIP_H가 걸음 주파수로 bob_amp만큼 오르내린다.
3. 경사면: 지면 법선 n_g. 사람은 면을 따라 걷으므로 면까지 거리는 1·2로만 바뀐다.

추정기 좌표의 원점은 매 순간의 IMU이므로 참 평면은 m_true(t) = −n_g / h(t)다.

자세 오차 주입 좌표계 (err_frame):
- "world": q_est = q_err ⊗ q (왼쪽 곱). 세계에 고정된 기울기. 스윕하면 광선마다 실효 피치 오차가 바뀐다.
- "body":  q_est = q ⊗ q_err (오른쪽 곱). 몸체에 고정. 장착 오차(MNT.US_POSE)와 같은 꼴이라 스윕해도 실효 오차가 거의 그대로다.

모드 (§5.5) `[해석]`: 시뮬레이션은 첫 STILL 뒤에서 시작한다고 보고 COLD 없이 PRIOR에서 시작한다.
- ρ < GND.RHO_LOCK가 GND.LOCK_T 이어지면 LOCKED. 판정은 m_lock = −e_z/h_ref, 후보 추정기를 h_ref 사전에서 새로 돌린다.
  후보가 기울기 ≤ GND.REACQ_TILT, |h − h_ref| ≤ GND.DH_REACQ, ρ ≥ GND.RHO_LOCK를 GND.LOCK_T 동안 만족하면 채택.
- 아니면 σ_θ > GND.SIG_TH_PRIOR → PRIOR, ρ ≥ GND.RHO_LOCK 그리고 σ_θ ≤ 문턱 → NORMAL.
  ρ < RHO_LOCK 이지만 LOCK_T가 안 됐으면 직전 모드를 유지한다(표에 없는 칸, 해석).
- h_ref = NORMAL 동안 h의 GND.HREF_BIN 폭 히스토그램 중앙값(0.5–1.6 m), 처음은 GND.PRIOR.h_init.

반증 조건 (§12.4, 사용자 지정 판정 2026-11-03):
- V1: δ = 3° + 교차축 IMU.CROSS_AXIS 주입. 잔차는 참 지면 표본 전체(분류와 무관)의 z RMS.
  ΔRMS ≥ 1 cm 이거나 ground_share(주입) < 0.9 × ground_share(기준)이면 FAIL.
- V3: NORMAL 모드 비율 < 50 %면 FAIL. 2026-11-05부터 정식 기준은 ToF만이다. 아래 초음파의 표는 참고이고,
  판정은 V3′(명세 §12.4, `diag_v3 --stage b`)로 한다.
"""
from __future__ import annotations

import argparse
import json
import math
import os
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, dataclass, replace
from enum import IntEnum
from pathlib import Path

import numpy as np

from cane_log.params import Params, params as P_DEFAULT
from cane_log.provenance import write_provenance

from . import ground_est as ge
from .geom import E_Z, angle_between, q_from_axis_angle, q_mul, q_rotate, q_to_R, ray_world, unit
from .ground_est import Cls, Sample
from .synth import Q_ID, _cross_axis_R, intersect, tof_zone_dirs_uniform

N_SEEDS = 5


@dataclass(frozen=True)
class Walk:
    """보행 장면. q(t) = R_z(−ψ(t)) ⊗ R_x(θ(t)), ψ = yaw_amp·sin(2π f_sweep t), θ = pitch_amp·sin(2π f_pitch t + φ)."""
    yaw_amp_deg: float = 30.0
    f_sweep: float = 0.5
    pitch_amp_deg: float = 3.0
    f_pitch: float = 1.8
    pitch_phase: float = 0.7
    bob_amp: float = 0.02          # 손잡이 상하 흔들림 [m]
    f_bob: float = 1.8
    slope_deg: float = 0.0         # 진행 방향(+y) 오르막 경사
    pivot: bool = True             # 손잡이 축 회전(IMU 이동) 켜기
    roll_deg: float = 0.0          # 몸체 전방축(+y) 둘레 상수 롤 (지팡이를 옆으로 기울여 쥠)

    def q(self, t: float) -> np.ndarray:
        psi = math.radians(self.yaw_amp_deg) * math.sin(2 * math.pi * self.f_sweep * t)
        th = math.radians(self.pitch_amp_deg) * math.sin(2 * math.pi * self.f_pitch * t + self.pitch_phase)
        q = q_mul(q_from_axis_angle(E_Z, -psi), q_from_axis_angle([1.0, 0.0, 0.0], th))
        if self.roll_deg:
            q = q_mul(q, q_from_axis_angle([0.0, 1.0, 0.0], math.radians(self.roll_deg)))
        return q

    def n_ground(self) -> np.ndarray:
        s = math.radians(self.slope_deg)
        return unit([0.0, -math.sin(s), math.cos(s)])

    def h(self, t: float, q, P: Params = P_DEFAULT) -> float:
        """IMU에서 지면까지 법선 거리. 손잡이 높이 + 흔들림 + 손잡이→IMU 변위(지팡이 축 방향 D_PIVOT)의 법선 성분."""
        n = self.n_ground()
        grip = P.MNT_USER_GRIP_H_SI + self.bob_amp * math.sin(2 * math.pi * self.f_bob * t)
        shaft = unit(P.MNT_CANE_AXIS_SHAFT_BODY)
        d = P.MNT_D_PIVOT_SI * (q_to_R(q) @ shaft if self.pivot else shaft)
        return grip * float(n[2]) + float(np.dot(n, d))


def seeded(walk: Walk, seed: int, n_seeds: int = N_SEEDS) -> Walk:
    """시드 k: 잡음 난수와 피치 위상 φ = φ₀ + 2πk/n_seeds. k = 0이 기본 장면."""
    return replace(walk, pitch_phase=walk.pitch_phase + 2 * math.pi * seed / n_seeds)


def _channel(channel: str, P: Params):
    if channel == "us":
        return P.US_RATE, [unit(P.MNT_US_POSE_E_BODY)], P.MNT_US_POSE_T_BODY_SI, P.US_SIGMA_R_SI, None
    if channel == "tof":
        q_tof = np.asarray(P.MNT_TOF_POSE_R_BODY_QUAT_WXYZ, dtype=float)
        q_tof = q_tof / np.linalg.norm(q_tof)
        e = [q_rotate(q_tof, d) for d in tof_zone_dirs_uniform(P)]
        return P.TOF_RATE_SI, e, P.MNT_TOF_POSE_T_BODY_SI, P.TOF_SIGMA_MAX_SI / 2, P.TOF_RANGE_MAX_SI
    raise ValueError(channel)


@dataclass
class Event:
    t: float
    samples: list            # [Sample] 추정 자세로 만든 광선
    m_true: np.ndarray
    u_true: list             # 참 광선 방향 (실효 피치 오차 계산용)
    n_g: np.ndarray


def _apply_err(q, q_err, frame: str):
    if frame == "world":
        return q_mul(q_err, q)
    if frame == "body":
        return q_mul(q, q_err)
    raise ValueError(frame)


def simulate_walk(channel: str, duration: float, walk: Walk = Walk(), q_err=Q_ID, err_frame: str = "world",
                  cross_axis: float = 0.0, drift_dps: float = 0.0, seed: int = 0, P: Params = P_DEFAULT) -> list[Event]:
    """참 자세로 참 거리, 추정 자세로 광선. drift_dps: x축 둘레로 시간에 비례해 커지는 오차(같은 err_frame)."""
    rng = np.random.default_rng(seed)
    rate, e_list, t_body, sig, r_max = _channel(channel, P)
    Rx = _cross_axis_R(cross_axis)
    n_g = walk.n_ground()
    events = []
    for k in range(int(duration * rate)):
        t = k / rate
        q = walk.q(t)
        m_true = -n_g / walk.h(t, q, P)
        q_est = _apply_err(q, q_err, err_frame)
        if drift_dps:
            q_est = _apply_err(q_est, q_from_axis_angle([1.0, 0.0, 0.0], math.radians(drift_dps * t)), err_frame)
        samples, u_true = [], []
        for e in e_list:
            tt, uu = ray_world(q, e, t_body)
            r = intersect(m_true, tt, uu)
            if r is not None:
                r = r + sig * rng.standard_normal()
                if r_max is not None and r > r_max:
                    r = None
            te, ue = ray_world(q_est, unit(Rx @ e), t_body)
            samples.append(Sample(te, ue, r, sig))
            u_true.append(uu)
        events.append(Event(t, samples, m_true, u_true, n_g))
    return events


def elev_deg(u, n) -> float:
    """지면에 대한 광선 내림각 α = atan2(−u·n, ‖u − (u·n)n‖) [°]."""
    un = float(np.dot(u, n))
    return math.degrees(math.atan2(-un, float(np.linalg.norm(np.asarray(u) - un * n))))


class Mode(IntEnum):
    COLD = 0
    NORMAL = 1
    PRIOR = 2
    LOCKED = 3


class ChannelSim:
    """추정기 + ρ + 모드(§5.5, 해석은 모듈 설명). step(ev)가 판정에 쓰인 토큰을 돌려준다."""

    def __init__(self, channel: str, P: Params = P_DEFAULT):
        self.ch, self.P = channel, P
        self.est = ge.GroundEst(channel, P)
        self.rho = ge.RhoWindow(P)
        self.mode = Mode.PRIOR
        self.h_ref = P.GND_PRIOR_H_INIT_SI
        self.h_hist: list[float] = []
        self.low_since = None
        self.cand = self.cand_rho = self.ok_since = None
        self.sig_th = P.GND_PRIOR_SIGMA_THETA_SI
        self.rho_now = None

    @property
    def m_used(self) -> np.ndarray:
        """지금 판정에 쓰는 평면: NORMAL·PRIOR는 추정한 m, LOCKED는 m_lock = −e_z/h_ref (§5.5)."""
        return -E_Z / self.h_ref if self.mode == Mode.LOCKED else self.est.m

    def _feed(self, est, rho, ev, h_prior=None):
        est.begin(h_prior=h_prior)
        toks = [est.judge(s) for s in ev.samples]
        for tok in toks:
            rho.push(ev.t, tok)
            if tok.cls == Cls.GROUND:
                est.add(tok)
        est.solve()
        return toks

    def _href_update(self):
        P = self.P
        h = self.est.h
        if 0.5 <= h <= 1.6:
            self.h_hist.append(round(h / P.GND_HREF_BIN_SI) * P.GND_HREF_BIN_SI)
            self.h_ref = float(np.median(self.h_hist))

    def step(self, ev: Event):
        P = self.P
        if self.mode != Mode.LOCKED:
            toks = self._feed(self.est, self.rho, ev)
            self.sig_th, _ = self.est.quality()
            self.rho_now = r = self.rho.rho(ev.t)
            if r is not None and r < P.GND_RHO_LOCK:
                self.low_since = ev.t if self.low_since is None else self.low_since
            else:
                self.low_since = None
            if self.low_since is not None and ev.t - self.low_since >= P.GND_LOCK_T_SI:
                self.mode = Mode.LOCKED
                self.cand = ge.GroundEst(self.ch, P, h0=self.h_ref)
                self.cand_rho = ge.RhoWindow(P)
                self.ok_since = None
            elif self.sig_th > P.GND_SIG_TH_PRIOR_SI:
                self.mode = Mode.PRIOR
            elif r is not None and r >= P.GND_RHO_LOCK:
                self.mode = Mode.NORMAL
            if self.mode == Mode.NORMAL:
                self._href_update()
            return toks
        # LOCKED: 판정은 m_lock, 후보는 h_ref 사전에서 따로 돈다
        m_lock = -E_Z / self.h_ref
        toks = [ge.judge_sample(m_lock, s, P=P) for s in ev.samples]
        self._feed(self.cand, self.cand_rho, ev, h_prior=self.h_ref)
        rc = self.cand_rho.rho(ev.t)
        self.rho_now = rc
        self.sig_th, _ = self.cand.quality()
        ok = (angle_between(-self.cand.m, E_Z) <= P.GND_REACQ_TILT_SI
              and abs(self.cand.h - self.h_ref) <= P.GND_DH_REACQ_SI
              and rc is not None and rc >= P.GND_RHO_LOCK)
        self.ok_since = (ev.t if self.ok_since is None else self.ok_since) if ok else None
        if self.ok_since is not None and ev.t - self.ok_since >= P.GND_LOCK_T_SI:
            self.est, self.rho = self.cand, self.cand_rho
            self.cand = self.cand_rho = self.ok_since = None
            self.low_since = None
            self.mode = Mode.PRIOR if self.sig_th > P.GND_SIG_TH_PRIOR_SI else Mode.NORMAL
        return toks


@dataclass
class RunResult:
    resid_rms: float          # 참 지면 표본 전체의 z RMS [m] (분류와 무관, t > warmup)
    resid_rms_ground: float   # GROUND로 분류된 표본만의 z RMS (지난 표의 지표)
    ground_share: float       # 유효 표본 중 GROUND 비율
    normal_share: float       # NORMAL 모드 사건 비율
    locked_share: float
    sig_th_p50_deg: float
    rho_p50: float
    solve_fail: int


def run(channel: str, events: list[Event], warmup: float = 5.0, P: Params = P_DEFAULT, trace: list | None = None) -> RunResult:
    """§3.3 순서로 먹이고 지표를 낸다. trace가 list면 사건마다 dict를 붙인다(그림용)."""
    sim = ChannelSim(channel, P)
    z_all, z_gnd, sig, rhos, modes = [], [], [], [], []
    n_valid = n_ground = 0
    for ev in events:
        mode_before = sim.mode
        toks = sim.step(ev)
        if trace is not None:
            trace.append({
                "t": ev.t, "mode": int(sim.mode),
                "valid": sum(tok.cls != Cls.INVALID for tok in toks),
                "ground": sum(tok.cls == Cls.GROUND for tok in toks),
                "d": [(tok.d, int(tok.cls)) for tok in toks if tok.d is not None],
                "eff_pitch": float(np.mean([elev_deg(ut, ev.n_g) - elev_deg(s.u, ev.n_g)
                                            for ut, s in zip(ev.u_true, ev.samples)])),
                "alpha_true": float(np.mean([elev_deg(ut, ev.n_g) for ut in ev.u_true])),
                "far_gate": float(np.mean([-P.GND_Z_D_SI / max(math.sin(math.radians(elev_deg(s.u, ev.n_g))), 1e-3)
                                           for s in ev.samples])),
                "sig_th_deg": math.degrees(sim.sig_th), "rho": sim.rho_now, "mode_before": int(mode_before),
            })
        if ev.t <= warmup:
            continue
        sig.append(sim.sig_th)
        rhos.append(np.nan if sim.rho_now is None else sim.rho_now)
        modes.append(sim.mode)
        for tok in toks:
            if tok.cls == Cls.INVALID:
                continue
            n_valid += 1
            zg = tok.z if tok.z_g is None else tok.z_g     # 지면 에코점 높이 (D1: u* 점)
            z_all.append(zg)
            if tok.cls == Cls.GROUND:
                n_ground += 1
                z_gnd.append(zg)
    rms = lambda z: float(np.sqrt(np.mean(np.square(z)))) if z else float("nan")
    return RunResult(
        resid_rms=rms(z_all), resid_rms_ground=rms(z_gnd),
        ground_share=n_ground / n_valid if n_valid else 0.0,
        normal_share=float(np.mean([m == Mode.NORMAL for m in modes])) if modes else 0.0,
        locked_share=float(np.mean([m == Mode.LOCKED for m in modes])) if modes else 0.0,
        sig_th_p50_deg=float(np.degrees(np.median(sig))),
        rho_p50=float(np.nanmedian(rhos)) if np.any(np.isfinite(rhos)) else float("nan"),
        solve_fail=sim.est.solve_fail,
    )


V1_LIMIT = 0.01         # §12.4: 잔차 RMS 증가 < 1 cm (반증 문턱, 판정 기준이라 레지스트리 밖)
V1_GROUND_RATIO = 0.9   # 사용자 지정(2026-11-03): ground_share(주입) ≥ 0.9 × 기준
V3_LIMIT = 0.5          # §12.4: NORMAL ≥ 50 %
DELTA_V1_DEG = 3.0      # §12.4: 주입 자세 오차
V1_AXIS = (1.0, 0.3, 0.0)


def q_v1() -> np.ndarray:
    return q_from_axis_angle(V1_AXIS, math.radians(DELTA_V1_DEG))


def v1_judge(base: RunResult, inj: RunResult) -> dict:
    d = inj.resid_rms - base.resid_rms
    ok_rms = math.isfinite(d) and d < V1_LIMIT
    ok_gs = inj.ground_share >= V1_GROUND_RATIO * base.ground_share
    return {"d_rms_m": d, "ok_rms": ok_rms, "ok_ground": ok_gs, "pass": bool(ok_rms and ok_gs)}


T_INJ_AFTER = 10.0      # D5: "잡은 뒤 주입" 시각 [s] (시험 정의)


def case(args) -> dict:
    """한 (채널, 장면, 시드): 주입 시점(처음부터 / 잡은 뒤)마다 기준 1회 + 주입(세계·몸체) 각 1회.
    model: "point" = 점 에코·중심 예측(지난 표), "d1" = 아래 초음파 원뿔 아래 끝 에코 + u*(c, n̂; β) 예측(D1).
    β 참값·가정값은 모두 US.BETA. ToF는 두 모형이 같다."""
    from . import diag as D
    channel, walk, seed, duration, drift, model, n_seeds = args
    w = seeded(walk, seed, n_seeds)
    kw = {}
    if model == "d1" and channel == "us":
        kw = {"echo": "cone_low", "predict": "ustar"}
    out = {"channel": channel, "walk": asdict(walk), "seed": seed, "drift_dps": drift, "model": model, "timing": {}}
    for timing, t0 in (("start", 0.0), ("after", T_INJ_AFTER)):
        warm = 5.0 if timing == "start" else T_INJ_AFTER
        base = run(channel, D.simulate(channel, duration, w, seed=seed, **kw), warmup=warm)
        res = {"base": asdict(base), "frames": {}}
        for frame in ("world", "body"):
            qe = {"q_world": q_v1()} if frame == "world" else {"q_body": q_v1()}
            ev = D.simulate(channel, duration, w, cross_axis=P_DEFAULT.IMU_CROSS_AXIS_FRAC, drift_dps=drift,
                            err_from=t0, seed=seed, **qe, **kw)
            inj = run(channel, ev, warmup=warm)
            res["frames"][frame] = {"inj": asdict(inj), "v1": v1_judge(base, inj)}
        out["timing"][timing] = res
    out["v3_pass"] = bool(out["timing"]["start"]["base"]["normal_share"] >= V3_LIMIT)
    return out


def scenes() -> list[tuple[str, Walk, float]]:
    out = []
    for ch in ("us", "tof"):
        for pa in (0.5, 1.0, 2.0, 3.0, 5.0):
            for ya in (15.0, 30.0, 45.0):
                out.append((ch, Walk(pitch_amp_deg=pa, yaw_amp_deg=ya), 0.0))
        for w in (Walk(bob_amp=0.0, pivot=False), Walk(bob_amp=0.04), Walk(slope_deg=5.0), Walk(roll_deg=15.0)):
            out.append((ch, w, 0.0))
        out.append((ch, Walk(), P_DEFAULT.GND_BIAS_GATE_ABS))
    return out


def grid(duration: float, workers: int | None = None, n_seeds: int = N_SEEDS, model: str = "point") -> list[dict]:
    jobs = [(ch, w, s, duration, dr, model, n_seeds) for ch, w, dr in scenes() for s in range(n_seeds)]
    with ProcessPoolExecutor(max_workers=workers or os.cpu_count()) as ex:
        return list(ex.map(case, jobs, chunksize=1))


def _variant(w: dict, drift: float) -> str:
    v = []
    if not w["pivot"]:
        v.append("IMU 중심·흔들림 0")
    elif w["bob_amp"] != 0.02:
        v.append(f"흔들림 {w['bob_amp']:g} m")
    if w["slope_deg"]:
        v.append(f"오르막 {w['slope_deg']:g}°")
    if w.get("roll_deg"):
        v.append(f"롤 {w['roll_deg']:g}°")
    if drift:
        v.append(f"드리프트 {drift:g} °/s")
    return ", ".join(v) or "—"


def _count(flags) -> str:
    k, n = sum(flags), len(flags)
    tag = "PASS" if k == n else ("FAIL" if k == 0 else "**갈림**")
    return f"{tag} {k}/{n}"


def summarize(rows: list[dict]) -> list[dict]:
    """장면 × 주입 시점 × 좌표계로 묶는다. 시드에 따라 판정이 갈리면 split = True."""
    groups: dict = {}
    for r in rows:
        key = (r["channel"], json.dumps(r["walk"], sort_keys=True), r["drift_dps"])
        groups.setdefault(key, []).append(r)
    out = []
    for (ch, wj, drift), rs in groups.items():
        w = json.loads(wj)
        v3 = [r["v3_pass"] for r in rs]
        for timing in ("start", "after"):
            for frame in ("world", "body"):
                f = [r["timing"][timing]["frames"][frame] for r in rs]
                b = [r["timing"][timing]["base"] for r in rs]
                v1 = [x["v1"]["pass"] for x in f]
                out.append({
                    "channel": ch, "pitch": w["pitch_amp_deg"], "yaw": w["yaw_amp_deg"], "variant": _variant(w, drift),
                    "timing": timing, "frame": frame,
                    "d_rms_cm": [100 * x["v1"]["d_rms_m"] for x in f],
                    "gs_base": [x["ground_share"] for x in b],
                    "gs_inj": [x["inj"]["ground_share"] for x in f],
                    "rho_inj": [x["inj"]["rho_p50"] for x in f],
                    "locked_inj": [x["inj"]["locked_share"] for x in f],
                    "v1": _count(v1), "v1_split": 0 < sum(v1) < len(v1),
                    "normal": [r["timing"]["start"]["base"]["normal_share"] for r in rs],
                    "v3": _count(v3), "v3_split": 0 < sum(v3) < len(v3),
                })
    return out


def _rng(xs, fmt="{:.2f}", scale=1.0) -> str:
    xs = [x * scale for x in xs if x is not None and math.isfinite(x)]
    if not xs:
        return "—"
    md = float(np.median(xs))
    lo, hi = min(xs), max(xs)
    return fmt.format(md) if fmt.format(lo) == fmt.format(hi) else f"{fmt.format(md)} [{fmt.format(lo)}–{fmt.format(hi)}]"


def to_md(summ: list[dict]) -> str:
    head = ("| 채널 | 피치 ° | 스윕 ± ° | 변형 | 주입 시점 | 주입 좌표 | V1 ΔRMS cm | ground_share 기준 → 주입 | ρ p50 (주입) | "
            "LOCKED % (주입) | V1 | NORMAL % | V3 |\n|" + "---|" * 13 + "\n")
    lines = []
    for s in summ:
        lines.append(
            f"| {s['channel']} | {s['pitch']:g} | {s['yaw']:g} | {s['variant']} | {'처음부터' if s['timing'] == 'start' else '잡은 뒤'} | "
            f"{'세계' if s['frame'] == 'world' else '몸체'} | "
            f"{_rng(s['d_rms_cm'])} | {_rng(s['gs_base'])} → {_rng(s['gs_inj'])} | {_rng(s['rho_inj'])} | "
            f"{_rng(s['locked_inj'], '{:.0f}', 100)} | {s['v1']} | {_rng(s['normal'], '{:.0f}', 100)} | {s['v3']} |")
    return head + "\n".join(lines) + "\n"


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="V1·V3 합성 사전 반증 (S2 선행, 실기 미검증)")
    ap.add_argument("--out", type=Path, default=Path("results/s2_pre"))
    ap.add_argument("--duration", type=float, default=40.0)
    ap.add_argument("--workers", type=int, default=None)
    ap.add_argument("--seeds", type=int, default=N_SEEDS)
    ap.add_argument("--model", choices=["point", "d1"], default="point")
    a = ap.parse_args(argv)
    rows = grid(a.duration, a.workers, a.seeds, a.model)
    summ = summarize(rows)
    a.out.mkdir(parents=True, exist_ok=True)
    write_provenance(a.out, "ref.walk", vars(a))
    (a.out / "v1_v3_synth.json").write_text(json.dumps({"rows": rows, "summary": summ}, ensure_ascii=False, indent=1),
                                            encoding="utf-8")
    P = P_DEFAULT
    md = ("# V1·V3 합성 사전 반증 — S2 선행, 실기 미검증\n\n"
          f"모형 {a.model}. 장면당 {a.duration:g} s, 시드 {a.seeds}개(잡음 + 피치 위상). 값은 중앙값 [최소–최대]. "
          f"판정 칸 'k/{a.seeds}'는 통과한 시드 수, **갈림**은 시드에 따라 판정이 바뀐 칸.\n\n"
          "- 모형: point = 점 에코·중심 예측, d1 = 아래 초음파 원뿔 아래 끝 에코(β = US.BETA) + 표본마다 u*(c, n̂; β) 예측(D1).\n"
          f"- 주입 시점: 처음부터(t = 0, 측정 t > 5 s), 잡은 뒤(t = {T_INJ_AFTER:g} s, 측정 t > {T_INJ_AFTER:g} s, 기준도 같은 창).\n"
          f"- V1: {DELTA_V1_DEG:g}° (축 {V1_AXIS}) + 교차축 {P.IMU_CROSS_AXIS_FRAC:g}. 잔차 = 참 지면 표본 전체의 z RMS. "
          f"FAIL = ΔRMS ≥ {100 * V1_LIMIT:g} cm 또는 ground_share(주입) < {V1_GROUND_RATIO} × 기준.\n"
          "- 주입 좌표: 세계 = q_err ⊗ q (왼쪽 곱), 몸체 = q ⊗ q_err (오른쪽 곱, 장착 오차와 같은 꼴).\n"
          f"- V3: NORMAL 모드 비율 < 50 %면 FAIL. 모드는 §5.5 상태기계(해석, LOCKED·후보 포함). "
          f"NORMAL = ρ ≥ {P.GND_RHO_LOCK} 그리고 σ_θ ≤ {P.GND_SIG_TH_PRIOR}°.\n\n" + to_md(summ))
    (a.out / "v1_v3_synth.md").write_text(md, encoding="utf-8")
    print(a.out / "v1_v3_synth.md")      # 표는 파일로만 (Windows 콘솔 cp949가 일부 기호를 못 낸다)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

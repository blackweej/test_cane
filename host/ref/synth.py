"""정답을 아는 합성 데이터 (CLAUDE.md 테스트 원칙: 산식은 합성 데이터로 먼저).

평면 지면, 좌우 스윕하는 지팡이, 상수 자세 오차를 만들어 ground_est·f1_alarm에 넣는다.
장착 기하(광선 방향·위치, ToF 자세)와 측정 주기·σ는 레지스트리(생성 params)에서 읽는다. 장면 수치(평면 기울기,
스윕 폭, 잡음)는 시험 입력이라 인자로 받는다. 실측 뒤에도 같은 생성기로 V1 같은 주입 시험을 재현할 수 있게
자세 오차는 q_err(세계 좌표 왼쪽 곱)로, 교차축 결합은 cross_axis로 넣는다.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from cane_log.params import Params, params as P_DEFAULT

from .f1_alarm import TOF_GRID
from .geom import E_Z, q_from_axis_angle, q_mul, q_rotate, ray_world, unit
from .ground_est import Cls, Sample

Q_ID = np.array([1.0, 0.0, 0.0, 0.0])


def plane_m(n, h: float) -> np.ndarray:
    """m = −n/h (n은 단위로 맞춘다)."""
    return -unit(n) / h


def intersect(m, t, u) -> float | None:
    """광선 t + r·u와 평면 m·p = 1의 교점 거리. 기하로 직접: n·(t + r u) = −h ⇒ r = (−h − n·t)/(n·u)."""
    m = np.asarray(m, dtype=float)
    h = 1.0 / np.linalg.norm(m)
    n = -m * h
    nu = float(np.dot(n, u))
    if nu >= 0.0:
        return None
    r = (-h - float(np.dot(n, t))) / nu
    return r if r > 0.0 else None


@dataclass(frozen=True)
class Motion:
    """지팡이 자세 q(t) = R_z(ψ(t)) ⊗ R_x(θ(t)). ψ = yaw_amp·sin(2π f_sw t), θ = pitch0 + pitch_amp·sin(2π f_p t).
    {B}가 수평일 때 아래 초음파 광선은 MNT.US_POSE.e_body(수평 −25°)."""
    yaw_amp: float = np.radians(30.0)
    f_sweep: float = 0.5           # 스윕 한 번 왕복 2 s → 반환점 사이 1 s
    pitch0: float = 0.0
    pitch_amp: float = np.radians(3.0)
    f_pitch: float = 1.8           # 보행 피치 여기

    def q(self, t: float) -> np.ndarray:
        psi = self.yaw_amp * np.sin(2 * np.pi * self.f_sweep * t)
        th = self.pitch0 + self.pitch_amp * np.sin(2 * np.pi * self.f_pitch * t)
        return q_mul(q_from_axis_angle(E_Z, -psi), q_from_axis_angle([1.0, 0.0, 0.0], th))


def tof_zone_dirs_uniform(P: Params = P_DEFAULT) -> np.ndarray:
    """`[임시: TOF.ZONE_DIR = uniform_grid]` 존 (i, j) 방향을 FOV를 8등분한 각 격자 중심으로 근사({T}: +y 보어사이트,
    +x 오른쪽, +z 위). 데이터시트 존 기하로 바뀌면 이 함수만 바꾼다. 시험 자료 생성용이며 ground_est는 이것을 모른다."""
    k = (np.arange(TOF_GRID) + 0.5) / TOF_GRID - 0.5
    az = k * P.TOF_FOV_H_SI
    el = k * P.TOF_FOV_V_SI
    dirs = [unit([np.tan(a), 1.0, np.tan(e)]) for e in el for a in az]
    return np.array(dirs)


def _cross_axis_R(c: float) -> np.ndarray:
    """교차축 결합(축마다 c만큼 다른 축이 섞임)을 몸체 벡터에 곱하는 행렬. §12.4 "교차축 1 %도 함께 주입"."""
    return np.eye(3) + c * (np.ones((3, 3)) - np.eye(3))


def simulate(channel: str, duration: float, m_true, motion: Motion = Motion(), q_err=Q_ID, sigma_r: float | None = None,
             rng: np.random.Generator | None = None, cross_axis: float = 0.0, P: Params = P_DEFAULT):
    """거리 사건 목록 [(t, [Sample, …])]. channel "us"는 사건당 표본 1, "tof"는 64.
    참 자세 q로 참 거리를 만들고(잡음 σ_r), 표본의 광선은 추정 자세 q_est = q_err ⊗ q로 만든다.
    그러면 추정기가 보는 세계에서 지면은 m_est = R(q_err)·m_true다(ADR-002 불변성의 정답).
    cross_axis는 추정 자세 쪽 광선 방향에만 곱해 상수가 아닌 자세 오차를 흉내 낸다(근사)."""
    rng = np.random.default_rng(0) if rng is None else rng
    if channel == "us":
        rate = P.US_RATE
        e_list = [unit(P.MNT_US_POSE_E_BODY)]
        t_body = P.MNT_US_POSE_T_BODY_SI
        sig = P.US_SIGMA_R_SI if sigma_r is None else sigma_r
        r_max = None
    elif channel == "tof":
        rate = P.TOF_RATE_SI
        q_tof = np.asarray(P.MNT_TOF_POSE_R_BODY_QUAT_WXYZ, dtype=float)
        q_tof = q_tof / np.linalg.norm(q_tof)
        e_list = [q_rotate(q_tof, d) for d in tof_zone_dirs_uniform(P)]
        t_body = P.MNT_TOF_POSE_T_BODY_SI
        sig = P.TOF_SIGMA_MAX_SI / 2 if sigma_r is None else sigma_r   # 시험 입력: 유효 문턱의 절반
        r_max = P.TOF_RANGE_MAX_SI
    else:
        raise ValueError(channel)
    Rx = _cross_axis_R(cross_axis)
    events = []
    n_ev = int(duration * rate)
    for k in range(n_ev):
        t = k / rate
        q = motion.q(t)
        q_est = q_mul(q_err, q)
        samples = []
        for e in e_list:
            tt, uu = ray_world(q, e, t_body)
            r = intersect(m_true, tt, uu)
            if r is not None:
                r = r + sig * rng.standard_normal()
                if r_max is not None and r > r_max:
                    r = None
            te, ue = ray_world(q_est, unit(Rx @ e), t_body)
            samples.append(Sample(te, ue, r, sig))
        events.append((t, samples))
    return events


def run_estimator(est, events, lam_fn=None, rho=None):
    """사건 목록을 §3.3 순서로 먹인다: begin → judge… → GROUND만 add → solve.
    lam_fn(dt)가 있으면 경과 시간 망각. 돌려주는 값: [(t, m, 토큰 목록)] (판정은 사건 시작 때의 m)."""
    out = []
    t_prev = None
    for t, samples in events:
        lam = None if lam_fn is None or t_prev is None else lam_fn(t - t_prev)
        est.begin(lam=lam)
        m_used = est.m.copy()
        toks = [est.judge(s) for s in samples]
        if rho is not None:
            for tok in toks:
                rho.push(t, tok)
        for tok in toks:
            if tok.cls == Cls.GROUND:
                est.add(tok)
        est.solve()
        out.append((t, m_used, toks))
        t_prev = t
    return out

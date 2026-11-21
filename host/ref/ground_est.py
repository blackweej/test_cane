"""지면 추정 기준 구현: 식 5-1–5-9, 분류 §5.7 (명세 §5.4, §5.7). float64.

상태: S2 선행, 실데이터 미검증. 추정기 모드(§5.5 COLD·NORMAL·PRIOR·LOCKED)와 h_ref 히스토그램은 식이 아니라
상태기계라 여기 없다. 모드에 따라 달라지는 입력(h_prior, LOCKED의 판정용 m)은 호출자가 넘긴다.

평면 표현 m = −n/h. 지면 위 점 p는 m·p = 1. 원점은 IMU, 좌표는 {W}(+z 위).
"""
from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass
from enum import IntEnum

import numpy as np

from cane_log.params import Params, params as P_DEFAULT

from .geom import E_Z, q_to_R

I3 = np.eye(3)


class Cls(IntEnum):
    INVALID = 0
    NEAR = 1
    FAR = 2
    GROUND = 3
    DEAD = 4


@dataclass(frozen=True)
class Sample:
    """광선 표본 하나. t: 센서 원점({W}, IMU 기준), u: 단위 방향({W}), r: 거리(무에코·무효 존이면 None), sigma_r: 거리 σ.
    beta: 원뿔 반각 β_eff [rad]. 주어지면 u는 원뿔 중심 c이고, 지면 판정은 표본마다 u*(c, n̂; β_eff)로 한다(D1).
    None이면 u 하나로 지면·F1을 모두 판정한다(ToF 존, 위 초음파, 기존 동작)."""
    t: np.ndarray
    u: np.ndarray
    r: float | None
    sigma_r: float
    beta: float | None = None


def u_star(m, c, beta: float) -> np.ndarray:
    """`[제안 D1, 명세 미반영]` 원뿔(중심 c, 반각 β) 안에서 평면 m에 가장 가까운 광선 = 지면 에코 방향.
    n̂ = −m/‖m‖(위), 아래 방향 g = −n̂, a = ∠(c, g) = atan2(‖c × g‖, c·g).
    a ≤ β면 u* = g (원뿔이 연직 아래를 품음). 아니면 u* = cos β·c + sin β·ŵ,  ŵ = unit(g − (g·c)c).
    롤·기울기와 무관하게 내림각 α_c + β 쪽 가장자리를 준다. judge 때의 m으로 계산한다(I3와 같은 m)."""
    m = np.asarray(m, dtype=float)
    c = np.asarray(c, dtype=float)
    g = m / float(np.linalg.norm(m))           # −n̂ = m/‖m‖ (m = −n/h)
    a = math.atan2(float(np.linalg.norm(np.cross(c, g))), float(np.dot(c, g)))
    if a <= beta:
        return g
    w = g - float(np.dot(g, c)) * c
    nw = float(np.linalg.norm(w))
    if nw < 1e-12:            # c가 연직 위(g와 반대): 가까운 쪽이 정해지지 않는다. 지면을 볼 수 없으니 c 그대로
        return c
    w = w / nw
    return math.cos(beta) * c + math.sin(beta) * w


# ── 식 5-1 – 5-3 ──────────────────────────────────────────────────────────

def r_hat(m, t, u) -> float | None:
    """(식 5-1) r̂ = (1 − m·t)/(m·u). m·u ≤ 0이면 지면을 볼 수 없는 광선 → None."""
    mu = float(np.dot(m, u))
    if mu <= 0.0:
        return None
    return (1.0 - float(np.dot(m, t))) / mu


def plane_hn(m):
    """(식 5-2) h = 1/‖m‖, n = −m·h."""
    h = 1.0 / float(np.linalg.norm(m))
    return h, -np.asarray(m, dtype=float) * h


def sin_alpha(m, u) -> float:
    """(식 5-2) sin α = −n·u = h·(m·u). 위를 보는 광선이면 음수."""
    h, _ = plane_hn(m)
    return h * float(np.dot(m, u))


def height_z(m, p) -> float:
    """(식 5-3) z = h·(1 − m·p). 지면 위 점 0, IMU 원점 h."""
    h, _ = plane_hn(m)
    return h * (1.0 - float(np.dot(m, p)))


def horiz_x(m, p) -> float:
    """(식 5-3) x = (p − (n·p)n)의 수평 성분 길이 ‖(v_x, v_y)‖.
    `[해석]` 명세 문구 "x = ‖p − (n·p)n‖ 의 수평 성분 길이"를 지면 평면 투영 v의 {W} 수평(x, y) 성분 길이로 읽었다.
    n = e_z면 ‖(p_x, p_y)‖와 같다. C 구현(classify.c)과 이 해석을 맞출 것."""
    _, n = plane_hn(m)
    v = np.asarray(p, dtype=float) - float(np.dot(n, p)) * n
    return math.hypot(v[0], v[1])


# ── 식 5-8 사전 ───────────────────────────────────────────────────────────

def prior(m, h_prior: float, P: Params = P_DEFAULT):
    """(식 5-8) Π = (ĥ²/σ_θπ²)(I − m̂m̂ᵀ) + (ĥ⁴/σ_hπ²) m̂m̂ᵀ,  m_π = −e_z / h_prior.
    m̂ = m/‖m‖, ĥ = 1/‖m‖ (직전 m). σ_θπ, σ_hπ = GND.PRIOR. 돌려주는 값: (Π, m_π)."""
    m = np.asarray(m, dtype=float)
    nm = float(np.linalg.norm(m))
    mh = m / nm
    hh = 1.0 / nm
    mmT = np.outer(mh, mh)
    Pi = (hh ** 2 / P.GND_PRIOR_SIGMA_THETA_SI ** 2) * (I3 - mmT) + (hh ** 4 / P.GND_PRIOR_SIGMA_H_SI ** 2) * mmT
    return Pi, -E_Z / h_prior


# ── §5.7 분류 ─────────────────────────────────────────────────────────────

def classify(m, s: Sample, P: Params = P_DEFAULT) -> Cls:
    """§5.7 표, 위에서부터 처음 맞는 행. d = r̂ − r.
    1 무효 → INVALID, 2 m·u ≤ 0 → NEAR, 3 d > GND.M → NEAR, 4 d < −GND.Z_D/sin α → FAR, 5 |d| ≤ GND.G_R → GROUND, 6 DEAD.
    FAR를 GROUND보다 먼저 본다(§5.7 [제안]: 가파른 광선에서 낙차 표본이 지면 게이트에 들지 않게)."""
    if s.r is None:
        return Cls.INVALID
    rh = r_hat(m, s.t, s.u)
    if rh is None:
        return Cls.NEAR
    d = rh - s.r
    if d > P.GND_M_SI:
        return Cls.NEAR
    if d < -P.GND_Z_D_SI / sin_alpha(m, s.u):
        return Cls.FAR
    if abs(d) <= P.GND_G_R_SI:
        return Cls.GROUND
    return Cls.DEAD


# ── 추정기 (식 5-4 – 5-7, 5-9) ───────────────────────────────────────────

@dataclass(frozen=True)
class Token:
    """judge 결과(I3). add는 이것만 받고, gen이 현재 세대와 다르면 단언 실패."""
    gen: int
    cls: Cls
    mu: float              # m·u (judge 때의 m)
    w: float               # (식 5-5) 1/(σ_r·m·u)². GROUND가 아니면 0
    p: np.ndarray | None   # p = t + r·u
    r: float | None
    d: float | None        # r̂ − r
    z: float | None        # (식 5-3)
    x: float | None        # (식 5-3)
    sin_eps: float         # 광선 앙각 sin ε = n·u (식 6-2: 아래 채널 ε = −α)
    z_g: float | None = None   # 지면 에코점(p = t + r·u*)의 높이. β 없는 표본은 z와 같다. z·x·sin ε는 F1용(원뿔 중심 c)


NO_GEN = -1   # 추정기가 없는 채널(위 초음파)의 토큰. add할 수 없다


def judge_sample(m, s: Sample, gen: int = NO_GEN, P: Params = P_DEFAULT) -> Token:
    """표본 하나를 평면 m으로 판정: 분류(§5.7), p, d, z·x(식 5-3), sin ε, w(식 5-5).
    위 초음파는 추정기가 없으므로 ToF 추정기의 m(또는 사전 m = −e_z/h_ref, v2 §3.3)으로 이 함수를 직접 부른다."""
    m = np.asarray(m, dtype=float)
    _, n = plane_hn(m)
    c = np.asarray(s.u, dtype=float)
    # D1: 지면 판정 광선 u_g. β가 있으면 u*(c, n̂; β), 없으면 c 그대로
    u_g = c if s.beta is None else u_star(m, c, s.beta)
    sg = s if s.beta is None else Sample(s.t, u_g, s.r, s.sigma_r)
    mu = float(np.dot(m, u_g))
    sin_eps = float(np.dot(n, c))
    cls = classify(m, sg, P)
    if cls == Cls.INVALID:
        return Token(gen, cls, mu, 0.0, None, None, None, None, None, sin_eps)
    t = np.asarray(s.t, dtype=float)
    p = t + s.r * u_g                 # 지면 에코점 (add에 쓰는 점)
    p_c = t + s.r * c                 # F1 높이용 점 (원뿔 중심, 식 6-1·6-2)
    rh = r_hat(m, s.t, u_g)
    d = None if rh is None else rh - s.r
    # (식 5-5) w = 1/(σ_r · m·u)², judge 때의 m (I3). u는 지면 판정 광선
    w = 1.0 / (s.sigma_r * mu) ** 2 if cls == Cls.GROUND else 0.0
    return Token(gen, cls, mu, w, p, s.r, d, height_z(m, p_c), horiz_x(m, p_c), sin_eps, height_z(m, p))


def lambda_elapsed(dt: float, P: Params = P_DEFAULT) -> float:
    """경과 시간 망각 λ = exp(−Δt/τ_w), τ_w = GND.TAU_W. §5.6 [미결: v2 §6.2] 비교 후보."""
    return math.exp(-dt / P.GND_TAU_W_SI)


class GroundEst:
    """채널 하나(아래 초음파 또는 ToF)의 추정기. 사건마다 begin → judge… → add… → solve."""

    def __init__(self, channel: str, P: Params = P_DEFAULT, h0: float | None = None):
        """channel: "us" | "tof". 초기 m = −e_z/h₀, h₀ 없으면 GND.PRIOR.h_init (§5.4 h_ref 초기값).
        `[제안]` 초기 Φ = Π(m₀), ξ = Π m₀: 관측 없이 사전만 있는 상태(COLD는 사전에서 돈다, §5.5)."""
        if channel not in ("us", "tof"):
            raise ValueError(channel)
        self.P = P
        self.lam_event = P.GND_LAMBDA_US if channel == "us" else P.GND_LAMBDA_TOF
        h = P.GND_PRIOR_H_INIT_SI if h0 is None else h0
        self.m = -E_Z / h
        self.Phi, m_pi = prior(self.m, h, P)
        self.xi = self.Phi @ m_pi
        self.gen = 0
        self.solve_fail = 0

    # (식 5-4)
    def begin(self, h_prior: float | None = None, lam: float | None = None) -> None:
        """(식 5-4) Φ ← λΦ + (1−λ)Π,  ξ ← λξ + (1−λ)Π m_π.
        h_prior: NORMAL이면 None(ĥ = 1/‖m‖), LOCKED면 h_ref. lam: None이면 사건당 λ(GND.LAMBDA_US|TOF),
        경과 시간 망각을 쓰려면 lambda_elapsed(Δt)를 넘긴다."""
        lam = self.lam_event if lam is None else lam
        hp = 1.0 / float(np.linalg.norm(self.m)) if h_prior is None else h_prior
        Pi, m_pi = prior(self.m, hp, self.P)
        self.Phi = lam * self.Phi + (1.0 - lam) * Pi
        self.xi = lam * self.xi + (1.0 - lam) * (Pi @ m_pi)
        self.gen += 1

    def judge(self, s: Sample, m_judge=None) -> Token:
        """직전 m으로 분류·z·x·sin ε·w. m_judge: LOCKED에서 판정용 m_lock = −e_z/h_ref를 넘긴다(§5.5)."""
        m = self.m if m_judge is None else m_judge
        return judge_sample(m, s, self.gen, self.P)

    # (식 5-5)
    def add(self, tok: Token) -> None:
        """(식 5-5) Φ ← Φ + w p pᵀ,  ξ ← ξ + w p. GROUND 토큰만. 세대가 다르면 단언 실패(I3)."""
        assert tok.gen == self.gen, "I3: 다른 세대의 judge 토큰"
        assert tok.cls == Cls.GROUND, "지면 토큰만 add한다(§3.3 10단계)"
        self.Phi = self.Phi + tok.w * np.outer(tok.p, tok.p)
        self.xi = self.xi + tok.w * tok.p

    # (식 5-6)
    def solve(self) -> bool:
        """(식 5-6) m = Φ⁻¹ξ, 3×3 대칭 Cholesky. 실패하면 m 유지, solve_fail 증가, False."""
        try:
            L = np.linalg.cholesky(self.Phi)
        except np.linalg.LinAlgError:
            self.solve_fail += 1
            return False
        y = np.linalg.solve(L, self.xi)
        m = np.linalg.solve(L.T, y)
        if not np.all(np.isfinite(m)):
            self.solve_fail += 1
            return False
        self.m = m
        return True

    # (식 5-7)
    def rotate(self, q_C) -> None:
        """(식 5-7) C = R(q_C);  m ← C m,  Φ ← C Φ Cᵀ,  ξ ← C ξ. epoch가 바뀔 때 새 epoch 표본 전에(I10)."""
        C = q_to_R(q_C)
        self.m = C @ self.m
        self.Phi = C @ self.Phi @ C.T
        self.xi = C @ self.xi

    # (식 5-9)
    def quality(self):
        """(식 5-9) σ_θ = ĥ·sqrt(λ_max(P⊥ Φ⁻¹ P⊥)),  σ_h = ĥ²·sqrt(m̂ᵀ Φ⁻¹ m̂),  P⊥ = I − m̂m̂ᵀ.
        Cov(m) ≈ Φ⁻¹ (역분산 가중). 돌려주는 값 (σ_θ [rad], σ_h [m])."""
        nm = float(np.linalg.norm(self.m))
        mh = self.m / nm
        hh = 1.0 / nm
        cov = np.linalg.inv(self.Phi)
        Pp = I3 - np.outer(mh, mh)
        lam_max = float(np.max(np.linalg.eigvalsh(Pp @ cov @ Pp)))
        sig_th = hh * math.sqrt(max(lam_max, 0.0))
        sig_h = hh ** 2 * math.sqrt(max(float(mh @ cov @ mh), 0.0))
        return sig_th, sig_h

    @property
    def h(self) -> float:
        return 1.0 / float(np.linalg.norm(self.m))


class RhoWindow:
    """(식 5-9) ρ = (GND.RHO_WIN 동안 GROUND 표본 수)/(같은 동안 m·u > 0인 유효 표본 수).
    분모가 0이면 None(정의되지 않음). 창은 표본 시각 기준 (t − RHO_WIN, t]."""

    def __init__(self, P: Params = P_DEFAULT):
        self.win = P.GND_RHO_WIN_SI
        self.q: deque = deque()

    def push(self, t: float, tok: Token) -> None:
        if tok.cls == Cls.INVALID or tok.mu <= 0.0:
            return
        self.q.append((t, tok.cls == Cls.GROUND))

    def rho(self, t: float) -> float | None:
        while self.q and self.q[0][0] <= t - self.win:
            self.q.popleft()
        if not self.q:
            return None
        return sum(1 for _, g in self.q if g) / len(self.q)

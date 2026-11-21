"""F1 공중 장애물 기준 구현: 식 6-1, 6-2, 6-3, 6-3a (명세 §6.1). float64.

상태: S2 선행, 실데이터 미검증. 여기 있는 것은 표본 양성과 유지 시간(경보가 켜져 있는가, x_alarm)뿐이다.
경보 상태기계의 CLEAR·ALERT·HOLD·REMIND 구분, 사건 0x01·0x02, 초음파 다수결(F1.US_VOTE, [미결]),
IMU 고장 비상 경로(USU.IMU_FAIL_R), 채널 무효는 식이 아니라 S3 범위다.

채널 이름: "us"(아래 초음파), "usu"(위 초음파), "tof"(ToF 존).
"""
from __future__ import annotations

import math
from collections import deque

from cane_log.params import Params, params as P_DEFAULT

from .ground_est import Cls, Token

CHANNELS = ("us", "usu", "tof")
TOF_GRID = 8   # VL53L8CX 8×8 존(배열 크기)


def x_max(channel: str, P: Params = P_DEFAULT) -> float:
    """(식 6-1) x_max = F1.BAND.x_max (아래 초음파, ToF), USU.X_MAX (위 초음파)."""
    return P.USU_X_MAX_SI if channel == "usu" else P.F1_BAND_X_MAX_SI


def beta(channel: str, P: Params = P_DEFAULT) -> float:
    """(식 6-2) β = US.BETA (아래 초음파) | USU.BETA (위 초음파) | ½·TOF.FOV.v/8 (ToF 존 하나). 반각 [rad]."""
    if channel == "us":
        return P.US_BETA_SI
    if channel == "usu":
        return P.USU_BETA_SI
    if channel == "tof":
        return P.TOF_FOV_V_SI / (2 * TOF_GRID)
    raise ValueError(channel)


def half_width(r: float, sin_eps: float, beta_: float, sigma_theta: float) -> float:
    """(식 6-2) w = w_beam + 2·r·σ_θ,  w_beam = r·sin(β)·cos ε.
    ε = 광선 앙각(아래 채널은 −α). 여기서는 지면 평면 기준 sin ε = n·u로 받는다(아래 채널에서 sin ε = −sin α).
    cos ε = sqrt(1 − sin²ε) (ε ∈ [−90°, 90°])."""
    cos_eps = math.sqrt(max(0.0, 1.0 - sin_eps * sin_eps))
    return r * math.sin(beta_) * cos_eps + 2.0 * r * sigma_theta


def sample_positive(tok: Token, channel: str, sigma_theta: float, cold: bool = False, asc: bool = False,
                    P: Params = P_DEFAULT) -> bool:
    """(식 6-1) 양성 ⇔ 분류 = NEAR ∧ x ≤ x_max(채널) ∧ [z − w, z + w] ∩ [z_lo, z_hi] ≠ ∅.
    z_lo, z_hi = F1.BAND. σ_θ는 그 채널이 기대는 추정기의 값(위 초음파는 ToF 추정기, §6.1).
    cold: 추정기 COLD면 대역 조건을 빼고 NEAR ∧ x ≤ x_max만(로직 §2.2). `[해석]` 문구대로 ASC 제외도 하지 않는다.
    asc: ToF 존의 열이 tof_cols에서 ASC(지면과 이어진 상승 구조)면 양성에서 뺀다(FR-F4-02). ToF에만 의미가 있다."""
    if tok.cls != Cls.NEAR:
        return False
    if tok.x > x_max(channel, P):
        return False
    if cold:
        return True
    if channel == "tof" and asc:
        return False
    w = half_width(tok.r, tok.sin_eps, beta(channel, P), sigma_theta)
    return tok.z - w <= P.F1_BAND_Z_HI_SI and tok.z + w >= P.F1_BAND_Z_LO_SI


def t_hold(walk: bool, T_sw: float | None, P: Params = P_DEFAULT) -> float:
    """(식 6-3) T_hold = clamp(walk_factor·T̂_sw, walk_min, walk_max)  (WALK, T̂_sw 유효)
                     = still                                        (STOP, 또는 T̂_sw 없음).  상수 F1.HOLD."""
    if not walk or T_sw is None:
        return P.F1_HOLD_STILL_SI
    return min(max(P.F1_HOLD_WALK_FACTOR_SI * T_sw, P.F1_HOLD_WALK_MIN_SI), P.F1_HOLD_WALK_MAX_SI)


def t_hold_up(T_hold: float, x_last_up: float, P: Params = P_DEFAULT) -> float:
    """(식 6-3a) T_hold,up = max(T_hold, x_last,up / F1.HOLD_UP.v_min)."""
    return max(T_hold, x_last_up / P.F1_HOLD_UP_V_MIN_SI)


class F1Hold:
    """채널별 유지(§6.1 "CLEAR 조건은 t − t_last > T_hold를 채널별로 본다").
    경보 켜짐 ⇔ 어느 채널이든 t − t_last,ch ≤ 그 채널의 유지 시간. 아래 초음파·ToF는 T_hold, 위 초음파는 T_hold,up.
    x_alarm (식 6-3) = min{ x : t − T_hold,ch ≤ t_양성 ≤ t } 를 채널마다 자기 유지 시간으로 본 뒤 최솟값.
    `[임시: 식 6-3·6-3a 결합 해석]` 명세는 x_alarm의 창을 T_hold 하나로 적었고, 6-3a로 위 채널만 경보가 남은 구간에서는
    그 창이 비어 x_alarm이 정의되지 않는다. 그래서 채널마다 자기 유지 창을 썼다. 원본 대조 필요."""

    def __init__(self, P: Params = P_DEFAULT):
        if P.F1_US_VOTE_ENABLED:
            raise NotImplementedError("F1.US_VOTE: 다수결은 [미결]이라 기준 구현에 없다")
        self.P = P
        self.t_last = {ch: None for ch in CHANNELS}
        self.x_last_up: float | None = None
        self.hist = {ch: deque() for ch in CHANNELS}
        # 이력 보존 한도: 어떤 T̂_sw에서도 유지 시간이 이보다 길 수 없다
        base = max(P.F1_HOLD_WALK_MAX_SI, P.F1_HOLD_STILL_SI)
        self._keep = {"us": base, "tof": base, "usu": t_hold_up(base, P.USU_X_MAX_SI, P)}

    def positive(self, channel: str, t: float, x: float) -> None:
        """양성 표본(시각 t, 수평거리 x)."""
        self.t_last[channel] = t
        if channel == "usu":
            self.x_last_up = x
        h = self.hist[channel]
        h.append((t, x))
        while h and h[0][0] < t - self._keep[channel]:
            h.popleft()

    def holds(self, walk: bool, T_sw: float | None) -> dict:
        T = t_hold(walk, T_sw, self.P)
        up = T if self.x_last_up is None else t_hold_up(T, self.x_last_up, self.P)
        return {"us": T, "tof": T, "usu": up}

    def active(self, t: float, walk: bool, T_sw: float | None) -> bool:
        hold = self.holds(walk, T_sw)
        return any(self.t_last[ch] is not None and t - self.t_last[ch] <= hold[ch] for ch in CHANNELS)

    def x_alarm(self, t: float, walk: bool, T_sw: float | None) -> float | None:
        hold = self.holds(walk, T_sw)
        xs = [x for ch in CHANNELS for (tp, x) in self.hist[ch] if t - hold[ch] <= tp <= t]
        return min(xs) if xs else None

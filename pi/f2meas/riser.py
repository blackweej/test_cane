"""단별 출력 (명세 §11 라, 최종 v3 §5.2.4). 균일성 판정은 하지 않는다(Pico f3_coord 몫).

공통 단높이·단너비 모델로 값을 거르지 않는다(I14). 단은 각자 독립으로 나간다.
"""
from __future__ import annotations

import enum
import math
from dataclasses import dataclass
from typing import TYPE_CHECKING

from .params import Params

if TYPE_CHECKING:
    from .stereo import Point


class Flag(enum.IntFlag):
    """RESULT v3 단별 플래그 (contract/golden_vectors.json uart.result_v3). 선언 순서가 비트 순서다."""
    EDGE_MIX = enum.auto()
    GAP2 = enum.auto()
    FAR = enum.auto()
    FIRST_FROM_IMU = enum.auto()


class Status(enum.IntEnum):
    """RESULT 상태 (명세 §9.2)."""
    OK = 0
    AMBIGUOUS = enum.auto()
    FEW_BACK = enum.auto()
    FEW_FWD = enum.auto()
    NO_STAIR = enum.auto()
    MOTION = enum.auto()
    CAM_ERR = enum.auto()
    OFF_AXIS = enum.auto()


NOSING = "nosing"
FLOOR_LINE = "floor_line"
FLOOR_IMU = "floor_imu"


@dataclass(frozen=True)
class Edge:
    """가설이 고른 가장자리 하나. gap_before: 앞 가장자리와 두 단 건너뛰기로 이어졌다."""
    point: Point
    kind: str = NOSING
    gap_before: bool = False


@dataclass(frozen=True)
class Step:
    h: float        # m, 노징에서 노징까지 연직 거리
    w: float        # m
    sigma_h: float  # m
    flags: Flag


def _quad(a, cov, b) -> float:
    """aᵀ C b, a·b는 2-벡터, C는 2×2."""
    return sum(a[i] * cov[i][j] * b[j] for i in range(len(a)) for j in range(len(b)))


def sigma_h(lo: Point, hi: Point, common_cov) -> float:
    """σ_hk² = Σ_zz(k) + Σ_zz(k−1) − 2 Cov(z_k, z_{k−1}).

    common_cov는 (β_U, β_L)에 공통으로 더해지는 오차의 2×2 공분산이다. 같은 외부 파라미터를 공유해서 생기며 값은
    calib이 준다. 선마다의 측정 오차는 서로 독립이라 Cov에 들어가지 않는다.
    """
    v_lo = lo.cov_zz + _quad(lo.jz, common_cov, lo.jz)
    v_hi = hi.cov_zz + _quad(hi.jz, common_cov, hi.jz)
    cov = _quad(hi.jz, common_cov, lo.jz)
    return math.sqrt(max(v_hi + v_lo - cov - cov, 0))


def steps(edges, s: int, params: Params, common_cov) -> list[Step]:
    """h_k = s(z_k − z_{k−1}), w_k = x_k − x_{k−1}. x ≤ NOS.XREP인 노징까지만 보고한다.

    edges는 앞에서 뒤 순서, s는 방향(+1 상승, −1 하강).
    """
    x_rep = params.si("NOS.XREP")
    sig_max = params.si("NOS.SIG_MAX")
    out = []
    for lo, hi in zip(edges, edges[1:]):
        if hi.point.x > x_rep:
            break
        sig = sigma_h(lo.point, hi.point, common_cov)
        flags = Flag(0)
        if lo.kind == FLOOR_IMU:
            flags |= Flag.FIRST_FROM_IMU
        elif lo.kind != hi.kind:
            flags |= Flag.EDGE_MIX
        if hi.gap_before:
            flags |= Flag.GAP2
        if sig > sig_max:
            flags |= Flag.FAR
        out.append(Step(h=s * (hi.point.z - lo.point.z), w=hi.point.x - lo.point.x, sigma_h=sig, flags=flags))
    return out


def few_status(x_nearest: float | None, params: Params) -> Status:
    """노징 2개 미만일 때의 상태. x_nearest는 찾은 노징의 x, 없으면 None.

    범위(NOS.MEAS_RANGE) 밖이면 앞뒤를 안내한다. 범위 안의 노징 1개는 AMBIGUOUS, 0개는 NO_STAIR다
    (2026-11-05 사용자 결정, 명세 §13 #46). 어느 쪽도 단별 값을 내지 않는다(I15).
    """
    if x_nearest is None:
        return Status.NO_STAIR
    if x_nearest < params.si("NOS.MEAS_RANGE", "min"):
        return Status.FEW_BACK
    if x_nearest > params.si("NOS.MEAS_RANGE", "max"):
        return Status.FEW_FWD
    return Status.AMBIGUOUS

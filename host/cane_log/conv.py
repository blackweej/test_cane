"""물리값 → 정수 필드 변환 (명세 §9 머리말 "물리값 → 정수 필드 반올림").

- 배율 곱은 float32로 한다. 두 float32의 곱은 double에서 정확하므로 f32(a*b)가 C의 float 곱과 비트 단위로 같다.
- 반올림은 가장 가까운 정수, 딱 중간이면 0에서 먼 쪽(C lroundf). round()는 짝수 쪽이라 쓰지 않는다.
- 범위를 넘으면 끝값에 고정하고 Saturation.count를 올린다(넘어가 돌지 않게).
"""
from __future__ import annotations

import math
import struct


def f32(x: float) -> float:
    return struct.unpack("<f", struct.pack("<f", x))[0]


def f32_bits(x: float) -> int:
    return struct.unpack("<I", struct.pack("<f", x))[0]


def f32_from_bits(b: int) -> float:
    return struct.unpack("<f", struct.pack("<I", b))[0]


def f32_mul(a: float, b: float) -> float:
    return f32(f32(a) * f32(b))


def round_half_away(x: float) -> int:
    """lroundf와 같다. floor(|x| + 0.5)는 0.49999999999999994에서 덧셈 반올림으로 1이 되어 틀리므로
    정수부를 떼고 소수부(정확히 계산된다)를 0.5와 비교한다."""
    a = abs(x)
    r = math.floor(a)
    if a - r >= 0.5:
        r += 1
    return int(math.copysign(r, x))


class Saturation:
    """끝값 고정 횟수. 호출자가 지표로 쓴다."""

    def __init__(self):
        self.count = 0


def scale_round_sat(x: float, scale: float, lo: int, hi: int, sat: Saturation | None = None) -> int:
    """round(f32(x)·f32(scale))를 [lo, hi]로 고정. x는 유한해야 한다(무효값 처리는 호출자 몫)."""
    if not math.isfinite(x):
        raise ValueError("유한하지 않은 값은 호출자가 무효 코드로 바꿔야 한다")
    r = round_half_away(f32_mul(x, scale))
    if r < lo or r > hi:
        if sat is not None:
            sat.count += 1
        r = lo if r < lo else hi
    return r

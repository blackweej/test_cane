"""쿼터니언·광선 (명세 §2.1, §3.3 4단계). float64.

규약: q = (w, x, y, z)는 {B} → {W}. v_W = q ⊗ v_B ⊗ q*. 각속도는 오른쪽 곱, 중력 재정렬 q_C는 왼쪽 곱(§2.1).
"""
from __future__ import annotations

import numpy as np

E_Z = np.array([0.0, 0.0, 1.0])


def q_mul(a, b) -> np.ndarray:
    """해밀턴 곱 a ⊗ b."""
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return np.array([
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    ])


def q_conj(q) -> np.ndarray:
    return np.array([q[0], -q[1], -q[2], -q[3]])


def q_normalize(q) -> np.ndarray:
    q = np.asarray(q, dtype=float)
    return q / np.linalg.norm(q)


def q_rotate(q, v) -> np.ndarray:
    """v' = q ⊗ (0, v) ⊗ q*."""
    p = np.concatenate(([0.0], np.asarray(v, dtype=float)))
    return q_mul(q_mul(q, p), q_conj(q))[1:]


def q_to_R(q) -> np.ndarray:
    """R(q): q_rotate(q, v) == R(q) @ v (단위 q)."""
    w, x, y, z = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


def q_from_axis_angle(axis, angle) -> np.ndarray:
    a = np.asarray(axis, dtype=float)
    a = a / np.linalg.norm(a)
    return np.concatenate(([np.cos(angle / 2)], np.sin(angle / 2) * a))


def angle_between(a, b) -> float:
    """두 벡터 사이 각. acos가 아니라 atan2(‖a×b‖, a·b) (§3.4)."""
    return float(np.arctan2(np.linalg.norm(np.cross(a, b)), np.dot(a, b)))


def unit(v) -> np.ndarray:
    v = np.asarray(v, dtype=float)
    return v / np.linalg.norm(v)


def ray_world(q, e_body, t_body):
    """§3.3 4단계: u = q ⊗ e ⊗ q*, t = q ⊗ t_body ⊗ q*. e_body는 단위로 맞춘다(레지스트리 값은 반올림돼 있다)."""
    return q_rotate(q, np.asarray(t_body, dtype=float)), q_rotate(q, unit(e_body))

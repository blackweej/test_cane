"""카메라 보정 (명세 §11 calib.py). 선행, 실기 미검증.

내부 파라미터(K), 왜곡, 위↔아래 외부 파라미터, 중력 방향, calib_id.
왜곡은 영상이 아니라 에지 좌표에만 푼다(§11 나 1): normalize()가 픽셀 → 정규화 좌표를 바꿀 때 푼다.
아직 없는 것: 공통 모드 공분산(외부 보정 오차가 β_U·β_L에 함께 주는 오차, 식이 명세에 없어 0으로 둔다),
부팅 때 공유 ψ 잔차로 위·아래 상대 각도 점검, 카메라 ↔ 몸체(MNT.CAM_POSE).

보정 파일(calib.json)은 pi/bench/calibrate.py가 OpenCV 체커보드 보정으로 만든다.
  R_LU, T_LU: cv2.stereoCalibrate(위 = 카메라 1, 아래 = 카메라 2)의 R, T. X_L = R_LU X_U + T_LU (m).
  gravity_u: 위 카메라 좌표의 중력(아래쪽) 단위 벡터. 바닥에 눕힌 체커보드의 법선에서 얻는다.
카메라 좌표는 OpenCV 관례(x 오른쪽, y 아래, z 광축).
"""
from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np

E_Z = np.array([0.0, 0.0, 1.0])


@dataclass(frozen=True)
class Intrinsics:
    f_px: float     # 전체 해상도 초점거리(x). fy가 없으면 y도 같다
    cx: float
    cy: float
    fy: float | None = None
    dist: tuple | None = None   # OpenCV 왜곡 계수(k1, k2, p1, p2, k3 …)

    def matrix(self) -> np.ndarray:
        fy = self.f_px if self.fy is None else self.fy
        return np.array([[self.f_px, 0.0, self.cx], [0.0, fy, self.cy], [0.0, 0.0, 1.0]])

    def normalize(self, px):
        """전체 해상도 픽셀 → 정규화 영상 좌표(왜곡을 푼 것). px는 (N, 2) 배열."""
        p = np.asarray(px, dtype=float)
        if self.dist is None and self.fy is None:
            return np.column_stack([(p[:, 0] - self.cx) / self.f_px, (p[:, 1] - self.cy) / self.f_px])
        if len(p) == 0:
            return p.copy()
        dist = np.zeros(0) if self.dist is None else np.asarray(self.dist, dtype=float)
        return cv2.undistortPoints(p.reshape(-1, 1, p.shape[1]), self.matrix(), dist).reshape(-1, p.shape[1])


def _intr(d: dict) -> Intrinsics:
    k = np.asarray(d["K"], dtype=float)
    return Intrinsics(float(k[0, 0]), float(k[0, -1]), float(k[1, -1]), float(k[1, 1]),
                      tuple(float(x) for x in np.ravel(d["dist"])))


@dataclass(frozen=True)
class Calib:
    calib_id: int
    upper: Intrinsics
    lower: Intrinsics
    r_lu: np.ndarray
    t_lu: np.ndarray
    gravity_u: np.ndarray
    raw: dict

    def rotations(self):
        """(R_cU, R_cL): 카메라 → 세계 회전. 세계 +z 위, +y는 위 카메라 광축의 수평 사영(앞), x = y × z."""
        r_u = world_from_gravity(self.gravity_u)
        return r_u, r_u @ self.r_lu.T

    def lower_offset_world(self) -> np.ndarray:
        """위 카메라 중심 → 아래 카메라 중심, 세계 좌표(m). 아래 중심은 위 좌표에서 −R_LUᵀ T_LU."""
        r_u = world_from_gravity(self.gravity_u)
        return r_u @ (-self.r_lu.T @ self.t_lu)


def world_from_gravity(g_cam) -> np.ndarray:
    """중력(아래쪽) 방향 g_cam(카메라 좌표) → 카메라 → 세계 회전 R_c.

    세계 축을 카메라 좌표로: e_z = −ĝ, e_y = 광축(0, 0, 1)의 수평 사영, e_x = e_y × e_z. R_c의 행이 이 세 축이다.
    """
    up = -np.asarray(g_cam, dtype=float)
    up = up / np.linalg.norm(up)
    fwd = E_Z - (E_Z @ up) * up
    n = np.linalg.norm(fwd)
    if n == 0:
        raise ValueError("광축이 연직이라 앞쪽을 정할 수 없다")
    fwd = fwd / n
    return np.vstack([np.cross(fwd, up), fwd, up])


def load(path) -> Calib:
    doc = json.loads(Path(path).read_text(encoding="utf-8"))
    return Calib(int(doc["calib_id"]), _intr(doc["upper"]), _intr(doc["lower"]),
                 np.asarray(doc["R_LU"], dtype=float), np.ravel(np.asarray(doc["T_LU"], dtype=float)),
                 np.asarray(doc["gravity_u"], dtype=float), doc)

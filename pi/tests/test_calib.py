"""calib: 왜곡을 에지 좌표에만 푸는 정규화, 중력 → R_c, 위·아래 외부 파라미터. 선행, 실기 미검증."""
import json
import math

import cv2
import numpy as np
import pytest

from f2meas import calib
from f2meas.calib import Intrinsics, world_from_gravity

PX = np.array([[10.0, 20.0], [800.5, 600.25], [1639.0, 1231.0]])


def test_no_distortion_path_is_unchanged():
    """왜곡이 없으면 지금까지와 같은 식(합성 시험이 이 경로를 쓴다)."""
    i = Intrinsics(1357.0, 819.5, 615.5)
    got = i.normalize(PX)
    assert np.array_equal(got, np.column_stack([(PX[:, 0] - 819.5) / 1357.0, (PX[:, 1] - 615.5) / 1357.0]))


def test_zero_distortion_matches_pinhole():
    i = Intrinsics(1357.0, 819.5, 615.5, 1357.0, (0.0, 0.0, 0.0, 0.0, 0.0))
    assert i.normalize(PX) == pytest.approx(Intrinsics(1357.0, 819.5, 615.5).normalize(PX), abs=1e-12)


def test_distortion_is_undone():
    """알려진 왜곡으로 투영한 점을 normalize가 원래 정규화 좌표로 되돌린다."""
    k = np.array([[1357.0, 0, 819.5], [0, 1360.0, 615.5], [0, 0, 1]])
    dist = np.array([-0.12, 0.05, 0.001, -0.0005, 0.0])
    truth = np.array([[-0.5, -0.4], [0.0, 0.0], [0.3, 0.2], [0.55, 0.42]])
    pts = cv2.projectPoints(np.column_stack([truth, np.ones(len(truth))]), np.zeros(3), np.zeros(3), k, dist)[0]
    i = Intrinsics(1357.0, 819.5, 615.5, 1360.0, tuple(dist))
    assert i.normalize(pts.reshape(-1, 2)) == pytest.approx(truth, abs=1e-6)
    assert i.normalize(np.zeros((0, 2))).shape == (0, 2)


def test_world_from_gravity_level_camera():
    r = world_from_gravity([0.0, 1.0, 0.0])         # 수평 카메라: 아래 = +y
    assert r @ np.array([0.0, 0.0, 1.0]) == pytest.approx([0.0, 1.0, 0.0])     # 광축 = 앞
    assert r @ np.array([1.0, 0.0, 0.0]) == pytest.approx([1.0, 0.0, 0.0])     # 오른쪽 = 세계 x
    assert r @ np.array([0.0, -1.0, 0.0]) == pytest.approx([0.0, 0.0, 1.0])    # 영상 위 = 세계 위


def test_world_from_gravity_matches_synthetic_tilt():
    """합성 시험(test_nosing_image.cam_rot)의 하향 기울기와 같은 회전."""
    tilt = math.radians(45)
    g = [0.0, math.cos(tilt), math.sin(tilt)]
    r = world_from_gravity(g)
    fwd = np.array([0.0, math.cos(tilt), -math.sin(tilt)])
    assert r @ np.array([0.0, 0.0, 1.0]) == pytest.approx(fwd)
    assert np.linalg.det(r) == pytest.approx(1.0)
    with pytest.raises(ValueError):
        world_from_gravity([0.0, 0.0, 1.0])


def test_load_and_lower_camera_pose(tmp_path):
    """아래 카메라가 위 카메라 0.40 m 아래, 15° 덜 숙였을 때."""
    tu, tl = math.radians(45), math.radians(30)
    r_u = world_from_gravity([0.0, math.cos(tu), math.sin(tu)])
    r_l = world_from_gravity([0.0, math.cos(tl), math.sin(tl)])
    c_l = np.array([0.0, 0.0, -0.40])               # 세계, 위 카메라 기준
    r_lu = r_l.T @ r_u                              # X_L = R_LU X_U + T
    t_lu = -r_l.T @ c_l
    k = [[1357.0, 0, 819.5], [0, 1357.0, 615.5], [0, 0, 1]]
    doc = {"calib_id": 3, "upper": {"K": k, "dist": [0] * 5}, "lower": {"K": k, "dist": [0] * 5},
           "R_LU": r_lu.tolist(), "T_LU": t_lu.tolist(), "gravity_u": [0.0, math.cos(tu), math.sin(tu)]}
    (tmp_path / "calib.json").write_text(json.dumps(doc), encoding="utf-8")
    c = calib.load(tmp_path / "calib.json")
    assert c.calib_id == 3 and c.upper.f_px == 1357.0
    ru, rl = c.rotations()
    assert ru == pytest.approx(r_u) and rl == pytest.approx(r_l)
    assert c.lower_offset_world() == pytest.approx(c_l)

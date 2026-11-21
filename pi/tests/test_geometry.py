"""§11 가·라: 정답을 아는 합성 계단으로 식 11-1, 11-2, h_k, σ_hk를 시험한다. 선행, 실기 미검증."""
import math

import numpy as np
import pytest

from f2meas import params as fparams
from f2meas.riser import FLOOR_IMU, FLOOR_LINE, Edge, Flag, Status, few_status, sigma_h, steps
from f2meas.stereo import Ray, line_beta, section_ex, triangulate

PRM = fparams.load()
H_U, H_L = PRM.si("CAM.H_U"), PRM.si("CAM.H_L")
ZERO = ((0.0, 0.0), (0.0, 0.0))


def rot_cam(tilt, d):
    """카메라→세계 회전. 카메라 축: x 오른쪽, y 아래, z 앞. 앞쪽 e_x로 tilt만큼 숙였다."""
    ex = section_ex(d)
    fwd = math.cos(tilt) * ex - math.sin(tilt) * np.array([0, 0, 1.0])
    right = -np.asarray(d, dtype=float)
    down = np.cross(fwd, right)
    return np.column_stack([right, down, fwd])


def image_line(r_c, centre, x, z, d):
    """단면 (x, z)에 있는 d 방향 노징의 정규화 영상 선."""
    ex = section_ex(d)
    base = x * ex + z * np.array([0, 0, 1.0])
    pts = [r_c.T @ (base + t * np.asarray(d) - centre) for t in (-0.4, 0.5)]
    return np.cross(pts[0] / pts[0][2], pts[1] / pts[1][2])


@pytest.mark.parametrize("yaw", [0.0, 0.3, -0.5, 2.0])
@pytest.mark.parametrize("x,z", [(1.0, 0.17), (1.3, 0.34), (1.56, 0.51), (0.9, -0.2)])
def test_line_to_point_recovers_nosing(yaw, x, z):
    d = np.array([math.cos(yaw), math.sin(yaw), 0.0])
    ex = section_ex(d)
    x_c = 0.05
    c_u = x_c * ex + np.array([0, 0, H_U])
    c_l = x_c * ex + np.array([0, 0, H_L])
    r_u = rot_cam(PRM.si("CAM.TILT_U"), d)
    r_l = rot_cam(PRM.si("CAM.TILT_L"), d)
    b_u = line_beta(image_line(r_u, c_u, x, z, d), r_u, d)
    b_l = line_beta(image_line(r_l, c_l, x, z, d), r_l, d)
    assert b_u == pytest.approx(math.atan2(H_U - z, x - x_c), abs=1e-9)
    p = triangulate(Ray(x_c, H_U, b_u, 1e-4), Ray(x_c, H_L, b_l, 1e-4))
    assert (p.x, p.z) == pytest.approx((x, z), abs=1e-9)


def test_parallel_rays_have_no_point():
    assert triangulate(Ray(0, H_U, 0.3, 1e-4), Ray(0, H_L, 0.3, 1e-4)) is None


def test_covariance_matches_monte_carlo():
    rng = np.random.default_rng(1)
    x, z, s_u, s_l = 1.2, 0.3, 2e-4, 3e-4
    b_u, b_l = math.atan2(H_U - z, x), math.atan2(H_L - z, x)
    p = triangulate(Ray(0, H_U, b_u, s_u), Ray(0, H_L, b_l, s_l))
    n = 40000
    xs, zs = [], []
    for e_u, e_l in zip(rng.normal(0, s_u, n), rng.normal(0, s_l, n)):
        q = triangulate(Ray(0, H_U, b_u + e_u, s_u), Ray(0, H_L, b_l + e_l, s_l))
        xs.append(q.x)
        zs.append(q.z)
    c = np.cov(xs, zs)
    assert c[0, 0] == pytest.approx(p.cov_xx, rel=0.05)
    assert c[1, 1] == pytest.approx(p.cov_zz, rel=0.05)
    assert c[0, 1] == pytest.approx(p.cov_xz, rel=0.05)


def nosing(x, z, sig=1e-4):
    return triangulate(Ray(0, H_U, math.atan2(H_U - z, x), sig), Ray(0, H_L, math.atan2(H_L - z, x), sig))


def test_steps_values_and_direction():
    e = [Edge(nosing(1.0, 0.17)), Edge(nosing(1.28, 0.34)), Edge(nosing(1.56, 0.51))]
    up = steps(e, +1, PRM, ZERO)
    assert [round(s.h, 6) for s in up] == [0.17, 0.17]
    assert [round(s.w, 6) for s in up] == [0.28, 0.28]
    assert all(s.flags == Flag(0) for s in up)
    assert steps(e, -1, PRM, ZERO)[0].h == pytest.approx(-0.17)


def test_common_mode_cancels_in_height():
    """같은 외부 파라미터 오차는 이웃 노징에 비슷하게 들어가 h에서 줄어든다. Cov 항을 빼면 더 크게 나온다."""
    lo, hi = nosing(1.0, 0.17), nosing(1.28, 0.34)
    c = ((1e-6, 0.0), (0.0, 1e-6))
    with_cov = sigma_h(lo, hi, c)
    v = lo.cov_zz + hi.cov_zz + sum(j ** 2 * 1e-6 for j in lo.jz) + sum(j ** 2 * 1e-6 for j in hi.jz)
    assert with_cov < math.sqrt(v)


def test_i14_odd_step_survives():
    """I14: 20 mm 다른 단 하나가 공통 모델로 지워지지 않고 그대로 나간다."""
    zs = [0.17, 0.34, 0.53, 0.70]
    e = [Edge(nosing(1.0 + 0.28 * i, z)) for i, z in enumerate(zs)]
    h = [s.h for s in steps(e, +1, PRM, ZERO)]
    assert h == pytest.approx([0.17, 0.19, 0.17])


def test_xrep_limits_report():
    e = [Edge(nosing(1.9, 0.17)), Edge(nosing(2.15, 0.34)), Edge(nosing(2.4, 0.51))]
    assert len(steps(e, +1, PRM, ZERO)) == 1


def test_flags():
    far = nosing(1.28, 0.34, sig=5e-3)
    assert Flag.FAR in steps([Edge(nosing(1.0, 0.17)), Edge(far)], +1, PRM, ZERO)[0].flags
    mix = steps([Edge(nosing(1.0, 0.0), FLOOR_LINE), Edge(nosing(1.0, 0.17))], +1, PRM, ZERO)[0]
    assert mix.flags == Flag.EDGE_MIX
    imu = steps([Edge(nosing(1.0, 0.0), FLOOR_IMU), Edge(nosing(1.0, 0.17))], +1, PRM, ZERO)[0]
    assert imu.flags == Flag.FIRST_FROM_IMU
    gap = steps([Edge(nosing(1.0, 0.17)), Edge(nosing(1.56, 0.51), gap_before=True)], +1, PRM, ZERO)[0]
    assert gap.flags == Flag.GAP2


def test_flag_and_status_codes_match_contract():
    assert [int(f) for f in (Flag.EDGE_MIX, Flag.GAP2, Flag.FAR, Flag.FIRST_FROM_IMU)] == [1, 2, 4, 8]
    assert [int(s) for s in Status] == list(range(8))


def test_few_status():
    assert few_status(0.3, PRM) == Status.FEW_BACK
    assert few_status(1.5, PRM) == Status.FEW_FWD
    assert few_status(None, PRM) == Status.NO_STAIR
    assert few_status(0.8, PRM) == Status.AMBIGUOUS

"""v0.1 §3.4 선 정밀화: 정답을 아는 합성 에지점으로 시험한다. 선행, 실기 미검증."""
import math

import numpy as np
import pytest
from scipy.special import erf

from f2meas import params as fparams
from f2meas.nosing import point_betas, refine_line, subpixel_edge, tukey_beta, vp_deviation
from f2meas.stereo import section_ex
from test_geometry import rot_cam

PRM = fparams.load()
YAW = 0.2
D = np.array([math.cos(YAW), math.sin(YAW), 0.0])
R_C = rot_cam(math.radians(30), D)
BETA = math.radians(35)
RNG_NOISE = 2e-4    # 정규화 좌표, 전체 해상도에서 약 0.5 px


def line_points(n=120, beta=BETA, d=D, r_c=R_C):
    """β인 평면 위의 영상 점들: 광선 cos β e_x − sin β e_z + t·d."""
    ex = section_ex(d)
    base = math.cos(beta) * ex - math.sin(beta) * np.array([0, 0, 1.0])
    pts = []
    for t in np.linspace(-0.4, 0.4, n):
        c = r_c.T @ (base + t * np.asarray(d))
        pts.append(c[:2] / c[2])
    return np.array(pts)


def test_point_betas_exact():
    assert point_betas(line_points(), R_C, D) == pytest.approx(BETA, abs=1e-12)


def test_refine_recovers_beta_and_sigma():
    rng = np.random.default_rng(0)
    est, sig = [], []
    for _ in range(400):
        f = refine_line(line_points() + rng.normal(0, RNG_NOISE, (120, 2)), R_C, D, PRM)
        est.append(f.beta)
        sig.append(f.sigma)
    assert np.mean(est) == pytest.approx(BETA, abs=1e-5)
    assert np.mean(sig) == pytest.approx(np.std(est), rel=0.2)


def test_outliers_do_not_move_beta():
    rng = np.random.default_rng(1)
    uv = line_points() + rng.normal(0, RNG_NOISE, (120, 2))
    plain = float(np.mean(point_betas(uv, R_C, D)))
    idx = rng.choice(120, 18, replace=False)
    uv[idx, 1] += 0.03
    robust = tukey_beta(point_betas(uv, R_C, D), PRM)[0]
    biased = float(np.mean(point_betas(uv, R_C, D)))
    assert abs(robust - plain) < 1e-4 < abs(biased - plain)


def test_exact_points_give_zero_sigma():
    assert tukey_beta(point_betas(line_points(), R_C, D), PRM)[1] == pytest.approx(0, abs=1e-9)


def test_non_horizontal_line_rejected():
    other = np.array([math.cos(YAW + 0.2), math.sin(YAW + 0.2), 0.0])
    uv = line_points(d=other)
    assert vp_deviation(uv, R_C, D) > PRM.si("NOS.VP_TOL")
    assert refine_line(uv, R_C, D, PRM) is None


def test_true_line_has_no_vp_deviation():
    assert vp_deviation(line_points(), R_C, D) == pytest.approx(0, abs=1e-9)


@pytest.mark.parametrize("shift", [-3.3, -1.0, 0.0, 0.4, 2.7])
def test_subpixel_edge(shift):
    half, sigma = PRM.raw("NOS.PROFILE", "half"), PRM.raw("NOS.PROFILE", "sigma")
    x = np.arange(-half, half + 1, dtype=float)
    profile = 50 + 100 * (1 + erf((x - shift) / 1.5)) / 2
    assert subpixel_edge(profile, sigma, half) == pytest.approx(shift, abs=0.1)


def test_edge_at_profile_end_is_none():
    half, sigma = PRM.raw("NOS.PROFILE", "half"), PRM.raw("NOS.PROFILE", "sigma")
    profile = np.ones(2 * half + 1)
    profile[0] = 0.0    # 에지가 첫 표본에 걸린다
    assert subpixel_edge(profile, sigma, half) is None

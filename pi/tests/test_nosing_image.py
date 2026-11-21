"""§11 나 영상 단계와 입력부터 끝까지: 정답을 아는 합성 계단 영상으로 시험한다. 선행, 실기 미검증.

단순 렌더링이고 Blender N1이 아니다. 어떤 단계의 통과도 아니다. 해상도는 시험 시간 때문에 절반(f = CAM.F_PX / 2)이다.
"""
import math

import cv2
import numpy as np
import pytest

from f2meas import params as fparams
from f2meas.calib import Intrinsics
from f2meas.nosing import (beta_histogram, detect, detect_edges, histogram_peaks, longest_run, make_view, stair_direction,
                           vote_psi)
from f2meas.riser import FLOOR_IMU, NOSING, Status, steps
from f2meas.stereo import E_Z, Camera, Floor, section_ex, solve

PRM = fparams.load()
W, H = 1640, 1232
INTR = Intrinsics(PRM.raw("CAM.F_PX") / 2, (W - 1) / 2, (H - 1) / 2)
FWD = np.array([0.0, 1.0, 0.0])
ZERO = ((0.0, 0.0), (0.0, 0.0))
OVER = PRM.si("NOS.OVERHANG")


def cam_rot(tilt):
    fwd = math.cos(tilt) * FWD - math.sin(tilt) * E_Z
    right = np.cross(FWD, E_Z)
    return np.column_stack([right, np.cross(fwd, right), fwd])


R_U, R_L = cam_rot(PRM.si("CAM.TILT_U")), cam_rot(PRM.si("CAM.TILT_L"))
HALF = PRM.si("CAM.VFOV") / 2
CAM_U = Camera(0.0, PRM.si("CAM.H_U"), PRM.si("CAM.TILT_U") - HALF, PRM.si("CAM.TILT_U") + HALF)
CAM_L = Camera(0.0, PRM.si("CAM.H_L"), PRM.si("CAM.TILT_L") - HALF, PRM.si("CAM.TILT_L") + HALF)


def stair(dist, rises, tread=0.28):
    z = np.cumsum(rises)
    return [(dist + k * tread, float(z[k])) for k in range(len(rises))]


def render(r_c, cam_z, d, nos, rises, seed, half_width=0.6, noise=2.0):
    """상승 계단. 밝기: 바닥 120, 챌면 60, 디딤판 170, 계단 밖 벽 90. 모든 경계는 단면 β의 함수다."""
    v, u = np.indices((H, W), dtype=np.float64)
    wc = np.stack([(u - INTR.cx) / INTR.f_px, (v - INTR.cy) / INTR.f_px, np.ones_like(u)], axis=-1)
    w = wc @ r_c.T
    ex = section_ex(d)
    sx, sz, sd = w @ ex, w @ E_Z, w @ d
    beta = np.arctan2(-sz, sx)
    bounds, shades = [], [120.0]
    prev_z = 0.0
    for (x, z), rise in zip(nos, rises):
        bounds += [math.atan2(cam_z - prev_z, x + OVER), math.atan2(cam_z - z, x)]
        shades += [60.0, 170.0]
        prev_z = z
    edges = -np.array(bounds)       # 가까운 쪽이 β가 크다
    img = np.array(shades)[np.searchsorted(edges, -beta)]
    rng_d = sd / np.hypot(sx, sz)
    # 계단 폭 밖: 대략 1.5 m 거리 기준의 좌우 범위
    img = np.where(np.abs(rng_d) * 1.5 > half_width, 90.0, img)
    img = cv2.GaussianBlur(img.astype(np.float32), (0, 0), 1.0)
    return img + np.random.default_rng(seed).normal(0, noise, img.shape).astype(np.float32)


def pair_images(dist, rises, psi=0.0, seed=0):
    d = stair_direction(psi, FWD)
    nos = stair(dist, rises)
    return nos, d, render(R_U, CAM_U.z0, d, nos, rises, seed), render(R_L, CAM_L.z0, d, nos, rises, seed + 1)


@pytest.fixture(scope="module")
def flat():
    nos, d, iu, il = pair_images(1.0, [0.17] * 6)
    return nos, d, detect(iu, il, R_U, R_L, INTR, INTR, FWD, PRM)


def test_stair_direction_convention():
    assert stair_direction(0.0, FWD) == pytest.approx(np.array([1.0, 0.0, 0.0]))
    d = stair_direction(math.radians(90), FWD)
    assert d == pytest.approx(np.array([0.0, -1.0, 0.0]))      # 위에서 볼 때 시계방향


def test_edges_lie_on_true_lines():
    nos, d, iu, _ = pair_images(1.0, [0.17] * 6)
    e = detect_edges(iu, PRM)
    assert len(e.px) > 0 and e.width == W // PRM.raw("NOS.BINNING")
    v = make_view(e, INTR, R_U)
    keep, idx = beta_histogram(v, d, PRM)[2:]
    target = CAM_U.beta_to(*nos[1])
    near = np.abs(idx[keep] * PRM.si("NOS.BETA_BIN") - target) < math.radians(0.1)
    assert np.count_nonzero(near) >= PRM.raw("NOS.MIN_LEN") * e.width


@pytest.mark.parametrize("psi_deg", [0.0, 8.0, -12.0])
def test_vote_finds_yaw(psi_deg):
    psi = math.radians(psi_deg)
    _, _, iu, il = pair_images(1.0, [0.17] * 6, psi=psi)
    views = [make_view(detect_edges(iu, PRM), INTR, R_U), make_view(detect_edges(il, PRM), INTR, R_L)]
    got = vote_psi(views, FWD, PRM)[0]
    assert got == pytest.approx(psi, abs=PRM.si("NOS.PSI_STEP"))


def test_histogram_peaks_keep_gap():
    h = np.array([0, 5, 6, 5, 0, 0, 9, 0, 3])
    assert histogram_peaks(h, 2) == [6, 2, 8]
    assert histogram_peaks([0, 5, 0, 6, 0], 3) == [3]


def test_longest_run_breaks_at_gap():
    px = np.array([[x, 0.0] for x in list(range(0, 100, 5)) + list(range(300, 340, 5))])
    assert len(longest_run(px, 40)) == 20


def test_lines_match_truth(flat):
    nos, _, det = flat
    betas = np.array([c.line.beta for c in det.upper])
    for x, z in nos:
        b = CAM_U.beta_to(x, z)
        if CAM_U.sees(b):
            assert np.min(np.abs(betas - b)) < math.radians(0.02)


def test_sigma_is_small_and_positive(flat):
    assert all(0 < c.line.sigma < math.radians(0.05) for c in flat[2].upper + flat[2].lower)


def test_polarity_and_profiles(flat):
    nos, _, det = flat
    half = PRM.raw("NOS.PROFILE", "half")
    b = CAM_U.beta_to(*nos[1])
    c = min(det.upper, key=lambda k: abs(k.line.beta - b))
    assert c.polarity == -1         # 위(먼 쪽)가 밝은 디딤판, 아래(가까운 쪽)가 어두운 챌면
    assert c.above.shape[1] == half and c.below.shape[1] == half


def test_side_range_is_symmetric(flat):
    c = flat[2].upper[0]
    assert c.line.lo < 0 < c.line.hi


def end_to_end(dist, rises, psi=0.0, seed=0):
    nos, _, iu, il = pair_images(dist, rises, psi, seed)
    det = detect(iu, il, R_U, R_L, INTR, INTR, FWD, PRM)
    sol = solve([c.line for c in det.upper], [c.line for c in det.lower], CAM_U, CAM_L, 1,
                Floor(0.0, FLOOR_IMU, 0.005), PRM)
    return nos, sol


@pytest.mark.parametrize("dist", [0.8, 1.0])
def test_end_to_end_flat(dist):
    nos, sol = end_to_end(dist, [0.17] * 6, seed=int(dist * 10))
    assert sol.status == Status.OK
    got = [e.point for e in sol.edges if e.kind == NOSING]
    assert len(got) >= 2
    h = [s.h for s in steps(list(sol.edges), 1, PRM, ZERO)]
    assert h == pytest.approx([0.17] * len(h), abs=0.005)


def test_end_to_end_i14_odd_step_survives():
    rises = [0.17, 0.19, 0.17, 0.17, 0.17, 0.17]
    _, sol = end_to_end(0.9, rises, seed=5)
    assert sol.status == Status.OK
    h = [s.h for s in steps(list(sol.edges), 1, PRM, ZERO)]
    assert h[1] == pytest.approx(0.19, abs=0.005)


@pytest.mark.parametrize("psi_deg", [8.0, -12.0])
def test_end_to_end_yawed_stair(psi_deg):
    _, sol = end_to_end(1.0, [0.17] * 6, psi=math.radians(psi_deg))
    assert sol.status == Status.OK
    h = [s.h for s in steps(list(sol.edges), 1, PRM, ZERO)]
    assert h == pytest.approx([0.17] * len(h), abs=0.003)


@pytest.mark.parametrize("psi_deg", [8.25, 20.25])
def test_end_to_end_yaw_between_grid_points(psi_deg):
    """ψ가 격자 사이여도 단높이 오차는 작다. 정밀화 단계가 없어 약 1 mm 오차를 감수한다."""
    _, sol = end_to_end(1.0, [0.17] * 6, psi=math.radians(psi_deg))
    assert sol.status == Status.OK
    h = [s.h for s in steps(list(sol.edges), 1, PRM, ZERO)]
    assert h == pytest.approx([0.17] * len(h), abs=0.003)


@pytest.mark.xfail(strict=True, reason="[미결] σ_β가 계통 오차보다 작으면 TOL_K·σ_β 허용폭이 좁아 맞는 선도 −1로 채점되고 노징 1개만 남는다. "
                                       "명세에 허용폭 하한이 없어 사용자 결정을 기다린다")
@pytest.mark.parametrize("psi_deg", [0.1, 0.25])
def test_small_yaw_is_measured(psi_deg):
    _, sol = end_to_end(1.0, [0.17] * 6, psi=math.radians(psi_deg))
    assert sol.status == Status.OK


@pytest.mark.xfail(strict=True, reason="[미결] 봉우리 간격 2빈이 비닝 픽셀 하나보다 좁아 같은 에지가 후보 둘로 나온다. "
                                       "같은 선을 합치는 규칙이 명세에 없어 사용자 결정을 기다린다")
def test_one_edge_gives_one_candidate(flat):
    betas = sorted(c.line.beta for c in flat[2].upper)
    assert min(np.diff(betas)) > math.radians(0.05)


def test_blank_image_gives_no_lines():
    img = np.random.default_rng(0).normal(120, 2, (H, W)).astype(np.float32)
    det = detect(img, img, R_U, R_L, INTR, INTR, FWD, PRM)
    assert det.upper == [] and det.lower == []

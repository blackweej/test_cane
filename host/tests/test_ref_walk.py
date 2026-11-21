"""host/ref/walk.py 보행 합성 모형 — 기하가 정의대로인지만 본다. S2 선행, 실기 미검증.

V1·V3의 합격 여부는 여기서 단언하지 않는다(그것은 반증 결과이고 results/s2_pre에 기록한다).
"""
import math

import numpy as np
import pytest

from cane_log.params import params as P
from ref import geom
from ref import walk as W


def test_h_at_rest_is_grip_minus_pivot_offset():
    w = W.Walk(bob_amp=0.0, pitch_amp_deg=0.0, yaw_amp_deg=0.0)
    shaft = geom.unit(P.MNT_CANE_AXIS_SHAFT_BODY)
    assert w.h(0.0, w.q(0.0)) == pytest.approx(P.MNT_USER_GRIP_H_SI + P.MNT_D_PIVOT_SI * shaft[2])


def test_pivot_and_bob_move_h():
    w = W.Walk(bob_amp=0.02)
    hs = [w.h(t, w.q(t)) for t in np.arange(0, 2, 0.01)]
    assert max(hs) - min(hs) > 0.03                      # 흔들림 ±2 cm + 손잡이축 회전
    w0 = W.Walk(bob_amp=0.0, pivot=False)
    hs0 = [w0.h(t, w0.q(t)) for t in np.arange(0, 2, 0.01)]
    assert max(hs0) - min(hs0) == pytest.approx(0.0, abs=1e-12)


def test_slope_normal():
    n = W.Walk(slope_deg=5.0).n_ground()
    assert np.linalg.norm(n) == pytest.approx(1.0)
    assert geom.angle_between(n, geom.E_Z) == pytest.approx(math.radians(5.0))


@pytest.mark.parametrize("channel", ["us", "tof"])
def test_true_plane_samples_lie_on_plane(channel):
    """오차 없는 표본의 끝점은 그 순간의 참 평면 위에 있다(잡음 σ 안)."""
    ev = W.simulate_walk(channel, 1.0, W.Walk(slope_deg=3.0))
    for e in ev:
        for s in e.samples:
            if s.r is None:
                continue
            p = s.t + s.r * s.u
            h = 1.0 / np.linalg.norm(e.m_true)
            assert abs(h * (1.0 - float(np.dot(e.m_true, p)))) < 6 * s.sigma_r


def test_injection_frames():
    """세계 고정 오차는 스윕 방위에 따라 실효 피치 오차가 바뀌고, 몸체 고정(x축)은 거의 바뀌지 않는다."""
    w = W.Walk(pitch_amp_deg=0.0, bob_amp=0.0, yaw_amp_deg=45.0)
    qe = geom.q_from_axis_angle([1.0, 0.0, 0.0], math.radians(3.0))

    def eff(frame):
        ev = W.simulate_walk("us", 2.0, w, q_err=qe, err_frame=frame)
        return [W.elev_deg(e.u_true[0], e.n_g) - W.elev_deg(e.samples[0].u, e.n_g) for e in ev]

    ew, eb = eff("world"), eff("body")
    assert max(ew) - min(ew) > 0.5                         # cos 45° ≈ 0.71 → 2.1–3°
    assert max(eb) - min(eb) < 0.05
    assert np.mean(eb) == pytest.approx(3.0, abs=0.05)
    with pytest.raises(ValueError):
        W.simulate_walk("us", 0.1, w, q_err=qe, err_frame="tool")


def test_run_tracks_moving_plane_without_error():
    """오차가 없으면 흔들리는 평면을 따라가고 지표가 유한하다."""
    r = W.run("tof", W.simulate_walk("tof", 10.0, W.Walk()), warmup=3.0)
    assert r.ground_share > 0.9
    assert math.isfinite(r.resid_rms) and r.resid_rms < 0.05
    assert r.solve_fail == 0

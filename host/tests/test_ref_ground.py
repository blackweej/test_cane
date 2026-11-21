"""host/ref 지면 추정(식 5-1–5-9, §5.7) — 정답을 아는 합성 데이터 시험.

S2 선행, 실데이터 미검증. 여기 통과는 식이 자기 정의대로 동작한다는 뜻이고, V1·V3(실로그)를 대신하지 않는다.
"""
import dataclasses

import numpy as np
import pytest

from cane_log.params import params as P
from ref import geom, synth
from ref import ground_est as ge
from ref.ground_est import Cls, Sample

H = P.GND_PRIOR_H_INIT_SI
M_TILT = synth.plane_m([0.03, 0.02, 1.0], H)   # 약 2° 기운 평면
M_FLAT = synth.plane_m([0.0, 0.0, 1.0], H)


def _rays(n, rng, down=True):
    u = rng.standard_normal((n, 3))
    u[:, 2] = -np.abs(u[:, 2]) if down else np.abs(u[:, 2])
    return u / np.linalg.norm(u, axis=1, keepdims=True), rng.uniform(-0.05, 0.05, (n, 3))


# ── 식 5-1 – 5-3 ──

def test_r_hat_matches_geometric_intersection():
    rng = np.random.default_rng(1)
    U, T = _rays(200, rng)
    for u, t in zip(U, T):
        r = synth.intersect(M_TILT, t, u)
        rh = ge.r_hat(M_TILT, t, u)
        if r is None:
            assert rh is None or rh <= 0
        else:
            assert rh == pytest.approx(r, rel=1e-12)
    U, T = _rays(50, rng, down=False)
    for u, t in zip(U, T):
        if np.dot(M_TILT, u) <= 0:
            assert ge.r_hat(M_TILT, t, u) is None


def test_plane_h_n_sin_alpha_z_x():
    h, n = ge.plane_hn(M_TILT)
    assert h == pytest.approx(H)
    assert np.linalg.norm(n) == pytest.approx(1.0)
    assert n[2] > 0                                         # n은 위(+z)
    u = geom.unit([0.0, 1.0, -0.5])
    assert ge.sin_alpha(M_TILT, u) == pytest.approx(-np.dot(n, u))
    t = np.zeros(3)
    p_ground = t + synth.intersect(M_TILT, t, u) * u
    assert ge.height_z(M_TILT, p_ground) == pytest.approx(0.0, abs=1e-12)
    assert ge.height_z(M_TILT, np.zeros(3)) == pytest.approx(H)
    p = np.array([0.3, 1.2, -0.4])
    assert ge.horiz_x(M_FLAT, p) == pytest.approx(np.hypot(0.3, 1.2))


# ── 식 5-8, 5-9: 관측이 없으면 σ_θ → σ_θπ, σ_h → σ_hπ (§5.4) ──

def test_quality_converges_to_prior_without_observations():
    est = ge.GroundEst("us")
    st, sh = est.quality()
    assert st == pytest.approx(P.GND_PRIOR_SIGMA_THETA_SI, rel=1e-9)
    assert sh == pytest.approx(P.GND_PRIOR_SIGMA_H_SI, rel=1e-9)
    # 관측으로 좁힌 뒤 관측을 끊으면 다시 사전으로 돌아간다
    synth.run_estimator(est, synth.simulate("us", 10, M_FLAT))
    st1, _ = est.quality()
    assert st1 < P.GND_PRIOR_SIGMA_THETA_SI / 2
    for _ in range(3000):
        est.begin()
        est.solve()
    st2, sh2 = est.quality()
    assert st2 == pytest.approx(P.GND_PRIOR_SIGMA_THETA_SI, rel=1e-3)
    assert sh2 == pytest.approx(P.GND_PRIOR_SIGMA_H_SI, rel=1e-3)
    assert np.isfinite(est.m).all()


# ── 식 5-4 – 5-6: 알려진 평면 복원 ──

@pytest.mark.parametrize("channel", ["us", "tof"])
@pytest.mark.parametrize("seed", [0, 1, 2])
def test_recovers_known_plane_within_reported_sigma(channel, seed):
    est = ge.GroundEst(channel)
    synth.run_estimator(est, synth.simulate(channel, 30, M_TILT, rng=np.random.default_rng(seed)))
    st, sh = est.quality()
    assert geom.angle_between(est.m, M_TILT) < 4 * st
    assert abs(est.h - H) < 4 * sh


def test_elapsed_time_forgetting_also_recovers():
    """경과 시간 망각(λ = exp(−Δt/τ_w))도 같은 평면을 복원한다. 사건 주기가 고정이면 사건당 λ와 거의 같다."""
    assert ge.lambda_elapsed(P.US_FRAME_SI) == pytest.approx(P.GND_LAMBDA_US, abs=1e-3)
    assert ge.lambda_elapsed(1.0 / P.TOF_RATE_SI) == pytest.approx(P.GND_LAMBDA_TOF, abs=1e-3)
    est = ge.GroundEst("tof")
    synth.run_estimator(est, synth.simulate("tof", 20, M_TILT), lam_fn=ge.lambda_elapsed)
    st, _ = est.quality()
    assert geom.angle_between(est.m, M_TILT) < 4 * st


@pytest.mark.parametrize("channel", ["us", "tof"])
def test_constant_attitude_error_is_absorbed(channel):
    """ADR-002 불변성의 합성판: 상수 자세 오차 δ = 3°면 추정기는 R(δ)·m을 찾고, 지면 잔차는 거의 늘지 않는다.
    교차축 1 %(IMU.CROSS_AXIS)를 함께 넣어도 잔차 증가 < 1 cm (§12.4 문턱을 합성 자료에 적용. V1 자체가 아니다)."""
    qe = geom.q_from_axis_angle([1.0, 0.3, 0.0], np.radians(3.0))

    def resid(q_err, cross):
        est = ge.GroundEst(channel)
        out = synth.run_estimator(est, synth.simulate(channel, 30, M_TILT, q_err=q_err, cross_axis=cross))
        z = [tok.z for t, _, toks in out if t > 5 for tok in toks if tok.cls == Cls.GROUND]
        return est, float(np.sqrt(np.mean(np.square(z))))

    _, base = resid(synth.Q_ID, 0.0)
    est, err = resid(qe, 0.0)
    st, _ = est.quality()
    assert geom.angle_between(est.m, geom.q_to_R(qe) @ M_TILT) < 4 * st
    assert err - base < 0.001
    _, err_x = resid(qe, P.IMU_CROSS_AXIS_FRAC)
    assert err_x - base < 0.01


# ── 식 5-7 ──

def test_rotate_keeps_state_consistent():
    est = ge.GroundEst("tof")
    synth.run_estimator(est, synth.simulate("tof", 5, M_TILT))
    m0 = est.m.copy()
    qc = geom.q_from_axis_angle([0.2, 1.0, 0.1], np.radians(1.5))
    est.rotate(qc)
    C = geom.q_to_R(qc)
    assert est.m == pytest.approx(C @ m0, abs=1e-12)
    assert est.solve()
    assert est.m == pytest.approx(C @ m0, rel=1e-9)        # Φ m = ξ가 회전 뒤에도 성립
    assert est.quality()[0] == pytest.approx(ge.GroundEst.quality(est)[0])


# ── I3, 해 실패 ──

def _ground_sample():
    u = geom.unit([0.0, 0.9, -0.42])
    t = np.zeros(3)
    return Sample(t, u, synth.intersect(M_FLAT, t, u), P.US_SIGMA_R_SI)


def test_i3_token_from_other_generation_fails():
    est = ge.GroundEst("us")
    est.begin()
    tok = est.judge(_ground_sample())
    assert tok.cls == Cls.GROUND
    est.begin()
    with pytest.raises(AssertionError, match="I3"):
        est.add(tok)


def test_add_rejects_non_ground_and_upper_channel_tokens():
    est = ge.GroundEst("us")
    est.begin()
    s = _ground_sample()
    far = Sample(s.t, s.u, s.r + 1.0, s.sigma_r)
    tok = est.judge(far)
    assert tok.cls == Cls.FAR
    with pytest.raises(AssertionError):
        est.add(tok)
    with pytest.raises(AssertionError, match="I3"):
        est.add(ge.judge_sample(est.m, s))                  # 추정기 밖 토큰(NO_GEN)


def test_weight_uses_judge_time_m():
    est = ge.GroundEst("us")
    est.begin()
    s = _ground_sample()
    tok = est.judge(s)
    assert tok.w == pytest.approx(1.0 / (s.sigma_r * np.dot(M_FLAT, s.u)) ** 2)


def test_solve_failure_keeps_m():
    est = ge.GroundEst("us")
    m0 = est.m.copy()
    est.Phi = -np.eye(3)
    assert not est.solve()
    assert est.solve_fail == 1
    assert est.m == pytest.approx(m0)


# ── §5.7 분류 순서 ──

def test_classify_rows_in_order():
    t = np.zeros(3)
    u = geom.unit([0.0, 0.9, -0.42])
    rg = synth.intersect(M_FLAT, t, u)
    sa = ge.sin_alpha(M_FLAT, u)
    sig = P.US_SIGMA_R_SI
    assert ge.classify(M_FLAT, Sample(t, u, None, sig)) == Cls.INVALID
    assert ge.classify(M_FLAT, Sample(t, geom.unit([0, 1, 0.1]), 2.0, sig)) == Cls.NEAR       # m·u ≤ 0
    assert ge.classify(M_FLAT, Sample(t, u, rg - P.GND_M_SI * 1.01, sig)) == Cls.NEAR
    assert ge.classify(M_FLAT, Sample(t, u, rg + P.GND_Z_D_SI / sa * 1.01, sig)) == Cls.FAR
    assert ge.classify(M_FLAT, Sample(t, u, rg + P.GND_G_R_SI * 0.99, sig)) == Cls.GROUND
    assert ge.classify(M_FLAT, Sample(t, u, rg - P.GND_G_R_SI * 1.01, sig)) == Cls.DEAD


def test_far_checked_before_ground_on_steep_ray():
    """sin α > Z_D/G_r이면 낙차 표본이 지면 게이트 안에 든다. FAR가 먼저라 지면에 들어가지 않는다(§5.7 [제안])."""
    t = np.zeros(3)
    u = geom.unit([0.0, 0.3, -1.0])
    sa = ge.sin_alpha(M_FLAT, u)
    assert sa > P.GND_Z_D_SI / P.GND_G_R_SI
    d = -0.5 * (P.GND_Z_D_SI / sa + P.GND_G_R_SI)            # −Z_D/sinα 와 −G_r 사이
    assert abs(d) <= P.GND_G_R_SI and d < -P.GND_Z_D_SI / sa
    r = synth.intersect(M_FLAT, t, u) - d
    assert ge.classify(M_FLAT, Sample(t, u, r, P.US_SIGMA_R_SI)) == Cls.FAR


# ── ρ (식 5-9) ──

def test_rho_window():
    est = ge.GroundEst("us")
    est.begin()
    rho = ge.RhoWindow()
    s = _ground_sample()
    g = est.judge(s)
    f = est.judge(Sample(s.t, s.u, s.r + 1.0, s.sigma_r))
    up = est.judge(Sample(s.t, geom.unit([0, 1, 0.2]), 2.0, s.sigma_r))
    inv = est.judge(Sample(s.t, s.u, None, s.sigma_r))
    assert rho.rho(0.0) is None
    for tok in (g, f, up, inv):
        rho.push(0.0, tok)
    rho.push(0.5, g)
    assert rho.rho(0.5) == pytest.approx(2 / 3)               # 위 광선·무효는 분모에서 빠짐
    assert rho.rho(0.5 + P.GND_RHO_WIN_SI) is None            # 창 밖으로 모두 빠짐 → 정의 안 됨
    rho.push(0.0 + 2 * P.GND_RHO_WIN_SI, g)
    assert rho.rho(2 * P.GND_RHO_WIN_SI) == 1.0


def test_params_injection_changes_reference():
    """실측 뒤 값 비교용: Params를 바꿔 넘기면 기준 구현이 그 값을 쓴다(레지스트리는 그대로)."""
    P2 = dataclasses.replace(P, GND_G_R_SI=P.GND_G_R_SI / 2)
    t = np.zeros(3)
    u = geom.unit([0.0, 0.9, -0.42])
    s = Sample(t, u, synth.intersect(M_FLAT, t, u) + P.GND_G_R_SI * 0.75, P.US_SIGMA_R_SI)
    assert ge.classify(M_FLAT, s, P) == Cls.GROUND
    assert ge.classify(M_FLAT, s, P2) == Cls.DEAD

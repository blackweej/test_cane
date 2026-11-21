"""host/ref/diag.py 진단 모형과 D1 u*의 기하 시험. S2 선행, 실기 미검증. 포착 여부 같은 판정 결과는 단언하지 않는다."""
import math

import numpy as np
import pytest

from cane_log.params import params as P
from ref import diag as D
from ref import f1_alarm as f1
from ref import geom, synth
from ref import ground_est as ge
from ref import walk as W
from ref.ground_est import Cls, Sample

H = P.GND_PRIOR_H_INIT_SI
M_FLAT = synth.plane_m([0.0, 0.0, 1.0], H)


def _elev(u):
    return math.degrees(math.atan2(-u[2], math.hypot(u[0], u[1])))


@pytest.mark.parametrize("frame", ["world", "body"])
def test_general_simulate_matches_walk(frame):
    """점 에코·평면·중심 예측이면 walk.simulate_walk와 같은 사건."""
    w = W.Walk()
    qe = W.q_v1()
    a = W.simulate_walk("us", 2.0, w, q_err=qe, err_frame=frame, cross_axis=0.01, seed=3)
    kw = {"q_world": qe} if frame == "world" else {"q_body": qe}
    b = D.simulate("us", 2.0, w, cross_axis=0.01, seed=3, **kw)
    for ea, eb in zip(a, b):
        sa, sb = ea.samples[0], eb.samples[0]
        assert sa.r == pytest.approx(sb.r, abs=1e-12)
        assert np.allclose(sa.u, sb.u, atol=1e-12)


def test_cone_low_reproduces_registry_r_ground():
    """평지·정지·피치 0에서 아래 끝 에코 거리 = h / sin(α + US.BETA) ≈ US.R_GROUND."""
    w = W.Walk(pitch_amp_deg=0.0, yaw_amp_deg=0.0, bob_amp=0.0)
    ev = D.simulate("us", 0.1, w, echo="cone_low", seed=0, P=P)
    h = w.h(0.0, w.q(0.0))
    a = math.atan2(-geom.unit(P.MNT_US_POSE_E_BODY)[2], geom.unit(P.MNT_US_POSE_E_BODY)[1])
    expect = h / math.sin(a + P.US_BETA_SI)
    assert ev[0].samples[0].r == pytest.approx(expect, abs=6 * P.US_SIGMA_R_SI)
    assert expect == pytest.approx(P.US_R_GROUND_SI, rel=0.02)


# ── D1: u*(c, n̂; β) ──

def test_u_star_lowers_by_beta_on_flat():
    c = geom.unit([0.0, 0.906, -0.423])
    u = ge.u_star(M_FLAT, c, math.radians(22.0))
    assert _elev(u) == pytest.approx(_elev(c) + 22.0, abs=1e-9)
    assert math.degrees(geom.angle_between(u, c)) == pytest.approx(22.0, abs=1e-9)


def test_u_star_contains_vertical():
    """원뿔이 연직 아래를 품으면 u* = −n̂."""
    c = geom.unit([0.0, 0.2, -1.0])
    u = ge.u_star(M_FLAT, c, math.radians(22.0))
    assert np.allclose(u, [0.0, 0.0, -1.0])


def test_u_star_follows_roll_but_fixed_vector_does_not():
    """롤 20°로 쥐어도 u*의 내림각은 α_c + β 그대로. 몸체 x축으로 내린 고정 벡터는 덜 내려간다."""
    w = W.Walk(roll_deg=20.0, pitch_amp_deg=0.0, yaw_amp_deg=0.0, bob_amp=0.0)
    q = w.q(0.0)
    c = geom.q_rotate(q, geom.unit(P.MNT_US_POSE_E_BODY))
    b = math.radians(22.0)
    u = ge.u_star(M_FLAT, c, b)
    fixed = geom.q_rotate(q, geom.q_rotate(geom.q_from_axis_angle([1, 0, 0], -b), geom.unit(P.MNT_US_POSE_E_BODY)))
    assert _elev(u) == pytest.approx(_elev(c) + 22.0, abs=1e-9)
    assert _elev(fixed) < _elev(u) - 0.5


def test_judge_with_beta_ground_and_f1_center():
    """아래 끝 에코 표본은 u*로 GROUND, z_g ≈ 0. F1용 z·sin ε는 원뿔 중심 c 기준."""
    c = geom.unit([0.0, 0.906, -0.423])
    b = math.radians(22.0)
    u = ge.u_star(M_FLAT, c, b)
    r = synth.intersect(M_FLAT, np.zeros(3), u)
    tok = ge.judge_sample(M_FLAT, Sample(np.zeros(3), c, r, P.US_SIGMA_R_SI, b))
    assert tok.cls == Cls.GROUND
    assert tok.z_g == pytest.approx(0.0, abs=1e-9)
    assert tok.sin_eps == pytest.approx(float(np.dot([0, 0, 1], c)))
    assert tok.z == pytest.approx(H + r * c[2])
    # β 없이 c로 판정하면 같은 거리가 NEAR(지난 진단의 실패 기제)
    assert ge.judge_sample(M_FLAT, Sample(np.zeros(3), c, r, P.US_SIGMA_R_SI)).cls == Cls.NEAR


def test_object_at_upper_cone_edge_is_f1_positive():
    """원뿔 위쪽 가장자리(c를 β만큼 올린 방향)의 물체가 지면 에코보다 GND.M 넘게 가까우면 NEAR, 중심 기준 높이로 F1 양성."""
    c = geom.unit([0.0, 0.906, -0.423])
    b = P.US_BETA_SI
    up = geom.q_rotate(geom.q_from_axis_angle([1, 0, 0], b), c)
    r_g = H / math.sin(math.radians(_elev(c)) + b)
    r = r_g - P.GND_M_SI - 0.1
    assert H + r * up[2] > P.F1_BAND_Z_LO_SI                        # 물체 높이는 대역 안
    tok = ge.judge_sample(M_FLAT, Sample(np.zeros(3), c, r, P.US_SIGMA_R_SI, b))
    assert tok.cls == Cls.NEAR
    assert f1.sample_positive(tok, "us", 0.0)


def test_object_within_gnd_m_of_ground_echo_is_masked():
    """특성 시험(D1의 한계): 지면 에코 거리 r_g에서 GND.M 안쪽의 물체 에코는 GROUND로 분류된다.
    US.R_GROUND 비고의 '지면 에코에 가림'이 r_g − GND.M부터 시작한다는 뜻. 동작이 바뀌면 이 시험을 다시 본다."""
    c = geom.unit([0.0, 0.906, -0.423])
    b = P.US_BETA_SI
    r_g = H / math.sin(math.radians(_elev(c)) + b)
    tok = ge.judge_sample(M_FLAT, Sample(np.zeros(3), c, r_g - 0.5 * P.GND_G_R_SI, P.US_SIGMA_R_SI, b))
    assert tok.cls == Cls.GROUND


# ── 지형 ──

def test_terrain_hit_switches_surface():
    r = D.Terrain(y0=2.0, slope_deg=5.0)
    o = np.array([0.0, 0.0, 1.0])
    s_flat, n_flat = r.hit(o, geom.unit([0.0, 1.0, -1.0]), None)
    assert s_flat == pytest.approx(math.sqrt(2.0)) and n_flat[2] == 1.0
    u = geom.unit([0.0, 1.0, -0.3])
    s_r, n_r = r.hit(o, u, None)
    p = o + s_r * u
    assert p[1] >= 2.0 and p[2] == pytest.approx(r.zg(p[1]), abs=1e-12)
    assert geom.angle_between(n_r, geom.E_Z) == pytest.approx(math.radians(5.0))


def test_terrain_cone_on_flat_matches_formula():
    t = D.Terrain()
    o = np.array([0.0, 0.0, H])
    c = geom.unit([0.0, 0.906, -0.423])
    r, _ = t.hit(o, c, math.radians(22.0))
    assert r == pytest.approx(H / math.sin(math.radians(_elev(c) + 22.0)), rel=1e-9)


def test_terrain_front_wall_nearest_point():
    """벽 0.8 m 앞, 원뿔이 벽 법선을 품으면 첫 에코는 수직 거리."""
    t = D.Terrain(wall_y=0.8)
    o = np.array([0.0, 0.0, 1.0])
    r, n = t.hit(o, geom.unit([0.0, 1.0, -0.2]), math.radians(22.0))
    assert r == pytest.approx(0.8) and n[1] == -1.0


# ── D4 ──

def test_d4_triggers_on_lost_and_not_on_flat():
    w = W.Walk()
    lost = D.simulate("us", 20.0, w, echo="cone_low", beta_deg=22.0, predict="center", seed=0)  # 중심 예측 = 지난 실패
    d = D.run_diag("us", lost, w, d4=D.D4Cfg(3.0, 0.8))
    assert d["d4"]["alerts"] and d["d4"]["alerts"][0] == pytest.approx(3.0, abs=0.1)
    assert d["d4"]["alarm_out"] < d["alarm_all"]
    flat = D.simulate("us", 20.0, w, seed=0, **D.D1)
    d = D.run_diag("us", flat, w, d4=D.D4Cfg(3.0, 0.8))
    assert not d["d4"]["alerts"] and not d["locked_runs"]


def test_v1b_job_runs():
    d = D.job_v1b(("us", 0.0, 0, 0, 10.0, 5))["diag"]
    assert d["t_capture"] is not None
    assert d["i8_alert"] is False


# ── 진단 v3: 반증 A의 식 ──

def test_g_geom_hand_values():
    """g(δ) = sin²δ / cos δ 손계산: δ = 30° → 0.25/0.8660 = 0.28868, δ = 60° → 0.75/0.5 = 1.5."""
    from ref import diag_v3 as V
    assert V.g_geom(math.radians(30.0)) == pytest.approx(0.288675, rel=1e-5)
    assert V.g_geom(math.radians(60.0)) == pytest.approx(1.5, rel=1e-12)
    assert V.predicted_ratio(math.radians(15.0), math.radians(45.0)) == pytest.approx(1.5 / V.g_geom(math.radians(15.0)))


def test_v3_sig_theta_matches_quality():
    """diag_v3.sig_theta는 GroundEst.quality()의 σ_θ와 같은 식(식 5-9)."""
    from ref import diag_v3 as V
    est = ge.GroundEst("us", P)
    sim_ev = D.simulate("us", 5.0, W.Walk(), seed=0, **D.D1)
    sim = W.ChannelSim("us", P)
    for ev in sim_ev:
        sim.step(ev)
    assert V.sig_theta(sim.est.m, sim.est.Phi) == pytest.approx(sim.est.quality()[0], rel=1e-12)
    assert V.sig_theta(est.m, np.zeros((3, 3))) == math.inf


def test_params_alpha_only_changes_us_dir():
    from ref import diag_v3 as V
    Pa = V.params_alpha(25.0)
    assert Pa.MNT_US_POSE_E_BODY == pytest.approx((0.0, math.cos(math.radians(25.0)), -math.sin(math.radians(25.0))))
    assert np.allclose(Pa.MNT_US_POSE_E_BODY, P.MNT_US_POSE_E_BODY, atol=1e-3)   # 레지스트리 prov와 같은 각
    assert Pa.US_BETA_SI == P.US_BETA_SI and Pa.GND_G_R_SI == P.GND_G_R_SI


# ── 낮은 장애물 (wall_rel) ──

def test_wall_rel_top_on_slope():
    """경사 위 장애물 꼭대기 = 그 자리 지면 + 높이. 그 위 점은 벽이 아니다."""
    t = D.Terrain(y0=-5.0, slope_deg=4.0, wall_y=20.0, wall_h=0.30, wall_rel=True)
    assert t.wall_top() == pytest.approx(25.0 * math.tan(math.radians(4.0)) + 0.30)
    _, _, ok = t.planes()[2]
    assert ok(np.array([0.0, 20.0, t.wall_top() - 0.01]))
    assert not ok(np.array([0.0, 20.0, t.wall_top() + 0.01]))


def test_edge_hit_hand_value():
    """센서 높이 0.9 m, 벽 1 m 앞, 0.30 m 꼭대기: 거리 = √(1² + 0.6²). 중심 광선(25°)은 벽 위 0.43 m를 지난다."""
    t = D.Terrain(y0=-5.0, wall_y=1.0, wall_h=0.30, wall_rel=True, stop_dist=0.0)
    o = np.array([0.0, 0.0, 0.9])
    c = geom.unit([0.0, math.cos(math.radians(25.0)), -math.sin(math.radians(25.0))])
    r, n = t.hit(o, c, math.radians(22.0))
    assert r == pytest.approx(math.hypot(1.0, 0.6)) and n[1] == -1.0


def test_edge_outside_cone_gives_no_edge():
    """꼭대기가 내림각 31°인데 원뿔이 25° ± 5°면 모서리 에코가 없다."""
    t = D.Terrain(y0=-5.0, wall_y=1.0, wall_h=0.30, wall_rel=True)
    o = np.array([0.0, 0.0, 0.9])
    c = geom.unit([0.0, math.cos(math.radians(25.0)), -math.sin(math.radians(25.0))])
    assert t.edge_hit(o, c, math.radians(5.0)) is None


def test_wall_rel_off_has_no_edge_candidate():
    """wall_rel을 끄면 모서리 후보가 없어 기존 hit과 같다: 낮은 벽의 모서리 거리가 나오지 않는다."""
    o = np.array([0.0, 0.0, 0.9])
    c = geom.unit([0.0, math.cos(math.radians(25.0)), -math.sin(math.radians(25.0))])
    r, _ = D.Terrain(y0=-5.0, wall_y=1.0, wall_h=0.30).hit(o, c, math.radians(22.0))
    assert r != pytest.approx(math.hypot(1.0, 0.6))


def test_events_carry_wall_normals():
    t = D.Terrain(y0=-5.0, wall_y=2.0, wall_h=0.30, wall_rel=True)
    ev = D.simulate("us", 1.4, W.Walk(), terrain=t, seed=0, **D.D1)
    assert any(e.normals[0][1] < -0.5 for e in ev)


# ── 진단 v3: lever·B의 식 ──

def test_lever_model_hand_values():
    """κ = 0이면 C·g, δ = 45°·κ² = 0.25면 C·g/√2 (sin δ cos δ = ½)."""
    from ref import diag_v3 as V
    d = math.radians(30.0)
    assert V.lever_model(d, 2.0, 0.0) == pytest.approx(2.0 * V.g_geom(d))
    d = math.radians(45.0)
    assert V.lever_model(d, 1.0, 0.25) == pytest.approx(V.g_geom(d) / math.sqrt(2.0))


def test_fit_lever_recovers_known_values():
    from ref import diag_v3 as V
    ds = [math.radians(x) for x in (15, 20, 25, 30, 37, 42, 47, 52)]
    C, k2 = V.fit_lever(ds, [V.lever_model(d, 5.5, 0.8) for d in ds])
    assert C == pytest.approx(5.5, rel=1e-3) and k2 == pytest.approx(0.8, rel=1e-3)


def test_e_zero_on_true_plane():
    """m_used = 참 평면이면 F1 지점 높이 오차 0, 기울어진 평면에서도."""
    from ref import diag_v3 as V
    m = synth.plane_m(geom.unit([0.0, -math.sin(0.1), math.cos(0.1)]), H)
    c = geom.unit([0.3, 0.9, -0.4])
    for x in V.B_E_DIST:
        assert V.e_at(m, m, c, x) == pytest.approx(0.0, abs=1e-12)
    assert V.e_at(M_FLAT, m, c, 1.0) != pytest.approx(0.0, abs=1e-3)


def test_d_zero_when_m_used_is_true():
    """잡음 없는 참 지면 표본을 참 평면으로 판정하면 d = 0."""
    t = np.zeros(3)
    u = geom.unit([0.0, 0.9, -0.4])
    r = ge.r_hat(M_FLAT, t, u)
    assert ge.judge_sample(M_FLAT, Sample(t, u, r, 0.03)).d == pytest.approx(0.0, abs=1e-12)


def test_m_used_locked_is_m_lock():
    sim = W.ChannelSim("us", P)
    assert np.array_equal(sim.m_used, sim.est.m)
    sim.mode = W.Mode.LOCKED
    assert np.allclose(sim.m_used, -geom.E_Z / sim.h_ref)


def test_b_wall_counts_wall_echoes():
    """장애물 시드 하나가 돌고 벽에서 온 표본을 센다. 판정 결과는 단언하지 않는다."""
    from ref import diag_v3 as V
    r = V.run_b_wall("us", 0.0, 0.30, 0, 30, V.B_DUR_WALL)
    assert r["n_wall"] > 0

"""host/ref F1(식 6-1, 6-2, 6-3, 6-3a) — 정답을 아는 합성 데이터 시험. S2 선행, 실데이터 미검증."""
import dataclasses
import math

import numpy as np
import pytest

from cane_log.params import params as P
from ref import f1_alarm as f1
from ref import geom, synth
from ref import ground_est as ge
from ref.ground_est import Cls, Sample

H = P.GND_PRIOR_H_INIT_SI
M_FLAT = synth.plane_m([0.0, 0.0, 1.0], H)


def obstacle_token(x, z_obj, channel_sigma=P.US_SIGMA_R_SI, m=M_FLAT):
    """IMU 원점에서 수평거리 x, 지면 위 높이 z_obj인 점을 맞힌 표본의 토큰."""
    h = 1.0 / np.linalg.norm(m)
    p = np.array([0.0, x, z_obj - h])
    r = float(np.linalg.norm(p))
    return ge.judge_sample(m, Sample(np.zeros(3), p / r, r, channel_sigma))


def test_token_geometry_for_obstacle():
    tok = obstacle_token(1.5, 1.0)
    assert tok.cls == Cls.NEAR
    assert tok.z == pytest.approx(1.0)
    assert tok.x == pytest.approx(1.5)


def test_upper_channel_is_always_near_and_z_is_h_plus_r_sin_eps():
    """위 초음파: m·u ≤ 0이라 언제나 NEAR(§5.7 2행), z = h·(1 − m·p) = h + r·sin ε (평평한 지면, §6.1)."""
    u = geom.unit(P.MNT_USU_POSE_E_BODY)
    r = 1.8
    tok = ge.judge_sample(M_FLAT, Sample(np.zeros(3), u, r, P.US_SIGMA_R_SI))
    assert tok.cls == Cls.NEAR
    assert tok.z == pytest.approx(H + r * tok.sin_eps)
    assert tok.sin_eps == pytest.approx(u[2])


def test_beta_per_channel():
    assert f1.beta("us") == P.US_BETA_SI
    assert f1.beta("usu") == P.USU_BETA_SI
    assert f1.beta("tof") == pytest.approx(0.5 * P.TOF_FOV_V_SI / 8)


def test_half_width_formula():
    """(식 6-2) w = r·sin β·cos ε + 2·r·σ_θ."""
    r, eps, b, st = 2.0, math.radians(-25), math.radians(22), math.radians(0.5)
    assert f1.half_width(r, math.sin(eps), b, st) == pytest.approx(r * math.sin(b) * math.cos(eps) + 2 * r * st)
    assert f1.half_width(r, math.sin(eps), b, 0.0) < f1.half_width(r, math.sin(eps), b, st)   # σ_θ가 크면 넓어짐


@pytest.mark.parametrize("channel", ["us", "tof", "usu"])
def test_band_edges(channel):
    st = math.radians(0.3)
    x = 1.0
    zh, zl = P.F1_BAND_Z_HI_SI, P.F1_BAND_Z_LO_SI

    def w_at(z):
        # 대역 식만 본다: 아래 경계 근처 점은 아래 채널에서 지면(GROUND)으로 분류되므로 분류를 NEAR로 고정한다
        tok = dataclasses.replace(obstacle_token(x, z), cls=Cls.NEAR)
        return tok, f1.half_width(tok.r, tok.sin_eps, f1.beta(channel), st)

    # 대역 안
    tok, _ = w_at(1.0)
    assert f1.sample_positive(tok, channel, st)
    # 위 경계: z − w ≤ z_hi 이면 양성. w는 z에 따라 바뀌므로 고정점 반복으로 경계를 찾는다
    z = zh
    for _ in range(50):
        _, w = w_at(z)
        z = zh + w
    tok_in, _ = w_at(z - 1e-6)
    tok_out, _ = w_at(z + 1e-6)
    assert f1.sample_positive(tok_in, channel, st)
    assert not f1.sample_positive(tok_out, channel, st)
    # 아래 경계: z + w ≥ z_lo
    z = zl
    for _ in range(50):
        _, w = w_at(z)
        z = zl - w
    tok_in, _ = w_at(z + 1e-6)
    tok_out, _ = w_at(z - 1e-6)
    assert f1.sample_positive(tok_in, channel, st)
    assert not f1.sample_positive(tok_out, channel, st)


def test_x_max_per_channel_and_cold():
    st = math.radians(0.3)
    far_x = (P.F1_BAND_X_MAX_SI + P.USU_X_MAX_SI) / 2 if P.USU_X_MAX_SI > P.F1_BAND_X_MAX_SI else P.F1_BAND_X_MAX_SI * 1.1
    tok = obstacle_token(far_x, 1.0)
    assert not f1.sample_positive(tok, "us", st)
    assert f1.sample_positive(tok, "usu", st) == (far_x <= P.USU_X_MAX_SI)
    # COLD: 대역 조건 없음 → 대역 밖 높이도 x 조건만으로 양성
    high = obstacle_token(1.0, P.F1_BAND_Z_HI_SI + 1.0)
    assert not f1.sample_positive(high, "us", st)
    assert f1.sample_positive(high, "us", st, cold=True)


def test_non_near_and_asc_are_not_positive():
    st = math.radians(0.3)
    u = geom.unit([0.0, 0.9, -0.42])
    ground = ge.judge_sample(M_FLAT, Sample(np.zeros(3), u, synth.intersect(M_FLAT, np.zeros(3), u), P.US_SIGMA_R_SI))
    assert ground.cls == Cls.GROUND
    assert not f1.sample_positive(ground, "us", st)
    tok = obstacle_token(1.0, 0.8)
    assert f1.sample_positive(tok, "tof", st)
    assert not f1.sample_positive(tok, "tof", st, asc=True)
    assert f1.sample_positive(tok, "us", st, asc=True)          # ASC는 ToF 열 분류에만


def test_t_hold_clamp_and_still():
    """(식 6-3)"""
    lo, hi, k = P.F1_HOLD_WALK_MIN_SI, P.F1_HOLD_WALK_MAX_SI, P.F1_HOLD_WALK_FACTOR_SI
    assert f1.t_hold(True, lo / k / 2) == lo
    assert f1.t_hold(True, hi / k * 2) == hi
    mid = (lo + hi) / 2 / k
    assert f1.t_hold(True, mid) == pytest.approx(k * mid)
    assert f1.t_hold(False, mid) == P.F1_HOLD_STILL_SI
    assert f1.t_hold(True, None) == P.F1_HOLD_STILL_SI


def test_t_hold_up():
    """(식 6-3a) 2 m 앞에서 본 물체 → 2/0.6 ≈ 3.3 s (명세 §6.1의 예)."""
    assert f1.t_hold_up(1.0, 2.0) == pytest.approx(2.0 / P.F1_HOLD_UP_V_MIN_SI)
    assert f1.t_hold_up(1.0, 0.1) == 1.0


def test_hold_is_per_channel():
    T_sw = 1.0
    T = f1.t_hold(True, T_sw)
    hold = f1.F1Hold()
    hold.positive("us", 0.0, 1.2)
    assert hold.active(T, True, T_sw)
    assert not hold.active(T + 1e-6, True, T_sw)
    # 위 채널 양성은 거리로 유지된다
    hold.positive("usu", 10.0, 2.0)
    T_up = f1.t_hold_up(T, 2.0)
    assert T_up > T
    assert hold.active(10.0 + T_up - 1e-9, True, T_sw)
    assert not hold.active(10.0 + T_up + 1e-6, True, T_sw)


def test_x_alarm_is_min_within_each_channel_window():
    T_sw = 1.0
    T = f1.t_hold(True, T_sw)
    hold = f1.F1Hold()
    hold.positive("us", 0.0, 1.5)
    hold.positive("tof", 0.1, 1.0)
    hold.positive("usu", 0.2, 1.8)
    assert hold.x_alarm(0.2, True, T_sw) == 1.0
    assert hold.x_alarm(0.1 + T + 1e-6, True, T_sw) == 1.8       # us·tof 창이 지나도 위 채널 창 안
    assert hold.x_alarm(0.2 + f1.t_hold_up(T, 1.8) + 1e-6, True, T_sw) is None


def test_vote_not_implemented():
    with pytest.raises(NotImplementedError):
        f1.F1Hold(dataclasses.replace(P, F1_US_VOTE_ENABLED=True))

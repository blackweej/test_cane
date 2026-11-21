"""식 6-8 기준 구현과 시뮬레이션 파라미터 연결. 선행, 실기 미검증."""
import numpy as np
import pytest

from f2sim import nosing_sim as sim
from f2sim.n0 import usable
from f2sim.uniformity import SEVERE, UNDECIDED, UNIFORM, judge, judge_median_n2

TAU = 15.0
SIG = [0.5, 0.5, 0.5]


def test_n3_golden_third_step_high():
    """기준 벡터 uart.result_v3: med 172 mm, 셋째 단 편차 19 mm → 심함."""
    assert judge([170.0, 172.0, 191.0], [0.6, 0.5, 0.5], TAU) == SEVERE


def test_n3_uniform():
    assert judge([170.0, 172.0, 180.0], SIG, TAU) == UNIFORM


def test_n2_counterexample():
    """20 mm 차이: 중앙값 편차 규칙은 10 mm < τ로 놓치고 차이 규칙은 잡는다."""
    h, s = [170.0, 190.0], [0.5, 0.5]
    assert judge_median_n2(h, s, TAU) == UNIFORM
    assert judge(h, s, TAU) == SEVERE


def test_n2_rule_off_is_undecided():
    assert judge([170.0, 190.0], [0.5, 0.5], TAU, rule_n2=False) == UNDECIDED


def test_n1_undecided():
    assert judge([170.0], [0.5], TAU) == UNDECIDED


def test_large_sigma_raises_threshold():
    assert judge([170.0, 172.0, 191.0], [8.0, 8.0, 8.0], TAU) == UNIFORM


def _sel(*xz):
    return [dict(x=x, z=z) for x, z in xz]


def test_usable_drops_gap2_step():
    """하강에서 340 mm 건너뜀은 판정에 들어가면 안 된다(거짓 심함)."""
    sel = _sel((1.0, 0.0), (1.28, -0.17), (1.84, -0.51), (2.12, -0.68))
    h, s, n_gap, n_far = usable([170.0, 340.0, 170.0], [0.5, 0.5, 0.5], sel, False, 2.0)
    assert h == [170.0, 170.0] and n_gap == 1 and n_far == 0
    assert judge(h, s, TAU) == UNIFORM


def test_usable_keeps_first_step_of_ascent():
    sel = _sel((1.0, 0.17), (1.28, 0.34), (1.84, 0.68))
    h, _, n_gap, _ = usable([170.0, 170.0, 340.0], [0.5, 0.5, 0.5], sel, True, 2.0)
    assert h == [170.0, 170.0] and n_gap == 1


def test_usable_drops_far_step():
    sel = _sel((1.0, 0.0), (1.28, -0.17), (1.56, -0.34))
    h, _, n_gap, n_far = usable([170.0, 170.0], [0.5, 3.0], sel, False, 2.0)
    assert h == [170.0] and n_gap == 0 and n_far == 1


def test_sim_reads_shared_params_in_metres():
    assert sim.PRM["NOS.OVERHANG"] == pytest.approx(0.025)
    assert sim.PRM["NOS.ANCHOR_UP"] == pytest.approx([0.05, 0.30])
    assert sim.PRM["NOS.ANCHOR_DOWN"] == pytest.approx(0.03)
    assert sim.PRM["NOS.GATE_X"] == pytest.approx([0.3, 4.0])


def test_sim_recovers_clean_ascent():
    r = sim.trial(np.random.default_rng(3), True, 1.0, 0.17, 0.28, 8, sb=0.005, slip=False)
    assert r["status"] == "ok" and r["correct"]
    assert np.max(np.abs(r["err_mm"])) < 5

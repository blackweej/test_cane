"""§11 다 대응·구조 단계: 정답을 아는 합성 단면으로 시험한다. 선행, 실기 미검증.

선 관측은 host/f2sim/nosing_sim.py의 scene·observe로 만든다. stereo.py가 쓰지 않는 독립 구현이다.
"""
import copy
import math

import numpy as np
import pytest

from f2meas import params as fparams
from f2meas.riser import FLOOR_IMU, FLOOR_LINE, NOSING, Flag, Status, steps
from f2meas.stereo import (DOUBLE, Camera, Floor, Line, Pair, Point, anchor_ok, beam_search, cast, explain,
                           guard_margin, make_pairs, ncc_half_width, ncc_term, next_ok, pick_floor, solve,
                           sorted_lines, step_ok, surface, triangulate, Ray)
from f2sim import nosing_sim as sim
from yaml12 import load_file

PRM = fparams.load()
ZERO = ((0.0, 0.0), (0.0, 0.0))
SB_DEG = 0.005
HALF = PRM.si("CAM.VFOV") / 2
CAM_U = Camera(0.0, PRM.si("CAM.H_U"), PRM.si("CAM.TILT_U") - HALF, PRM.si("CAM.TILT_U") + HALF)
CAM_L = Camera(0.0, PRM.si("CAM.H_L"), PRM.si("CAM.TILT_L") - HALF, PRM.si("CAM.TILT_L") + HALF)
FLOOR = Floor(0.0, FLOOR_IMU, 0.005)


def lines(obs):
    return [Line(math.radians(b), math.radians(SB_DEG), -1.0, 1.0) for b, *_ in obs]


def observed(up, dist, seed=0, rise=0.17, tread=0.28, n=8, bump=None, slip=False, miss=0.0):
    rng = np.random.default_rng(seed)
    nos, ln = sim.scene(up, dist, rise, tread, n, bump, slip, True)
    u = sim.observe(rng, ln, nos, up, 0.0, sim.HU, sim.PRM["CAM.TILT_U"], SB_DEG, miss)
    low = sim.observe(rng, ln, nos, up, 0.0, sim.HL, sim.PRM["CAM.TILT_L"], SB_DEG, miss)
    return nos, lines(u), lines(low)


def params_with(**over):
    doc = copy.deepcopy(load_file(fparams.DEFAULT_PATH))
    for k, v in over.items():
        doc["keys"][k.replace("__", ".")]["v"] = v
    return fparams.Params(doc)


def pair(i, j, x, z):
    return Pair(i, j, Point(x, z, (0, 0), (0, 0), 0, 0, 0))


def test_triangulated_pairs_contain_the_truth():
    nos, u, low = observed(True, 1.0)
    ps = make_pairs(sorted_lines(u), sorted_lines(low), CAM_U, CAM_L, PRM)
    assert any(abs(p.point.x - 1.0) < 0.005 and abs(p.point.z - 0.17) < 0.005 for p in ps)


def test_gate_drops_far_pairs():
    far = Line(math.atan2(CAM_U.z0, 9.0), 1e-4, -1.0, 1.0)
    far_l = Line(math.atan2(CAM_L.z0, 9.0), 1e-4, -1.0, 1.0)
    assert make_pairs([far], [far_l], CAM_U, CAM_L, PRM) == []


def test_overlap_rejects_lines_on_different_sides():
    x, z = 1.0, 0.17
    bu, bl = CAM_U.beta_to(x, z), CAM_L.beta_to(x, z)
    left = Line(bu, 1e-4, -1.0, -0.5)
    assert make_pairs([left], [Line(bl, 1e-4, 0.5, 1.0)], CAM_U, CAM_L, PRM) == []
    assert len(make_pairs([left], [Line(bl, 1e-4, -1.0, -0.5)], CAM_U, CAM_L, PRM)) == 1


def test_step_limits_and_double():
    a, b, c = pair(0, 0, 1.0, 0.17), pair(1, 1, 1.28, 0.34), pair(2, 2, 1.56, 0.51)
    assert step_ok(a, b, 1, PRM)
    assert not step_ok(a, b, -1, PRM)
    assert not step_ok(a, c, 1, PRM)
    assert step_ok(a, c, 1, PRM, DOUBLE)


def test_order_must_be_preserved():
    a, b = pair(1, 0, 1.0, 0.17), pair(0, 1, 1.28, 0.34)
    assert not next_ok(a, b, 1, [a, b], PRM)


def test_double_step_only_without_middle_pair():
    a, m, c = pair(0, 0, 1.0, 0.17), pair(1, 1, 1.28, 0.34), pair(2, 2, 1.56, 0.51)
    assert next_ok(a, c, 1, [a, c], PRM)
    assert not next_ok(a, c, 1, [a, m, c], PRM)


def test_anchor():
    assert anchor_ok(pair(0, 0, 1.0, 0.17), 1, 0.0, PRM)
    assert not anchor_ok(pair(0, 0, 1.0, 0.34 + 0.17), 1, 0.0, PRM)
    assert anchor_ok(pair(0, 0, 1.0, 0.01), -1, 0.0, PRM)
    assert not anchor_ok(pair(0, 0, 1.0, -0.17), -1, 0.0, PRM)


def test_pick_floor():
    line = triangulate(Ray(0, CAM_U.z0, CAM_U.beta_to(0.8, 0.01), 1e-4), Ray(0, CAM_L.z0, CAM_L.beta_to(0.8, 0.01), 1e-4))
    assert pick_floor(0.0, 0.01, [line], True, PRM).kind == FLOOR_LINE
    assert pick_floor(0.1, 0.01, [line], True, PRM) == Floor(0.1, FLOOR_IMU, 0.01)
    assert pick_floor(0.1, 0.01, [line], False, PRM).kind == FLOOR_LINE
    assert pick_floor(0.1, 0.01, [], False, PRM) is None


def test_cast_matches_simulation_surface():
    nos = [(1.0, 0.17), (1.28, 0.34), (1.56, 0.51)]
    flat, wall = surface(nos, 1, 0.0, PRM)
    sim_h, sim_v = sim.surface(True, nos, 0.0)
    for deg in np.arange(20.0, 60.0, 0.7):
        got = cast(CAM_U, math.radians(deg), flat, wall)
        want = sim.cast(CAM_U.z0, deg, sim_h, sim_v)
        assert got == pytest.approx(want[1:], abs=1e-9)


def test_true_staircase_explains_better_than_shifted():
    nos, u, low = observed(True, 1.0)
    u, low = sorted_lines(u), sorted_lines(low)
    truth = [(float(x), float(z)) for x, z in nos[:3]]
    shifted = [(x + 0.14, z + 0.085) for x, z in truth]
    assert explain(truth, 1, 0.0, u, low, CAM_U, CAM_L, PRM) > explain(shifted, 1, 0.0, u, low, CAM_U, CAM_L, PRM)


@pytest.mark.parametrize("dist", [0.7, 0.85, 1.0])
def test_ascent_recovers_truth(dist):
    nos, u, low = observed(True, dist, seed=int(dist * 10))
    r = solve(u, low, CAM_U, CAM_L, 1, FLOOR, PRM)
    assert r.status == Status.OK
    got = [(e.point.x, e.point.z) for e in r.edges if e.kind == NOSING]
    assert len(got) >= 2
    for (x, z), (tx, tz) in zip(got, nos):
        assert (x, z) == pytest.approx((tx, tz), abs=0.01)


def test_descent_recovers_truth():
    nos, u, low = observed(False, 0.7, seed=4)
    r = solve(u, low, CAM_U, CAM_L, -1, FLOOR, PRM)
    assert r.status == Status.OK
    assert r.edges[0].kind == NOSING
    h = [s.h for s in steps(list(r.edges), -1, PRM, ZERO)]
    assert h == pytest.approx([0.17] * len(h), abs=0.005)


def test_i14_odd_step_survives_correspondence():
    """I14: 20 mm 높은 단 하나가 대응 단계를 지나도 그대로 남는다."""
    _, u, low = observed(True, 0.8, seed=2, bump=(1, 0.02))
    r = solve(u, low, CAM_U, CAM_L, 1, FLOOR, PRM)
    assert r.status == Status.OK
    h = [s.h for s in steps(list(r.edges), 1, PRM, ZERO)]
    assert h[1] == pytest.approx(0.19, abs=0.005)
    assert h[0] == pytest.approx(0.17, abs=0.005)


def test_i15_ambiguous_has_no_values():
    """I15: 여유가 문턱보다 작으면 값을 내지 않는다."""
    _, u, low = observed(True, 1.0)
    r = solve(u, low, CAM_U, CAM_L, 1, FLOOR, params_with(NOS__MARGIN_MIN=10000))
    assert r.status == Status.AMBIGUOUS and r.edges == ()


def test_guard_ignores_same_heights():
    a = (pair(0, 0, 1.0, 0.170), pair(1, 1, 1.28, 0.340))
    b = (pair(0, 1, 1.01, 0.172), pair(1, 2, 1.29, 0.343))
    c = (pair(0, 2, 1.0, 0.170), pair(1, 3, 1.28, 0.400))
    from f2meas.stereo import Hypothesis
    ranked = [Hypothesis(a, 10.0), Hypothesis(b, 9.5), Hypothesis(c, 6.0)]
    assert guard_margin(ranked, PRM) == 4.0
    assert guard_margin(ranked[:2], PRM) == math.inf


def test_no_lines_is_no_stair():
    assert solve([], [], CAM_U, CAM_L, 1, FLOOR, PRM).status == Status.NO_STAIR


def test_no_floor_is_no_stair():
    _, u, low = observed(True, 1.0)
    assert solve(u, low, CAM_U, CAM_L, 1, None, PRM).status == Status.NO_STAIR


def test_single_nosing_in_range_is_ambiguous():
    """2026-11-05 사용자 결정: 측정 범위 안의 노징 1개는 불확실."""
    x, z = 0.9, 0.17
    r = solve([Line(CAM_U.beta_to(x, z), 1e-4, -1.0, 1.0)], [Line(CAM_L.beta_to(x, z), 1e-4, -1.0, 1.0)],
              CAM_U, CAM_L, 1, FLOOR, PRM)
    assert r.status == Status.AMBIGUOUS and r.edges == ()


def test_floor_edge_flags_first_step():
    _, u, low = observed(True, 1.0)
    r = solve(u, low, CAM_U, CAM_L, 1, FLOOR, PRM)
    first = steps(list(r.edges), 1, PRM, ZERO)[0]
    assert first.flags & Flag.FIRST_FROM_IMU
    assert first.h == pytest.approx(0.17, abs=0.005)


def test_gap2_marked_when_a_nosing_is_missing():
    nos, u, low = observed(True, 0.7, slip=False)
    keep_u = [ln for ln in sorted_lines(u) if abs(ln.beta - CAM_U.beta_to(*nos[1])) > 1e-3]
    keep_l = [ln for ln in sorted_lines(low) if abs(ln.beta - CAM_L.beta_to(*nos[1])) > 1e-3]
    r = solve(keep_u, keep_l, CAM_U, CAM_L, 1, FLOOR, params_with(NOS__MARGIN_MIN=-10000))
    assert any(e.gap_before for e in r.edges)


def test_photo_term_can_decide():
    nos, u, low = observed(True, 1.0)
    u, low = sorted_lines(u), sorted_lines(low)
    ps = make_pairs(u, low, CAM_U, CAM_L, PRM)
    plain = beam_search(ps, 1, 0.0, u, low, CAM_U, CAM_L, PRM)
    bonus = beam_search(ps, 1, 0.0, u, low, CAM_U, CAM_L, PRM, photo=lambda seq: 5.0)
    assert bonus[0].score == pytest.approx(plain[0].score + 5.0 * PRM.raw("NOS.W_PHOTO"))


def test_ncc_term():
    rng = np.random.default_rng(0)
    a = rng.normal(100, 20, 200)
    assert ncc_term(a, a * 0.5 + 30, PRM) == pytest.approx(1.0)
    assert ncc_term(a, -a, PRM) == pytest.approx(-1.0)
    assert ncc_term(np.full(200, 90.0), a, PRM) == 0.0


def test_ncc_half_width_is_clipped():
    assert ncc_half_width(1.0, PRM) == PRM.raw("NOS.NCC_PERP_MIN")
    assert ncc_half_width(1000.0, PRM) == PRM.raw("NOS.NCC_PERP_MAX")
    assert ncc_half_width(20.0, PRM) == pytest.approx(20.0 * PRM.raw("NOS.NCC_PERP_FRAC"))

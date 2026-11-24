"""host/biassim: 구동기가 결함을 재현하고 세 안이 뜻대로 움직이는가 (합성 백색 잡음, 시험 3 T3-1.5 선행)."""
import math

import numpy as np
import pytest

from biassim import engine as E
from biassim import scenarios as S
from biassim.build import build, find_gcc
from cane_log.params import params as P

pytestmark = pytest.mark.skipif(find_gcc() is None, reason="gcc가 없다")
DEG = math.radians(1.0)
Z = np.array([0.0, 0.0, 1.0])


@pytest.fixture(scope="module")
def dll():
    return build(11.02)


@pytest.fixture(scope="module")
def noise():
    return E.open_noise(None)


def simulate(dll, noise, cfg, pieces, seed=0):
    """pieces: ("s", 길이, 회전 °/s 또는 None) | ("w", 길이)"""
    tl = E.Timeline(noise.fs)
    spans = []
    for p in pieces:
        if p[0] == "w":
            tl.walk(p[1])
        else:
            rot = None if p[2] is None else E.trapezoid(p[2] * DEG, p[1], Z, step_on=True)
            spans.append(tl.still(p[1], rot=rot))
    w, f, t, truth = tl.arrays(noise, np.random.default_rng(seed))
    return E.run(dll, cfg, w, f, t, 1.0 / noise.fs).ev, truth, spans


CFG = {c.name: c for c in E.CONFIGS}


def agrees(ev):
    return int(np.sum((ev["flags"] & E.AGREE) != 0))


def test_old_rule_takes_slow_rotation(dll, noise):
    """결함 재현(회귀 기준): 옛 규칙은 3 s 회전 0.5 °/s를 바이어스로 바꾼다"""
    ev, truth, sp = simulate(dll, noise, CFG["0"], [("s", 5, None), ("w", 10), ("s", 3, 0.5)])
    e = ev[ev["t"] >= sp[1][0] * E.US]
    assert agrees(e) >= 1
    assert abs(math.degrees(e["b"][:, 2].astype(float).max() - truth[2]) - 0.5) < 0.05


def test_driver_order_matches_still_det(dll, noise):
    """첫 정지는 W′ = STILL.WIN에서 들어가고(0.5 s), 그 뒤 REAPPLY_T 간격으로 다시 낸다"""
    ev, _, sp = simulate(dll, noise, CFG["0"], [("s", 5, None)])
    assert ev["type"][0] == E.ENTER and ev["flags"][0] & E.FIRST
    assert abs(ev["t"][0] / E.US - sp[0][0] - P.STILL_WIN_SI) < 0.02
    d = np.diff(ev["t"].astype(np.int64)) / E.US
    assert np.all(ev["type"][1:] == E.REAPPLY) and np.all(np.abs(d - P.STILL_REAPPLY_T_SI) < 0.02)


def test_a_one_vote_per_stop(dll, noise):
    # 같은 정지의 후보만으로는 바꾸지 않는다
    ev, truth, _ = simulate(dll, noise, CFG["A gap0"], [("s", 5, None), ("w", 10), ("s", 20, 0.5)])
    assert agrees(ev) == 0 and math.degrees(np.abs(ev["b"][-1] - truth).max()) < 0.05
    # 다른 두 정지의 같은 후보는 받는다
    ev, truth, _ = simulate(dll, noise, CFG["A gap2"], [("s", 5, None), ("w", 10), ("s", 3, 0.5), ("w", 10), ("s", 3, 0.5)])
    assert agrees(ev) == 1
    # 다른 값이면 받지 않는다
    ev, truth, _ = simulate(dll, noise, CFG["A gap2"], [("s", 5, None), ("w", 10), ("s", 3, 0.5), ("w", 10), ("s", 3, -0.5)])
    assert agrees(ev) == 0


def test_a_gap_min_joins_flicker(dll, noise):
    """회전 중 짧게 깨진 정지: gap 0이면 두 정지로 보고 받고, gap_min보다 짧으면 같은 정지로 본다"""
    pc = [("s", 5, None), ("w", 10), ("s", 4, 0.5), ("w", 0.5), ("s", 4, 0.5)]
    assert agrees(simulate(dll, noise, CFG["A gap0"], pc)[0]) >= 1
    assert agrees(simulate(dll, noise, CFG["A gap10"], pc)[0]) == 0


def test_b_duration(dll, noise):
    ev, truth, _ = simulate(dll, noise, CFG["B T10"], [("s", 5, None), ("w", 10), ("s", 6, 0.5)])
    assert agrees(ev) == 0
    ev, truth, sp = simulate(dll, noise, CFG["B T10"], [("s", 5, None), ("w", 10), ("s", 25, 0.5)])
    assert agrees(ev) >= 1


def test_c_only_gate(dll, noise):
    ev, truth, _ = simulate(dll, noise, CFG["C"], [("s", 5, None), ("w", 10), ("s", 20, 0.5)])
    assert agrees(ev) == 0 and math.degrees(np.abs(ev["b"][-1] - truth).max()) < 0.05
    # D·Δt가 넓어지면 첫 후보를 받는다(0.1 °/s, 130 s 뒤). 받아도 가중 평균이라 b̂은 일부만 움직인다
    ev, truth, sp = simulate(dll, noise, CFG["C"], [("s", 5, None), ("w", 130), ("s", 5, 0.1)])
    e = ev[(ev["t"] >= sp[1][0] * E.US) & (ev["type"] == E.ENTER)]
    assert e["flags"][0] == E.ACCEPT
    assert math.degrees(np.abs(e["b"][0] - truth).max()) > 0.005


def test_firmware_equals_a_gap5(dll, noise):
    """펌웨어(원본 stopinit.c)의 규칙 = 시뮬 안 A gap5(STILL.BIAS_VOTE_GAP): 회전·깜빡임·두 정지 일치에서 사건열이 비트 단위로 같다"""
    assert P.STILL_BIAS_VOTE_GAP == CFG["A gap5"].gap_min
    for pc in ([("s", 5, None), ("w", 10), ("s", 20, 0.5)],
               [("s", 5, None), ("w", 10), ("s", 3, 0.5), ("w", 10), ("s", 3, 0.5)],
               [("s", 5, None), ("w", 10), ("s", 4, 0.5), ("w", 0.5), ("s", 4, 0.5), ("w", 4), ("s", 4, 0.5)],
               [("s", 5, None), ("w", 10), ("s", 3, 0.5), ("w", 10), ("s", 3, -0.5), ("w", 8), ("s", 6, 2.0), ("w", 5), ("s", 3, None)]):
        a, fw = (simulate(dll, noise, c, pc)[0] for c in (CFG["A gap5"], E.FW))
        assert a.tobytes() == fw.tobytes()


def test_firmware_ignores_one_slow_rotation(dll, noise):
    ev, truth, _ = simulate(dll, noise, E.FW, [("s", 5, None), ("w", 10), ("s", 20, 0.5)])
    assert agrees(ev) == 0 and math.degrees(np.abs(ev["b"][-1] - truth).max()) < 0.05


def test_variants_same_when_gate_passes(dll, noise):
    """게이트를 통과하는 정상 정지에서는 모든 안과 펌웨어의 b̂이 비트 단위로 같다"""
    pc = [("s", 5, None), ("w", 10), ("s", 3, None), ("w", 10), ("s", 3, None)]
    ref = simulate(dll, noise, CFG["0"], pc)[0]
    for c in E.CONFIGS + [E.FW]:
        ev = simulate(dll, noise, c, pc)[0]
        assert ev["b"].tobytes() == ref["b"].tobytes(), c.name


def test_deterministic(dll, noise):
    cell = dict(w=0.5, dur=5, dt=10, prof="ramp")
    for name in ("0", "A gap2", "B T10", "C"):
        a = S.run_cell("S1", cell, 3, noise, dll, configs=[CFG[name]])
        b = S.run_cell("S1", cell, 3, noise, dll, configs=[CFG[name]])
        assert a == b
    pc = [("s", 5, None), ("w", 10), ("s", 8, 0.5)]
    assert simulate(dll, noise, CFG["B T5"], pc)[0].tobytes() == simulate(dll, noise, CFG["B T5"], pc)[0].tobytes()


def test_walk_yaw_err(dll):
    """방위 오차: z축 1 °/s를 10 s면 −10°(b̂이 크면 참보다 덜 돈다)"""
    assert abs(E.walk_yaw_err_deg(dll, [0, 0, DEG], 10.0, 1 / 1713.0) + 10.0) < 0.05

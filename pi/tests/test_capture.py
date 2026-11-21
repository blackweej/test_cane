"""capture: 가짜 백엔드로 노출 순서, 노출 고정, 전환 방식을 본다. 선행, 실기 미검증(Pi 하드웨어 경로는 시험하지 않는다)."""
import math

import numpy as np
import pytest

from f2meas import params as fparams
from f2meas.capture import CAMERA_OF, Capturer, Lock, lock_from_meter, parse_seq
from f2meas.nosing import motion_pairs
from f2meas.stereo import Line

PRM = fparams.load()
EXP_MAX_US = PRM.si("CAP.EXP_MAX") / PRM.unit("us")
SHADE = {"U": 50, "L": 200}


class FakeBackend:
    def __init__(self, auto_exp_us=40000.0, auto_gain=2.0, gain_max=8.0):
        self.selected = None
        self.opened = None
        self.calls = []
        self.controls = {}
        self.auto = (auto_exp_us, auto_gain)
        self._gain_max = gain_max
        self.t = 0

    def select(self, cam, i2c):
        self.selected = cam
        self.calls.append(("select", cam, i2c))

    def open(self):
        self.opened = self.selected
        self.calls.append(("open", self.selected))

    def close(self):
        self.calls.append(("close",))

    def frame(self, controls):
        self.controls.update(controls or {})
        self.calls.append(("frame", self.selected))
        if self.controls.get("AeEnable", True):
            exp, gain = self.auto
        else:
            exp, gain = self.controls["ExposureTime"], self.controls["AnalogueGain"]
        img = np.full((4, 6), SHADE[self.selected], dtype=np.uint8)
        return img, {"ExposureTime": exp, "AnalogueGain": gain, "ColourGains": (1.5, 1.2), "SensorTimestamp": self.t}

    def gain_max(self):
        return self._gain_max

    def sleep(self, s):
        self.calls.append(("sleep", s))
        self.t += 1

    def now_ns(self):
        self.t += 1
        return self.t


def test_parse_seq():
    assert parse_seq("A1-B-A2") == ["A1", "B", "A2"]
    assert parse_seq("A1-B") == ["A1", "B"]
    for bad in ("B-A1", "A1-C", "A1-B-B", ""):
        with pytest.raises(ValueError):
            parse_seq(bad)


def test_lock_caps_exposure_and_compensates_gain():
    lk = lock_from_meter(4 * EXP_MAX_US, 2.0, (1.5, 1.2), 100.0, PRM)
    assert lk.exposure_us == round(EXP_MAX_US)
    assert lk.gain == pytest.approx(8.0)
    assert lk.colour_gains == (1.5, 1.2)
    assert lk.controls()["AeEnable"] is False and lk.controls()["AwbEnable"] is False


def test_lock_respects_gain_max_and_short_exposure():
    assert lock_from_meter(4 * EXP_MAX_US, 2.0, None, 5.0, PRM).gain == 5.0
    lk = lock_from_meter(EXP_MAX_US / 2, 3.0, None, 5.0, PRM)
    assert lk.exposure_us == round(EXP_MAX_US / 2) and lk.gain == 3.0
    assert "AwbEnable" not in lk.controls()


@pytest.mark.parametrize("switch", ["pins", "reopen"])
def test_sequence_cameras_and_lock(switch):
    b = FakeBackend()
    cap = Capturer(b, PRM, switch)
    cap.init()
    frames, info = cap.shoot()
    seq = parse_seq(PRM.raw("CAP.SEQ"))
    assert [f.name for f in frames] == seq
    assert [f.camera for f in frames] == [CAMERA_OF[n] for n in seq]
    for f in frames:
        assert int(f.image[0, 0]) == SHADE[f.camera]        # 그 카메라의 영상
        assert f.meta["exposure_us"] <= EXP_MAX_US           # 세 노출 모두 고정값
        assert f.meta["exposure_us"] == info["lock"]["exposure_us"]
        assert f.meta["gain"] == pytest.approx(info["lock"]["gain"])
    assert info["switch"] == switch and info["params_version"] == PRM.version


def test_pins_mode_switches_without_reopening():
    b = FakeBackend()
    cap = Capturer(b, PRM, "pins")
    cap.init()
    n_open = sum(c[0] == "open" for c in b.calls)
    cap.shoot()
    assert sum(c[0] == "open" for c in b.calls) == n_open           # 측정 중 다시 열지 않는다
    later = [c for c in b.calls if c[0] == "select"][len(("L", "U")):]
    assert later and all(c[2] is False for c in later)               # 핀만 바꾼다(I²C 안 씀)


def test_reopen_mode_reopens_each_exposure():
    b = FakeBackend()
    cap = Capturer(b, PRM, "reopen")
    cap.init()
    cap.shoot()
    opens = [c for c in b.calls if c[0] == "open"]
    assert len(opens) == len(parse_seq(PRM.raw("CAP.SEQ")))         # 측광은 A1 카메라를 연 채로 쓴다
    assert all(c[2] for c in b.calls if c[0] == "select")


def test_discard_frames_before_each_exposure():
    b = FakeBackend()
    cap = Capturer(b, PRM, "pins")
    cap.init()
    start = len(b.calls)
    cap.shoot()
    n = sum(c[0] == "frame" for c in b.calls[start:])
    meter = 1 + 1
    assert n == meter + len(parse_seq(PRM.raw("CAP.SEQ"))) * (PRM.raw("CAP.DISCARD") + 1)


def test_shoot_requires_init():
    with pytest.raises(RuntimeError):
        Capturer(FakeBackend(), PRM).shoot()


def test_motion_pairs_mutual_nearest():
    a = [Line(math.radians(b), math.radians(0.01), -1, 1) for b in (40.0, 35.0, 30.0)]
    b = [Line(math.radians(b), math.radians(0.01), -1, 1) for b in (40.02, 34.99, 33.0)]
    got = motion_pairs(a, b)
    assert [round(math.degrees(p.dbeta), 6) for p in got] == [0.02, -0.01]       # 30°는 33°와 상호 최근접이 아니다
    assert got[0].sigma == pytest.approx(math.hypot(math.radians(0.01), math.radians(0.01)))
    assert motion_pairs([], b) == []

"""차례 촬영 (명세 §11 capture.py, 최종 v3 §3.5·§11.2). 선행, 실기 미검증.

어댑터 선택 → CAP.SEQ(A1 위 → B 아래 → A2 위) → 노출마다 Y 채널.
A1 카메라에서 자동 노출·화이트밸런스로 한 번 재고(측광), 노출을 CAP.EXP_MAX 안으로 줄이며 이득으로 밝기를 맞춘 뒤
그 값을 세 노출 모두에 고정한다(CAP.EXPO_LOCK).
  [제안] 측광 프레임을 따로 두고 A1부터 고정값으로 찍는다. 명세는 "A1에서 정해 B·A2에 고정"이라 A1 자체를 어느 값으로
  찍는지 적지 않았다. 셋을 같은 값으로 찍어야 광도 항과 A1–A2 비교가 같은 조건이 된다.
  [제안] 노출을 줄인 만큼 이득을 올린다(노출 × 이득 유지). 이득 상한은 카메라가 알려 주는 범위.

전환 방식 두 가지(M12 비교용):
  pins   — 두 센서를 한 번씩 초기화해 둔 뒤 선택 핀만 바꾼다(Arducam previewOpencv.py 방식).
  reopen — 노출마다 카메라를 닫고, 핀·I²C로 고른 뒤 다시 연다(AdapterTestDemo.py 방식).
  출처: github.com/ArduCAM/RaspberryPi, Multi_Camera_Adapter/Multi_Adapter_Board_4Channel/Multi_Camera_Adapter_V2.2_python
  (커밋 34e9637). 값은 f2_nosing_params.yaml의 CAP.MUX_*·CAP.SETTLE·CAP.DISCARD.
  VERIFY(Pi 실기, M12): pins 방식에서 set_controls가 지금 고른 센서에 닿는지(I²C 채널은 초기화 때 마지막 것에 남는다).
  메타데이터의 노출·이득을 프레임마다 기록하니, 요청값과 다르면 보고서에서 드러난다.

촬영 펄스(GPIO23, Pico 연동)는 service.py가 shoot(on_frame=...)으로 노출마다 낸다(세션 3). 하지 않는 것: 측정 원본 보관 개수 관리.
"""
from __future__ import annotations

import subprocess
import time
from dataclasses import dataclass

import numpy as np

from .params import Params
from .record import Frame

CAMERA_OF = {"A1": "U", "B": "L", "A2": "U"}
SWITCH_MODES = ("pins", "reopen")
CH_KEY = {"U": "CAP.MUX_CH_U", "L": "CAP.MUX_CH_L"}
SEL = ("sel0", "sel1", "sel2")


def parse_seq(text: str) -> list:
    """CAP.SEQ 문자열("A1-B-A2" 또는 "A1-B") → 노출 이름 목록."""
    names = text.split("-")
    if any(n not in CAMERA_OF for n in names) or names[0] != "A1" or len(set(names)) != len(names):
        raise ValueError(f"CAP.SEQ {text!r}를 알 수 없다")
    return names


@dataclass(frozen=True)
class Lock:
    exposure_us: int
    gain: float
    colour_gains: tuple | None

    def controls(self) -> dict:
        c = {"AeEnable": False, "ExposureTime": self.exposure_us, "AnalogueGain": self.gain}
        if self.colour_gains is not None:
            c.update(AwbEnable=False, ColourGains=self.colour_gains)
        return c


def lock_from_meter(exposure_us: float, gain: float, colour_gains, gain_max: float, params: Params) -> Lock:
    """측광값 → 고정값. 노출 ≤ CAP.EXP_MAX, 줄인 비율만큼 이득을 올리되 gain_max를 넘지 않는다."""
    exp_max_us = params.si("CAP.EXP_MAX") / params.unit("us")
    exp = min(float(exposure_us), exp_max_us)
    g = min(float(gain) * float(exposure_us) / exp, gain_max) if exp > 0 else float(gain)
    return Lock(int(round(exp)), g, None if colour_gains is None else tuple(float(c) for c in colour_gains))


class Capturer:
    """backend는 select(cam, i2c), open(), close(), frame(controls) → (Y, meta), gain_max(), sleep(s), now_ns()를 갖는다."""

    def __init__(self, backend, params: Params, switch: str = "pins"):
        if switch not in SWITCH_MODES:
            raise ValueError(f"전환 방식 {switch!r}")
        if params.raw("CAP.EXPO_LOCK") is not True:
            raise ValueError("CAP.EXPO_LOCK = false 경로는 명세에 없다")
        self.b, self.p, self.switch = backend, params, switch
        self.seq = parse_seq(params.raw("CAP.SEQ"))
        self.current = None
        self.ready = False

    def _settle(self, which: str):
        self.b.sleep(self.p.si("CAP.SETTLE", which))

    def _discard(self, controls=None):
        for _ in range(self.p.raw("CAP.DISCARD")):
            self.b.frame(controls)

    def init(self):
        """pins: 아래 → 위 순서로 한 번씩 골라 열고, 위 카메라를 연 채로 둔다. reopen: 아무것도 열지 않는다."""
        if self.switch == "pins":
            for cam in ("L", "U"):
                self.b.select(cam, True)
                self._settle("init")
                self.b.close()
                self.b.open()
                self._settle("warmup")
            self.current = "U"
        self.ready = True

    def _go(self, cam: str):
        if cam == self.current:
            return
        if self.switch == "pins":
            self.b.select(cam, False)
            self._settle("select")
        else:
            self.b.close()
            self.b.select(cam, True)
            self._settle("init")
            self.b.open()
        self.current = cam

    def meter(self) -> tuple[Lock, dict]:
        """A1 카메라에서 자동 노출로 한 프레임을 재고 고정값을 낸다."""
        self._go(CAMERA_OF[self.seq[0]])
        auto = {"AeEnable": True, "AwbEnable": True}
        self.b.frame(auto)
        self._settle("warmup")
        _, md = self.b.frame(auto)
        lock = lock_from_meter(md["ExposureTime"], md["AnalogueGain"], md.get("ColourGains"), self.b.gain_max(), self.p)
        return lock, md

    def shoot(self, on_frame=None) -> tuple[list, dict]:
        """한 측정. 돌려주는 값 (Frame 목록(노출 순서), 측정 정보). on_frame(이름)은 노출 프레임을 받은 직후마다 부른다(촬영 펄스)."""
        if not self.ready:
            raise RuntimeError("init()을 먼저 부른다")
        t0 = self.b.now_ns()
        lock, md = self.meter()
        t_meter = self.b.now_ns()
        frames = []
        for name in self.seq:
            cam = CAMERA_OF[name]
            t_sw = self.b.now_ns()
            self._go(cam)
            self._discard(lock.controls())
            y, fm = self.b.frame(lock.controls())
            t_end = self.b.now_ns()
            if on_frame is not None:
                on_frame(name)
            frames.append(Frame(name, cam, np.ascontiguousarray(y, dtype=np.uint8), {
                "t_ns": t_end - t0,
                "switch_ns": t_end - t_sw,
                "sensor_ts_ns": fm.get("SensorTimestamp"),
                "exposure_us": fm.get("ExposureTime"),
                "gain": fm.get("AnalogueGain"),
                "colour_gains": fm.get("ColourGains"),
            }))
        info = {
            "seq": "-".join(self.seq),
            "switch": self.switch,
            "params_version": self.p.version,
            "lock": {"exposure_us": lock.exposure_us, "gain": lock.gain, "colour_gains": lock.colour_gains},
            "meter": {"exposure_us": md.get("ExposureTime"), "gain": md.get("AnalogueGain")},
            "meter_ns": t_meter - t0,
            "total_ns": self.b.now_ns() - t0,
        }
        return frames, info

    def close(self):
        self.b.close()
        self.ready = False
        self.current = None


class PiBackend:
    """Pi 4 + Arducam V2.2 + IMX219. picamera2·gpiozero는 Pi에만 있으므로 여기서만 가져온다.

    VERIFY(Pi 실기): create_still_configuration의 YUV420 main 배열이 (h·3/2, w) 모양이고 위 h줄이 Y인지,
    메타데이터 키(ExposureTime µs, AnalogueGain, ColourGains, SensorTimestamp ns), camera_controls["AnalogueGain"]이
    (최소, 최대, 기본)인지. picamera2 매뉴얼(datasheets.raspberrypi.com/camera/picamera2-manual.pdf)로 확인한다.
    """

    def __init__(self, params: Params):
        from gpiozero import DigitalOutputDevice
        self.p = params
        self.pins = {s: DigitalOutputDevice(params.raw("CAP.MUX_GPIO", s)) for s in SEL}
        self.w, self.h = params.raw("CAP.RES", "w"), params.raw("CAP.RES", "h")
        self.cam = None

    def select(self, cam: str, i2c: bool):
        ch = self.p.raw(CH_KEY[cam])
        for s in SEL:
            self.pins[s].value = ch[s]
        if i2c:
            bus = self.p.raw("CAP.MUX_I2C")
            subprocess.run(["i2cset", "-y", str(bus["bus"]), hex(bus["addr"]), hex(bus["reg"]), hex(ch["i2c"])],
                           check=True)

    def open(self):
        from picamera2 import Picamera2
        self.cam = Picamera2()
        self.cam.configure(self.cam.create_still_configuration(main={"size": (self.w, self.h), "format": "YUV420"}))
        self.cam.start()

    def close(self):
        if self.cam is not None:
            self.cam.close()
            self.cam = None

    def frame(self, controls):
        if controls:
            self.cam.set_controls(controls)
        req = self.cam.capture_request()
        try:
            arr = req.make_array("main")
            md = req.get_metadata()
        finally:
            req.release()
        return arr[:self.h, :self.w], md

    def gain_max(self) -> float:
        return float(self.cam.camera_controls["AnalogueGain"][1])

    @staticmethod
    def sleep(s: float):
        time.sleep(s)

    @staticmethod
    def now_ns() -> int:
        return time.monotonic_ns()

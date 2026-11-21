"""F2 측정 서비스 (명세 §11 service.py, §6.5 시퀀스의 Pi 쪽). systemd가 부팅 때 띄운다(pi/system). 선행, 실기 미검증.

  python -m f2meas.service [--params …] [--port /dev/serial0] [--no-gpio]

1. f2_nosing_params.yaml을 읽는다. 키가 없거나 null이면 READY를 보내지 않고 끝낸다(I16) → Pico pi_power 기동 상한 → FAULT.
2. 카메라를 초기화하고 READY(PI.SW_VERSION, calib_id, params_version)를 ACK가 올 때까지 보낸다.
   살아있음 GPIO24는 커널 gpio-poweroff 오버레이가 낸다(커널이 도는 동안 높음, 종료 끝에 낮음. pi/system/config.txt, VERIFY).
3. CAPTURE_REQ → 차례 촬영(CAP.SEQ). 노출 프레임을 받을 때마다 GPIO23 촬영 펄스(PI.CAP_PULSE). 끝나면 CAPTURE_DONE.
   POSES(같은 req_id) → 계산(pipeline.solve_full) → RESULT v3. RETRY → 다시 찍는다. ABORT → 버린다. HALT → poweroff.
   상태가 OK가 아니면 단별 필드를 비운다(I15, cane_log.uart.encode_result). 모호한 결과를 값으로 바꾸지 않는다.
   카메라·어댑터 예외 → RESULT CAM_ERR. 보정 파일이 없거나 계산 예외 → FAIL(3 내부 오류).
[임시: 세션 3] 계산은 지그 경로(보정 중력, CAM.H_U, 바닥 σ = PI.FLOOR_SIGMA)다. CAPTURE_REQ의 g_B·m_B·품질·방향 힌트와 POSES는
   측정 원본에 남기기만 한다. 쓰려면 카메라↔몸체 외부 파라미터가 보정 파일에 있어야 한다(pipeline.py).
측정 원본(Y 3장 + CAPTURE_REQ + POSES + RESULT + 파라미터 판)은 PI.DATA_DIR 아래 측정마다 한 폴더(record.py).
"""
from __future__ import annotations

import argparse
import datetime
import subprocess
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from f2meas import calib as fcalib  # noqa: E402
from f2meas import params as fparams  # noqa: E402
from f2meas import pipeline, record  # noqa: E402
from f2meas.riser import Status  # noqa: E402
from f2meas.uart_link import RP, U, Link  # noqa: E402


class GpioPulse:
    """GPIO23 촬영 펄스(PI.GPIO.capture, 폭 PI.CAP_PULSE). gpiozero는 Pi에만 있다."""

    def __init__(self, prm):
        from gpiozero import DigitalOutputDevice
        self.dev = DigitalOutputDevice(prm.raw("PI.GPIO", "capture"))
        self.width = prm.si("PI.CAP_PULSE")

    def fire(self):
        self.dev.on()
        time.sleep(self.width)
        self.dev.off()


class NoPulse:
    def fire(self):
        pass


class Service:
    def __init__(self, link: Link, capturer, pulse, prm, cal, recorder=None, poweroff=None, clock=time.monotonic):
        self.link, self.cap, self.pulse, self.prm, self.cal = link, capturer, pulse, prm, cal
        self.recorder = recorder
        self.poweroff = poweroff or (lambda: subprocess.run(["systemctl", "poweroff"], check=False))
        self.clock = clock
        self.req = None        # 지금 측정의 CaptureReq
        self.req_raw = b""
        self.frames = None
        self.info = None
        self.halted = False
        self.log: list[str] = []

    # ── 시작 ──
    def ready(self, tries: int | None = None) -> bool:
        cid = self.cal.calib_id if self.cal is not None else 0
        payload = U.encode_ready(self.prm.raw("PI.SW_VERSION"), cid, self.prm.version)
        n = 0
        while tries is None or n < tries:
            if self.link.send(U.T_READY, payload):
                return True
            n += 1
        return False

    # ── 사건 ──
    def handle(self, t: int, p: bytes):
        if t == U.T_CAPTURE_REQ:
            try:
                r = U.decode_capture_req(p)
            except U.FrameError:
                self.log.append("CAPTURE_REQ 형식 오류")
                return
            self.req, self.req_raw = r, bytes(p)
            self._capture()
        elif t == U.T_RETRY:
            req, _ = U.decode_req_id(p, False)
            if self.req is not None and req == self.req.req_id:
                self._capture()
        elif t == U.T_POSES:
            req, ex = U.decode_poses(p)
            if self.req is None or req != self.req.req_id or self.frames is None:
                self.log.append(f"POSES req_id {req}: 지금 측정이 아니다")
                return
            self._result(bytes(p), ex)
        elif t == U.T_ABORT:
            req, why = U.decode_req_id(p, True)
            if self.req is not None and req == self.req.req_id:
                self.log.append(f"ABORT req_id {req} 사유 {why}")
                self.req, self.frames = None, None
        elif t == U.T_HALT:
            self.halted = True
            self.poweroff()
        elif t == U.T_PING:
            self.link.send(U.T_PONG)

    def _capture(self):
        self.frames = None
        try:
            frames, info = self.cap.shoot(on_frame=lambda name: self.pulse.fire())
        except Exception as e:   # 카메라·어댑터 응답 없음 → RESULT CAM_ERR(§6.5 표)
            self.log.append(f"촬영 실패: {e}")
            self._send_result(Status.CAM_ERR, [], None, None)
            self.req = None
            return
        self.frames, self.info = frames, info
        self.link.send(U.T_CAPTURE_DONE, U.encode_req_id(self.req.req_id))

    def _result(self, poses_raw: bytes, exposures):
        req = self.req
        if self.cal is None:
            self.log.append("보정 파일이 없다")
            self.link.send(U.T_FAIL, U.encode_req_id(req.req_id, U.FAIL_INTERNAL))
            self.req = self.frames = None
            return
        try:
            res = pipeline.solve_full(self.frames, {}, self.prm, self.cal, self.prm.si("PI.FLOOR_SIGMA"))
        except Exception as e:
            self.log.append(f"계산 실패: {e}")
            self.link.send(U.T_FAIL, U.encode_req_id(req.req_id, U.FAIL_INTERNAL))
            self.req = self.frames = None
            return
        st = Status[res["status"]]
        steps = [U.step_from_si(s["h"], s["w"], s["sigma_h"], s["flags"]) for s in res["steps"]][:RP.F2_STEPS_MAX]
        payload = self._send_result(st, steps, res.get("psi"), pipeline.first_nosing_x(res.get("edges", [])))
        if self.recorder is not None:
            try:
                self.recorder(self.frames, {**(self.info or {}), "capture_req": self.req_raw.hex(),
                                            "poses": poses_raw.hex(), "result": payload.hex(),
                                            "exposures": [[t, list(q)] for t, q in exposures], "solve": {
                                                k: res[k] for k in ("status", "psi", "steps", "timing") if k in res}})
            except OSError as e:
                self.log.append(f"측정 원본 기록 실패: {e}")
        self.req = self.frames = None

    def _send_result(self, st: Status, steps, psi, x_first) -> bytes:
        ok = st == Status.OK
        payload = U.encode_result(self.req.req_id, int(st), pipeline.ASCENT if ok else 0,
                                  U.psi_from_si(psi) if ok and psi is not None else 0,
                                  U.x_from_si(x_first) if ok and x_first is not None else 0,
                                  self.prm.version, steps if ok else [])
        if not self.link.send(U.T_RESULT, payload):
            self.log.append("RESULT ACK 없음")
        return payload

    def run(self):
        while not self.halted:
            f = self.link.get(timeout=RP.UART_LINK_ACK_TIMEOUT_SI)
            if f is not None:
                ftype, _seq, payload = f
                self.handle(ftype, payload)


def make_recorder(prm):
    root = Path(prm.raw("PI.DATA_DIR"))

    def rec(frames, info):
        name = datetime.datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        record.save(root / name, frames, info)
    return rec


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--params", type=Path, default=fparams.DEFAULT_PATH)
    ap.add_argument("--port", help="UART 장치(기본 PI.UART_DEV)")
    ap.add_argument("--no-gpio", action="store_true", help="촬영 펄스를 내지 않는다(벤치에서 Pico 없이)")
    ap.add_argument("--switch", default="pins", choices=("pins", "reopen"))
    a = ap.parse_args(argv)
    try:
        prm = fparams.load(a.params)
    except fparams.ParamError as e:   # I16: READY를 보내지 않는다
        print(f"f2meas.service: 파라미터 오류, 시작하지 않는다: {e}", file=sys.stderr)
        return 1
    cal = None
    cpath = Path(prm.raw("PI.CALIB_PATH"))
    if cpath.exists():
        cal = fcalib.load(cpath)
    else:
        print(f"f2meas.service: 보정 파일 {cpath} 없음 — 측정마다 FAIL(내부 오류)", file=sys.stderr)
    import serial   # pyserial (pi/requirements.txt)
    from f2meas.capture import Capturer, PiBackend
    port = serial.Serial(a.port or prm.raw("PI.UART_DEV"), baudrate=RP.UART_LINK_BAUD,
                         timeout=RP.UART_LINK_ACK_TIMEOUT_SI)
    link = Link(port)
    link.start()
    cap = Capturer(PiBackend(prm), prm, a.switch)
    try:
        cap.init()
    except Exception as e:   # 카메라가 없어도 READY는 보낸다: 측정은 CAM_ERR로 끝난다
        print(f"f2meas.service: 카메라 초기화 실패: {e}", file=sys.stderr)
    svc = Service(link, cap, NoPulse() if a.no_gpio else GpioPulse(prm), prm, cal, make_recorder(prm))
    svc.ready()
    svc.run()
    return 0


if __name__ == "__main__":
    sys.exit(main())

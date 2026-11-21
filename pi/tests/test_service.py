"""Pi 측정 서비스·UART 시험 (명세 §9.2, §11 service.py). 가짜 Pico 포트로 프레임 흐름을 본다.

  - uart_link: 기준 벡터(uart.*) 프레임을 끊고, ACK를 바로 보내고, 같은 seq·CRC는 넘기지 않으며, ACK가 없으면 retries회 다시 보낸다
  - service: READY → CAPTURE_REQ → 노출마다 펄스 → CAPTURE_DONE → POSES → RESULT(req_id), RETRY는 다시 찍기, ABORT는 버림,
    지난 req_id의 POSES는 무시, HALT는 poweroff, 촬영 예외 → RESULT CAM_ERR(n = 0, I15), 보정 없음 → FAIL(3)
  - I16: yaml에서 PI.* 키 하나를 지우면 서비스가 READY 없이 끝난다(종료 코드 1)
"""
import json
from pathlib import Path

import numpy as np
import pytest

from f2meas import params as fparams
from f2meas import pipeline, service
from f2meas.record import Frame
from f2meas.uart_link import RP, U, FrameParser, Link

ROOT = Path(__file__).resolve().parents[2]
PRM = fparams.load()
GOLDEN = json.loads((ROOT / "contract" / "golden_vectors.json").read_text(encoding="utf-8"))


class FakePico:
    """Pi가 쓴 바이트를 받는다. auto_ack면 ACK가 아닌 프레임마다 Pico처럼 ACK를 link에 넣는다."""

    def __init__(self, auto_ack=True):
        self.link = None
        self.auto_ack = auto_ack
        self.parser = FrameParser()
        self.frames = []   # (종류, seq, 페이로드)
        self.seq = 0

    def write(self, b):
        for f in self.parser.feed(b):
            t, seq, p = U.decode_frame(f)
            self.frames.append((t, seq, p))
            if self.auto_ack and t != U.T_ACK:
                self.link.feed(U.encode_ack(seq))

    def read(self, n):
        return b""

    def send(self, t, p=b""):
        """Pico → Pi 프레임 하나를 link에 넣고 그 프레임을 꺼내 서비스에 넘길 수 있게 돌려준다."""
        self.link.feed(U.encode_frame(t, self.seq, p))
        self.seq = (self.seq + 1) % U.SEQ_MOD
        return self.link.get(timeout=0)

    def sent(self, t):
        return [x for x in self.frames if x[0] == t]


def make_link(auto_ack=True):
    pico = FakePico(auto_ack)
    link = Link(pico)
    pico.link = link
    return pico, link


def test_parser_and_golden_frames():
    p = FrameParser()
    raw = b"".join(bytes.fromhex(GOLDEN["uart"][k]["hex"]) for k in ("ready", "result_v3", "halt"))
    out = p.feed(b"\x00\x11" + raw[:7]) + p.feed(raw[7:])
    assert [U.decode_frame(f)[0] for f in out] == [U.T_READY, U.T_RESULT, U.T_HALT]


def test_link_acks_and_dedupes():
    pico, link = make_link()
    frame = bytes.fromhex(GOLDEN["uart"]["retry"]["hex"])
    link.feed(frame)
    link.feed(frame)   # 같은 seq·같은 CRC: ACK만 다시
    assert len(pico.sent(U.T_ACK)) == 2 and link.stats["dup"] == 1
    assert link.get(timeout=0)[0] == U.T_RETRY and link.get(timeout=0) is None
    other = U.encode_frame(U.T_ABORT, U.decode_frame(frame)[1], U.encode_req_id(12, U.ABORT_TIMEOUT))
    link.feed(other)   # 같은 seq, 다른 프레임(Pico가 다시 켜짐): 넘긴다
    assert link.get(timeout=0)[0] == U.T_ABORT


def test_link_retries_then_fails():
    pico, link = make_link(auto_ack=False)
    t = [0.0]

    def clock():
        t[0] += RP.UART_LINK_ACK_TIMEOUT_SI   # 부를 때마다 시간 초과
        return t[0]
    link.clock = clock
    assert not link.send(U.T_CAPTURE_DONE, U.encode_req_id(3))
    assert len(pico.frames) == RP.UART_LINK_RETRIES + 1 and link.stats["fail"] == 1


class FakeCap:
    def __init__(self, n=3, fail=False):
        self.n, self.fail, self.shots = n, fail, 0

    def shoot(self, on_frame=None):
        if self.fail:
            raise RuntimeError("어댑터 응답 없음")
        self.shots += 1
        frames = []
        for name, cam in (("A1", "U"), ("B", "L"), ("A2", "U"))[:self.n]:
            frames.append(Frame(name, cam, np.zeros((4, 4), np.uint8), {}))
            on_frame(name)
        return frames, {"seq": "A1-B-A2"}


class Pulse:
    def __init__(self):
        self.n = 0

    def fire(self):
        self.n += 1


class Cal:
    calib_id = 0x00030007


def fake_solve(status="OK"):
    def solve(frames, info, prm, cal, floor_sigma):
        assert floor_sigma == pytest.approx(prm.si("PI.FLOOR_SIGMA"))
        steps = [{"h": 0.170, "w": 0.280, "sigma_h": 0.00045, "flags": 0},
                 {"h": 0.172, "w": 0.281, "sigma_h": 0.0005, "flags": 0},
                 {"h": 0.191, "w": 0.279, "sigma_h": 0.0006, "flags": 0}] if status == "OK" else []
        edges = [{"x": 1.02, "kind": "nosing"}] if status == "OK" else []
        return {"status": status, "psi": -0.0218, "steps": steps, "edges": edges, "timing": {}}
    return solve


def capture_req(req_id=12):
    return U.encode_capture_req(req_id, (0.0, 0.0, 1.0), (0.0, 0.0, -0.8333333), 1, 200, 1)


def poses(req_id=12):
    q = (1.0, 0.0, 0.0, 0.0)
    return U.encode_poses(req_id, [(0, q), (310000, q), (620000, q)])


def run_one(svc, pico, req_id=12):
    f = pico.send(U.T_CAPTURE_REQ, capture_req(req_id))
    svc.handle(f[0], f[2])
    f = pico.send(U.T_POSES, poses(req_id))
    svc.handle(f[0], f[2])


def test_service_measurement_flow(monkeypatch):
    monkeypatch.setattr(pipeline, "solve_full", fake_solve())
    pico, link = make_link()
    recs = []
    svc = service.Service(link, FakeCap(), Pulse(), PRM, Cal(), recorder=lambda fr, info: recs.append(info))
    assert svc.ready(tries=1)
    r = U.decode_ready(pico.sent(U.T_READY)[0][2])
    assert (r.sw_version, r.calib_id, r.params_version) == (PRM.raw("PI.SW_VERSION"), Cal.calib_id, PRM.version)
    run_one(svc, pico)
    assert svc.pulse.n == 3 and U.decode_req_id(pico.sent(U.T_CAPTURE_DONE)[0][2], False)[0] == 12
    res = U.decode_result(pico.sent(U.T_RESULT)[0][2])
    assert res.req_id == 12 and res.status == 0 and res.direction == 1 and len(res.steps) == 3
    assert [s.h_0p1mm for s in res.steps] == [1700, 1720, 1910] and res.steps[0].sigma_h_0p01mm == 45
    assert res.first_nosing_mm == 1020 and res.params_version == PRM.version and res.psi_0p01deg == -125
    assert recs and recs[0]["result"] == pico.sent(U.T_RESULT)[0][2].hex()
    # ACK: 서비스가 받은 Pico 프레임마다
    assert len(pico.sent(U.T_ACK)) == 2


def test_service_retry_abort_stale_halt(monkeypatch):
    monkeypatch.setattr(pipeline, "solve_full", fake_solve())
    pico, link = make_link()
    cap = FakeCap()
    halted = []
    svc = service.Service(link, cap, Pulse(), PRM, Cal(), poweroff=lambda: halted.append(1))
    f = pico.send(U.T_CAPTURE_REQ, capture_req(5))
    svc.handle(f[0], f[2])
    f = pico.send(U.T_RETRY, U.encode_req_id(5))
    svc.handle(f[0], f[2])
    assert cap.shots == 2
    f = pico.send(U.T_POSES, poses(4))   # 지난 측정
    svc.handle(f[0], f[2])
    assert not pico.sent(U.T_RESULT)
    f = pico.send(U.T_ABORT, U.encode_req_id(5, U.ABORT_MOVING))
    svc.handle(f[0], f[2])
    f = pico.send(U.T_POSES, poses(5))   # ABORT 뒤에는 결과를 내지 않는다
    svc.handle(f[0], f[2])
    assert not pico.sent(U.T_RESULT)
    f = pico.send(U.T_HALT)
    svc.handle(f[0], f[2])
    assert halted and svc.halted


def test_service_failures(monkeypatch):
    monkeypatch.setattr(pipeline, "solve_full", fake_solve("AMBIGUOUS"))
    pico, link = make_link()
    svc = service.Service(link, FakeCap(), Pulse(), PRM, Cal())
    run_one(svc, pico, 7)
    res = U.decode_result(pico.sent(U.T_RESULT)[0][2])
    assert res.status == 1 and not res.steps and res.direction == 0   # I15: 모호하면 값을 내지 않는다
    pico, link = make_link()
    svc = service.Service(link, FakeCap(fail=True), Pulse(), PRM, Cal())
    f = pico.send(U.T_CAPTURE_REQ, capture_req(8))
    svc.handle(f[0], f[2])
    res = U.decode_result(pico.sent(U.T_RESULT)[0][2])
    assert res.status == 6 and res.req_id == 8 and not pico.sent(U.T_CAPTURE_DONE)
    pico, link = make_link()
    svc = service.Service(link, FakeCap(), Pulse(), PRM, None)   # 보정 없음
    run_one(svc, pico, 9)
    assert U.decode_req_id(pico.sent(U.T_FAIL)[0][2], True) == (9, U.FAIL_INTERNAL)


def test_service_refuses_incomplete_params(tmp_path):
    text = (ROOT / "params" / "f2_nosing_params.yaml").read_text(encoding="utf-8")
    lines = [ln for ln in text.splitlines() if not ln.strip().startswith("PI.CAP_PULSE:")]
    bad = tmp_path / "p.yaml"
    bad.write_text("\n".join(lines) + "\n", encoding="utf-8")
    assert service.main(["--params", str(bad)]) == 1

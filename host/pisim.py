"""Pi 흉내 (시험 1 T1-4.12 타임아웃 경로, T1-4.10·4.11 벤치). PC + USB-UART 어댑터를 Pi 자리에 둔다. 실기 미검증.

  cd host && python -m pisim --port COM7 --mode normal
  python -m pisim --port COM7 --mode no_result      # 결과 시간 초과 → Pico F2_STATUS 0x83, ABORT

배선(docs/test1_bench.md §9): 어댑터 TX → Pico GP1, RX → GP0, GND. DTR → GP14(살아있음), RTS → GP15(촬영 펄스).
  어댑터는 3.3 V 신호여야 한다. FTDI·CH340의 DTR·RTS는 "켬"이 낮음이라 --invert가 기본이다(VERIFY: 어댑터마다 다르다).
  Pico가 GP13으로 Pi 전원을 켜는 것은 PC가 알 수 없으므로, 이 흉내는 시작하면 바로 "켜진" 것으로 본다
  (--boot-s 뒤 살아있음). READY는 첫 CAPTURE_REQ까지 --ready-every마다 다시 보낸다: Pico는 BOOT일 때만 받으므로
  흉내를 띄운 뒤 아무 때나 Pico 버튼을 누르면 된다(실제 Pi는 READY를 한 번만 보낸다).

방식(--mode)
  normal       READY, CAPTURE_REQ마다 펄스 n번(--gap-s 간격) → CAPTURE_DONE → POSES → RESULT(uart.result_v3 단, req_id 맞춤)
  no_ready     살아있음만 올리고 READY를 안 보낸다            → Pico 기동 상한(ready_factor × PI.T_BOOT) → FAULT, 재시도
  no_alive     READY만 보내고 살아있음을 안 올린다             → 같은 경로
  no_pulse     CAPTURE_REQ에 펄스를 안 낸다                    → 촬영 시간 초과 F2.MEAS_TIMEOUT.capture → 0x83 + ABORT
  no_result    펄스는 내고 RESULT를 안 보낸다                  → 결과 시간 초과 F2.MEAS_TIMEOUT.result → 0x83 + ABORT
  no_ack       Pico 프레임에 ACK를 안 보낸다                   → UART.LINK 재전송 뒤 링크 실패 → 0x83
  fail         POSES에 FAIL(3)                                → 0x83
  status=N     RESULT 상태 N(1 AMBIGUOUS … 7 OFF_AXIS)        → 0x87 … 0x8B, 5 MOTION이면 RETRY 뒤 다시 MOTION → 0x80
  halt_hang    HALT를 받아도 살아있음을 내리지 않는다          → PI.HALT_TIMEOUT 강제 차단
매 사건을 시각과 함께 찍는다. Pico 쪽 판정은 기록(s1.capture)의 EVT 9·10과 S1STAT g·h로 본다(s1.checks T1-4.12).
"""
from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "pi"))
sys.path.insert(0, str(Path(__file__).resolve().parent))
from cane_log import uart as U  # noqa: E402
from cane_log.params import params as RP  # noqa: E402
from f2meas.uart_link import Link  # noqa: E402

MODES = ("normal", "no_ready", "no_alive", "no_pulse", "no_result", "no_ack", "fail", "halt_hang")
PULSE_S = 0.001      # 흉내 펄스 폭(Pico는 상승 엣지만 본다)
SW_VERSION = 0xFFFF  # 흉내임을 READY에 표시
RESULT_STEPS = [U.Step(1700, 280, 45, 0), U.Step(1720, 281, 50, 0), U.Step(1910, 279, 60, 0)]   # uart.result_v3


class Lines:
    def __init__(self, ser, invert: bool):
        self.ser, self.inv = ser, invert

    def alive(self, on: bool):
        self.ser.dtr = (not on) if self.inv else on

    def pulse(self):
        self.ser.rts = not self.inv
        time.sleep(PULSE_S)
        self.ser.rts = self.inv


class NoAckLink(Link):
    def feed(self, data: bytes):
        """ACK를 보내지 않는 받기(no_ack)."""
        for f in self.parser.feed(data):
            try:
                t, seq, p = U.decode_frame(f)
            except U.FrameError:
                continue
            if t == U.T_ACK:
                self.acks.put(seq)
            else:
                self.rx.put((t, seq, p))


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", required=True)
    ap.add_argument("--mode", default="normal")
    ap.add_argument("--boot-s", type=float, default=2.0, help="시작부터 살아있음·READY까지(흉내 기동 시간)")
    ap.add_argument("--gap-s", type=float, default=0.3, help="펄스 사이(흉내 전환 시간)")
    ap.add_argument("--n", type=int, default=3, help="노출 수(CAP.SEQ)")
    ap.add_argument("--compute-s", type=float, default=0.5, help="POSES에서 RESULT까지(흉내 계산 시간)")
    ap.add_argument("--ready-every", type=float, default=1.0, help="첫 CAPTURE_REQ까지 READY를 다시 보내는 간격")
    ap.add_argument("--no-invert", action="store_true", help="DTR·RTS 켬 = 높음인 어댑터")
    a = ap.parse_args(argv)
    status = None
    if a.mode.startswith("status="):
        status = int(a.mode.split("=", 1)[1])
    elif a.mode not in MODES:
        ap.error(f"--mode는 {MODES} 또는 status=N")
    import serial
    ser = serial.Serial(a.port, baudrate=RP.UART_LINK_BAUD, timeout=RP.UART_LINK_ACK_TIMEOUT_SI)
    lines = Lines(ser, not a.no_invert)
    lines.alive(False)
    link = (NoAckLink if a.mode == "no_ack" else Link)(ser)
    link.start()
    t0 = time.monotonic()

    def log(s):
        print(f"{time.monotonic() - t0:8.3f} s  {s}", flush=True)

    time.sleep(a.boot_s)
    if a.mode != "no_alive":
        lines.alive(True)
        log("살아있음 높음")
    req = None
    motions = 0
    t_ready = None
    while True:
        if a.mode != "no_ready" and req is None and (t_ready is None or time.monotonic() - t_ready >= a.ready_every):
            t_ready = time.monotonic()
            ok = link.send(U.T_READY, U.encode_ready(SW_VERSION, 0, 0))
            log(f"READY {'ACK' if ok else 'ACK 없음'}")
        f = link.get(timeout=RP.UART_LINK_ACK_TIMEOUT_SI)
        if f is None:
            continue
        t, _, p = f
        if t == U.T_CAPTURE_REQ:
            req = U.decode_capture_req(p)
            log(f"CAPTURE_REQ req_id {req.req_id} m_src {req.m_src} 품질 {req.quality} 힌트 {req.stair_hint}")
            if a.mode == "no_pulse":
                continue
            for i in range(a.n):
                time.sleep(a.gap_s)
                lines.pulse()
                log(f"펄스 {i + 1}")
            link.send(U.T_CAPTURE_DONE, U.encode_req_id(req.req_id))
        elif t == U.T_RETRY:
            log("RETRY")
            for i in range(a.n):
                time.sleep(a.gap_s)
                lines.pulse()
        elif t == U.T_POSES:
            rq, ex = U.decode_poses(p)
            log(f"POSES req_id {rq} t_rel {[e[0] for e in ex]}")
            if a.mode == "no_result":
                continue
            time.sleep(a.compute_s)
            if a.mode == "fail":
                link.send(U.T_FAIL, U.encode_req_id(rq, U.FAIL_INTERNAL))
                log("FAIL")
                continue
            st = 0 if status is None else status
            if st == U.RESULT_STATUS_OK:
                payload = U.encode_result(rq, 0, 1, -125, 1020, 0, RESULT_STEPS)
            else:
                payload = U.encode_result(rq, st, 0, 0, 0, 0, [])
                motions += st == 5
            ok = link.send(U.T_RESULT, payload)
            log(f"RESULT 상태 {st} {'ACK' if ok else 'ACK 없음'}")
        elif t == U.T_ABORT:
            rq, why = U.decode_req_id(p, True)
            log(f"ABORT req_id {rq} 사유 {why}")
        elif t == U.T_HALT:
            log("HALT")
            if a.mode != "halt_hang":
                time.sleep(a.boot_s)
                lines.alive(False)
                log("살아있음 낮음(꺼짐)")
                return 0
        elif t == U.T_PING:
            link.send(U.T_PONG)


if __name__ == "__main__":
    sys.exit(main())

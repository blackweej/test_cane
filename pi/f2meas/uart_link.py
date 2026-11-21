"""Pi 쪽 Pico–Pi UART (명세 §9.2). 바이트는 host/cane_log/uart.py 하나로 만든다(기준 벡터 contract/golden_vectors.json uart.*).

ACK 시간·재전송 수는 Pico와 같아야 하므로 레지스트리 UART.LINK(host/cane_log/params.py)를 읽는다.
  - ACK가 아닌 프레임을 받으면 바로 ACK(seq 반향)를 보낸다. 같은 seq·같은 CRC를 다시 받으면 ACK만 다시 보내고 넘기지 않는다
    (Pico uart_link.c와 같은 해석: Pico가 다시 켜져 seq가 0부터 시작해도 새 프레임을 버리지 않게).
  - 보내기는 정지-대기: ack_timeout 안에 ACK가 없으면 retries회 다시 보내고, 그래도 없으면 실패를 돌려준다.
  - 받기는 읽기 스레드 하나가 한다. 촬영(수 초) 중에도 Pico 프레임에 ACK가 늦지 않게(Pico는 ACK 없으면 측정을 0x83으로 끝낸다).
port는 read(n) → bytes(시간 초과 있음), write(b)를 가진 객체(pyserial Serial 또는 시험의 가짜).
"""
from __future__ import annotations

import queue
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent / "host"))
from cane_log import uart as U  # noqa: E402
from cane_log.params import params as RP  # noqa: E402

READ_CHUNK = U.HEADER_LEN + RP.UART_LINK_PAYLOAD_MAX + U.CRC_LEN


class FrameParser:
    """바이트 열 → 완전한 프레임(A5 5A … crc). CRC는 디코드에서 본다."""

    def __init__(self):
        self.buf = bytearray()

    def feed(self, data: bytes) -> list[bytes]:
        self.buf += data
        out = []
        while True:
            i = self.buf.find(U.MAGIC)
            if i < 0:
                del self.buf[:max(len(self.buf) - 1, 0)]
                return out
            del self.buf[:i]
            if len(self.buf) < U.HEADER_LEN:
                return out
            n = int.from_bytes(self.buf[U.HEADER_LEN - U.CRC_LEN:U.HEADER_LEN], "little")
            if n > RP.UART_LINK_PAYLOAD_MAX:
                del self.buf[:len(U.MAGIC)]
                continue
            total = U.HEADER_LEN + n + U.CRC_LEN
            if len(self.buf) < total:
                return out
            out.append(bytes(self.buf[:total]))
            del self.buf[:total]


class Link:
    def __init__(self, port, clock=time.monotonic):
        self.port = port
        self.clock = clock
        self.parser = FrameParser()
        self.rx: queue.Queue = queue.Queue()
        self.acks: queue.Queue = queue.Queue()
        self.wlock = threading.Lock()
        self.tx_seq = 0
        self.last_rx = None   # (seq, crc)
        self.stats = {"rx": 0, "crc": 0, "dup": 0, "tx": 0, "resend": 0, "fail": 0}
        self._stop = threading.Event()
        self._thread = None

    # ── 받기 ──
    def _write(self, b: bytes):
        with self.wlock:
            self.port.write(b)

    def feed(self, data: bytes):
        """받은 바이트(읽기 스레드 또는 시험이 직접 부른다)."""
        for f in self.parser.feed(data):
            try:
                t, seq, p = U.decode_frame(f)
            except U.FrameError:
                self.stats["crc"] += 1
                continue
            if t == U.T_ACK:
                self.acks.put(seq)
                continue
            self._write(U.encode_ack(seq))
            key = (seq, f[-U.CRC_LEN:])
            if key == self.last_rx:
                self.stats["dup"] += 1
                continue
            self.last_rx = key
            self.stats["rx"] += 1
            self.rx.put((t, seq, p))

    def _reader(self):
        while not self._stop.is_set():
            b = self.port.read(READ_CHUNK)
            if b:
                self.feed(b)

    def start(self):
        self._thread = threading.Thread(target=self._reader, name="uart_rx", daemon=True)
        self._thread.start()

    def stop(self):
        self._stop.set()

    def get(self, timeout: float | None = None):
        """받은 프레임 하나 (종류, seq, 페이로드). 없으면 None."""
        try:
            return self.rx.get(timeout=timeout)
        except queue.Empty:
            return None

    # ── 보내기 ──
    def send(self, ftype: int, payload: bytes = b"") -> bool:
        seq = self.tx_seq
        self.tx_seq = (self.tx_seq + 1) % U.SEQ_MOD
        frame = U.encode_frame(ftype, seq, payload)
        for attempt in range(RP.UART_LINK_RETRIES + 1):
            if attempt:
                self.stats["resend"] += 1
            self._write(frame)
            self.stats["tx"] += 1
            deadline = self.clock() + RP.UART_LINK_ACK_TIMEOUT_SI
            while True:
                left = deadline - self.clock()
                if left <= 0:
                    break
                try:
                    a = self.acks.get(timeout=left)
                except queue.Empty:
                    break
                if a == seq:
                    return True
        self.stats["fail"] += 1
        return False

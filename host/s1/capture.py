"""S1 로그 기록기: USB CDC로 오는 로그를 그대로 파일에 쓰고 매니페스트에 한 줄 더한다.

  python -m s1.capture --port COM5 --purpose seq1h --purpose crc1h --scene indoor \\
      --power usb --vbus connected --scene-down 0.9:1.1 --scene-up none --minutes 65 [--dir data/s1] [--notes "..."]

- 바이트를 손대지 않고 쓴다. 10 s마다 레코드 수·CRC 오류·채널별 핑 수를 보여 준다.
- --minutes가 지나거나 Ctrl+C로 멈추면 data/s1/manifest.json에 {file, purpose, scene, power, vbus, scene_*, start, end, notes}를 더한다.
- purpose: crc1h(1시간 CRC), seq1h(순차 발사 1시간), v0(V0 세트), cell1h(셀 전원 1시간). 여러 개 줄 수 있다.
- scene(V0): indoor 실내, sidewalk 보도, slope 경사, curb 연석, sunlight 직사광, oblique_sweep 비스듬한 스윕. 그 밖은 자유 문자열.
- 셀 전원 시험(cell1h)은 --power cell --vbus cut(VBUS를 끊은 데이터 전용 케이블)로 기록해야 리포트가 PASS를 낼 수 있다.
- 포트를 1200 bps로 열면 Pico가 BOOTSEL로 재부팅하므로(usb_desc.c) 이 도구는 115200으로 연다(CDC라 속도는 의미 없음).
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from datetime import datetime
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from cane_log import kinds as k  # noqa: E402
from cane_log.reader import ReadStats, iter_records  # noqa: E402

OPEN_BAUD = 115200
READ_CHUNK = 65536
STATUS_EVERY_S = 10
ROOT = Path(__file__).resolve().parents[2]


class Live:
    """스트림을 조각으로 받아 레코드를 센다(파일에는 원 바이트를 그대로 쓴다)."""

    def __init__(self):
        self.tail = b""
        self.stats = ReadStats()
        self.counts = {}
        self.us = {0: 0, 1: 0}

    def feed(self, chunk: bytes):
        data = self.tail + chunk
        st = ReadStats()
        for r in iter_records(data, st):
            self.counts[r.name] = self.counts.get(r.name, 0) + 1
            if r.kind == k.K_US:
                self.us[r.payload[0]] = self.us.get(r.payload[0], 0) + 1
        self.stats.records += st.records
        self.stats.crc_errors += st.crc_errors
        keep = st.truncated_tail if st.truncated_tail else (1 if data.endswith(b"\xA5") else 0)
        self.tail = data[len(data) - keep:] if keep else b""


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", required=True)
    ap.add_argument("--purpose", action="append", choices=("crc1h", "seq1h", "v0", "cell1h"), default=[])
    ap.add_argument("--scene", default="")
    ap.add_argument("--power", choices=("usb", "cell"), required=True)
    ap.add_argument("--vbus", choices=("connected", "cut"), required=True)
    ap.add_argument("--scene-down")
    ap.add_argument("--scene-up")
    ap.add_argument("--minutes", type=float, default=0.0, help="0이면 Ctrl+C까지")
    ap.add_argument("--dir", type=Path, default=ROOT / "data" / "s1")
    ap.add_argument("--notes", default="")
    a = ap.parse_args(argv)
    try:
        import serial  # pyserial
    except ImportError:
        print("pyserial이 없다(.venv)", file=sys.stderr)
        return 2
    a.dir.mkdir(parents=True, exist_ok=True)
    start = datetime.now()
    tag = "_".join(a.purpose) or "log"
    name = f"S1_{tag}_{a.scene or 'na'}_{start.strftime('%m%d_%H%M%S')}.bin"
    path = a.dir / name
    live = Live()
    t_end = time.monotonic() + a.minutes * 60 if a.minutes > 0 else None
    next_status = time.monotonic() + STATUS_EVERY_S
    nbytes = 0
    with serial.Serial(a.port, OPEN_BAUD, timeout=0.2) as ser, path.open("wb") as f:
        ser.dtr = True  # TinyUSB tud_cdc_connected()는 DTR을 본다
        print(f"기록 시작: {path}")
        try:
            while t_end is None or time.monotonic() < t_end:
                chunk = ser.read(READ_CHUNK)
                if chunk:
                    f.write(chunk)
                    nbytes += len(chunk)
                    live.feed(chunk)
                if time.monotonic() >= next_status:
                    next_status += STATUS_EVERY_S
                    f.flush()
                    print(f"  {nbytes / 1e6:.1f} MB, 레코드 {live.stats.records}, CRC 오류 {live.stats.crc_errors}, "
                          f"US 아래 {live.us.get(0, 0)} 위 {live.us.get(1, 0)}, "
                          f"IMU {live.counts.get('IMU', 0)}, TOF {live.counts.get('TOF', 0)}")
        except KeyboardInterrupt:
            print("멈춤(Ctrl+C)")
    end = datetime.now()
    man = a.dir / "manifest.json"
    data = json.loads(man.read_text(encoding="utf-8")) if man.exists() else {"logs": []}
    data["logs"].append({"file": name, "purpose": a.purpose, "scene": a.scene, "power": a.power, "vbus": a.vbus,
                         "scene_down": a.scene_down, "scene_up": a.scene_up,
                         "start": start.isoformat(timespec="seconds"), "end": end.isoformat(timespec="seconds"),
                         "bytes": nbytes, "notes": a.notes})
    man.write_text(json.dumps(data, ensure_ascii=False, indent=1), encoding="utf-8")
    print(f"매니페스트에 더함: {man}")
    return 0


if __name__ == "__main__":
    sys.exit(main())

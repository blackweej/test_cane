"""로그 기록기: USB CDC로 오는 로그를 그대로 파일에 쓰고 매니페스트에 한 줄 더한다. 이름의 s1은 옛 단계 번호다.

  python -m s1.capture --port COM5 --purpose crc1h --purpose seq1h --scene indoor \\
      --power usb --vbus connected --scene-down 0.9:1.1 --scene-up none --minutes 65 [--dir data/s1] [--notes "..."]

- 바이트를 손대지 않고 쓴다. 10 s마다 레코드 수·CRC 오류·채널별 핑 수를 보여 준다.
- 시작하고 1–2 s 안에 펌웨어 판(S1STAT c의 unconn·us_hold)과 레지스트리 SHA(CFG)를 확인한다. 틀리면 알리고 기록을 멈춘다
  (시험 1 T1-0.1·0.2, 2026-11-17 옛 펌웨어로 1시간을 날린 일). --no-fw-check로 무시한다.
- 기록 중에 CRC 오류, IMU 버림 증가, 2 × SYS.LOG_STATS_T 넘는 무수신을 바로 알린다.
- --minutes가 지나거나 Ctrl+C로 멈추면 data/s1/manifest.json에 {file, purpose, scene, power, vbus, scene_*, start, end, notes}를
  더하고, 그 기록으로 시험 1의 층 표(가장 아래 실패 층)를 찍는다(--no-summary로 끈다).
- purpose: crc1h·seq1h(시험 1 정지 장면 1시간), v0(시험 2 보행 기록), cell1h(시험 2 전체 시험 1시간 동작),
  세션 2 벤치 ptr(포인터 구동)·ptr_stall(축을 막음)·ptr_slip(밀었다 뗌)·ptr_behind(목표 뒤쪽)·ble(실기 앱),
  세션 3 벤치 i17(측정 중 포인터 요청)·meas(Pi와 측정)·tmo(host/pisim.py 시간 초과 경로). 여러 개 줄 수 있다.
- scene(V0): indoor 실내, sidewalk 보도, slope 경사, curb 연석, sunlight 직사광, oblique_sweep 비스듬한 스윕. 그 밖은 자유 문자열.
- 포트를 1200 bps로 열면 Pico가 BOOTSEL로 재부팅하므로(usb_desc.c) 이 도구는 115200으로 연다(CDC라 속도는 의미 없음).
"""
from __future__ import annotations

import argparse
import json
import re
import sys
import time
from datetime import datetime
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from cane_log import kinds as k  # noqa: E402
from cane_log.params import REGISTRY_SHA256  # noqa: E402
from cane_log.params import params as P  # noqa: E402
from cane_log.reader import ReadStats, iter_records  # noqa: E402

OPEN_BAUD = 115200
READ_CHUNK = 65536
STATUS_EVERY_S = 10
ROOT = Path(__file__).resolve().parents[2]
STAT_RE = re.compile(r"(\w+)=(-?\d+)")


class Live:
    """스트림을 조각으로 받아 레코드를 센다(파일에는 원 바이트를 그대로 쓴다).
    펌웨어 판과 레지스트리를 알아내고, 기록기가 바로 찍을 경고를 warnings에 모은다."""

    def __init__(self):
        self.tail = b""
        self.stats = ReadStats()
        self.counts = {}
        self.us = {0: 0, 1: 0}
        self.cfg_sha = None     # 첫 CFG의 레지스트리 SHA 앞 4 B
        self.fw_new = None      # None = 아직 모름, True = S1STAT c에 unconn·us_hold가 있음, False = 옛 펌웨어
        self._saw_b = False
        self.imu_drop = None    # 첫 줄은 기준(계수가 부팅 뒤 누적이라 앞 연결의 버림이 섞여 있다)
        self.warnings: list[str] = []

    def feed(self, chunk: bytes):
        data = self.tail + chunk
        st = ReadStats()
        for r in iter_records(data, st):
            self.counts[r.name] = self.counts.get(r.name, 0) + 1
            if r.kind == k.K_US:
                self.us[r.payload[0]] = self.us.get(r.payload[0], 0) + 1
            elif r.kind == k.K_CFG and self.cfg_sha is None:
                self.cfg_sha = k.decode_cfg_payload(r.payload).registry_sha32
            elif r.kind == k.K_TEXT:
                self._text(r.payload.decode("utf-8", errors="replace"))
        self.stats.records += st.records
        self.stats.crc_errors += st.crc_errors
        if st.crc_errors:
            self.warnings.append(f"CRC 오류 +{st.crc_errors}(누적 {self.stats.crc_errors}): USB 케이블·허브(T1-0.3)")
        keep = st.truncated_tail if st.truncated_tail else (1 if data.endswith(b"\xA5") else 0)
        self.tail = data[len(data) - keep:] if keep else b""

    def _text(self, s: str):
        # 펌웨어는 1 s마다 S1STAT a, b, c 세 줄을 이 순서로 낸다. b 다음에 c 없이 a가 오면 c 줄이 없는 펌웨어다
        if s.startswith("S1STAT c"):
            if self.fw_new is None:
                self.fw_new = "unconn=" in s and "us_hold=" in s
            self._saw_b = False
        elif s.startswith("S1STAT b"):
            self._saw_b = True
        elif s.startswith("S1STAT a"):
            if self._saw_b and self.fw_new is None:
                self.fw_new = False
            self._saw_b = False
            m = dict(STAT_RE.findall(s))
            if "imu_drop" in m:
                d = int(m["imu_drop"])
                if self.imu_drop is not None and d > self.imu_drop:
                    self.warnings.append(f"IMU 버림 +{d - self.imu_drop}: 로그 버퍼가 찼다, 호스트가 늦게 읽는다(T1-0.7)")
                self.imu_drop = d


def fw_problems(live: Live) -> list[str] | None:
    """펌웨어 판·레지스트리 확인. None = 아직 판단할 수 없음(S1STAT을 기다림), [] = 문제 없음."""
    if live.fw_new is None:
        return None
    probs = []
    if not live.fw_new:
        probs.append("S1STAT에 unconn·us_hold가 없다: 초음파 짝 수정(2026-11-23) 전 펌웨어다. 최신 릴리스 UF2를 다시 굽는다(T1-0.1)")
    host = k.sha32_of(REGISTRY_SHA256)
    if live.cfg_sha is None:
        probs.append("CFG 레코드가 없다: 레지스트리를 확인할 수 없다(T1-0.2)")
    elif live.cfg_sha != host:
        probs.append(f"펌웨어 레지스트리 SHA {live.cfg_sha:08x} ≠ 호스트 {host:08x}: 같은 커밋으로 빌드·분석한다(T1-0.2)")
    return probs


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", required=True)
    ap.add_argument("--purpose", action="append",
                    choices=("crc1h", "seq1h", "v0", "cell1h", "ptr", "ptr_stall", "ptr_slip", "ptr_behind", "ble",
                             "i17", "meas", "tmo"),
                    default=[])
    ap.add_argument("--scene", default="")
    ap.add_argument("--power", choices=("usb", "cell"), required=True)
    ap.add_argument("--vbus", choices=("connected", "cut"), required=True)
    ap.add_argument("--scene-down")
    ap.add_argument("--scene-up")
    ap.add_argument("--minutes", type=float, default=0.0, help="0이면 Ctrl+C까지")
    ap.add_argument("--dir", type=Path, default=ROOT / "data" / "s1")
    ap.add_argument("--notes", default="")
    ap.add_argument("--no-fw-check", action="store_true", help="펌웨어 판·레지스트리가 달라도 멈추지 않는다")
    ap.add_argument("--no-summary", action="store_true", help="끝난 뒤 시험 1 층 표를 찍지 않는다")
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
    fw_done, aborted = a.no_fw_check, False
    gap_lim = 2 * P.SYS_LOG_STATS_T_SI
    with serial.Serial(a.port, OPEN_BAUD, timeout=0.2) as ser, path.open("wb") as f:
        ser.dtr = True  # TinyUSB tud_cdc_connected()는 DTR을 본다
        print(f"기록 시작: {path}")
        last_rx, gap_warned = time.monotonic(), False
        try:
            while t_end is None or time.monotonic() < t_end:
                chunk = ser.read(READ_CHUNK)
                now = time.monotonic()
                if chunk:
                    f.write(chunk)
                    nbytes += len(chunk)
                    live.feed(chunk)
                    if gap_warned:
                        print(f"  다시 받는다({now - last_rx:.1f} s 공백)")
                        gap_warned = False
                    last_rx = now
                elif not gap_warned and now - last_rx > gap_lim:
                    print(f"  !! {gap_lim:g} s 넘게 아무것도 안 온다: 케이블·포트·펌웨어 멈춤(T1-0.5)")
                    gap_warned = True
                for w in live.warnings:
                    print(f"  !! {w}")
                live.warnings.clear()
                if not fw_done:
                    probs = fw_problems(live)
                    if probs is not None:
                        fw_done = True
                        if probs:
                            for p in probs:
                                print(f"!! {p}")
                            print("!! 기록을 멈춘다. 이 펌웨어로는 시험 판정을 낼 수 없다(무시하려면 --no-fw-check)")
                            aborted = True
                            break
                        print("  펌웨어 판·레지스트리: 이상 없음")
                if now >= next_status:
                    next_status += STATUS_EVERY_S
                    f.flush()
                    print(f"  {nbytes / 1e6:.1f} MB, 레코드 {live.stats.records}, CRC 오류 {live.stats.crc_errors}, "
                          f"US 아래 {live.us.get(0, 0)} 위 {live.us.get(1, 0)}, "
                          f"IMU {live.counts.get('IMU', 0)}, TOF {live.counts.get('TOF', 0)}")
        except KeyboardInterrupt:
            print("멈춤(Ctrl+C)")
    if aborted:
        print(f"매니페스트에 더하지 않았다. 남은 파일: {path}")
        return 3
    end = datetime.now()
    man = a.dir / "manifest.json"
    data = json.loads(man.read_text(encoding="utf-8")) if man.exists() else {"logs": []}
    entry = {"file": name, "purpose": a.purpose, "scene": a.scene, "power": a.power, "vbus": a.vbus,
             "scene_down": a.scene_down, "scene_up": a.scene_up,
             "start": start.isoformat(timespec="seconds"), "end": end.isoformat(timespec="seconds"),
             "bytes": nbytes, "notes": a.notes}
    data["logs"].append(entry)
    man.write_text(json.dumps(data, ensure_ascii=False, indent=1), encoding="utf-8")
    print(f"매니페스트에 더함: {man}")
    if not a.no_summary:
        from s1 import checks
        from s1.analyze import analyze_file, parse_scene
        print("시험 1 층 표 (분석 중, 1시간 기록은 몇 분 걸린다)")
        rep = analyze_file(path, parse_scene(a.scene_down), parse_scene(a.scene_up))
        print(checks.render_log_text(checks.evaluate_log(checks.T1_ITEMS, entry, rep), 1))
    return 0


if __name__ == "__main__":
    sys.exit(main())

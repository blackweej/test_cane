#!/usr/bin/env python3
"""로그 레코드 바이트 검사: C 인코더(firmware/test/log_vec 하네스)와 Python 인코더(host/cane_log/kinds.py)가 같은가.

  python tools/check_log_records.py [--harness build/host/log_vec.exe]

하네스는 고정 입력으로 "이름 16진" 줄을 낸다. 같은 입력을 여기서 Python으로 만들어 비교하고,
리더(host/cane_log/reader.py)가 하네스 출력 전체를 CRC 오류 없이 읽는지도 본다.
종료 코드 0 = 전부 일치, 1 = 불일치, 2 = 하네스 오류.
"""
from __future__ import annotations

import argparse
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "host"))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from _cli import setup_stdio  # noqa: E402
from cane_log import kinds as k  # noqa: E402
from cane_log.reader import ReadStats, iter_records  # noqa: E402


def default_harness() -> Path:
    for name in ("log_vec.exe", "log_vec"):
        p = ROOT / "build" / "host" / name
        if p.exists():
            return p
    return ROOT / "build" / "host" / "log_vec"


def expected() -> dict[str, bytes]:
    f = k.encode_record_frame
    zones = [(i * 97, 0xFFFF if i == 31 else i, i % 13) for i in range(k.TOF_ZONES_PER_HALF)]
    text = bytes(ord("A") + (i % 26) for i in range(k.CFG_TEXT_MAX))
    cfg = dict(registry_version=9, pi_params_version=0, codebook_version=0,
               build_opts=k.BUILD_LOG_USB | k.BUILD_CAL_SVC, fw_stage=1, reboot_cause=2,
               chip_reset_raw=0x00020000, registry_sha32=0x78563412, cal_summary=0)
    return {
        "imu": f(0x0123456789ABCDEF, k.K_IMU, k.encode_imu_payload((-32768, 1, 32767), (-1, 0, 2048), 0xFEDCBA98,
                                                                   k.IMU_FLAG_DEN)),
        "us_down": f(1000000000, k.K_US, k.encode_us_payload(k.US_CH_DOWN, 1000000123, 1000006000, 1008, 0)),
        "us_up_dead": f(0xFFFFFFFFFFFF0000, k.K_US, k.encode_us_payload(
            k.US_CH_UP, 0, 0, k.US_R_INVALID, k.US_ST_NOECHO | k.US_ST_NO_RESPONSE)),
        "us_up_hold": f(5, k.K_US, k.encode_us_payload(k.US_CH_UP, 77, 38077, k.US_R_INVALID,
                                                       k.US_ST_NOECHO | k.US_ST_FALL_TIMEOUT)),
        "tof_half1": f(123450000, k.K_TOF, k.encode_tof_payload(0xFFFF, 1, 123456789, 123470000, zones)),
        "act": f(9, k.K_ACT, k.encode_act_payload(2, 513, 10, 20)),
        "ptr": f(11, k.K_PTR, k.encode_ptr_payload(-90.0, 2500, 0.125, 3, 1)),
        "evt": f(12, k.K_EVT, k.encode_evt_payload(13, 0, 1, -2)),
        "btn": f(13, k.K_BTN, k.encode_btn_payload(0, 1)),
        "ble_in": f(14, k.K_BLE_IN, k.encode_ble_in_payload(0x0002, b"\x01\x02\xff")),
        "cfg_full": f(0, k.K_CFG, k.encode_cfg_payload(**cfg, part=0, nparts=2, text=text)),
        "cfg_part": f(0, k.K_CFG, k.encode_cfg_payload(**cfg, part=1, nparts=2, text=b"IMU.FS.gyro,US.GUARD")),
        "text": f(1, k.K_TEXT, b"LOGDROP imu=0"),
        "align": f(20, k.K_ALIGN, k.encode_align_payload(0xFFFFFFFF, k.ALIGN_DROPPED, 15000, (0.0, 0.0, 0.0, 0.0), 0)),
        "align_ok": f(21, k.K_ALIGN, k.encode_align_payload(k.align_id(2, 0x123456789), k.ALIGN_OK, 312,
                                                           (0.70710677, -0.5, 0.25, -0.4330127), 0xFFFF)),
        "decision": f(21, k.K_DECISION, k.encode_decision_payload(7, 63, 4, 1)),
        "vibw": f(22, k.K_VIBW, k.encode_vibw_payload(1, -1500, 1)),
        "nav": f(28, k.K_NAV, k.encode_nav_payload(151.25, -3.5, 12.75, 4.0, 183, 0, 1, 1)),
        "nav_gated": f(29, k.K_NAV, k.encode_nav_payload(0.0, None, None, None, 44, 0x21, 0, 0)),
        "meas": f(30, k.K_MEAS, k.encode_meas_payload(bytes([12, 1, 2]), bytes([12, 3]), bytes([12, 0, 0xFF, 0]), 1, -128)),
        "meas_abort": f(31, k.K_MEAS, k.encode_meas_payload(bytes([12, 1, 2]), b"", b"", 0xFF, -128)),
        "gpio_in": f(32, k.K_GPIO_IN, k.encode_gpio_in_payload(14, 1)),
        "core_still": f(23, k.K_CORE, k.encode_core_payload(k.CORE_STILL, 65535, 0xFFFFFFFF00000001,
                                                            0.99999, 0.001, -0.002, 0.0, 1e-3, -2e-3, 5e-4,
                                                            0.1, -0.2, 9.8, 1.25)),
        "core_epoch": f(24, k.K_CORE, k.encode_core_payload(k.CORE_EPOCH, 2, 123456789, 0.99999, 0.001, -0.002, 0.0)),
        "core_moving": f(25, k.K_CORE, k.encode_core_payload(k.CORE_MOVING, 99)),
        "core_turn": f(26, k.K_CORE, k.encode_core_payload(k.CORE_TURN, 1000000, 3.25, 2.0, -0.5)),
        "core_imu_fault": f(27, k.K_CORE, k.encode_core_payload(k.CORE_IMU_FAULT, 7, 1)),
    }


def main(argv=None) -> int:
    setup_stdio()
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--harness", type=Path, default=default_harness())
    args = ap.parse_args(argv)
    try:
        out = subprocess.run([str(args.harness)], capture_output=True, text=True, check=True).stdout
    except (OSError, subprocess.CalledProcessError) as e:
        print(f"check_log_records: 하네스 실행 실패: {e}", file=sys.stderr)
        return 2
    got, scalars = {}, {}
    for line in out.splitlines():
        name, _, rest = line.partition(" ")
        if name == "cfg_too_long":
            scalars[name] = int(rest)
        else:
            got[name] = bytes.fromhex(rest)
    exp = expected()
    bad = []
    for name, b in exp.items():
        if got.get(name) != b:
            bad.append(f"{name}: C {got.get(name, b'').hex(' ')} ≠ Python {b.hex(' ')}")
    extra = set(got) - set(exp)
    if extra:
        bad.append(f"Python 쪽에 없는 하네스 항목: {sorted(extra)}")
    if scalars.get("cfg_too_long") != 0:
        bad.append("233 B를 넘는 CFG 조각을 C 인코더가 거부하지 않았다")
    try:
        k.encode_cfg_payload(9, 0, 0, 0, 1, 0, 0, 0, 0, 0, 1, b"x" * (k.CFG_TEXT_MAX + 1))
        bad.append("233 B를 넘는 CFG 조각을 Python 인코더가 거부하지 않았다")
    except ValueError:
        pass
    st = ReadStats()
    recs = list(iter_records(b"".join(got.values()), st))
    if st.crc_errors or len(recs) != len(got):
        bad.append(f"리더: 레코드 {len(recs)}/{len(got)}, CRC 오류 {st.crc_errors}")
    cfg = k.decode_cfg_payload(exp["cfg_part"][12:-2])
    if (cfg.reboot_cause, cfg.part, cfg.nparts, cfg.text) != (2, 1, 2, "IMU.FS.gyro,US.GUARD"):
        bad.append(f"CFG 디코드: {cfg}")
    for b in bad:
        print(f"check_log_records: {b}", file=sys.stderr)
    if bad:
        return 1
    print(f"check_log_records: {len(exp)}개 레코드 C·Python 일치, 리더 CRC 오류 0")
    return 0


if __name__ == "__main__":
    sys.exit(main())

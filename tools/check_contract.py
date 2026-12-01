#!/usr/bin/env python3
"""contract/golden_vectors.json(v2)을 C 인코더와 Python 인코더 양쪽에서 검사한다 (CLAUDE.md 규칙 14).

각 벡터마다:
  1. Python 인코더 출력 == json hex
  2. C 인코더 출력(firmware/test/contract_vec 하네스) == json hex
  3. json hex를 Python·C 디코더로 읽은 결과가 서로 같고, 입력 필드와도 같다
_superseded 아래 옛 벡터는:
  4. 현재 디코더(Python·C)가 모두 거부한다
  5. 위에서 만든 어떤 인코더 출력과도 같지 않다

UART 프레임의 seq(전송 순번)는 fields에 없으므로 json hex의 넷째 바이트에서 가져온다.
종료 코드 0 = 전부 일치, 1 = 불일치, 2 = 하네스·입력 오류.
"""
from __future__ import annotations

import argparse
import json
import math
import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "host"))

from cane_log import ble, kinds, uart  # noqa: E402
from cane_log.conv import f32, f32_bits  # noqa: E402
from cane_log.crc import crc16_ccitt_false  # noqa: E402

GOLDEN = ROOT / "contract" / "golden_vectors.json"
CONTRACT_H = ROOT / "firmware" / "src" / "proto" / "contract.h"
BLE_CODEC_H = ROOT / "firmware" / "src" / "proto" / "ble_codec.h"
GATT = ROOT / "firmware" / "src" / "ble" / "cane.gatt"
EXPECTED_VERSION = 2
NAN_BITS = "0x7fc00000"



def check_gatt_uuids() -> list[str]:
    """GATT 표(cane.gatt)의 128비트 UUID가 contract.h의 기준(0593xxxx-…)과 ble_codec.h의 특성 16비트 부분과 맞는지(§9.3).
    반환: 불일치 목록. 표의 UUID 중 기준을 따르지 않는 것, ble_codec.h의 BLE_CH_*·BLE_SVC_* 중 표에 없는 것."""
    m = re.search(r'#define\s+CANE_CONTRACT_UUID_BASE\s+"([0-9a-fA-Fx-]+)"', CONTRACT_H.read_text(encoding="utf-8"))
    if not m:
        return ["contract.h에 CANE_CONTRACT_UUID_BASE가 없다"]
    base = m.group(1).lower()
    if base.count("xxxx") != 1:
        return [f"UUID 기준 {base}에 xxxx 자리가 하나가 아니다"]
    pre, post = base.split("xxxx")
    pat = re.compile(re.escape(pre) + r"([0-9a-f]{4})" + re.escape(post))
    gatt = GATT.read_text(encoding="utf-8").lower()
    bad = []
    used = set()
    for line in gatt.splitlines():
        if line.strip().startswith("//"):
            continue
        for u in re.findall(r"[0-9a-f]{8}-[0-9a-f]{4}-[0-9a-f]{4}-[0-9a-f]{4}-[0-9a-f]{12}", line):
            mm = pat.fullmatch(u)
            if not mm:
                bad.append(f"cane.gatt: {u}가 UUID 기준 {base}를 따르지 않는다")
            else:
                used.add(int(mm.group(1), 16))
    codec = BLE_CODEC_H.read_text(encoding="utf-8")
    for name, val in re.findall(r"\b(BLE_(?:CH|SVC)_[A-Z_]+)\s*=\s*(0x[0-9A-Fa-f]+)", codec):
        if int(val, 16) not in used:
            bad.append(f"ble_codec.h {name} = {val}가 cane.gatt에 없다")
    if not used:
        bad.append("cane.gatt에서 기준을 따르는 UUID를 하나도 찾지 못했다")
    return bad


def check_gatt_security(text: str | None = None) -> list[str]:
    """명세 §9.3 "쓰기 특성은 모두 암호화 연결을 요구한다"가 BTstack에서 실제로 걸리는지.
    WRITE·WRITE_WITHOUT_RESPONSE 특성마다 WRITE_ENCRYPTED와 ENCRYPTION_KEY_SIZE_16이 함께 있어야 한다.
    BTstack(pico-sdk 2.3.1 lib/btstack/src/ble/att_db.c att_validate_security 397–432행)은 보안 수준 1(ENCRYPTED)에서
    속성 플래그의 키 길이 4비트(flags >> 12)가 0이면 검사하지 않고 통과시킨다. compile_gatt.py(tool/compile_gatt.py
    285–355행)는 WRITE_ENCRYPTED만으로는 그 4비트를 채우지 않는다. 2026-11-29 실측: 페어링 없이(ble_enc 0) 쓰기가 받아졌다.
    반환: 어긴 특성 목록."""
    gatt = GATT.read_text(encoding="utf-8") if text is None else text
    bad = []
    for line in gatt.splitlines():
        s = line.strip()
        if not s.startswith("CHARACTERISTIC"):
            continue
        parts = [p.strip() for p in s.split(",")]
        flags = set(re.findall(r"[A-Z][A-Z0-9_]*", " ".join(parts[2:])))
        if not flags & {"WRITE", "WRITE_WITHOUT_RESPONSE"}:
            continue
        miss = [f for f in ("WRITE_ENCRYPTED", "ENCRYPTION_KEY_SIZE_16") if f not in flags]
        if miss:
            bad.append(f"cane.gatt: {parts[1]} 쓰기 특성에 {'·'.join(miss)}가 없다(암호화가 걸리지 않는다)")
    return bad


def default_harness() -> Path:
    for name in ("contract_vec.exe", "contract_vec"):
        for sub in ("", "firmware/test", "test"):
            p = ROOT / "build" / "host" / sub / name
            if p.exists():
                return p
    return ROOT / "build" / "host" / "contract_vec"


def hexs(b: bytes) -> str:
    return " ".join(f"{x:02X}" for x in b)


def norm_hex(s: str) -> str:
    return " ".join(s.split()).upper()


def lead_int(v) -> int:
    if isinstance(v, bool):
        return int(v)
    if isinstance(v, int):
        return v
    s = str(v).replace("−", "-")
    m = re.match(r"\s*(-?(?:0x[0-9A-Fa-f]+|\d+))", s)
    if not m:
        raise ValueError(f"정수를 읽을 수 없다: {v!r}")
    return int(m.group(1), 0)


def fbits(x) -> str:
    return NAN_BITS if x is None else f"0x{f32_bits(float(x)):08x}"


def quat_from_field(e: dict) -> tuple[float, float, float, float]:
    if "q_wxyz" in e:
        return tuple(f32(float(c)) for c in e["q_wxyz"])
    m = re.match(r"\s*([xyz])축\s*([\d.]+)\s*°", e["q"])
    if not m:
        raise ValueError(f"회전 표기를 읽을 수 없다: {e['q']!r}")
    axis, deg = m.group(1), float(m.group(2))
    h = math.radians(deg) / 2.0
    w, s = f32(math.cos(h)), f32(math.sin(h))
    v = {"x": (s, 0.0, 0.0), "y": (0.0, s, 0.0), "z": (0.0, 0.0, s)}[axis]
    return (w, *v)


class Harness:
    def __init__(self, path: Path):
        self.path = path

    def run(self, *args) -> str:
        r = subprocess.run([str(self.path), *map(str, args)], capture_output=True, text=True, encoding="utf-8")
        if r.returncode != 0:
            raise RuntimeError(f"하네스 실패 {args}: {r.stderr.strip()}")
        return r.stdout.strip()


# ───────────── Python 디코더 결과를 C 하네스와 같은 문자열로 ─────────────

def py_dec_nav_input(b: bytes) -> str:
    try:
        v = ble.decode_nav_input(b)
    except ble.DecodeError:
        return "REJECT"

    def f(x):
        return (0, 0) if x is None else (x, 1)
    th, thv = f(v.theta_target_x10)
    rem, remv = f(v.remaining_m)
    chi, chiv = f(v.chi_x10)
    spd, spdv = f(v.speed_cmps)
    sig, sigv = f(v.sigma_chi_deg)
    acc, accv = f(v.accuracy_m)
    return (f"th={th} thv={thv} rem={rem} remv={remv} st={v.nav_state} chi={chi} chiv={chiv} spd={spd} "
            f"spdv={spdv} sig={sig} sigv={sigv} acc={acc} accv={accv} seq={v.seq}")


def py_dec_f3(b: bytes) -> str:
    try:
        r = ble.decode_f3_result(b)
    except ble.DecodeError:
        return "REJECT"
    return (f"req_id={r.req_id} status={r.status} dir={r.direction} unif={r.uniformity} level={r.level} "
            f"n={r.n} calib={r.calib_id}")


def py_dec_ref_sync(b: bytes) -> str:
    try:
        c = ble.decode_ref_sync_chunk(b)
    except ble.DecodeError:
        return "REJECT"
    return f"ver={c.version} off={c.offset} total={c.total} len={len(c.data)}"


def py_dec_frame(b: bytes) -> str:
    try:
        t, seq, p = uart.decode_frame(b)
    except uart.FrameError:
        return "REJECT"
    head = f"type=0x{t:02X} seq={seq} "
    try:
        if t == uart.T_CAPTURE_REQ:
            r = uart.decode_capture_req(p)
            g = ",".join(f"0x{f32_bits(x):08x}" for x in r.g_body)
            m = ",".join(f"0x{f32_bits(x):08x}" for x in r.m_body)
            return head + f"req_id={r.req_id} g={g} m={m} m_src={r.m_src} quality={r.quality} hint={r.stair_hint}"
        if t == uart.T_POSES:
            req, ex = uart.decode_poses(p)
            s = f"req_id={req} n={len(ex)}"
            for i, (tt, q) in enumerate(ex):
                s += f" t{i}={tt} q{i}=" + ",".join(f"0x{f32_bits(c):08x}" for c in q)
            return head + s
        if t == uart.T_RESULT:
            r = uart.decode_result(p)
            s = (f"req_id={r.req_id} status={r.status} dir={r.direction} n={len(r.steps)} psi={r.psi_0p01deg} "
                 f"first={r.first_nosing_mm} pver={r.params_version}")
            for i, st in enumerate(r.steps):
                s += f" s{i}={st.h_0p1mm},{st.w_mm},{st.sigma_h_0p01mm},{st.flags}"
            return head + s
        if t == uart.T_READY:
            r = uart.decode_ready(p)
            return head + f"sw={r.sw_version} calib={r.calib_id} pver={r.params_version}"
        if t in (uart.T_RETRY, uart.T_CAPTURE_DONE, uart.T_ABORT, uart.T_FAIL):
            two = t in (uart.T_ABORT, uart.T_FAIL)
            req, why = uart.decode_req_id(p, two)
            return head + (f"req_id={req} reason={why}" if two else f"req_id={req}")
    except uart.FrameError:
        return "REJECT"
    return head + f"len={len(p)}"


def c_reject(s: str) -> str:
    return "REJECT" if s.startswith("REJECT") or " REJECT" in s else s


# ───────────── 벡터별 인코드 ─────────────

# metrics 하네스 인자: present 비트(TLV 종류), ble_metrics_t 필드 순서, 0x0C 방향 −1·0·+1 × 상태 8개, 0x0D·0x0E·0x0F
_MET_PRESENT = {
    ble.MET_POSE_DROP: ("pose_drop_pm",), ble.MET_CLK_RMS: ("clk_rms_us",),
    ble.MET_NORMAL: ("normal_us_pct", "normal_tof_pct"), ble.MET_F1: ("f1_count", "f1_mean_ms"),
    ble.MET_F2_UNAVAIL: ("f2_unavail_pct", "f2_unavail_alerts"), ble.MET_PI_BOOT: ("pi_boots", "pi_false_boots"),
    ble.MET_SERVO_DUTY: ("servo_duty_pm",), ble.MET_NAV_MISSED: ("nav_missed",), ble.MET_PTR_STALL: ("ptr_stall",),
    ble.MET_PTR_SLIP: ("ptr_slip",), ble.MET_USU_ECHO: ("usu_echo_pct",), ble.MET_RESETS: ("resets",),
    ble.MET_PI_POWER: ("pi_power",), ble.MET_PTR_DEFER: ("ptr_defer",),
}


def metrics_args(f: dict, rows: dict) -> list:
    present = sum(1 << t for t, ks in _MET_PRESENT.items() if all(k in f for k in ks))
    if rows:
        present |= 1 << ble.MET_F2_STATUS
    dirs = sum(1 << (d + 1) for d in rows)
    counts = [c for d in ble.MET_F2_DIRS for c in (rows.get(d) or [0] * ble.MET_F2_STATES)]
    return [present, *(f.get(k, 0) for k in ble.METRICS_FIELDS), dirs, *counts,
            f.get("resets", 0), f.get("pi_power", 0), f.get("ptr_defer", 0)]


def build_cases(g: dict):
    """(이름, python 바이트, C 인자, 기대 hex, 디코드 종류, 기대 디코드 문자열 또는 None)"""
    cases = []
    B = g["ble"]

    for name in ("nav_input_nav", "nav_input_heartbeat"):
        v = B[name]
        f = v["fields"]
        py = ble.encode_nav_input(f["theta_target_deg"], f["remaining_m"], f["nav_state"], f["chi_deg"],
                                  f["speed_mps"], f["sigma_chi_deg"], f["accuracy_m"], f["seq"])
        cargs = ["nav_input", fbits(f["theta_target_deg"]), fbits(f["remaining_m"]), f["nav_state"],
                 fbits(f["chi_deg"]), fbits(f["speed_mps"]), fbits(f["sigma_chi_deg"]), fbits(f["accuracy_m"]),
                 f["seq"]]
        cases.append((f"ble.{name}", py, cargs, v["hex"], "nav_input", None))

    v = B["nav_status"]
    f = v["fields"]
    py = ble.encode_nav_status(f["cane_heading_deg"], f["offset_valid"], f["f3_state"], f["last_nav_input_seq"])
    cases.append(("ble.nav_status", py, ["nav_status", fbits(f["cane_heading_deg"]), f["offset_valid"],
                                         f["f3_state"], f["last_nav_input_seq"]], v["hex"], None, None))

    v = B["event_f1_on"]
    f = v["fields"]
    py = ble.encode_event_f1_on(f["pico_ms"], f["distance_mm"], lead_int(f["channel_bits"]))
    assert lead_int(f["code"]) == ble.EVT_F1_ON and f["len"] == 3
    cases.append(("ble.event_f1_on", py, ["event_f1_on", f["pico_ms"], f["distance_mm"],
                                          lead_int(f["channel_bits"])], v["hex"], None, None))

    v = B["event_f2_status_ambiguous"]
    f = v["fields"]
    py = ble.encode_event_f2_status(f["pico_ms"], lead_int(f["stage"]))
    cases.append(("ble.event_f2_status_ambiguous", py, ["event_f2_status", f["pico_ms"], lead_int(f["stage"])],
                  v["hex"], None, None))

    v = B["event_fault_usu"]
    f = v["fields"]
    py = ble.encode_event_fault(f["pico_ms"], lead_int(f["fault"]))
    cases.append(("ble.event_fault_usu", py, ["event_fault", f["pico_ms"], lead_int(f["fault"])], v["hex"],
                  None, None))

    v = B["event_f2_preview_down"]
    f = v["fields"]
    assert lead_int(f["code"]) == ble.EVT_F2_PREVIEW and f["len"] == 5
    args = [f["pico_ms"], lead_int(f["kind"]), f["edge_mm"], f["depth_mm"]]
    cases.append(("ble.event_f2_preview_down", ble.encode_event_f2_preview(*args), ["event_f2_preview", *args],
                  v["hex"], None, None))

    v = B["event_mode_walk"]
    f = v["fields"]
    assert lead_int(f["code"]) == ble.EVT_MODE
    args = [f["pico_ms"], lead_int(f["mode"])]
    cases.append(("ble.event_mode_walk", ble.encode_event_mode(*args), ["event_mode", *args], v["hex"], None, None))

    v = B["event_hint_cold"]
    f = v["fields"]
    assert lead_int(f["code"]) == ble.EVT_HINT
    args = [f["pico_ms"], lead_int(f["hint"])]
    cases.append(("ble.event_hint_cold", ble.encode_event_hint(*args), ["event_hint", *args], v["hex"], None, None))

    v = B["config_read"]
    f = v["fields"]
    args = [f["h0_mm"], f["pointer_on"], f["codebook_version"]]
    cases.append(("ble.config_read", ble.encode_config(*args), ["config", *args], v["hex"], None, None))

    for name in ("metrics_all", "metrics_session2"):
        v = B[name]
        f = dict(v["fields"])
        rows = {int(d): r for d, r in (f.pop("f2_status", None) or {}).items()}
        m = dict(f, f2_status=rows) if rows else dict(f)
        cases.append((f"ble.{name}", ble.encode_metrics(m), ["metrics", *metrics_args(f, rows)], v["hex"], None, None))

    for name in ("f3_result_v3", "f3_result_v3_no_ref"):
        v = B[name]
        f = v["fields"]
        args = [f["req_id"], lead_int(f["status"]), lead_int(f["direction"]), lead_int(f["uniformity"]),
                lead_int(f["level"]), f["n"], f["calib_id"]]
        py = ble.encode_f3_result(*args)
        expect = (f"req_id={args[0]} status={args[1]} dir={args[2]} unif={args[3]} level={args[4]} "
                  f"n={args[5]} calib={args[6]}")
        cases.append((f"ble.{name}", py, ["f3_result", *args], v["hex"], "f3_result", expect))

    v = B["reg_candidate"]
    f = v["fields"]
    assert f["n"] == len(f["risers_0p1mm"])
    warn = lead_int(f["warn"])
    py = ble.encode_reg_candidate(f["median_0p1mm"], f["sd_0p1mm"], f["risers_0p1mm"], warn)
    cases.append(("ble.reg_candidate", py, ["reg_candidate", f["median_0p1mm"], f["sd_0p1mm"], warn, f["n"],
                                            *f["risers_0p1mm"]], v["hex"], None, None))

    for name in ("sync_ack_applied", "sync_ack_same"):
        v = B[name]
        f = v["fields"]
        args = [f["version"], lead_int(f["status"])]
        cases.append((f"ble.{name}", ble.encode_sync_ack(*args), ["sync_ack", *args], v["hex"], None, None))

    v = B["ref_sync_chunk"]   # 앱 → 지팡이: 펌웨어는 디코더만(cargs None)
    f = v["fields"]
    data = f["data_ascii"].encode("utf-8")
    py = ble.encode_ref_sync_chunk(f["version"], f["offset"], f["total"], data)
    cases.append(("ble.ref_sync_chunk", py, None, v["hex"], "ref_sync",
                  f"ver={f['version']} off={f['offset']} total={f['total']} len={len(data)}"))

    U = g["uart"]
    for name, maker in (("ping", uart.encode_ping), ("ack", uart.encode_ack)):
        v = U[name]
        f = v["fields"]
        assert lead_int(f["type"]) == (uart.T_PING if name == "ping" else uart.T_ACK)
        cases.append((f"uart.{name}", maker(f["seq"]), [name, f["seq"]], v["hex"], "frame", None))

    def seq_of(hx):
        return bytes.fromhex(hx)[3]

    v = U["capture_req_v3"]
    f = v["fields"]
    seq = seq_of(v["hex"])
    g_b = [f32(x) for x in f["g_body"]]
    m_b = [f32(x) for x in f["m_body"]]
    m_src, hint = lead_int(f["m_src"]), lead_int(f["stair_hint"])
    py = uart.encode_frame(uart.T_CAPTURE_REQ, seq,
                           uart.encode_capture_req(f["req_id"], g_b, m_b, m_src, f["quality"], hint))
    cases.append(("uart.capture_req_v3", py,
                  ["capture_req", seq, f["req_id"], *map(fbits, g_b), *map(fbits, m_b), m_src, f["quality"], hint],
                  v["hex"], "frame",
                  f"type=0x10 seq={seq} req_id={f['req_id']} g=" + ",".join(fbits(x) for x in g_b) + " m="
                  + ",".join(fbits(x) for x in m_b) + f" m_src={m_src} quality={f['quality']} hint={hint}"))

    v = U["poses"]
    f = v["fields"]
    seq = seq_of(v["hex"])
    ex = [(e["t_rel_us"], quat_from_field(e)) for e in f["exposures"]]
    assert len(ex) == f["n"]
    py = uart.encode_frame(uart.T_POSES, seq, uart.encode_poses(f["req_id"], ex))
    cargs = ["poses", seq, f["req_id"], len(ex)]
    exp = f"type=0x14 seq={seq} req_id={f['req_id']} n={len(ex)}"
    for i, (t, q) in enumerate(ex):
        cargs += [t, *map(fbits, q)]
        exp += f" t{i}={t} q{i}=" + ",".join(fbits(c) for c in q)
    cases.append(("uart.poses", py, cargs, v["hex"], "frame", exp))

    for name in ("result_v3", "result_v3_ambiguous"):
        v = U[name]
        f = v["fields"]
        seq = seq_of(v["hex"])
        steps = [uart.Step(s["h_0p1mm"], s["w_mm"], s["sigma_h_0p01mm"], s["flags"]) for s in f.get("steps", [])]
        assert len(steps) == f["n"]
        status, direction = lead_int(f["status"]), lead_int(f["direction"])
        py = uart.encode_frame(uart.T_RESULT, seq, uart.encode_result(
            f["req_id"], status, direction, f["psi_0p01deg"], f["first_nosing_mm"], f["params_version"], steps))
        cargs = ["result", seq, f["req_id"], status, direction, f["psi_0p01deg"], f["first_nosing_mm"],
                 f["params_version"], len(steps)]
        exp = (f"type=0x91 seq={seq} req_id={f['req_id']} status={status} dir={direction} n={len(steps)} "
               f"psi={f['psi_0p01deg']} first={f['first_nosing_mm']} pver={f['params_version']}")
        for i, s in enumerate(steps):
            cargs += [s.h_0p1mm, s.w_mm, s.sigma_h_0p01mm, s.flags]
            exp += f" s{i}={s.h_0p1mm},{s.w_mm},{s.sigma_h_0p01mm},{s.flags}"
        cases.append((f"uart.{name}", py, cargs, v["hex"], "frame", exp))

    # 세션 3: 짧은 페이로드(READY, RETRY·CAPTURE_DONE, ABORT·FAIL, HALT)
    v = U["ready"]
    f = v["fields"]
    seq = seq_of(v["hex"])
    py = uart.encode_frame(uart.T_READY, seq, uart.encode_ready(f["sw_version"], f["calib_id"], f["params_version"]))
    cases.append(("uart.ready", py, ["ready", seq, f["sw_version"], f["calib_id"], f["params_version"]], v["hex"], "frame",
                  f"type=0x81 seq={seq} sw={f['sw_version']} calib={f['calib_id']} pver={f['params_version']}"))
    for name in ("retry", "capture_done", "abort_timeout", "fail"):
        v = U[name]
        f = v["fields"]
        seq = seq_of(v["hex"])
        t = lead_int(f["type"])
        why = lead_int(f["reason"]) if "reason" in f else None
        py = uart.encode_frame(t, seq, uart.encode_req_id(f["req_id"], why))
        cargs = ["reqid", t, seq, f["req_id"]] + ([why] if why is not None else [])
        exp = f"type=0x{t:02X} seq={seq} req_id={f['req_id']}" + (f" reason={why}" if why is not None else "")
        cases.append((f"uart.{name}", py, cargs, v["hex"], "frame", exp))
    v = U["halt"]
    seq = seq_of(v["hex"])
    cases.append(("uart.halt", uart.encode_frame(uart.T_HALT, seq, b""), ["empty", uart.T_HALT, seq], v["hex"], "frame",
                  f"type=0x20 seq={seq} len=0"))

    v = g["log"]["imu_record"]
    f = v["fields"]
    kind = lead_int(f["kind"])
    py = kinds.encode_record_frame(f["t_us"], kind, kinds.encode_imu_payload(
        f["omega_raw"], f["f_raw"], lead_int(f["chip_ts"]), f["flags"]))
    cases.append(("log.imu_record", py, ["log_imu", f["t_us"], kind, *f["omega_raw"], *f["f_raw"],
                                         lead_int(f["chip_ts"]), f["flags"]], v["hex"], None, None))
    return cases


SUPERSEDED_KIND = {
    "f3_result_app_layout_v1": "f3_result",
    "f3_result_with_dir_v1": "f3_result",
    "capture_req_v2": "frame",
    "result_v2": "frame",
}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--harness", type=Path, default=None)
    ap.add_argument("--golden", type=Path, default=GOLDEN)
    args = ap.parse_args(argv)

    harness_path = args.harness or default_harness()
    if not harness_path.exists():
        print(f"check_contract: C 하네스가 없다: {harness_path} (cmake --build build/host 먼저)", file=sys.stderr)
        return 2
    h = Harness(harness_path)
    g = json.loads(args.golden.read_text(encoding="utf-8"))
    if g.get("_version") != EXPECTED_VERSION:
        print(f"check_contract: 기준 벡터 버전 {g.get('_version')} ≠ {EXPECTED_VERSION}", file=sys.stderr)
        return 2

    fails = []
    rows = []

    # CRC
    c = g["crc16"]
    data = c["check_input_ascii"].encode("ascii")
    want = int(c["check_value"], 16)
    py_crc = crc16_ccitt_false(data)
    c_crc = int(h.run("crc", data.hex()), 16)
    ok = py_crc == want and c_crc == want
    rows.append(("crc16", ok, ok, "-"))
    if not ok:
        fails.append(f"crc16: py={py_crc:04X} c={c_crc:04X} want={want:04X}")

    produced = set()
    for name, py, cargs, want_hex, dkind, expect_dec in build_cases(g):
        want_hex = norm_hex(want_hex)
        py_hex = hexs(py)
        # cargs None: 앱 → 지팡이 방향이라 펌웨어에 인코더가 없다(디코더만 대조)
        c_hex = norm_hex(h.run("enc", *cargs)) if cargs is not None else None
        produced.update({py_hex} | ({c_hex} if c_hex else set()))
        py_ok = py_hex == want_hex
        c_ok = (c_hex == want_hex) if cargs is not None else "-"
        if not py_ok:
            fails.append(f"{name}: Python 인코더\n    얻음 {py_hex}\n    기대 {want_hex}")
        if c_ok is False:
            fails.append(f"{name}: C 인코더\n    얻음 {c_hex}\n    기대 {want_hex}")
        dec_ok = "-"
        if dkind:
            wb = bytes.fromhex(want_hex)
            py_d = {"nav_input": py_dec_nav_input, "f3_result": py_dec_f3, "frame": py_dec_frame,
                    "ref_sync": py_dec_ref_sync}[dkind](wb)
            c_d = h.run("dec", dkind, want_hex.replace(" ", ""))
            dec_ok = py_d == c_d and (expect_dec is None or py_d == expect_dec) and "REJECT" not in py_d
            if not dec_ok:
                fails.append(f"{name}: 디코드\n    Python {py_d}\n    C      {c_d}\n    기대   {expect_dec}")
        rows.append((name, py_ok, c_ok, dec_ok))

    for name, v in g.get("_superseded", {}).items():
        dkind = SUPERSEDED_KIND.get(name)
        if dkind is None:
            fails.append(f"_superseded.{name}: 어느 디코더로 검사할지 표에 없다(check_contract.SUPERSEDED_KIND)")
            continue
        wh = norm_hex(v["hex"])
        wb = bytes.fromhex(wh)
        py_d = {"f3_result": py_dec_f3, "frame": py_dec_frame}[dkind](wb)
        c_d = c_reject(h.run("dec", dkind, wh.replace(" ", "")))
        rejected = py_d == "REJECT" and c_d == "REJECT"
        not_emitted = wh not in produced
        if not rejected:
            fails.append(f"_superseded.{name}: 현재 디코더가 받아들였다 (Python {py_d!r}, C {c_d!r})")
        if not not_emitted:
            fails.append(f"_superseded.{name}: 현재 인코더가 이 옛 바이트를 냈다")
        rows.append((f"_superseded.{name}", "거부" if rejected else "받아들임!",
                     "미출력" if not_emitted else "출력함!", "-"))

    # config 쓰기 검사: Python check_config ↔ C ble_config_check ↔ 기대
    for i, cs in enumerate(g["ble"]["config_write_checks"]["cases"]):
        wb = bytes.fromhex(cs["hex"])
        rc = ble.check_config(wb)
        py_d = "OK" if rc == ble.CFG_OK else f"REJECT {rc}"
        c_d = h.run("dec", "config", norm_hex(cs["hex"]).replace(" ", ""))
        ok = py_d == c_d == cs["expect"]
        if not ok:
            fails.append(f"ble.config_write_checks[{i}] {cs['hex']}: Python {py_d}, C {c_d}, 기대 {cs['expect']}")
        rows.append((f"ble.config_write_checks[{i}]", py_d == cs["expect"], c_d == cs["expect"], "-"))

    # Reference 쓰기 길이 검사: Python check_ref_write ↔ C ble_ref_write_check ↔ 기대
    ref_ch = {"reg_arm": ble.CH_REG_ARM, "ref_sync": ble.CH_REF_SYNC, "ref_select": ble.CH_REF_SELECT}
    for i, cs in enumerate(g["ble"]["ref_write_checks"]["cases"]):
        ch = ref_ch[cs["char"]]
        wb = bytes.fromhex(cs["hex"])
        rc = ble.check_ref_write(ch, wb)
        py_d = "OK" if rc == ble.CFG_OK else f"REJECT {rc}"
        c_d = h.run("dec", f"refw_{ch:04x}", norm_hex(cs["hex"]).replace(" ", ""))
        ok = py_d == c_d == cs["expect"]
        if not ok:
            fails.append(f"ble.ref_write_checks[{i}] {cs['char']} {cs['hex']}: Python {py_d}, C {c_d}, 기대 {cs['expect']}")
        rows.append((f"ble.ref_write_checks[{i}]", py_d == cs["expect"], c_d == cs["expect"], "-"))

    gatt_bad = check_gatt_uuids()   # §9.3 UUID: GATT 표 ↔ 합의 기준
    fails.extend(gatt_bad)
    rows.append(("gatt_uuids(cane.gatt ↔ contract.h)", not gatt_bad, "-", "-"))
    sec_bad = check_gatt_security()   # §9.3 쓰기 특성 암호화가 BTstack에서 실제로 걸리는지
    fails.extend(sec_bad)
    rows.append(("gatt_write_encrypted(cane.gatt)", not sec_bad, "-", "-"))

    print(f"{'벡터':40} {'Python':7} {'C':7} 디코드")
    for name, a, b, d in rows:
        def m(x):
            return "-" if x == "-" else ("일치" if x is True else ("불일치" if x is False else x))
        print(f"{name:40} {m(a):7} {m(b):7} {m(d)}")
    if fails:
        print("\n불일치:", file=sys.stderr)
        for f_ in fails:
            print("  " + f_, file=sys.stderr)
        return 1
    print(f"\n기준 벡터 v{EXPECTED_VERSION}: {len(rows)}개 항목 모두 일치 (하네스 {harness_path.name})")
    return 0


if __name__ == "__main__":
    sys.exit(main())

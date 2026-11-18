"""S1 분석·리포트 시험: 정답을 아는 합성 로그로 판정이 맞게 나오는지 본다.
합성 로그는 펌웨어와 같은 배치(cane_log.kinds 인코더)로 만든다: CFG, S1INIT, 1 s S1STAT, IMU(1667 Hz, DEN), 초음파 US.FRAME 바퀴, ToF 15 Hz."""
import json

import numpy as np
import pytest

from cane_log import kinds as k
from cane_log.params import REGISTRY_SHA256, params as P
from s1 import analyze, report

DUR_S = 12.0          # 시험용 짧은 로그(리포트의 1시간 기준을 --duration-min으로 줄여 본다)
DUR_MIN = 10.0


def synth(dur_s=DUR_S, t_boot=1_000_000, down_r=1.0, up_r=None, false_up_at=(), drop_down=(), drop_imu=(),
          corrupt_at=None, seed=1, fast_gyro_at=(), accel_sat_at=(), tof_period_us=None, tof_dup=False):
    rng = np.random.default_rng(seed)
    recs = []
    f = k.encode_record_frame
    sha = k.sha32_of(REGISTRY_SHA256)
    for part, text in enumerate([b"US.GUARD,", b"TOF.RATE"]):
        recs.append((t_boot, f(t_boot, k.K_CFG, k.encode_cfg_payload(9, 0, 0, k.BUILD_LOG_USB, 1, 1, 0x10000, sha, 0,
                                                                     part, 2, text))))
    recs.append((t_boot, f(t_boot, k.K_TEXT, b"S1INIT imu=1 whoami=0x6b tof=1 tof_st=0 us=1")))
    t0s = np.arange(t_boot, t_boot + int(dur_s * 1e6), P.US_FRAME_US)
    c = P.US_SOUND_SPEED_SI
    for i, t0 in enumerate(t0s):
        t0 = int(t0)
        if i not in drop_down:
            w = int(2 * down_r / c * 1e6)
            rise = t0 + P.US_TRIG_PULSE_US + 300
            recs.append((t0, f(t0, k.K_US, k.encode_us_payload(0, rise, rise + w, round(down_r * 1000), 0))))
            down_end = rise + w
        else:
            down_end = t0 + 5000
        tu = down_end + P.US_GUARD_US
        if up_r is None and i not in false_up_at:
            rise = tu + P.US_TRIG_PULSE_US + 450
            recs.append((tu, f(tu, k.K_US, k.encode_us_payload(1, rise, rise + 38000, k.US_R_INVALID,
                                                                k.US_ST_NOECHO | k.US_ST_FALL_TIMEOUT))))
        else:
            r = 1.0 if i in false_up_at else up_r
            w = int(2 * r / c * 1e6)
            rise = tu + P.US_TRIG_PULSE_US + 450
            recs.append((tu, f(tu, k.K_US, k.encode_us_payload(1, rise, rise + w, round(r * 1000), 0))))
    # IMU: 칩 시계 24 LSB(600 µs)마다, 아래 트리거 직후 첫 표본에 DEN
    n_imu = int(dur_s * P.IMU_ODR)
    t_s = t_boot + (np.arange(n_imu) * 1e6 / P.IMU_ODR).astype(np.int64)
    ts = 5000 + np.arange(n_imu) * 24
    den_idx = set(np.searchsorted(t_s, t0s).tolist())
    for i in range(n_imu):
        if i in drop_imu:
            continue
        t_read = int(t_s[i]) + 4000 + int(rng.integers(0, 200))
        gz = 16000 if i in fast_gyro_at else 3            # 16000 LSB × 70 mdps = 1120 dps > 50 % × 2000
        az = 32767 if i in accel_sat_at else 2048
        recs.append((t_read, f(t_read, k.K_IMU, k.encode_imu_payload((1, 2, gz), (0, 0, az), int(ts[i]),
                                                                       k.IMU_FLAG_DEN if i in den_idx else 0))))
    # ToF
    # 프레임마다 거리가 달라지게 한다(실기에서도 잡음 때문에 이웃 프레임이 똑같지 않다). tof_dup이면 같은 프레임을
    # 99 µs 뒤에 한 번 더 싣는다(INT 내림 엣지가 둘 잡혀 두 번 읽은 경우)
    seq = 0
    for j, ti in enumerate(np.arange(t_boot, t_boot + int(dur_s * 1e6), tof_period_us or int(1e6 / P.TOF_RATE))):
        zones = [(1500 + j % 7, 10, 5)] * 32
        for tr in ([int(ti), int(ti) + 99] if tof_dup else [int(ti)]):
            for h in (0, 1):
                recs.append((tr, f(tr, k.K_TOF, k.encode_tof_payload(seq & 0xFFFF, h, tr + 300, tr + 6300, zones))))
            seq += 1
    # 1 s 통계
    for s in range(1, int(dur_s)):
        t = t_boot + s * 1_000_000
        recs.append((t, f(t, k.K_TEXT, b"S1STAT a imu_drop=0 q0_drop=0 boot_skip=40 fifo_ovr=0 gap_viol=0 assert=0@0")))
        recs.append((t, f(t, k.K_TEXT, f"S1STAT b us_ovr=0 us_rst=0 ka={s // 10}".encode())))
    recs.sort(key=lambda x: x[0])
    data = bytearray(b"".join(r for _, r in recs))
    if corrupt_at is not None:
        data[int(len(data) * corrupt_at)] ^= 0x55
    return bytes(data)


def write_manifest(tmp_path, logs):
    entries = []
    for i, (data, meta) in enumerate(logs):
        name = f"log{i}.bin"
        (tmp_path / name).write_bytes(data)
        entries.append({"file": name, **meta})
    (tmp_path / "manifest.json").write_text(json.dumps({"logs": entries}), encoding="utf-8")
    return tmp_path / "manifest.json"


def run_report(tmp_path, logs):
    man = write_manifest(tmp_path, logs)
    out = tmp_path / "r.md"
    report.main(["--manifest", str(man), "--out", str(out), "--duration-min", str(DUR_MIN)])
    return {v["code"]: v for v in json.loads(out.with_suffix(".json").read_text(encoding="utf-8"))}, out


CELL = {"purpose": ["crc1h", "seq1h", "cell1h"], "scene": "indoor", "power": "cell", "vbus": "cut",
        "scene_down": "0.9:1.1", "scene_up": "none"}


def test_clean_log_measures():
    rep = analyze.analyze_bytes(synth(), scene_down=(0.9, 1.1), scene_up="none")
    assert rep.crc_errors == 0 and len(rep.boots) == 1
    b = rep.boots[0]
    assert b.reboot_cause == "POR" and b.fw_stage == 1 and b.provisional_keys == ["US.GUARD", "TOF.RATE"]
    for ch in ("down", "up"):
        assert b.us[ch].rate_min_window_hz >= int(1.0 / P.US_FRAME_SI)
        assert b.us[ch].interval_max_ms <= P.US_FRAME_US / 1000 + 0.5
        assert b.us[ch].false_echo_suspect == 0
    assert b.us["up"].noecho == b.us["up"].pings and b.us["up"].fall_timeout == b.us["up"].pings
    assert b.imu["missing_by_chip_ts"] == 0 and b.imu["den_rising"] == b.us["down"].pings
    assert b.tof["frames"] == pytest.approx(DUR_S * P.TOF_RATE, abs=1) and b.tof["incomplete"] == 0
    assert b.tof["valid_zone_share"] == 1.0
    assert b.clock["pairs"] == b.us["down"].pings and b.clock["rms_us_max"] < 400  # 합성 DEN 지연 0–600 µs 균등
    assert b.stall_gaps == 0


def test_all_pass(tmp_path):
    v0 = [(synth(seed=i), {"purpose": ["v0"], "scene": s, "power": "usb", "vbus": "connected"})
          for i, s in enumerate(report.V0_SCENES)]
    res, out = run_report(tmp_path, [(synth(), CELL)] + v0)
    assert [res[c]["result"] for c in ("C1", "C2", "C3", "C4")] == ["PASS"] * 4
    assert "S1 합격 판정 리포트" in out.read_text(encoding="utf-8")


def test_crc_error_after_sync_fails_c1(tmp_path):
    res, _ = run_report(tmp_path, [(synth(corrupt_at=0.5), CELL)])
    assert res["C1"]["result"] == "FAIL"
    assert res["C1"]["logs"][0]["crc_errors_after_sync"] >= 1


def test_partial_frame_before_sync_is_not_counted():
    data = synth()
    junk = b"\x00\x13\xA5\x5A" + data[5:40]   # 기록을 레코드 중간에서 시작한 것처럼
    rep = analyze.analyze_bytes(junk + data)
    assert rep.crc_errors_after_sync == 0


def test_reboot_fails_cell_and_c1(tmp_path):
    two = synth(dur_s=6) + synth(dur_s=8, seed=2)   # 두 번째 부팅: 시각이 다시 1 s부터
    res, _ = run_report(tmp_path, [(two, CELL)])
    assert res["C4"]["result"] == "FAIL" and res["C4"]["logs"][0]["boots"] == 2
    assert res["C1"]["result"] == "FAIL"


def test_vbus_connected_cell_is_undecided(tmp_path):
    res, _ = run_report(tmp_path, [(synth(), {**CELL, "vbus": "connected"})])
    assert res["C4"]["result"] == "판정 불가"


def test_false_echo_on_empty_scene_fails_c2(tmp_path):
    res, _ = run_report(tmp_path, [(synth(false_up_at=(30, 31, 90)), CELL)])
    assert res["C2"]["result"] == "FAIL"
    assert res["C2"]["logs"][0]["up"]["false_echo_suspect"] == 3


def test_no_scene_is_undecided(tmp_path):
    meta = {**CELL, "scene_down": None, "scene_up": None}
    res, _ = run_report(tmp_path, [(synth(), meta)])
    assert res["C2"]["result"] == "판정 불가"


def test_dropped_pings_fail_rate(tmp_path):
    # 연속 4핑 빠짐 → 핑 간격 5바퀴(US.FRAME 95 ms면 475 ms) > 100 ms, 1 s 창의 핑 수 < 10
    res, _ = run_report(tmp_path, [(synth(drop_down=(50, 51, 52, 53)), CELL)])
    row = res["C2"]["logs"][0]
    assert res["C2"]["result"] == "FAIL" and row["down"]["interval_max_ms"] == pytest.approx(5 * P.US_FRAME_US / 1000, abs=1)
    assert row["down"]["rate_min_1s_hz"] < P.USU_RATE_MIN_SI


def test_missing_imu_samples_counted():
    rep = analyze.analyze_bytes(synth(drop_imu=(100, 101, 102, 5000, 9000)))
    assert rep.boots[0].imu["missing_by_chip_ts"] == 5


def test_v0_missing_scene_fails(tmp_path):
    scenes = [s for s in report.V0_SCENES if s != "curb"]
    v0 = [(synth(seed=i), {"purpose": ["v0"], "scene": s, "power": "usb", "vbus": "connected"})
          for i, s in enumerate(scenes)]
    res, _ = run_report(tmp_path, v0)
    assert res["C3"]["result"] == "FAIL"
    bad = [x for x in res["C3"]["logs"] if x["result"] == "FAIL"]
    assert len(bad) == 1 and "curb" in bad[0]["scene"]


def test_capture_live_parser_matches_whole_file():
    """기록기의 조각 단위 해석이 파일 전체 해석과 같은 레코드 수를 낸다(조각 경계가 프레임 중간·A5 바로 뒤여도)."""
    from s1.capture import Live
    data = synth(dur_s=3)
    whole = analyze.analyze_bytes(data)
    live = Live()
    rng = np.random.default_rng(7)
    i = 0
    while i < len(data):
        n = int(rng.integers(1, 700))
        live.feed(data[i:i + n])
        i += n
    assert live.stats.records == whole.records and live.stats.crc_errors == 0


def test_fs_review_r1(tmp_path):
    res, _ = run_report(tmp_path, [(synth(fast_gyro_at=(500, 501), accel_sat_at=(900,)), CELL)])
    r1 = res["R1"]
    assert r1["result"] == "재검토 필요"
    row = r1["logs"][0]
    assert row["gyro_over_review"] == 2 and row["accel_sat"] == 1 and row["gyro_norm_max_dps"] == pytest.approx(1120, abs=1)
    assert res["C1"]["result"] == "PASS"     # R1은 통과 조건이 아니다


def test_fs_review_clean(tmp_path):
    res, _ = run_report(tmp_path, [(synth(), CELL)])
    assert res["R1"]["result"] == "해당 없음"


def test_tof_duplicate_reads_and_stretched_period():
    """같은 프레임을 두 번 읽은 기록: rate_hz는 두 배로 보이지만 중복을 뺀 주기가 센서의 실제 주기다.
    2026-11-17 실기 10분 기록의 모양(설정 15 Hz, 실제 90 ms, 프레임마다 두 번 판독)이다."""
    b = analyze.analyze_bytes(synth(tof_period_us=90_000, tof_dup=True)).longest
    n = b.tof["frames"]
    assert b.tof["dup_frames"] == n // 2
    assert b.tof["period_ms_median"] == pytest.approx(90.0)
    assert b.tof["rate_unique_hz"] == pytest.approx(1e6 / 90_000, rel=1e-3)
    assert b.tof["rate_hz"] > 1.9 * b.tof["rate_unique_hz"]
    assert b.tof["rate_cfg_hz"] == P.TOF_RATE_SI


def test_tof_clean_has_no_duplicates():
    b = analyze.analyze_bytes(synth()).longest
    assert b.tof["dup_frames"] == 0
    assert b.tof["period_ms_median"] == pytest.approx(1000.0 / P.TOF_RATE, abs=0.01)

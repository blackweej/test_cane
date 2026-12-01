"""시험 1·2 로그 항목(s1.checks)·리포트·기록기 시험: 정답을 아는 합성 로그로 판정과 "가장 아래 실패 층"이 맞게 나오는지 본다.
합성 로그는 펌웨어와 같은 배치(cane_log.kinds 인코더)로 만든다: CFG, S1INIT, 1 s S1STAT a·b·c, IMU(1667 Hz, DEN),
초음파 US.FRAME 바퀴, ToF 15 Hz."""
import json

import numpy as np
import pytest

from cane_log import ble, kinds as k
from cane_log.params import REGISTRY_SHA256, params as P
from s1 import analyze, checks, report

DUR_S = 12.0          # 시험용 짧은 로그(리포트의 1시간 기준을 --duration-min으로 줄여 본다)
DUR_MIN = 10.0


def synth(dur_s=DUR_S, t_boot=1_000_000, down_r=1.0, up_r=None, false_up_at=(), drop_down=(), drop_imu=(),
          corrupt_at=None, seed=1, fast_gyro_at=(), accel_sat_at=(), tof_period_us=None, tof_dup=False,
          old_fw=False, sha=None, gap=None, stat_drop=None, pipe=True, pose_drop=0, fw_stage=None, extra=(), us_lag=0,
          den_extra_at_us=()):
    """old_fw: S1STAT c 줄이 없는 펌웨어(묵은 버퍼 수정 전). sha: CFG의 레지스트리 SHA 앞 4 B(기본 = 호스트).
    pipe: S1STAT d(판정 경로, 개발 세션 1 펌웨어) 줄을 낸다. pose_drop: 그 줄의 al_drop(초마다 늘어남).
    fw_stage: CFG의 펌웨어 판(1 = S1 로그 빌드, 11 = 개발 세션 1). 기본은 old_fw면 1, 아니면 11.
    gap: (시작 s, 끝 s) 동안의 레코드를 모두 지운다(호스트가 안 읽은 공백). stat_drop: (s, n) = s초부터 S1STAT a의 imu_drop = n.
    extra: 더 넣을 (t, 프레임) 목록(세션 2 레코드). us_lag: 짝이 밀린 펌웨어(us_start − us_done, us_hold·us_sync 없음)."""
    rng = np.random.default_rng(seed)
    fw_stage = (1 if old_fw else 11) if fw_stage is None else fw_stage
    recs = []
    f = k.encode_record_frame
    sha = k.sha32_of(REGISTRY_SHA256) if sha is None else sha
    for part, text in enumerate([b"US.GUARD,", b"TOF.RATE"]):
        recs.append((t_boot, f(t_boot, k.K_CFG, k.encode_cfg_payload(9, 0, 0, k.BUILD_LOG_USB, fw_stage, 1, 0x10000, sha, 0,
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
    den_idx |= set(np.searchsorted(t_s, t_boot + np.asarray(den_extra_at_us, np.int64)).tolist())   # 가짜 DEN 표시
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
    # 1 s 통계: 펌웨어처럼 a, b, c 순서(old_fw면 c 없음)
    for s in range(1, int(dur_s)):
        t = t_boot + s * 1_000_000
        drop = stat_drop[1] if stat_drop and s >= stat_drop[0] else 0
        recs.append((t, f(t, k.K_TEXT, f"S1STAT a imu_drop={drop} q0_drop=0 boot_skip=40 fifo_ovr=0 gap_viol=0 "
                                       f"assert=0@0".encode())))
        recs.append((t, f(t, k.K_TEXT, f"S1STAT b us_start={10 * s + us_lag} us_done={10 * s} us_ovr=0 us_rst=0 "
                                       f"ka={s // 10}".encode())))
        if not old_fw:
            recs.append((t, f(t, k.K_TEXT, b"S1STAT c tof_poll=0 tof_err=0 tof_dup=0 unconn=0"
                         + (b" us_hold=0 us_sync=0" if not us_lag else b""))))
        if pipe and not old_fw:   # 1 s에 아래·위 약 10.5, ToF 15
            recs.append((t, f(t, k.K_TEXT, f"S1STAT d ev_us={10 * s} ev_usu={10 * s} ev_tof={15 * s} al_ok={35 * s} "
                                           f"al_wait={s} al_wait_max=4000 al_drop={pose_drop * s} al_nopose=0 "
                                           f"pend_full=0 mode=2".encode())))
    recs.extend(extra)
    if gap is not None:
        g0, g1 = t_boot + int(gap[0] * 1e6), t_boot + int(gap[1] * 1e6)
        recs = [x for x in recs if not g0 <= x[0] < g1]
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


def run_report(tmp_path, logs, test="all"):
    """반환: (시험 번호 → 시험 JSON, 항목 번호 → 항목 JSON, 리포트 경로, 종료 코드)"""
    man = write_manifest(tmp_path, logs)
    out = tmp_path / "r.md"
    rc = report.main(["--manifest", str(man), "--out", str(out), "--duration-min", str(DUR_MIN), "--test", test])
    data = json.loads(out.with_suffix(".json").read_text(encoding="utf-8"))
    tests = {t["test"]: t for t in data["tests"]}
    items = {i["id"]: i for t in data["tests"] for i in t["items"]}
    return tests, items, out, rc


def log_rows(tests, test, file):
    le = next(x for x in tests[test]["logs"] if x["file"] == file)
    return le, {r["id"]: r for r in le["rows"]}


BENCH = {"purpose": ["crc1h", "seq1h"], "scene": "indoor", "power": "usb", "vbus": "connected",
         "scene_down": "0.9:1.1", "scene_up": "none"}
CELL = {**BENCH, "purpose": ["crc1h", "seq1h", "cell1h"], "power": "cell", "vbus": "cut"}


def v0_logs(scenes=None):
    return [(synth(seed=i), {"purpose": ["v0"], "scene": s, "power": "usb", "vbus": "connected"})
            for i, s in enumerate(scenes or checks.V0_SCENES)]


def test_clean_log_measures():
    rep = analyze.analyze_bytes(synth(), scene_down=(0.9, 1.1), scene_up="none")
    assert rep.crc_errors == 0 and len(rep.boots) == 1
    b = rep.boots[0]
    assert b.reboot_cause == "POR" and b.fw_stage == 11 and b.provisional_keys == ["US.GUARD", "TOF.RATE"]
    for ch in ("down", "up"):
        assert b.us[ch].rate_min_window_hz >= int(1.0 / P.US_FRAME_SI)
        assert b.us[ch].interval_max_ms <= P.US_FRAME_US / 1000 + 0.5
        assert b.us[ch].false_echo_suspect == 0 and b.us[ch].false_echo_spans == []
    assert b.us["up"].noecho == b.us["up"].pings and b.us["up"].fall_timeout == b.us["up"].pings
    assert b.imu["missing_by_chip_ts"] == 0 and b.imu["den_rising"] == b.us["down"].pings
    assert b.imu["accel_norm_mean_mg"] == pytest.approx(2048 * P.IMU_SENS_XL)
    assert b.tof["frames"] == pytest.approx(DUR_S * P.TOF_RATE, abs=1) and b.tof["incomplete"] == 0
    assert b.tof["valid_zone_share"] == 1.0
    assert b.clock["pairs"] == b.us["down"].pings and b.clock["rms_us_max"] < 400  # 합성 DEN 지연 0–600 µs 균등
    assert b.stall_gaps == 0 and b.stall_list == [] and b.drop_spans == []
    assert b.stat["unconn"] == 0


def test_clock_spurious_den_mark_is_not_paired():
    """이미 쓴 펄스 뒤에 찍힌 가짜 DEN 표시(2026-11-23 1시간 기록의 4105.8 s)는 짝짓지 않는다(펌웨어 clock_map과 같다)"""
    clean = analyze.analyze_bytes(synth()).boots[0].clock
    for frame, ms in ((60, 20), (61, 12), (62, 30)):      # 진짜 표시 12–30 ms 뒤(판독은 펄스에서 US.FRAME/2 안)
        pulse = frame * P.US_FRAME_US
        c = analyze.analyze_bytes(synth(den_extra_at_us=(pulse + ms * 1000,))).boots[0].clock
        assert c["unpaired"] == 1 and c["pairs"] == clean["pairs"]
        assert c["max_us_max"] == clean["max_us_max"]
    assert clean["unpaired"] == 0 and clean["unpaired_t_us"] == []


def test_all_pass(tmp_path):
    tests, items, out, rc = run_report(tmp_path, [(synth(), CELL)] + v0_logs())
    assert tests[1]["result"] == "PASS" and tests[2]["result"] == "PASS" and rc == 0
    assert tests[1]["lowest_fail_layer"] is None
    judged = [i for i in items.values() if i["kind"] == "판정" and i["id"].startswith("T1") and i["id"] not in S2_IDS + S3_IDS]
    assert judged and all(i["result"] == "PASS" for i in judged)
    assert items["T2-3.1"]["result"] == "PASS" and items["T2-3.2"]["result"] == "PASS"
    assert items["T2-4.9"]["result"] == "PASS"
    text = out.read_text(encoding="utf-8")
    assert "시험 1 — 센서 벤치" in text and "| T1-0.1 |" in text and "docs/verification.md" in text


def test_crc_error_after_sync_fails_layer0(tmp_path):
    tests, items, _, rc = run_report(tmp_path, [(synth(corrupt_at=0.5), BENCH)], test="1")
    assert items["T1-0.3"]["result"] == "FAIL" and rc == 1
    assert tests[1]["lowest_fail_layer"] == 0
    assert "첫 정상 레코드 뒤 1" in items["T1-0.3"]["values"][0]["value"]


def test_partial_frame_before_sync_is_not_counted():
    data = synth()
    junk = b"\x00\x13\xA5\x5A" + data[5:40]   # 기록을 레코드 중간에서 시작한 것처럼
    rep = analyze.analyze_bytes(junk + data)
    assert rep.crc_errors_after_sync == 0


def test_old_firmware_gap_points_to_layer0(tmp_path):
    """2026-11-17 기록의 모양: 옛 펌웨어(S1STAT c 없음), 호스트가 안 읽은 공백 동안 IMU 버림이 늘었다.
    가장 아래 실패 층은 0(펌웨어 판·공백)이고, 공백 탓에 깨진 초음파 주기(층 2)는 '아래 층 영향 가능'으로 묶인다."""
    data = synth(old_fw=True, gap=(3.0, 8.0), stat_drop=(8, 5000))
    tests, items, out, _ = run_report(tmp_path, [(data, BENCH)], test="1")
    assert tests[1]["lowest_fail_layer"] == 0
    assert items["T1-0.1"]["result"] == "FAIL" and "unconn" in items["T1-0.1"]["values"][0]["value"]
    assert items["T1-0.5"]["result"] == "FAIL"
    assert "그사이 IMU 버림 +5000" in items["T1-0.5"]["values"][0]["value"]
    le, rows = log_rows(tests, 1, "log0.bin")
    assert le["lowest_fail_layer"] == 0
    assert rows["T1-2.6"]["result"] == "FAIL" and rows["T1-2.6"]["below"] is True
    assert rows["T1-0.1"]["below"] is False
    assert "s에 끝남" in rows["T1-2.6"]["value"]
    text = out.read_text(encoding="utf-8")
    assert "가장 아래 실패 층: 0(기록·판)" in text and "(아래 층 영향 가능)" in text


def test_registry_mismatch_fails(tmp_path):
    _, items, _, _ = run_report(tmp_path, [(synth(sha=0x12345678), BENCH)], test="1")
    assert items["T1-0.2"]["result"] == "FAIL" and "12345678" in items["T1-0.2"]["values"][0]["value"]


def test_reboot_fails_layer0_and_hour(tmp_path):
    two = synth(dur_s=6) + synth(dur_s=8, seed=2)   # 두 번째 부팅: 시각이 다시 1 s부터
    _, items, _, _ = run_report(tmp_path, [(two, CELL)])
    assert items["T1-0.4"]["result"] == "FAIL"
    assert items["T2-4.9"]["result"] == "FAIL" and "부팅 2번" in items["T2-4.9"]["values"][0]["value"]


def test_hour_item_does_not_gate(tmp_path):
    """전체 시험 1시간 동작(T2-4.9)은 막지 않는다(2026-11-18 사용자 결정): 실패해도 시험 2 판정은 PASS."""
    short_cell = {"purpose": ["cell1h"], "scene": "indoor", "power": "cell", "vbus": "cut"}
    tests, items, _, rc = run_report(tmp_path, [(synth(dur_s=6), short_cell)] + v0_logs(), test="2")
    assert items["T2-4.9"]["result"] == "FAIL" and items["T2-4.9"]["gate"] is False
    assert tests[2]["result"] == "PASS" and rc == 0


def test_hour_vbus_connected_is_undecided(tmp_path):
    _, items, _, _ = run_report(tmp_path, [(synth(), {**CELL, "vbus": "connected"})])
    assert items["T2-4.9"]["result"] == "판정 불가"


def test_hour_late_attach_passes(tmp_path):
    """USB 없이 돌리다가 끝에 연결: 첫 레코드가 부팅 뒤 기준 시간을 넘었으면 그동안 꺼지지 않았다."""
    late = {"purpose": ["cell1h"], "scene": "indoor", "power": "cell", "vbus": "connected"}
    _, items, _, _ = run_report(tmp_path, [(synth(dur_s=3, t_boot=int((DUR_MIN + 5) * 1e6)), late)], test="2")
    assert items["T2-4.9"]["result"] == "PASS" and "늦게 연결" in items["T2-4.9"]["values"][0]["value"]


def test_false_echo_on_empty_scene_fails_with_times(tmp_path):
    _, items, _, _ = run_report(tmp_path, [(synth(false_up_at=(30, 31, 90)), BENCH)], test="1")
    it = items["T1-2.8"]
    assert it["result"] == "FAIL"
    v = it["values"][0]["value"]
    assert "위(none) 3" in v and "때:" in v and "2번" in v      # 이웃한 30·31은 한 구간, 90은 따로


def test_echo_spans_group_neighbours():
    b = analyze.analyze_bytes(synth(false_up_at=(30, 31, 90)), scene_down=(0.9, 1.1), scene_up="none").longest
    spans = b.us["up"].false_echo_spans
    assert [s["n"] for s in spans] == [2, 1]
    assert spans[0]["t0_s"] < spans[0]["t1_s"] < spans[1]["t0_s"]


def test_no_scene_is_undecided(tmp_path):
    meta = {**BENCH, "scene_down": None, "scene_up": None}
    tests, items, _, _ = run_report(tmp_path, [(synth(), meta)], test="1")
    assert items["T1-2.8"]["result"] == "판정 불가"
    assert tests[1]["result"] == "판정 불가"


def test_dropped_pings_fail_rate(tmp_path):
    # 연속 4핑 빠짐 → 핑 간격 5바퀴(US.FRAME 95 ms면 475 ms) > 100 ms, 1 s 창의 핑 수 < 10
    _, items, _, _ = run_report(tmp_path, [(synth(drop_down=(50, 51, 52, 53)), BENCH)], test="1")
    it = items["T1-2.6"]
    assert it["result"] == "FAIL" and f"{5 * P.US_FRAME_US / 1000:.1f} ms" in it["values"][0]["value"]
    b = analyze.analyze_bytes(synth(drop_down=(50, 51, 52, 53))).longest
    assert b.us["down"].rate_min_window_hz < P.USU_RATE_MIN_SI
    assert b.us["down"].interval_max_at_s == pytest.approx((1_000_000 + 54 * P.US_FRAME_US) / 1e6)


def test_missing_imu_samples_counted():
    rep = analyze.analyze_bytes(synth(drop_imu=(100, 101, 102, 5000, 9000)))
    assert rep.boots[0].imu["missing_by_chip_ts"] == 5


def test_drop_spans_use_first_line_as_baseline():
    """버림 계수는 부팅 뒤 누적이라 포트를 다시 연 기록의 첫 줄에 앞 연결의 버림이 있다. 그것은 '버린 때'가 아니다."""
    b = analyze.analyze_bytes(synth(stat_drop=(1, 777))).longest        # 첫 줄부터 777: 늘어난 때 없음
    assert b.drop_spans == [] and b.stat["imu_drop"] == 777
    b = analyze.analyze_bytes(synth(stat_drop=(5, 300))).longest        # 5초 줄에서 늘었다
    assert len(b.drop_spans) == 1 and b.drop_spans[0]["imu"] == 300 and b.drop_spans[0]["t0_s"] == pytest.approx(6.0)


def test_v0_missing_scene_fails(tmp_path):
    scenes = [s for s in checks.V0_SCENES if s != "curb"]
    _, items, _, _ = run_report(tmp_path, v0_logs(scenes), test="2")
    it = items["T2-3.1"]
    assert it["result"] == "FAIL" and "빠짐: 연석" in it["values"][0]["value"]


def test_v0_path_catches_walking_fault(tmp_path):
    """장면마다 쓸 수 있는 기록이 있어도(T2-3.1 PASS) 보행 기록 하나가 CRC 오류면 T2-3.2가 층 0으로 가리킨다."""
    bad = (synth(seed=9, corrupt_at=0.3), {"purpose": ["v0"], "scene": "sidewalk", "power": "usb", "vbus": "connected"})
    tests, items, _, rc = run_report(tmp_path, v0_logs() + [bad], test="2")
    assert items["T2-3.1"]["result"] == "PASS"
    it = items["T2-3.2"]
    assert it["result"] == "FAIL" and rc == 1
    bad_row = next(v for v in it["values"] if v["file"] == "log6.bin")
    assert bad_row["result"] == "FAIL" and "층 0" in bad_row["value"] and "T1-0.3" in bad_row["value"]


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


def _feed_all(data):
    from s1.capture import Live
    live = Live()
    step = 4096
    for i in range(0, len(data), step):
        live.feed(data[i:i + step])
    return live


def test_capture_fw_check():
    from s1.capture import fw_problems
    assert fw_problems(_feed_all(synth(dur_s=3))) == []
    old = fw_problems(_feed_all(synth(dur_s=3, old_fw=True)))
    assert old and any("T1-0.1" in p for p in old)
    other = fw_problems(_feed_all(synth(dur_s=3, sha=0x12345678)))
    assert other and any("T1-0.2" in p for p in other)


def test_capture_fw_check_waits_for_stat_lines():
    from s1.capture import Live, fw_problems
    data = synth(dur_s=3)
    live = Live()
    live.feed(data[:200])           # CFG·S1INIT까지만: S1STAT이 아직 없다
    assert fw_problems(live) is None


def test_capture_warns_on_imu_drop():
    live = _feed_all(synth(dur_s=6, stat_drop=(3, 50)))
    assert any("IMU 버림 +50" in w for w in live.warnings)


def test_capture_summary_text_marks_layers():
    data = synth(old_fw=True, gap=(3.0, 8.0))
    rep = analyze.analyze_bytes(data, scene_down=(0.9, 1.1), scene_up="none")
    entry = {"file": "x.bin", "purpose": ["crc1h"]}
    le = checks.evaluate_log(checks.T1_ITEMS, entry, rep, DUR_MIN)
    text = checks.render_log_text(le, 1)
    assert "가장 아래 실패 층 0(기록·판)" in text and "← 아래 층 실패의 영향일 수 있음" in text


def test_length_only_for_long_purposes():
    rep = analyze.analyze_bytes(synth(dur_s=3))
    le = checks.evaluate_log(checks.T1_ITEMS, {"file": "b.bin", "purpose": []}, rep, DUR_MIN)
    rows = {r.item.id: r for r in le.rows}
    assert rows["T1-0.6"].result == "해당 없음"
    le = checks.evaluate_log(checks.T1_ITEMS, {"file": "b.bin", "purpose": ["seq1h"]}, rep, DUR_MIN)
    assert {r.item.id: r for r in le.rows}["T1-0.6"].result == "FAIL"


def test_up_ping_gap_limit_follows_frame_and_noecho():
    """T1-2.7: 위 핑 간격 상한 = US.FRAME + US.NOECHO_MAX(위 핑이 아래 에코 끝에 매인다), 아래(T1-2.6)는 1/USU.RATE_MIN 그대로.
    바퀴 하나를 놓친 간격(2·FRAME)은 위 상한도 넘는다."""
    up = checks._ping_gap_limit_ms("up")
    down = checks._ping_gap_limit_ms("down")
    assert up == pytest.approx((P.US_FRAME_US + P.US_NOECHO_MAX_US) / 1000)
    assert down == pytest.approx(1000 / P.USU_RATE_MIN_SI)
    assert down < up < 2 * P.US_FRAME_US / 1000
    rep = analyze.analyze_bytes(synth(), scene_down=(0.9, 1.1), scene_up="none")
    b = rep.boots[0]
    ctx = checks.Ctx(BENCH, rep, DUR_MIN)
    items = {i.id: i for i in checks.T1_ITEMS}
    assert items["T1-2.7"].judge(ctx)[0] == "PASS"
    b.us["up"].interval_max_ms = up - 1.0          # 아래 거리가 바뀌어 위 핑이 바퀴 안에서 움직임: 정상
    assert items["T1-2.7"].judge(ctx)[0] == "PASS"
    b.us["up"].interval_max_ms = 2 * P.US_FRAME_US / 1000   # 바퀴 하나를 놓침
    assert items["T1-2.7"].judge(ctx)[0] == "FAIL"
    b.us["down"].interval_max_ms = down + 1.0      # 아래 기준은 그대로
    assert items["T1-2.6"].judge(ctx)[0] == "FAIL"


def test_item_ids_are_unique_and_layered():
    ids = [i.id for i in checks.ITEMS]
    assert len(ids) == len(set(ids))
    for i in checks.ITEMS:
        assert i.layer in checks.LAYERS[i.test]
    # 시험 1 항목은 층 순서로 놓여 있다(층 표가 위로 쌓이게)
    layers = [i.layer for i in checks.T1_ITEMS]
    assert layers == sorted(layers)


def test_verification_doc_matches_items():
    """docs/verification.md와 checks.ITEMS가 같은 번호·이름을 쓴다. 문서에서 '로그 도구'로 적은 항목은 모두 코드에 있다."""
    from pathlib import Path
    doc = Path(__file__).resolve().parents[2] / "docs" / "verification.md"
    if not doc.exists():
        pytest.skip("docs/verification.md 없음")
    text = doc.read_text(encoding="utf-8")
    for it in checks.ITEMS:
        assert f"| {it.id} | {it.title} |" in text, it.id
    code_ids = {it.id for it in checks.ITEMS}
    for line in text.splitlines():
        cells = [c.strip() for c in line.strip().strip("|").split("|")]
        if len(cells) >= 6 and cells[0][:2] in ("T1", "T2", "T3") and cells[-1].startswith("로그 도구"):
            assert cells[0] in code_ids, cells[0]


def test_fs_review(tmp_path):
    _, items, _, _ = run_report(tmp_path, [(synth(fast_gyro_at=(500, 501), accel_sat_at=(900,)), CELL)])
    v = items["T2-2.4"]["values"][0]["value"]
    assert v.startswith("재검토 필요") and "넘는 표본 2" in v and "가속도 포화 1" in v and "1120 dps" in v
    assert items["T1-0.3"]["result"] == "PASS"     # 풀스케일 반증은 판정 항목이 아니다


def test_fs_review_clean(tmp_path):
    _, items, _, _ = run_report(tmp_path, [(synth(), CELL)])
    assert not items["T2-2.4"]["values"][0]["value"].startswith("재검토 필요")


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


def test_tof_duplicate_fails_item(tmp_path):
    _, items, _, _ = run_report(tmp_path, [(synth(tof_period_us=90_000, tof_dup=True), BENCH)], test="1")
    assert items["T1-1.14"]["result"] == "FAIL"


def test_tof_clean_has_no_duplicates():
    b = analyze.analyze_bytes(synth()).longest
    assert b.tof["dup_frames"] == 0
    assert b.tof["period_ms_median"] == pytest.approx(1000.0 / P.TOF_RATE, abs=0.01)


def test_us_pairing_lag(tmp_path):
    """거리와 시각의 짝이 밀린 펌웨어(§13 #55, 2026-11-23 기록의 모양: 시작 − 끝 6바퀴, us_hold 없음).
    T1-2.5 FAIL. 세션 2 판부터는 T1-0.1도 FAIL. 기록기는 처음부터 멈춘다."""
    from s1.capture import fw_problems
    _, items, _, _ = run_report(tmp_path, [(synth(), BENCH)], test="1")
    assert items["T1-0.1"]["result"] == "PASS" and items["T1-2.5"]["result"] == "PASS"
    bad = synth(us_lag=6, fw_stage=13)
    _, items, _, rc = run_report(tmp_path, [(bad, BENCH)], test="1")
    assert items["T1-2.5"]["result"] == "FAIL" and "6바퀴" in items["T1-2.5"]["values"][0]["value"] and rc == 1
    assert items["T1-0.1"]["result"] == "FAIL" and "us_hold" in items["T1-0.1"]["values"][0]["value"]
    assert any("us_hold" in p for p in fw_problems(_feed_all(synth(dur_s=3, us_lag=6))))


def test_pose_drop_item(tmp_path):
    """T1-2.11: S1STAT d의 al_drop ÷ 거리 사건. 1 % 넘으면 FAIL.
    S1 로그 빌드(펌웨어 판 1)의 기록은 해당 없음이고 시험 1 판정을 막지 않는다(지금 릴리스로 하는 1시간 재측정).
    세션 1 판인데 d 줄이 없으면 판정 불가."""
    _, items, _, _ = run_report(tmp_path, [(synth(), BENCH)], test="1")
    assert items["T1-2.11"]["result"] == "PASS"
    _, items, _, rc = run_report(tmp_path, [(synth(pose_drop=1), BENCH)], test="1")   # 1/35 ≈ 2.9 %
    assert items["T1-2.11"]["result"] == "FAIL" and rc == 1
    tests, items, _, rc = run_report(tmp_path, [(synth(pipe=False, fw_stage=1), BENCH)], test="1")
    assert items["T1-2.11"]["result"] == "해당 없음"
    assert tests[1]["result"] == "PASS" and rc == 0
    _, items, _, _ = run_report(tmp_path, [(synth(pipe=False), BENCH)], test="1")
    assert items["T1-2.11"]["result"] == "판정 불가"



# ---------------------------------------------------------------- 세션 2: 포인터·BLE·듀티(T1-4.2–4.8, T2-4.5)

T_BOOT = 1_000_000
TICK = P.SYS_TICK_US


def ptr_move(t0, frm, to, *, slew=None, arrive_err=0.5, power=1, stall=False, end_power=0):
    """PTR 레코드 열(20 ms마다): 명령각을 slew(°/s)로 frm → to, 멈춤 3번, HOLD 5번(엔코더 = 명령 − arrive_err), IDLE.
    stall이면 경사 중간에 STALLED(그 순간 서보 전원 end_power)로 끝낸다. 반환: (레코드, 끝 시각)"""
    f = k.encode_record_frame
    slew = P.PTR_SLEW if slew is None else slew
    out, t, cmd = [], t0, frm
    step = slew * TICK / 1e6 * (1 if to >= frm else -1)
    while True:
        cmd = min(cmd + step, to) if step > 0 else max(cmd + step, to)
        out.append((t, f(t, k.K_PTR, k.encode_ptr_payload(cmd, 1500, cmd - step / 2, 1, power))))
        t += TICK
        if stall and abs(cmd - frm) >= abs(to - frm) / 2:
            out.append((t, f(t, k.K_PTR, k.encode_ptr_payload(cmd, 0, cmd - step, 3, end_power))))
            out.append((t, f(t, k.K_EVT, k.encode_evt_payload(15, 0, 1, 0x0B))))
            return out, t + TICK
        if cmd == to:
            break
    for _ in range(3):
        out.append((t, f(t, k.K_PTR, k.encode_ptr_payload(to, 1500, to - arrive_err, 1, power))))
        t += TICK
    for _ in range(5):
        out.append((t, f(t, k.K_PTR, k.encode_ptr_payload(to, 1500, to - arrive_err, 2, power))))
        t += TICK
    out.append((t, f(t, k.K_PTR, k.encode_ptr_payload(to, 0, to - arrive_err, 0, 0))))
    return out, t + TICK


def ptr_req(t, deg, neutral=0):
    return (t, k.encode_record_frame(t, k.K_EVT, k.encode_evt_payload(16, 0, neutral, round(deg * 10))))


def s2_log(kind="ptr", **kw):
    """세션 2 펌웨어(판 12) 벤치 기록. kind: ptr(구동 둘), stall, slip, behind, ble"""
    f = k.encode_record_frame
    ex, t = [], T_BOOT + 2_000_000
    if kind in ("ptr", "behind", "slip"):
        r, t = ptr_move(t, 0.0, 30.0, slew=kw.get("slew"), arrive_err=kw.get("arrive_err", 0.5))
        ex += r
        r, t = ptr_move(t + 500_000, 30.0, -45.0)
        ex += r
    if kind == "stall":
        r, t = ptr_move(t, 0.0, 60.0, stall=True, end_power=kw.get("end_power", 0))
        ex += r
    if kind == "slip":   # 쉬다가 밀림: SLIP_WAIT 동안 전원·펄스 0(fought면 1), 떼고 다시 보냄
        pw = 1 if kw.get("fought") else 0
        for i in range(10):
            ex.append((t, f(t, k.K_PTR, k.encode_ptr_payload(-45.0, 1500 if pw else 0, -30.0, 4, pw))))
            t += TICK
        r, t = ptr_move(t, -30.0, -45.0)
        ex += r
    if kind == "behind":   # 목표가 뒤: 끝(+90°) 요청이 이어진다. flip이면 한 번 −90°로 뒤집힌다
        end = P.PTR_RANGE_MAX
        for i in range(6):
            ex.append(ptr_req(t + i * 1_000_000, -end if kw.get("flip") and i == 3 else end))
    if kind == "ble":
        seqs = kw.get("seqs", range(10))
        for i, q in enumerate(seqs):
            ti = t + i * 1_000_000
            d = ble.encode_nav_input(157.8, 640, 1, 151.2, 1.21, 9, 4, q)
            ex.append((ti, f(ti, k.K_BLE_IN, k.encode_ble_in_payload(0x0101, d))))
    return synth(fw_stage=checks.FW_STAGE_SESSION2, extra=ex)


S2_LOGS = [(s2_log("ptr"), {"purpose": ["ptr"]}), (s2_log("stall"), {"purpose": ["ptr_stall"]}),
           (s2_log("slip"), {"purpose": ["ptr_slip"]}), (s2_log("behind"), {"purpose": ["ptr_behind"]}),
           (s2_log("ble"), {"purpose": ["ble"]})]
S2_IDS = ("T1-4.2", "T1-4.3", "T1-4.4", "T1-4.6", "T1-4.7", "T1-4.8")
S3_IDS = ("T1-4.10", "T1-4.11", "T1-4.12")


def test_session2_bench_items_pass(tmp_path):
    tests, items, _, rc = run_report(tmp_path, [(synth(), BENCH)] + S2_LOGS, test="1")
    for i in S2_IDS:
        assert items[i]["result"] == "PASS", (i, items[i]["values"])
    assert tests[1]["result"] == "PASS" and rc == 0


def test_session2_items_without_logs_do_not_gate(tmp_path):
    """1시간 기록만 있으면 세션 2 항목은 판정 불가로 보이고 시험 1 판정을 막지 않는다."""
    tests, items, _, rc = run_report(tmp_path, [(synth(), BENCH)], test="1")
    for i in S2_IDS:
        assert items[i]["result"] == "판정 불가"
    assert tests[1]["result"] == "PASS" and rc == 0


def test_session2_items_na_on_old_firmware(tmp_path):
    _, items, _, _ = run_report(tmp_path, [(synth(fw_stage=11), {"purpose": ["ptr"]})], test="1")
    assert items["T1-4.2"]["result"] == "해당 없음"


def test_pointer_slew_and_arrival_fail(tmp_path):
    _, items, _, rc = run_report(tmp_path, [(s2_log("ptr", slew=2 * P.PTR_SLEW, arrive_err=5.0), {"purpose": ["ptr"]})],
                                 test="1")
    assert items["T1-4.2"]["result"] == "FAIL" and items["T1-4.3"]["result"] == "FAIL" and rc == 1


def test_pointer_stall_keeps_power_fails(tmp_path):
    _, items, _, _ = run_report(tmp_path, [(s2_log("stall", end_power=1), {"purpose": ["ptr_stall"]})], test="1")
    assert items["T1-4.4"]["result"] == "FAIL"
    _, items, _, _ = run_report(tmp_path, [(s2_log("ptr"), {"purpose": ["ptr_stall"]})], test="1")
    assert items["T1-4.4"]["result"] == "FAIL"   # 축을 막았는데 걸림이 없다


def test_pointer_slip_fighting_fails(tmp_path):
    _, items, _, _ = run_report(tmp_path, [(s2_log("slip", fought=True), {"purpose": ["ptr_slip"]})], test="1")
    assert items["T1-4.6"]["result"] == "FAIL"
    assert items["T1-4.2"]["result"] == "FAIL"   # 쉬는 중 전원·펄스


def test_pointer_behind_flip_fails(tmp_path):
    _, items, _, _ = run_report(tmp_path, [(s2_log("behind", flip=True), {"purpose": ["ptr_behind"]})], test="1")
    assert items["T1-4.7"]["result"] == "FAIL"


def test_ble_missed_sequence_fails(tmp_path):
    b = analyze.analyze_bytes(s2_log("ble", seqs=[250, 251, 253, 254, 255, 0, 1])).longest
    assert b.s2["nav_input"]["missed"] == 1 and b.s2["nav_input"]["n"] == 7   # 255 → 0 순환은 누락이 아니다
    _, items, _, _ = run_report(tmp_path, [(s2_log("ble", seqs=[250, 251, 253]), {"purpose": ["ble"]})], test="1")
    assert items["T1-4.8"]["result"] == "FAIL"


def walk_log(servo_s, walk_s=8.0):
    """WALK 구간(모드 EVT 1: STOP → WALK → STOP)과 그 안의 서보 ACT 구간 하나(여는 레코드 + 실제 끝으로 닫는 레코드)"""
    f = k.encode_record_frame
    t0 = T_BOOT + 1_000_000
    t1 = t0 + int(walk_s * 1e6)
    on, off = t0 + 1_000_000, t0 + 1_000_000 + int(servo_s * 1e6)
    ex = [(t0, f(t0, k.K_EVT, k.encode_evt_payload(1, 1, 2, 0))), (t1, f(t1, k.K_EVT, k.encode_evt_payload(1, 2, 1, 0))),
          (on, f(on, k.K_ACT, k.encode_act_payload(2, 7, on, off + 2_000_000))),
          (off, f(off, k.K_ACT, k.encode_act_payload(2, 7, on, off)))]
    return synth(fw_stage=checks.FW_STAGE_SESSION2, extra=ex)


def test_pointer_duty_walk(tmp_path):
    """T2-4.5: WALK 8 s 중 서보 0.4 s = 5 % → PASS, 1.6 s = 20 % → FAIL. 닫는 ACT가 예상 끝을 실제 끝으로 줄인다."""
    b = analyze.analyze_bytes(walk_log(0.4)).longest
    assert b.s2["walk_s"] == pytest.approx(8.0) and b.s2["duty_walk"] == pytest.approx(0.05)
    v0 = {"purpose": ["v0"], "scene": "indoor", "power": "usb", "vbus": "connected"}
    _, items, _, _ = run_report(tmp_path, [(walk_log(0.4), v0)], test="2")
    assert items["T2-4.5"]["result"] == "PASS"
    _, items, _, _ = run_report(tmp_path, [(walk_log(1.6), v0)], test="2")
    assert items["T2-4.5"]["result"] == "FAIL"


# ---------------------------------------------------------------- 세션 3: Pi·F2 측정(T1-3.3, T1-4.10–4.12)

def evt(t, src, prev, new, arg=0):
    return (t, k.encode_record_frame(t, k.K_EVT, k.encode_evt_payload(src, prev, new, arg)))


def meas_log(result_s=1.2, result_status=0, codes=(), close=True, ptr_during=False, drive_after=1, drive_inside=False):
    """MEAS 하나: 모드 STOP → MEAS(t0), Pi OFF → BOOT → READY, f3_coord IDLE → WAIT_PI → CAPTURE → RESULT → IDLE,
    촬영 펄스 3개(ALIGN 채널 3), MEAS 레코드(RESULT 원문), 모드 MEAS → STOP. ptr_during이면 측정 중 포인터 요청."""
    f = k.encode_record_frame
    t0 = T_BOOT + 2_000_000
    t_ready = t0 + 3_000_000
    t_done = t_ready + int(result_s * 1e6)
    ex = [evt(t0, 1, 1, 5), evt(t0, 9, 0, 1), evt(t0, 10, 0, 1, 1), evt(t_ready, 9, 1, 2), evt(t_ready, 10, 1, 2, 1),
          evt(t_ready, 9, 2, 3)]
    for i in range(3):
        tp = t_ready + 100_000 + i * 300_000
        ex.append((tp + 5000, f(tp + 5000, k.K_ALIGN, k.encode_align_payload(k.align_id(k.ALIGN_CH_CAPTURE, tp), k.ALIGN_OK,
                                                                               5000, (1.0, 0.0, 0.0, 0.0), 1))))
    ex.append(evt(t_ready + 800_000, 10, 2, 3, 1))
    for c in codes:
        ex.append(evt(t_done, 10, 0, 0, c))
    res = bytes([1, result_status, 1, 0]) + bytes(6)
    if close:
        ex += [evt(t_done, 10, 3, 0, 1), evt(t_done, 9, 3, 2),
               (t_done, f(t_done, k.K_MEAS, k.encode_meas_payload(bytes(28), bytes(62), res, 1, -128))),
               evt(t_done, 1, 5, 1)]
    if ptr_during:
        ex.append(ptr_req(t0 + 500_000, 30.0))
        if drive_inside:
            ex.append((t0 + 600_000, f(t0 + 600_000, k.K_ACT, k.encode_act_payload(2, 9, t0 + 600_000, t0 + 900_000))))
        for i in range(drive_after):
            ta = t_done + TICK
            ex.append((ta, f(ta, k.K_ACT, k.encode_act_payload(2, 10 + i, ta, ta + 300_000))))
    return synth(dur_s=12.0, fw_stage=checks.FW_STAGE_SESSION3, extra=ex)


def test_session3_meas_items(tmp_path):
    b = analyze.analyze_bytes(meas_log()).longest
    m = b.s3["meas"]
    assert len(m) == 1 and m[0]["result_status"] == 0 and m[0]["result_s"] == pytest.approx(1.2)
    assert b.s3["pulses"] == 3 and b.s3["pulse_gaps_s"] == [pytest.approx(0.3), pytest.approx(0.3)]
    assert b.s3["boots"][0]["s"] == pytest.approx(3.0)
    _, items, _, _ = run_report(tmp_path, [(meas_log(), {"purpose": ["meas"]})], test="1")
    assert items["T1-4.11"]["result"] == "PASS" and items["T1-4.12"]["result"] == "PASS"
    assert items["T1-3.3"]["result"] == "보고"
    _, items, _, _ = run_report(tmp_path, [(meas_log(result_s=3.5), {"purpose": ["meas"]})], test="1")
    assert items["T1-4.11"]["result"] == "FAIL"


def test_session3_timeout_paths(tmp_path):
    # 실패 사유가 있는 측정은 통과, 사유 없이 끝나거나 끝나지 않은 측정은 FAIL
    _, items, _, _ = run_report(tmp_path, [(meas_log(result_status=0xFF, codes=(0x83,)), {"purpose": ["tmo"]})], test="1")
    assert items["T1-4.12"]["result"] == "PASS"
    _, items, _, _ = run_report(tmp_path, [(meas_log(result_status=4), {"purpose": ["tmo"]})], test="1")
    assert items["T1-4.12"]["result"] == "FAIL"   # 결과 상태 4인데 0x82가 없다
    _, items, _, _ = run_report(tmp_path, [(meas_log(close=False), {"purpose": ["tmo"]})], test="1")
    assert items["T1-4.12"]["result"] == "FAIL"


def test_session3_i17(tmp_path):
    _, items, _, _ = run_report(tmp_path, [(meas_log(ptr_during=True), {"purpose": ["i17"]})], test="1")
    assert items["T1-4.10"]["result"] == "PASS"
    _, items, _, _ = run_report(tmp_path, [(meas_log(ptr_during=True, drive_inside=True), {"purpose": ["i17"]})], test="1")
    assert items["T1-4.10"]["result"] == "FAIL"
    _, items, _, _ = run_report(tmp_path, [(meas_log(ptr_during=True, drive_after=0), {"purpose": ["i17"]})], test="1")
    assert items["T1-4.10"]["result"] == "FAIL"   # 풀린 뒤 마지막 명령이 나가지 않음
    _, items, _, _ = run_report(tmp_path, [(meas_log(), {"purpose": ["i17"]})], test="1")
    assert items["T1-4.10"]["result"] == "판정 불가"

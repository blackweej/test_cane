"""T3-2.11 도구(s1.f3acc) 시험: 정답을 아는 합성 NAV 레코드로 오프셋 오차·정규화 오차가 맞게 나오는지."""
import json

import numpy as np

from cane_log import kinds as k
from cane_log.params import params as P
from s1 import f3acc

T0 = 10_000_000


def nav_log(n=200, off_true=12.0, bearing=87.5, sd=4.0, noise_sd=4.0, bias=0.0, seed=3, valid=True):
    """1 Hz NAV 레코드. θ_center = bearing − off_true(지팡이 방위 = 진행 방위), ô = off_true + 잡음(SD noise_sd) + bias"""
    rng = np.random.default_rng(seed)
    out = b""
    for i in range(n):
        th = (bearing - off_true + 3.0 * np.sin(i / 7.0)) % 360.0   # 스윕 중심이 조금씩 흔들려도 ô_true는 따라간다
        o_true = (bearing - th + 180.0) % 360.0 - 180.0
        o = o_true + rng.normal(0.0, noise_sd) + bias
        out += k.encode_record_frame(T0 + i * 1_000_000, k.K_NAV, k.encode_nav_payload(
            th, 0.0, o, sd if valid else P.F3_OFFSET_VALID_SD + 1.0, i & 0xFF, 0, 1, 1))
    return out


SEG = [{"t0_s": 10.0, "t1_s": 300.0, "bearing_deg": 87.5}]


def run(data):
    return f3acc.evaluate(f3acc.nav_records(data), SEG)


def test_consistent_filter_passes():
    r = run(nav_log())
    assert r["result"] == "PASS" and r["used"] == 200
    assert 0.8 < r["norm_sd"] < 1.2 and r["err_p95_deg"] < 15.0


def test_underestimated_p_fails():
    r = run(nav_log(sd=1.5))   # 실제 오차 SD 4°인데 √P 1.5° → 정규화 SD ≈ 2.7
    assert r["result"] == "FAIL" and r["norm_sd"] > 1.4 and "R 배율" in r["why"]


def test_biased_offset_fails():
    r = run(nav_log(bias=20.0, sd=5.0))   # √P는 유효(≤ F3.OFFSET_VALID_SD), 오차는 20° 치우침
    assert r["result"] == "FAIL" and r["err_p95_deg"] > 15.0


def test_wrap_at_180():
    """ô ≈ +179°, 참값 ≈ −179°: 오차는 2°이지 358°가 아니다"""
    r = run(nav_log(off_true=179.0, noise_sd=0.5, sd=0.5))
    assert r["err_p95_deg"] < 3.0


def test_invalid_offset_is_undecided(tmp_path):
    r = run(nav_log(valid=False))
    assert r["result"] == "판정 불가" and r["used"] == 0
    log = tmp_path / "a.bin"
    log.write_bytes(nav_log())
    truth = tmp_path / "t.json"
    truth.write_text(json.dumps({"segments": SEG}), encoding="utf-8")
    assert f3acc.main([str(log), "--truth", str(truth)]) == 0

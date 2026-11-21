"""f2real 보고서: 정답 대조 규칙과 합성 영상 끝까지. 선행, 실기 미검증."""
import json
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parent.parent.parent
sys.path.insert(0, str(ROOT / "pi" / "tests"))

from f2meas import params as fparams  # noqa: E402
from f2real import report  # noqa: E402

PRM = fparams.load()
STAIR = {"risers_mm": [170, 190, 170, 170, 170, 170], "treads_mm": [280] * 5}


def _doc(points, steps=None, d_m=0.9):
    edges = [{"x": points[0][0], "z": 0.0, "kind": "floor_imu", "cov_zz": 0.0, "gap_before": False}]
    edges += [{"x": x, "z": z, "kind": "nosing", "cov_zz": 0.0, "gap_before": False} for x, z in points]
    return {"status": "OK", "edges": edges, "steps": steps or [], "meta": {"info": {"stair": "S", "D_m": d_m}}}


def test_match_correct_stair():
    pts = [(0.9, 0.17), (1.18, 0.36), (1.46, 0.53)]
    idx, wrong = report.match(_doc(pts), STAIR, PRM)
    assert idx == [-1, 0, 1, 2] and not wrong
    assert report.step_truth(idx, STAIR) == pytest.approx([0.17, 0.19, 0.17])


def test_match_flags_one_period_shift():
    """한 주기 어긋난 오매칭(높이는 그럴듯하지만 x가 한 단 앞)은 틀림이다."""
    pts = [(0.9 + 0.28, 0.17), (1.18 + 0.28, 0.36)]
    assert report.match(_doc(pts), STAIR, PRM)[1]


def test_match_flags_height_off_and_duplicates():
    assert report.match(_doc([(0.9, 0.17 + 0.02)]), STAIR, PRM)[1]
    assert report.match(_doc([(0.9, 0.17), (0.9, 0.171)]), STAIR, PRM)[1]


def test_gap2_step_truth_spans_two_risers():
    idx = [-1, 0, 2]
    assert report.step_truth(idx, STAIR) == pytest.approx([0.17, 0.36])


def test_usable_steps_follow_spec_flags():
    st = [{"flags": 0}, {"flags": 8}, {"flags": 2}, {"flags": 4}, {"flags": 1}]
    assert report.usable(st) == [{"flags": 0}, {"flags": 8}]


def test_end_to_end_synthetic(tmp_path):
    from bench import run_set
    from f2meas import record
    from test_bench import _calib_file, _to_u8
    from test_nosing_image import pair_images

    rises = [r / 1000 for r in STAIR["risers_mm"]]
    for k, dist in enumerate((0.8, 0.9)):
        _, _, iu, il = pair_images(dist, rises, 0.0, k)
        frames = [record.Frame("A1", "U", _to_u8(iu)), record.Frame("B", "L", _to_u8(il))]
        record.save(tmp_path / "set" / f"d{k}" / "000", frames,
                    {"tag": f"syn_d{k}", "switch": "pins", "total_ns": 2_000_000_000, "meter_ns": 500_000_000,
                     "info": {"stair": "S", "D_m": dist, "h_u_m": PRM.si("CAM.H_U")}})
    calib = _calib_file(tmp_path / "calib.json")
    res = tmp_path / "r.jsonl"
    assert run_set.main(["--set", str(tmp_path / "set"), "--stage", "full", "--calib", str(calib),
                         "--floor-sigma-mm", "5", "--out", str(res)]) == 0
    (tmp_path / "truth.yaml").write_text(json.dumps({"stairs": {"S": STAIR}}), encoding="utf-8")
    out = tmp_path / "rep"
    assert report.main(["--results", str(res), "--truth", str(tmp_path / "truth.yaml"), "--out", str(out),
                        "--set", str(tmp_path / "set"), "--calib", str(calib), "--overlay", "all"]) == 0
    md = (out / "report.md").read_text(encoding="utf-8")
    assert "| syn_d0 |" in md and "| syn_d1 |" in md and "capture_total[pins]" in md
    docs = report.load_results([res])
    s = report.summarize_full(docs, {"S": STAIR}, PRM, 15)
    assert s["ok_pct"] == 100 and s["wrong_pct"] == 0 and s["err_max"] < 5
    assert s["severe_hit_pct"] == 100 or np.isnan(s["severe_hit_pct"])       # 19 mm 단: 정답 라벨이 심함이면 잡아야 한다
    assert len(list((out / "overlay").glob("*.png"))) == len(("A1", "B")) * len(docs)
    assert (out / "provenance.json").exists()

"""host/pisim.py(Pi 흉내) 시험: 방식 이름 검사와 RESULT 단이 기준 벡터 uart.result_v3과 같은지."""
import json
from pathlib import Path

import pytest

import pisim
from cane_log import uart as U


def test_bad_mode_rejected():
    with pytest.raises(SystemExit):
        pisim.main(["--port", "X", "--mode", "bogus"])


def test_result_steps_match_golden():
    g = json.loads((Path(__file__).resolve().parents[2] / "contract" / "golden_vectors.json").read_text(encoding="utf-8"))
    want = [(s["h_0p1mm"], s["w_mm"], s["sigma_h_0p01mm"], s["flags"]) for s in g["uart"]["result_v3"]["fields"]["steps"]]
    assert [(s.h_0p1mm, s.w_mm, s.sigma_h_0p01mm, s.flags) for s in pisim.RESULT_STEPS] == want
    assert U.decode_result(U.encode_result(12, 0, 1, -125, 1020, 0, pisim.RESULT_STEPS)).steps == tuple(pisim.RESULT_STEPS)

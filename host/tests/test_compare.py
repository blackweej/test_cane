"""host/compare.py 시험 (시험 3 층 3·4의 도구).

호스트 빌드의 test_replay가 내는 실기 흉내 로그(코어1 접착층을 core1_main 순서로 돌린 합성 보행)를 쓴다.
  - 그대로: 재생과 비트 일치 → 종료 코드 0
  - DECISION 하나의 분류를 바꾸면: 불일치 → 1
  - 초기화 표시보다 뒤부터 자르면: 판정 불가 → 3
하네스가 없으면(호스트 미빌드) 건너뛴다.
"""
import os
import struct
import subprocess
from pathlib import Path

import pytest

import compare
from cane_log import kinds as k
from cane_log.reader import iter_records

ROOT = Path(__file__).resolve().parents[2]
BUILD = ROOT / "build" / "host"


def _exe(name: str) -> Path | None:
    for p in (BUILD / name, BUILD / f"{name}.exe"):
        if p.exists():
            return p
    return None


SIM, HARNESS = _exe("test_replay"), _exe("cane_replay")
pytestmark = pytest.mark.skipif(SIM is None or HARNESS is None, reason="호스트 빌드(test_replay, cane_replay)가 없다")


@pytest.fixture(scope="module")
def sim_log(tmp_path_factory) -> Path:
    out = tmp_path_factory.mktemp("replay") / "sim.bin"
    env = dict(os.environ, REPLAY_DUMP=str(out))
    p = subprocess.run([str(SIM)], env=env, capture_output=True, text=True, encoding="utf-8", errors="replace")
    assert p.returncode == 0, p.stdout + p.stderr
    assert out.exists() and out.stat().st_size > 0
    return out


def _rewrite(src: Path, dst: Path, edit) -> None:
    """레코드를 하나씩 edit(rec) → (t, kind, payload) 또는 None(버림)으로 바꿔 다시 프레임으로 쓴다."""
    frames = []
    for r in iter_records(src.read_bytes()):
        e = edit(r)
        if e is not None:
            frames.append(k.encode_record_frame(*e))
    dst.write_bytes(b"".join(frames))


def test_same(sim_log, capsys):
    assert compare.main([str(sim_log), "--harness", str(HARNESS)]) == 0
    out = capsys.readouterr().out
    assert "초기화부터" in out and "결과: 일치" in out


def test_decision_flip_is_mismatch(sim_log, tmp_path, capsys):
    done = []

    def edit(r):
        if r.kind == k.K_DECISION and not done:
            ev, i, cls, pos = struct.unpack(k.DECISION_FMT, r.payload)
            done.append(1)
            return r.t_us, r.kind, struct.pack(k.DECISION_FMT, ev, i, (cls + 1) % 5, pos)
        return r.t_us, r.kind, r.payload

    bad = tmp_path / "bad.bin"
    _rewrite(sim_log, bad, edit)
    assert done
    assert compare.main([str(bad), "--harness", str(HARNESS)]) == 1
    assert "첫 차이 #0" in capsys.readouterr().out


def test_midstream_is_undecidable(sim_log, tmp_path):
    cut = tmp_path / "cut.bin"
    _rewrite(sim_log, cut, lambda r: (r.t_us, r.kind, r.payload) if r.t_us >= 3_000_000 else None)
    assert compare.main([str(cut), "--harness", str(HARNESS)]) == 3


def test_missing_log():
    assert compare.main([str(ROOT / "없는파일.bin"), "--harness", str(HARNESS)]) == 2

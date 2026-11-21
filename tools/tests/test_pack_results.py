"""tools/pack_results.py 시험: 이름 검사, 작은 기록은 logs/로, 큰 기록은 zip으로, LOGS.md·NOTES.md, 리포트."""
import json
import sys
import zipfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools"))
sys.path.insert(0, str(ROOT / "host"))
sys.path.insert(0, str(ROOT / "host" / "tests"))

import pack_results  # noqa: E402
from test_s1_report import synth  # noqa: E402


def make_manifest(d: Path, sizes):
    d.mkdir(parents=True)
    logs = []
    for i, n in enumerate(sizes):
        name = f"S1_{i}.bin"
        (d / name).write_bytes(synth(dur_s=2.0) if n is None else b"\0" * n)
        logs.append({"file": name, "purpose": ["crc1h"], "power": "usb", "vbus": "connected"})
    (d / "manifest.json").write_text(json.dumps({"logs": logs}), encoding="utf-8")
    return d / "manifest.json"


def test_bad_name(tmp_path):
    assert pack_results.main(["--name", "a b", "--root", str(tmp_path)]) == 2


def test_pack_small_and_big(tmp_path, monkeypatch):
    m = make_manifest(tmp_path / "data", [None, 2048])
    monkeypatch.setattr(pack_results, "SMALL_MAX", 1024 * 1024)
    big = tmp_path / "data" / "S1_1.bin"
    big.write_bytes(b"\0" * (2 * 1024 * 1024))
    extra = tmp_path / "pisim_normal.txt"
    extra.write_text("0.0 s READY", encoding="utf-8")
    assert pack_results.main(["--name", "t_1", "--manifest", str(m), "--extra", str(extra), "--root", str(tmp_path),
                              "--notes", "책상"]) == 0
    out = tmp_path / "submissions" / "t_1"
    assert (out / "logs" / "S1_0.bin").exists() and not (out / "logs" / "S1_1.bin").exists()
    assert (out / "report.md").exists() and (out / "report.json").exists()
    assert (out / "extra" / "pisim_normal.txt").exists() and "책상" in (out / "NOTES.md").read_text(encoding="utf-8")
    logs = (out / "LOGS.md").read_text(encoding="utf-8")
    assert "S1_1.bin" in logs and "results-t_1" in logs
    with zipfile.ZipFile(tmp_path / "build" / "submissions" / "t_1_logs.zip") as z:
        assert z.namelist() == ["S1_1.bin"]

"""record: 측정 원본 왕복. 선행, 실기 미검증."""
import numpy as np
import pytest

from f2meas import record


def _frames():
    rng = np.random.default_rng(0)
    return [record.Frame(n, c, rng.integers(0, 256, (12, 16), dtype=np.uint8), {"exposure_us": 9000 + k})
            for k, (n, c) in enumerate([("A1", "U"), ("B", "L"), ("A2", "U")])]


def test_roundtrip(tmp_path):
    fr = _frames()
    record.save(tmp_path / "m1", fr, {"seq": "A1-B-A2", "params_version": 6, "tag": "계단1"})
    got, info = record.load(tmp_path / "m1")
    assert info["seq"] == "A1-B-A2" and info["tag"] == "계단1" and info["format"] == record.FORMAT
    assert [(f.name, f.camera) for f in got] == [(f.name, f.camera) for f in fr]
    for a, b in zip(fr, got):
        assert np.array_equal(a.image, b.image) and b.image.dtype == np.uint8
        assert b.meta == a.meta
    assert record.by_name(got)["B"].camera == "L"


def test_refuses_to_overwrite(tmp_path):
    record.save(tmp_path / "m1", _frames(), {})
    with pytest.raises(FileExistsError):
        record.save(tmp_path / "m1", _frames(), {})


def test_rejects_non_y_image(tmp_path):
    bad = [record.Frame("A1", "U", np.zeros((4, 4, 3), dtype=np.uint8))]
    with pytest.raises(ValueError):
        record.save(tmp_path / "m2", bad, {})

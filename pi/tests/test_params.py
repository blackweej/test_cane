"""I16: 파라미터 파일이 불완전하면 서비스가 시작하지 않는다."""
import copy
import math

import pytest

from f2meas import params as fparams
from yaml12 import load_file


@pytest.fixture
def doc():
    return copy.deepcopy(load_file(fparams.DEFAULT_PATH))


def test_real_file_loads():
    p = fparams.load()
    assert p.version >= 3
    assert p.si("NOS.SIG_MAX") == pytest.approx(0.002)
    assert p.si("NOS.ANCHOR_UP", "min") == pytest.approx(0.05)
    assert p.si("CAM.TILT_L") == pytest.approx(math.radians(30))
    assert p.si("NOS.XREP") == pytest.approx(2.2)
    assert p.si("NOS.BEAM") == 24


def test_all_file_keys_are_required(doc):
    """파일에 새 키가 생겼는데 REQUIRED_KEYS에 없으면 I16이 그 키를 지키지 못한다."""
    assert set(doc["keys"]) == set(fparams.REQUIRED_KEYS)


@pytest.mark.parametrize("key", fparams.REQUIRED_KEYS)
def test_missing_key_refuses_start(doc, key):
    del doc["keys"][key]
    with pytest.raises(fparams.ParamError):
        fparams.Params(doc)


def test_null_value_refuses_start(doc):
    doc["keys"]["NOS.OVERLAP"]["v"] = None
    with pytest.raises(fparams.ParamError):
        fparams.Params(doc)


def test_null_sub_value_refuses_start(doc):
    doc["keys"]["NOS.GATE_X"]["v"]["max"] = None
    with pytest.raises(fparams.ParamError):
        fparams.Params(doc)


def test_missing_unit_table_refuses_start(doc):
    del doc["meta"]["unit_si"]
    with pytest.raises(fparams.ParamError):
        fparams.Params(doc)


def test_missing_file_refuses_start(tmp_path):
    with pytest.raises(fparams.ParamError):
        fparams.load(tmp_path / "없음.yaml")

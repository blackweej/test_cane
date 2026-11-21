"""f2_nosing_params.yaml 로더 (명세 §11, I16, CLAUDE.md 규칙 18).

키가 하나라도 없거나 null이면 ParamError를 낸다. 서비스는 그때 시작하지 않고 READY도 보내지 않는다.
값 검사는 tools/check_nosing_params.py의 validate_params()를 그대로 쓴다.
"""
from __future__ import annotations

import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent.parent
sys.path.insert(0, str(ROOT / "tools"))
from check_nosing_params import validate_params  # noqa: E402
from yaml12 import load_file  # noqa: E402

DEFAULT_PATH = ROOT / "params" / "f2_nosing_params.yaml"

REQUIRED_KEYS = (
    "CAP.SEQ", "CAP.EXPO_LOCK", "CAP.EXP_MAX", "CAP.RES", "CAP.MUX_I2C", "CAP.MUX_GPIO", "CAP.MUX_CH_U", "CAP.MUX_CH_L",
    "CAP.SETTLE", "CAP.DISCARD",
    "PI.SW_VERSION", "PI.UART_DEV", "PI.GPIO", "PI.CAP_PULSE", "PI.FLOOR_SIGMA", "PI.DATA_DIR", "PI.CALIB_PATH",
    "CAM.H_U", "CAM.H_L", "CAM.BASELINE", "CAM.TILT_U", "CAM.TILT_L", "CAM.VFOV", "CAM.F_PX", "CAM.D_TARGET",
    "NOS.BINNING", "NOS.EDGE_SIGMA", "NOS.EDGE_PCT", "NOS.PSI_RANGE", "NOS.PSI_STEP", "NOS.BETA_BIN",
    "NOS.VOTE_ANGLE_TOL", "NOS.MIN_LEN", "NOS.GAP", "NOS.PROFILE", "NOS.VP_TOL",
    "NOS.PEAK_GAP", "NOS.TUKEY_C", "NOS.MAD_SCALE", "NOS.IRLS_MAX",
    "NOS.GATE_X", "NOS.GATE_Z", "NOS.OVERLAP", "NOS.DZ", "NOS.DX", "NOS.ANCHOR_UP", "NOS.ANCHOR_DOWN",
    "NOS.FLOOR_AGREE", "NOS.OVERHANG", "NOS.LIP", "NOS.TAIL", "NOS.VIS_TOL",
    "NOS.TOL_K", "NOS.SCOPE", "NOS.BEAM", "NOS.MARGIN_MIN", "NOS.AMBIG_DH",
    "NOS.W_PHOTO", "NOS.NCC_PERP_FRAC", "NOS.NCC_PERP_MIN", "NOS.NCC_PERP_MAX", "NOS.NCC_TRIM", "NOS.TEX_MIN",
    "NOS.XREP", "NOS.SIG_MAX", "NOS.MEAS_RANGE",
)


class ParamError(ValueError):
    """파라미터 파일이 불완전하다. 서비스를 시작하지 않는다(I16)."""


class Params:
    def __init__(self, doc):
        errs = validate_params(doc)
        if not errs:
            errs = [f"{k}: 키가 없다" for k in REQUIRED_KEYS if k not in doc["keys"]]
        if not errs and not doc["meta"].get("unit_si"):
            errs = ["meta.unit_si가 없다"]
        if errs:
            raise ParamError("; ".join(errs))
        self.version = doc["meta"]["params_version"]
        self._keys = doc["keys"]
        self._unit_si = doc["meta"]["unit_si"]

    def raw(self, key, sub=None):
        """파일에 적힌 값 그대로."""
        v = self._keys[key]["v"]
        return v if sub is None else v[sub]

    def unit(self, name: str) -> float:
        """meta.unit_si의 배율(그 단위 1이 몇 SI인가). 코드에 단위 환산 숫자를 두지 않기 위해 쓴다."""
        return self._unit_si[name]

    def si(self, key, sub=None):
        """SI 값. deg → rad, meta.unit_si에 있는 단위는 그 배율. 그 밖의 단위(px, ratio 등)는 그대로."""
        v = self.raw(key, sub)
        unit = self._keys[key]["unit"]
        if unit == "deg":
            return math.radians(v)
        return v * self._unit_si.get(unit, 1)


def load(path=DEFAULT_PATH) -> Params:
    try:
        doc = load_file(path)
    except OSError as e:
        raise ParamError(f"파라미터 파일을 읽지 못했다: {e}") from e
    return Params(doc)

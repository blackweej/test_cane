#!/usr/bin/env python3
"""params/registry.yaml → firmware/src/gen/params.h, host/cane_log/params.py

규칙은 registry의 meta.codegen을 그대로 따른다(명세 §12.1, CLAUDE.md 규칙 2·3).
  - 이름: IMU.GYRO_ND → P_IMU_GYRO_ND (C), params.IMU_GYRO_ND (Python). 맵은 하위 키마다 상수 하나.
  - 단위: si_units / si_extra 표대로 _SI, _FRAC, _BYTES 상수를 함께 낸다.
  - prov를 쓴 값은 P_<KEY>_PROVISIONAL 1, 목록은 P_PROVISIONAL_LIST.
  - v와 prov가 모두 null이면 값 상수를 만들지 않고 P_<KEY>_MISSING 1만 낸다(쓰면 컴파일 오류).
  - derived 식은 SI로 계산해 쓰고, v와 다르면 경고한다. 입력이 prov면 결과도 PROVISIONAL.
  - static_asserts는 아래 ASSERTS 표로 C _Static_assert가 되고, 생성기도 같은 식을 검사한다.

종료 코드: 0 정상, 1 정적 단언 위반(파일은 쓴다. 컴파일도 실패한다), 2 레지스트리 형식 오류, 3 --check 불일치.
"""
from __future__ import annotations

import argparse
import hashlib
import math
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from yaml12 import load_text  # noqa: E402

ROOT = Path(__file__).resolve().parent.parent
DEFAULT_REGISTRY = ROOT / "params" / "registry.yaml"
DEFAULT_OUT_C = ROOT / "firmware" / "src" / "gen" / "params.h"
DEFAULT_OUT_PY = ROOT / "host" / "cane_log" / "params.py"

# 표준 중력. mg는 정의상 G_STD의 1/1000이라 측정값이 아니라 단위 정의다(meta.codegen.si_extra).
G_STD = 9.80665
DEG = math.pi / 180.0

# 원단위 → SI 배율 (meta.codegen.si_units)
SI_FACTOR = {
    "mm": 1e-3, "cm": 1e-2, "ms": 1e-3, "us": 1e-6, "kHz": 1e3,
    "deg": DEG, "dps": DEG, "dps/s": DEG, "dps/rtHz": DEG,
    "mg": G_STD * 1e-3, "mdps": DEG * 1e-3,
    "m": 1.0, "s": 1.0, "Hz": 1.0, "m/s": 1.0, "m/s2": 1.0,
}
# 원단위 → (접미어, 배율) (meta.codegen.si_extra)
EXTRA = {"percent": ("_FRAC", 0.01), "KB": ("_BYTES", 1024)}

# meta.codegen.time_us: 시간 단위 키는 _US(마이크로초 정수)도 낸다. 1e6은 단위 정의다.
TIME_UNITS = ("us", "ms", "s")
US_PER_S = 1e6
INT_SUFFIXES = ("_US", "_GPIO", "_INST")
# meta.codegen.pins: "GP<n>" → _GPIO n, "SPI<n>"·"I2C<n>"·"UART<n>" → _INST n
GPIO_RE = re.compile(r"^GP(\d+)$")
INST_RE = re.compile(r"^(?:SPI|I2C|UART)(\d+)$")

# meta.codegen.time_rule: 표본 수 환산. (이름, 시간 키, 레이트 키). 새 항목은 여기에만 더한다.
SAMPLES = [("P_STILL_WIN_SAMPLES", "STILL.WIN", "IMU.ODR")]
# meta.codegen.ticks: PIO 틱 수 환산. (이름, 시간 키, 틱 키). 정수 = 가장 가까운 정수(≥ 1 단언).
TICKS = [
    ("P_US_TRIG_PULSE_TICKS", "US.TRIG_PULSE", "US.PIO_TICK"),
    ("P_US_NOECHO_MAX_TICKS", "US.NOECHO_MAX", "US.PIO_TICK"),
    ("P_US_GUARD_TICKS", "US.GUARD", "US.PIO_TICK"),
    ("P_USU_NOECHO_HOLD_TICKS", "USU.NOECHO_HOLD", "US.PIO_TICK"),
]

# meta.codegen.static_asserts의 문장 → (태그, 식). 식은 Python 문법(and/or), C로 옮길 때 &&/|| 와 f 접미어.
# 레지스트리 목록과 이 표가 어긋나면 생성기가 멈춘다(문장을 지어내 해석하지 않기 위해).
ASSERTS = {
    "I1: P_GND_G_R_SI < P_GND_M_SI":
        ("I1", "P_GND_G_R_SI < P_GND_M_SI"),
    "I2: P_GND_DH_REACQ_SI < P_F1_BAND_Z_LO_SI":
        ("I2", "P_GND_DH_REACQ_SI < P_F1_BAND_Z_LO_SI"),
    "F2.AVAIL_ON.ratio > F2.AVAIL_OFF.ratio (히스테리시스)":
        ("F2_AVAIL_HYST", "P_F2_AVAIL_ON_RATIO > P_F2_AVAIL_OFF_RATIO"),
    "TIME.RING_LEN / IMU.ODR >= 0.150 s (FR-SYS-03)":
        ("FR_SYS_03", "P_TIME_RING_LEN / P_IMU_ODR_SI >= 0.150"),
    "IMU.FIFO_WATERMARK_T <= IMU.FIFO_READ_MAX":
        ("FIFO_WM", "P_IMU_FIFO_WATERMARK_T_SI <= P_IMU_FIFO_READ_MAX_SI"),
    "PTR.ARRIVE_TOL < F3.SERVO_DEADBAND":
        ("PTR_ARRIVE", "P_PTR_ARRIVE_TOL_SI < P_F3_SERVO_DEADBAND_SI"),
    "US.FRAME >= 1/US.RATE 이고 USU.RATE >= USU.RATE_MIN (순차 발사 한 바퀴가 두 채널 주기를 정함)":
        ("US_SEQ", "P_US_FRAME_SI >= 1.0 / P_US_RATE_SI and P_USU_RATE_SI >= P_USU_RATE_MIN_SI"),
    "VIB.MIN.off >= VIB.STOP (부호표 정적 검사의 전제)":
        ("VIB_MIN_OFF", "P_VIB_MIN_OFF_SI >= P_VIB_STOP_SI"),
}
# time_rule이 요구하는 단언(2026-11-03 결정: _SAMPLES ≥ 1)
EXTRA_ASSERTS = [("STILL_WIN_SAMPLES", "P_STILL_WIN_SAMPLES >= 1")] + [
    (n[2:], f"{n} >= 1") for n, _, _ in TICKS]


class RegistryError(Exception):
    pass


def round_half_away(x: float) -> int:
    """가장 가까운 정수, 딱 중간이면 0에서 먼 쪽(C lroundf). round()는 짝수 쪽이라 쓰지 않는다.
    floor(|x| + 0.5)는 |x| = 0.49999999999999994에서 덧셈이 1.0으로 반올림되어 틀리므로,
    정수부를 떼고 소수부(정확히 계산된다)를 0.5와 비교한다."""
    a = abs(x)
    r = math.floor(a)
    if a - r >= 0.5:
        r += 1
    return int(math.copysign(r, x))


def cname(dotted: str) -> str:
    return "P_" + dotted.replace(".", "_").upper()


class Leaf:
    """상수 하나(스칼라, 목록, 문자열). 맵 값은 하위 키마다 Leaf 하나."""

    def __init__(self, dotted, value, unit, status, provisional, missing):
        self.dotted = dotted
        self.name = cname(dotted)
        self.value = value
        self.unit = unit
        self.status = status
        self.provisional = provisional
        self.missing = missing
        self.derived_from = None


def _split_units(unit, subkeys, key, warnings):
    if unit is None:
        return {s: None for s in subkeys}
    parts = [p.strip() for p in str(unit).split(",")]
    if len(parts) == 1:
        return {s: parts[0] for s in subkeys}
    if len(parts) == len(subkeys):
        return dict(zip(subkeys, parts))
    warnings.append(f"{key}: 단위 목록 {unit!r}({len(parts)}개)과 하위 키 {subkeys}({len(subkeys)}개)가 "
                    f"맞지 않아 원값만 낸다(_SI 없음). 레지스트리 unit을 하위 키 수에 맞춰 주세요")
    return {s: None for s in subkeys}


def collect(keys: dict, warnings: list) -> list[Leaf]:
    leaves = []
    for key, e in keys.items():
        if not isinstance(e, dict) or "v" not in e or "unit" not in e:
            raise RegistryError(f"{key}: v와 unit이 있는 맵이어야 한다")
        v, prov, unit, status = e["v"], e.get("prov"), e["unit"], e.get("status")
        if v is None and prov is None:
            leaves.append(Leaf(key, None, unit, status, False, True))
            continue
        base = v if v is not None else prov
        if isinstance(base, dict):
            vd = v if isinstance(v, dict) else {}
            pd = prov if isinstance(prov, dict) else {}
            subkeys = list(dict.fromkeys(list(vd) + list(pd)))
            if v is None:
                subkeys = list(pd)
            units = _split_units(unit, subkeys, key, warnings)
            for s in subkeys:
                if not isinstance(s, str):
                    raise RegistryError(f"{key}: 하위 키 {s!r}가 문자열이 아니다(YAML 불리언 변환?)")
                if vd.get(s) is not None:
                    leaves.append(Leaf(f"{key}.{s}", vd[s], units[s], status, False, False))
                elif pd.get(s) is not None:
                    leaves.append(Leaf(f"{key}.{s}", pd[s], units[s], status, True, False))
                else:
                    leaves.append(Leaf(f"{key}.{s}", None, units[s], status, False, True))
        else:
            leaves.append(Leaf(key, base, unit, status, v is None, False))
        if "enabled" in e:
            leaves.append(Leaf(f"{key}.ENABLED", bool(e["enabled"]), "bool", status, False, False))
        if "override" in e:
            ov = e["override"]
            leaves.append(Leaf(f"{key}.OVERRIDE_MIN", ov["min"], unit, status, False, False))
            leaves.append(Leaf(f"{key}.OVERRIDE_MAX", ov["max"], unit, status, False, False))
    return leaves


def _is_num(x):
    return isinstance(x, (int, float)) and not isinstance(x, bool)


def si_value(leaf: Leaf):
    """(접미어, 값) 목록. 원값 외에 낼 환산 상수들."""
    out = []
    if leaf.missing or leaf.unit is None:
        return out
    u = str(leaf.unit)
    if isinstance(leaf.value, str):
        m = GPIO_RE.match(leaf.value)
        if m:
            out.append(("_GPIO", int(m.group(1))))
        m = INST_RE.match(leaf.value)
        if m:
            out.append(("_INST", int(m.group(1))))
        return out
    vals = leaf.value if isinstance(leaf.value, list) else [leaf.value]
    if not all(_is_num(x) for x in vals):
        return out
    conv = None
    if u in SI_FACTOR:
        conv = ("_SI", SI_FACTOR[u])
    elif u in EXTRA:
        conv = EXTRA[u]
    if conv is not None:
        suffix, k = conv
        if suffix == "_BYTES" and all(isinstance(x, int) for x in vals):
            conv_vals = [x * k for x in vals]
        else:
            conv_vals = [float(x) * k for x in vals]
        out.append((suffix, conv_vals if isinstance(leaf.value, list) else conv_vals[0]))
    # _SI가 맨 앞이어야 한다(apply_derived가 첫 항목을 SI 값으로 읽는다)
    if u in TIME_UNITS and not isinstance(leaf.value, list):
        out.append(("_US", round_half_away(float(leaf.value) * SI_FACTOR[u] * US_PER_S)))
    return out


def eval_derived(expr: str, si_of: dict) -> tuple[float, list[str]]:
    """식의 KEY / KEY.sub를 SI 값으로 바꿔 계산. 쓰인 키 목록도 돌려준다."""
    used = []

    def sub(m):
        name = m.group(0)
        if name not in si_of:
            raise KeyError(name)
        used.append(name)
        return repr(si_of[name])

    py = re.sub(r"[A-Z][A-Z0-9]*\.[A-Z0-9_]+(?:\.[a-z_][a-z0-9_]*)?", sub, expr)
    val = eval(py, {"__builtins__": {}}, {"sin": math.sin, "cos": math.cos, "sqrt": math.sqrt})
    return float(val), used


def apply_derived(keys, leaves, warnings):
    by = {l.dotted: l for l in leaves}

    def si_map():
        m = {}
        for l in leaves:
            if l.missing:
                continue
            conv = si_value(l)
            if conv and conv[0][0] == "_SI" and _is_num(conv[0][1]):
                m[l.dotted] = conv[0][1]
            elif _is_num(l.value) and l.unit in ("none", "ratio", None):
                m[l.dotted] = float(l.value)
        return m

    for key, e in keys.items():
        expr = e.get("derived")
        if not expr:
            continue
        leaf = by[key]
        try:
            val_si, used = eval_derived(expr, si_map())
        except KeyError as miss:
            warnings.append(f"{key}: derived '{expr}'의 입력 {miss} 값이 없어 v/prov를 그대로 쓴다")
            continue
        factor = SI_FACTOR.get(str(leaf.unit), 1.0 if str(leaf.unit) in ("none", "ratio") else None)
        if factor is None:
            warnings.append(f"{key}: derived 결과 단위 {leaf.unit!r}를 환산할 수 없어 v/prov를 그대로 쓴다")
            continue
        raw = val_si / factor
        if leaf.value is not None and _is_num(leaf.value):
            if not math.isclose(raw, float(leaf.value), rel_tol=1e-9, abs_tol=1e-12):
                warnings.append(f"{key}: derived '{expr}' = {raw!r} 가 v = {leaf.value!r} 와 다르다. 계산값을 쓴다")
        leaf.value = raw
        leaf.missing = False
        leaf.provisional = any(by[u].provisional for u in used)
        leaf.derived_from = expr


def build_constants(leaves):
    """이름 → (값, provisional, 주석). MISSING은 별도 집합."""
    consts = {}
    missing = []
    prov_keys = []
    for l in leaves:
        if l.missing:
            missing.append(l)
            continue
        if l.provisional:
            prov_keys.append(l.dotted)
        consts[l.name] = l.value
        for suffix, val in si_value(l):
            consts[l.name + suffix] = val
    return consts, missing, prov_keys


def add_samples(consts, by, warnings):
    out = {}
    for name, tkey, rkey in SAMPLES:
        t = consts.get(cname(tkey) + "_SI")
        r = consts.get(cname(rkey) + "_SI")
        if t is None or r is None:
            warnings.append(f"{name}: {tkey} 또는 {rkey} 값이 없어 만들지 않는다")
            continue
        out[name] = (round_half_away(t * r), by[tkey].provisional or by[rkey].provisional)
    for name, tkey, kkey in TICKS:
        t = consts.get(cname(tkey) + "_SI")
        k = consts.get(cname(kkey) + "_SI")
        if t is None or k is None:
            warnings.append(f"{name}: {tkey} 또는 {kkey} 값이 없어 만들지 않는다")
            continue
        out[name] = (round_half_away(t / k), by[tkey].provisional or by[kkey].provisional)
    return out


def eval_assert(expr, consts):
    names = re.findall(r"\bP_[A-Z0-9_]+\b", expr)
    absent = [n for n in names if n not in consts]
    if absent:
        return None, absent
    return bool(eval(expr, {"__builtins__": {}}, dict(consts))), []


def to_c_expr(expr):
    c = expr.replace(" and ", " && ").replace(" or ", " || ")
    c = re.sub(r"(?<![\w.])(\d+\.\d*(?:[eE][-+]?\d+)?)(?![\w.])", r"\1f", c)
    return c


# ───────────────────────────── 출력 ─────────────────────────────

def c_literal(v, force_float=False):
    if isinstance(v, bool):
        return "1" if v else "0"
    if isinstance(v, int) and not force_float:
        return f"({v})" if v < 0 else str(v)
    if _is_num(v):
        s = repr(float(v))
        if "inf" in s or "nan" in s:
            raise RegistryError(f"유한하지 않은 값 {v}")
        s = s + "f"
        return f"({s})" if s.startswith("-") else s
    if isinstance(v, str):
        return '"' + v.replace("\\", "\\\\").replace('"', '\\"') + '"'
    if isinstance(v, list):
        return "{" + ", ".join(c_literal(x, force_float=any(isinstance(y, float) for y in v)) for x in v) + "}"
    raise RegistryError(f"C로 낼 수 없는 값 {v!r}")


def py_literal(v):
    if isinstance(v, list):
        return "(" + ", ".join(py_literal(x) for x in v) + ("," if len(v) == 1 else "") + ")"
    if isinstance(v, float):
        return repr(v)
    return repr(v)


def py_type(v):
    if isinstance(v, bool):
        return "bool"
    if isinstance(v, int):
        return "int"
    if isinstance(v, float):
        return "float"
    if isinstance(v, str):
        return "str"
    if isinstance(v, list):
        return "tuple"
    return "object"


def render(registry_text: str, reg: dict, warnings: list):
    meta = reg["meta"]
    codegen = meta["codegen"]
    listed = list(codegen.get("static_asserts", []))
    unknown = [a for a in listed if a not in ASSERTS]
    dropped = [a for a in ASSERTS if a not in listed]
    if unknown or dropped:
        raise RegistryError("static_asserts 목록과 gen_params.ASSERTS가 다르다.\n  표에 없음: "
                            + repr(unknown) + "\n  레지스트리에서 빠짐: " + repr(dropped))

    keys = reg["keys"]
    leaves = collect(keys, warnings)
    apply_derived(keys, leaves, warnings)
    by = {l.dotted: l for l in leaves}
    consts, missing, prov_keys = build_constants(leaves)

    names = [l.name for l in leaves]
    dup = {n for n in names if names.count(n) > 1}
    if dup:
        raise RegistryError(f"상수 이름 충돌: {sorted(dup)}")

    samples = add_samples(consts, by, warnings)
    for name, (val, prov) in samples.items():
        consts[name] = val

    assert_results = []
    for text in listed:
        tag, expr = ASSERTS[text]
        assert_results.append((tag, expr, text, *eval_assert(expr, consts)))
    for tag, expr in EXTRA_ASSERTS:
        assert_results.append((tag, expr, "time_rule·ticks: ≥ 1", *eval_assert(expr, consts)))

    sha = hashlib.sha256(registry_text.encode("utf-8")).hexdigest()
    version = meta["registry_version"]

    # ── C ──
    c = []
    c.append("/* GENERATED by tools/gen_params.py from params/registry.yaml — DO NOT EDIT (CLAUDE.md 규칙 2). */")
    c.append("#ifndef CANE_GEN_PARAMS_H")
    c.append("#define CANE_GEN_PARAMS_H")
    c.append("")
    c.append(f"#define P_REGISTRY_VERSION {version}")
    c.append(f'#define P_REGISTRY_SHA256 "{sha}"')
    c.append("/* 표준 중력: mg 단위의 정의(meta.codegen.si_extra) */")
    c.append(f"#define G_STD {c_literal(G_STD)}")
    c.append("")
    for l in leaves:
        tag = []
        if l.status:
            tag.append(str(l.status))
        if l.provisional:
            tag.append("PROVISIONAL")
        if l.derived_from:
            tag.append(f"derived: {l.derived_from}")
        c.append(f"/* {l.dotted} [{l.unit}] {' · '.join(tag)} */")
        if l.missing:
            c.append(f"#define {l.name}_MISSING 1")
            continue
        val = l.value
        if isinstance(val, list):
            c.append(f"#define {l.name}_LEN {len(val)}")
        c.append(f"#define {l.name} {c_literal(val)}")
        for suffix, sval in si_value(l):
            c.append(f"#define {l.name}{suffix} {c_literal(sval, force_float=suffix not in INT_SUFFIXES)}")
        if l.provisional:
            c.append(f"#define {l.name}_PROVISIONAL 1")
    c.append("")
    c.append("/* time_rule·ticks: 표본 수와 PIO 틱 수 (가장 가까운 정수, 중간은 0에서 먼 쪽) */")
    for name, (val, prov) in samples.items():
        c.append(f"#define {name} {val}")
        if prov:
            c.append(f"#define {name}_PROVISIONAL 1")
    c.append("")
    c.append(f'#define P_PROVISIONAL_LIST "{",".join(prov_keys)}"')
    c.append(f"#define P_PROVISIONAL_COUNT {len(prov_keys)}")
    c.append(f'#define P_MISSING_LIST "{",".join(m.dotted for m in missing)}"')
    c.append(f"#define P_MISSING_COUNT {len(missing)}")
    c.append("")
    c.append("/* 정적 단언 (meta.codegen.static_asserts) */")
    for tag, expr, text, ok, absent in assert_results:
        if absent:
            c.append(f"/* 단언 생략 {tag}: {', '.join(absent)} 값 없음 — {text} */")
            continue
        msg = (text if text.startswith(tag + ":") else f"{tag}: {text}").replace('"', "'")
        c.append(f'_Static_assert({to_c_expr(expr)}, "{msg}");')
    c.append("")
    c.append("#endif /* CANE_GEN_PARAMS_H */")
    c_text = "\n".join(c) + "\n"

    # ── Python ──
    p = []
    p.append('"""GENERATED by tools/gen_params.py from params/registry.yaml — DO NOT EDIT (CLAUDE.md 규칙 2).')
    p.append("")
    p.append("값이 없는 키(v, prov 모두 null)는 속성이 없다. 접근하면 AttributeError(규칙 3).")
    p.append('"""')
    p.append("from dataclasses import dataclass")
    p.append("")
    p.append(f"REGISTRY_VERSION = {version}")
    p.append(f'REGISTRY_SHA256 = "{sha}"')
    p.append(f"G_STD = {G_STD!r}")
    p.append("PROVISIONAL = (" + "".join(f"{k!r}, " for k in prov_keys) + ")")
    p.append("MISSING = (" + "".join(f"{m.dotted!r}, " for m in missing) + ")")
    p.append("")
    p.append("")
    p.append("@dataclass(frozen=True)")
    p.append("class Params:")
    for l in leaves:
        attr = l.name[2:]
        if l.missing:
            p.append(f"    {attr}_MISSING: bool = True")
            continue
        p.append(f"    {attr}: {py_type(l.value)} = {py_literal(l.value)}")
        for suffix, sval in si_value(l):
            p.append(f"    {attr}{suffix}: {py_type(sval)} = {py_literal(sval)}")
        if l.provisional:
            p.append(f"    {attr}_PROVISIONAL: bool = True")
    for name, (val, prov) in samples.items():
        p.append(f"    {name[2:]}: int = {val}")
    p.append("")
    p.append("")
    p.append("params = Params()")
    py_text = "\n".join(p) + "\n"

    return c_text, py_text, assert_results


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--registry", type=Path, default=DEFAULT_REGISTRY)
    ap.add_argument("--out-c", type=Path, default=DEFAULT_OUT_C)
    ap.add_argument("--out-py", type=Path, default=DEFAULT_OUT_PY)
    ap.add_argument("--check", action="store_true", help="파일을 쓰지 않고, 다시 생성한 결과와 같은지만 본다")
    args = ap.parse_args(argv)

    text = args.registry.read_text(encoding="utf-8")
    warnings: list[str] = []
    try:
        reg = load_text(text)
        c_text, py_text, results = render(text, reg, warnings)
    except RegistryError as e:
        print(f"gen_params: 레지스트리 오류: {e}", file=sys.stderr)
        return 2

    for w in warnings:
        print(f"gen_params: 경고: {w}", file=sys.stderr)

    if args.check:
        bad = []
        for path, want in ((args.out_c, c_text), (args.out_py, py_text)):
            have = path.read_text(encoding="utf-8") if path.exists() else None
            if have != want:
                bad.append(str(path))
        if bad:
            print("gen_params --check: 생성 파일이 레지스트리와 다르다. python tools/gen_params.py 를 돌리세요: "
                  + ", ".join(bad), file=sys.stderr)
            return 3
        print("gen_params --check: 최신")
        return 0

    for path, data in ((args.out_c, c_text), (args.out_py, py_text)):
        path.parent.mkdir(parents=True, exist_ok=True)
        with open(path, "w", encoding="utf-8", newline="\n") as f:
            f.write(data)

    failed = [(t, txt) for t, _e, txt, ok, absent in results if ok is False]
    skipped = [(t, absent) for t, _e, _txt, ok, absent in results if absent]
    for t, absent in skipped:
        print(f"gen_params: 경고: 단언 {t} 생략 ({', '.join(absent)} 값 없음)", file=sys.stderr)
    if failed:
        for t, txt in failed:
            print(f"gen_params: 정적 단언 위반 {t}: {txt}", file=sys.stderr)
        return 1
    print(f"gen_params: registry v{reg['meta']['registry_version']} → {args.out_c.name}, {args.out_py.name}")
    return 0


if __name__ == "__main__":
    sys.exit(main())

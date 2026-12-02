"""gen_params 통과 조건 (0단계):
  ① 레지스트리 값을 바꾸면 생성 파일만 바뀐다(그 키의 줄과 해시 줄만).
  ② 정적 단언 I1·I2가 걸린다(생성 헤더가 컴파일되지 않는다).
  ③ 규칙 3: v·prov 모두 null인 키는 상수가 없어 쓰면 컴파일 오류, PROVISIONAL 표시, on/off 키.
"""
import difflib
import importlib.util
import re
import subprocess
import sys

import pytest

from conftest import ROOT

import gen_params

REGISTRY = ROOT / "params" / "registry.yaml"


def generate(tmp, registry_text):
    reg = tmp / "registry.yaml"
    reg.write_text(registry_text, encoding="utf-8")
    out_c, out_py = tmp / "params.h", tmp / "params.py"
    rc = gen_params.main(["--registry", str(reg), "--out-c", str(out_c), "--out-py", str(out_py)])
    return rc, out_c, out_py


def set_value(text, key, sub, new):
    """key 블록 안의 v(또는 v 맵의 sub)를 new로 바꾼 레지스트리 텍스트."""
    lines = text.splitlines(keepends=True)
    start = next(i for i, l in enumerate(lines) if l.strip() == f"{key}:")
    for i in range(start + 1, len(lines)):
        s = lines[i]
        if re.match(r"^  \S", s):
            break
        if sub is None and re.match(r"^\s+v:\s", s):
            lines[i] = re.sub(r"v:\s.*", f"v: {new}", s)
            return "".join(lines)
        if sub is not None and re.match(r"^\s+v:\s*\{", s):
            lines[i] = re.sub(rf"({sub}:\s*)[^,}}]+", rf"\g<1>{new}", s)
            return "".join(lines)
    raise AssertionError(f"{key} v를 찾지 못했다")


def compile_c(gcc, tmp, header, body="int main(void){return 0;}"):
    src = tmp / "t.c"
    src.write_text(f'#include "{header.name}"\n{body}\n', encoding="utf-8")
    r = subprocess.run([gcc, "-std=c11", "-ffp-contract=off", "-fno-fast-math", "-I", str(header.parent), "-c",
                        str(src), "-o", str(tmp / "t.o")], capture_output=True, text=True)
    return r.returncode, r.stderr


def test_repo_generated_files_are_current():
    assert gen_params.main(["--check"]) == 0


def test_change_only_touches_that_key(ascii_tmp):
    text = REGISTRY.read_text(encoding="utf-8")
    a = ascii_tmp / "a"
    b = ascii_tmp / "b"
    a.mkdir(), b.mkdir()
    assert generate(a, text)[0] == 0
    assert generate(b, set_value(text, "GND.M", None, "0.21"))[0] == 0
    for name in ("params.h", "params.py"):
        old = (a / name).read_text(encoding="utf-8").splitlines()
        new = (b / name).read_text(encoding="utf-8").splitlines()
        changed = [l for l in difflib.unified_diff(old, new, lineterm="", n=0)
                   if l[:1] in "+-" and not l.startswith(("+++", "---"))]
        assert changed, "값을 바꿨는데 생성 파일이 그대로다"
        for l in changed:
            assert re.search(r"\bP_GND_M(_SI)?\b|^[+-]\s+GND_M(_SI)?:|SHA256", l), \
                f"GND.M과 무관한 줄이 바뀌었다: {l}"
    # 저장소의 생성 파일은 시험이 건드리지 않는다
    assert gen_params.main(["--check"]) == 0


@pytest.mark.parametrize("key,sub,bad,tag", [
    ("GND.G_R", None, "0.25", "I1"),          # G_R ≥ M
    ("GND.DH_REACQ", None, "0.3", "I2"),      # DH_REACQ ≥ F1.BAND.z_lo
])
def test_static_asserts_break(ascii_tmp, gcc, key, sub, bad, tag):
    text = REGISTRY.read_text(encoding="utf-8")
    ok_rc, ok_h, _ = generate(ascii_tmp, text)
    assert ok_rc == 0
    rc, err = compile_c(gcc, ascii_tmp, ok_h)
    assert rc == 0, err

    rc_gen, bad_h, _ = generate(ascii_tmp, set_value(text, key, sub, bad))
    assert rc_gen == 1, "생성기도 단언 위반을 보고해야 한다"
    rc, err = compile_c(gcc, ascii_tmp, bad_h)
    assert rc != 0, "단언을 깨는 값인데 컴파일이 됐다"
    assert "static assertion failed" in err and f"{tag}:" in err


def test_missing_key_is_compile_error(ascii_tmp, gcc):
    rc, h, py = generate(ascii_tmp, REGISTRY.read_text(encoding="utf-8"))
    assert rc == 0
    text = h.read_text(encoding="utf-8")
    assert "#define P_IMU_BIAS_REPRO_MISSING 1" in text
    assert not re.search(r"#define P_IMU_BIAS_REPRO\s", text)
    rc, _ = compile_c(gcc, ascii_tmp, h, "int main(void){ return (int)(P_IMU_BIAS_REPRO_MISSING); }")
    assert rc == 0
    rc, err = compile_c(gcc, ascii_tmp, h, "int main(void){ float x = P_IMU_BIAS_REPRO; return (int)x; }")
    assert rc != 0 and "P_IMU_BIAS_REPRO" in err

    spec = importlib.util.spec_from_file_location("gen_py_params", py)
    mod = importlib.util.module_from_spec(spec)
    sys.modules["gen_py_params"] = mod
    spec.loader.exec_module(mod)
    assert mod.params.IMU_BIAS_REPRO_MISSING is True
    with pytest.raises(AttributeError):
        _ = mod.params.IMU_BIAS_REPRO  # key-ref: missing-ok (규칙 3: 값 없는 키는 속성이 없다)
    assert "IMU.BIAS_REPRO" in mod.MISSING


def test_provisional_and_on_off_keys(ascii_tmp):
    rc, h, _ = generate(ascii_tmp, REGISTRY.read_text(encoding="utf-8"))
    text = h.read_text(encoding="utf-8")
    # VIB.MIN prov {on, off}: YAML 1.1 불리언으로 깨지면 이 이름이 안 나온다
    assert "#define P_VIB_MIN_ON 80" in text and "#define P_VIB_MIN_OFF 120" in text
    assert "#define P_VIB_MIN_OFF_PROVISIONAL 1" in text
    assert "#define P_PWR_KEEPALIVE_ON_SI" in text
    lst = re.search(r'#define P_PROVISIONAL_LIST "([^"]*)"', text).group(1).split(",")
    assert "STILL.WIN" in lst and "VIB.MIN.off" in lst
    # 맵 하위 키 하나만 prov: F2.CMP_TAU.much_factor
    assert "#define P_F2_CMP_TAU_MUCH_FACTOR_PROVISIONAL 1" in text
    assert "#define P_F2_CMP_TAU_FLOOR_PROVISIONAL" not in text


def test_units_and_samples(ascii_tmp):
    rc, h, _ = generate(ascii_tmp, REGISTRY.read_text(encoding="utf-8"))
    text = h.read_text(encoding="utf-8")
    assert "#define P_US_FRAME_SI 0.095f" in text                    # ms → s
    assert "#define P_SYS_LOG_BUF_BYTES 32768" in text                # KB → ×1024, 정수
    assert "#define P_BAT_STAGES_SHUTDOWN_FRAC 0.01f" in text         # percent → ÷100
    assert "#define G_STD 9.80665f" in text
    # STILL.WIN prov 0.5 s × IMU.ODR 1667 Hz = 833.5 → 0에서 먼 쪽 834
    assert "#define P_STILL_WIN_SAMPLES 834" in text
    assert "#define P_STILL_WIN_SAMPLES_PROVISIONAL 1" in text
    # 단위 목록 개수가 맞지 않는 키는 원값만
    assert "#define P_PTR_PULSE_US_MIN 500" in text and "P_PTR_PULSE_US_MIN_SI" not in text


def test_pins_us_and_ticks(ascii_tmp):
    """S1에서 더한 생성 규칙: 핀 번호(_GPIO), 주변장치 번호(_INST), µs 정수(_US), PIO 틱(_TICKS)."""
    rc, h, py = generate(ascii_tmp, REGISTRY.read_text(encoding="utf-8"))
    assert rc == 0
    text = h.read_text(encoding="utf-8")
    assert "#define P_US_PINS_IO_GPIO 10\n" in text
    assert "#define P_USU_PINS_TRIG_GPIO 4\n" in text           # registry v23: GP28 → GP4
    assert "#define P_IMU_PINS_SPI_INST 0\n" in text and "#define P_TOF_PINS_I2C_INST 1\n" in text
    assert "#define P_US_FRAME_US 95000\n" in text                     # 정수, float 아님
    assert "#define P_SYS_LOG_STATS_T_US 1000000\n" in text
    # US.TRIG_PULSE prov 10 µs ÷ US.PIO_TICK 1 µs, prov가 결과에 이어진다
    assert "#define P_US_TRIG_PULSE_TICKS 10\n#define P_US_TRIG_PULSE_TICKS_PROVISIONAL 1\n" in text
    assert "#define P_US_NOECHO_MAX_TICKS 35000\n" in text
    assert '_Static_assert(P_US_GUARD_TICKS >= 1' in text
    ns = {}
    exec(py.read_text(encoding="utf-8"), ns)
    p = ns["params"]
    assert p.US_PINS_IO_GPIO == 10 and p.US_FRAME_US == 95000 and isinstance(p.US_FRAME_US, int)
    assert p.US_TRIG_PULSE_TICKS == 10


def test_ticks_round_half_away(ascii_tmp):
    text = set_value(REGISTRY.read_text(encoding="utf-8"), "US.PIO_TICK", None, 4)
    text = set_value(text, "US.NOECHO_MAX", None, 0.01)      # 10 µs ÷ 4 µs = 2.5 → 3
    rc, h, _ = generate(ascii_tmp, text)
    assert rc == 0
    assert "#define P_US_NOECHO_MAX_TICKS 3\n" in h.read_text(encoding="utf-8")


def test_round_half_away_differs_from_python_round():
    assert gen_params.round_half_away(2.5) == 3 and round(2.5) == 2
    assert gen_params.round_half_away(-2.5) == -3
    assert gen_params.round_half_away(833.5) == 834
    assert gen_params.round_half_away(0.49999999999999994) == 0


def test_assert_table_must_match_registry(ascii_tmp):
    text = REGISTRY.read_text(encoding="utf-8").replace(
        '      - "PTR.ARRIVE_TOL < F3.SERVO_DEADBAND"\n', '      - "PTR.ARRIVE_TOL <= F3.SERVO_DEADBAND"\n')
    rc, _, _ = generate(ascii_tmp, text)
    assert rc == 2

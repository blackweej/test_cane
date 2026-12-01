"""검사 도구의 깨뜨리는 시험: check_includes(I7), check_math_usage, check_ram, check_nosing_params(I16),
check_pins(I13), check_key_refs, check_src_lists, expect_fail."""
import textwrap

from conftest import ROOT

import check_includes
import check_key_refs
import check_math_usage
import check_nosing_params
import check_pins
import check_ram
import check_src_lists
import expect_fail

FIX = ROOT / "tools" / "tests" / "fixtures"


# ── I7 ──

def test_i7_direct_include_fails():
    _, v = check_includes.find_violations(FIX / "i7_direct")
    assert len(v) == 1 and v[0][1][-1] == "pi_power.h"
    assert check_includes.main(["--root", str(FIX / "i7_direct")]) == 1


def test_i7_checks_tree_under_a_dir_named_build(tmp_path):
    """건너뛰는 폴더 이름은 --root 아래에서만 본다. 저장소가 build라는 폴더 아래에 있으면 검사가 비어 통과하던 결함의 시험."""
    import shutil
    root = tmp_path / "build" / "third_party" / "i7_direct"
    shutil.copytree(FIX / "i7_direct", root)
    checked, v = check_includes.find_violations(root)
    assert checked and len(v) == 1
    assert check_includes.main(["--root", str(root)]) == 1


def test_i7_transitive_include_fails():
    _, v = check_includes.find_violations(FIX / "i7_transitive")
    assert len(v) == 1 and v[0][1] == ["f2_pipe.c", "helper.h", "ble_svc.h"]


def test_i7_comments_ignored_and_ok_passes():
    checked, v = check_includes.find_violations(FIX / "i7_ok")
    assert [p.name for p in checked] == ["tof_cols.c"] and v == []


def test_i7_real_tree_passes():
    assert check_includes.main(["--root", str(ROOT / "firmware")]) == 0


def test_i7_extern_without_header_fails():
    """금지 헤더를 포함하지 않고 extern 선언으로 금지 모듈 함수를 부르는 경우."""
    _, v = check_includes.find_violations(FIX / "i7_extern")
    assert len(v) == 1 and v[0][1][-1].startswith("pi_power_state")
    assert check_includes.main(["--root", str(FIX / "i7_extern")]) == 1


def test_i7_reports_absent_guarded_files(capsys):
    """검사 대상 파일이 없으면 이름을 적는다(이름이 바뀌어 검사가 비는 것을 보이게)."""
    assert check_includes.main(["--root", str(FIX / "i7_ok")]) == 0
    out = capsys.readouterr().out
    assert "아직 없음" in out and "f4_pipe.c" in out and "us_seq.c" in out


# ── I13·핀 배치 ──

def test_i13_trigger_pin_outside_us_seq_fails():
    bad = check_pins.scan(FIX / "i13_outside")
    assert len(bad) == 1 and "P_US_PINS_IO_GPIO" in bad[0] and "dist_us.c" in bad[0]
    assert check_pins.main(["--root", str(FIX / "i13_outside")]) == 1


def test_i13_owner_and_real_tree_pass():
    assert check_pins.scan(FIX / "i13_owner") == []
    assert check_pins.main(["--root", str(ROOT / "firmware")]) == 0


def test_pins_layout_wireless_and_overlap():
    bad = check_pins.scan_registry_pins(FIX / "pins_bad" / "src" / "gen" / "params.h")
    assert any(b.startswith("GP24") and "무선" in b for b in bad)
    assert any(b.startswith("GP8") and "여러 키" in b for b in bad)
    assert not any(b.startswith("GP27") for b in bad)          # 별칭(VIB.PIN, PWR.PINS.vib)은 허용


def test_pins_missing_root_is_not_a_violation_exit():
    assert check_pins.main(["--root", str(FIX / "no_such_dir")]) == 2


# ── 키 참조 ──

def test_key_refs_flags_c_python_and_docs():
    bad = check_key_refs.check(FIX / "keyref_bad")
    assert any("x.c" in b and "P_IMU_FS_GYRO" in b for b in bad)
    assert any("use.py" in b and "IMU_FS_GYRO" in b for b in bad)
    assert any("a.md" in b and "IMU.FS.gyro" in b for b in bad)
    assert not any("`IMU.FS_G`" in b for b in bad)
    assert not any("P_NULL_KEY" in b for b in bad)   # 값이 null인 키(_MISSING 표시)는 위반이 아니다
    assert len(bad) == 3


def test_key_refs_real_tree_passes():
    assert check_key_refs.main([]) == 0


# ── 소스 목록 ──

def test_src_lists_flags_each_mismatch():
    bad = check_src_lists.check(FIX / "srclist_bad")
    assert any(b.startswith("algo/b.c") and "ALGO_SRC에만" in b for b in bad)
    assert any(b.startswith("algo/c.c") and "어느 목록에도" in b for b in bad)
    assert any(b.startswith("src/proto/q.c") and "PROTO_SRC에만" in b for b in bad)
    assert any(b.startswith("src/core0/x.c") and "loop0" in b and "CORE0_SRC" in b for b in bad)
    assert len(bad) == 4


def test_src_lists_real_tree_passes():
    assert check_src_lists.main(["--root", str(ROOT / "firmware")]) == 0


def test_src_lists_renamed_list_is_reported(tmp_path):
    """목록 이름이 바뀌어 읽지 못하면 조용히 통과하지 않는다."""
    (tmp_path / "cmake").mkdir()
    (tmp_path / "CMakeLists.txt").write_text("add_library(cane_algo STATIC algo/a.c)\nset(PROTO_SRC p.c)\n",
                                             encoding="utf-8")
    (tmp_path / "cmake" / "fw.cmake").write_text("set(ALGO_FILES ${FW}/algo/a.c)\n", encoding="utf-8")
    bad = check_src_lists.check(tmp_path)
    assert bad and all("찾지 못했다" in b for b in bad)


# ── expect_fail ──

def test_expect_fail_accepts_only_a_found_violation(tmp_path):
    tools = ROOT / "tools"
    assert expect_fail.main([str(tools / "check_includes.py"), "--root", str(FIX / "i7_direct")]) == 0
    assert expect_fail.main([str(tools / "check_includes.py"), "--root", str(FIX / "i7_ok")]) == 1     # 통과한 검사
    assert expect_fail.main([str(tools / "check_pins.py"), "--root", str(FIX / "no_such_dir")]) == 1  # 종료 코드 2
    crash = tmp_path / "crash.py"
    crash.write_text("raise RuntimeError('x')\n", encoding="utf-8")
    assert expect_fail.main([str(crash)]) == 1                                                         # 예외로 죽음


# ── 수학 사용 ──

def test_math_usage_flags_libm_and_acos_angles():
    _, findings = check_math_usage.scan(FIX / "math_bad")
    msgs = [m for _, _, m in findings]
    assert any("sinf" in m for m in msgs)
    assert any("atan2" in m for m in msgs)
    assert sum("mx_vec_angle" in m for m in msgs) == 2     # dot3(...)와 qw


def test_math_usage_ok_fixture_and_real_tree():
    assert check_math_usage.scan(FIX / "math_ok")[1] == []
    assert check_math_usage.main(["--root", str(ROOT / "firmware")]) == 0


# ── RAM ──

def _ram(req, with_objdump=True):
    m = (FIX / "ram" / "fw.map").read_text(encoding="utf-8")
    od = (FIX / "ram" / "fw.objdump").read_text(encoding="utf-8") if with_objdump else None
    return check_ram.check(m, check_ram.read_required(FIX / "ram" / req), od)


def test_ram_ok_with_ram_callee():
    ok, errors, _ = _ram("req_ok.txt")
    assert ok == ["core0_ok"] and errors == []


def test_ram_fails_when_calling_flash():
    ok, errors, _ = _ram("req_bad.txt")
    assert ok == [] and any("core0_bad → flash_helper" in e for e in errors)


def test_ram_follows_veneer_to_flash():
    ok, errors, _ = _ram("req_veneer.txt")
    assert ok == [] and any("flash_only" in e for e in errors)


def test_ram_function_in_flash_fails_even_without_objdump():
    ok, errors, _ = _ram("req_in_flash.txt", with_objdump=False)
    assert ok == [] and "RAM 구간 밖" in errors[0]


def test_ram_missing_symbol_fails():
    ok, errors, _ = _ram("req_missing.txt")
    assert ok == [] and "맵에 없음" in errors[0]


def test_ram_cli_exit_codes():
    d = FIX / "ram"
    assert check_ram.main([str(d / "fw.map"), str(d / "req_ok.txt"), "--objdump-text", str(d / "fw.objdump")]) == 0
    assert check_ram.main([str(d / "fw.map"), str(d / "req_bad.txt"), "--objdump-text", str(d / "fw.objdump")]) == 1


# ── f2_nosing_params (I16) ──

def test_real_nosing_params_pass():
    assert check_nosing_params.main([]) == 0


def _write(p, text):
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(textwrap.dedent(text), encoding="utf-8")


def test_null_value_and_missing_unit_rejected(tmp_path):
    y = tmp_path / "p.yaml"
    _write(y, """
        meta: {params_version: 1, status_codes: [design]}
        keys:
          NOS.A: {v: null, unit: m, status: design}
          NOS.B: {v: {min: 1, max: null}, unit: m, status: design}
          NOS.C: {v: 2, status: design}
          NOS.D: {v: 2, unit: m, status: guessed}
        """)
    errs = check_nosing_params.validate_params(check_nosing_params.load_file(y))
    assert any("NOS.A" in e and "null" in e for e in errs)
    assert any("NOS.B.max" in e for e in errs)
    assert any("NOS.C" in e and "unit" in e for e in errs)
    assert any("NOS.D" in e and "status" in e for e in errs)
    import pytest
    with pytest.raises(ValueError):
        check_nosing_params.load_params(y)


def test_mirror_mismatch_rejected(tmp_path):
    """Pico와 함께 쓰는 촬영 키(mirror: registry)가 registry.yaml과 다르면 실패한다(2026-11-17 사용자 결정)."""
    src = (ROOT / "params" / "f2_nosing_params.yaml").read_text(encoding="utf-8")
    assert "CAP.EXP_MAX:   {v: 10," in src
    y = tmp_path / "p.yaml"
    y.write_text(src.replace("CAP.EXP_MAX:   {v: 10,", "CAP.EXP_MAX:   {v: 12,"), encoding="utf-8")
    assert check_nosing_params.main(["--params", str(y)]) == 1
    errs = check_nosing_params.check_mirrors(check_nosing_params.load_file(y),
                                             check_nosing_params.load_file(ROOT / "params" / "registry.yaml"))
    assert len(errs) == 1 and "CAP.EXP_MAX" in errs[0]


def test_deleting_a_key_breaks_service_start(tmp_path):
    """I16 깨뜨리는 시험: yaml 키 하나를 지우면, 그 키를 부르는 Pi 코드 검사가 실패한다."""
    src = (ROOT / "params" / "f2_nosing_params.yaml").read_text(encoding="utf-8")
    y = tmp_path / "p.yaml"
    y.write_text("\n".join(l for l in src.splitlines() if not l.strip().startswith("NOS.MARGIN_MIN:")),
                 encoding="utf-8")
    pi = tmp_path / "pi"
    _write(pi / "f2meas" / "stereo.py", """
        def guard(P, s1, s2):
            return (s1 - s2) < P["NOS.MARGIN_MIN"]
        """)
    assert check_nosing_params.main(["--params", str(y), "--pi-root", str(pi)]) == 1


def test_pi_literals(tmp_path):
    pi = tmp_path / "pi"
    _write(pi / "f2meas" / "riser.py", """
        def f(xs, P):
            a = xs[-1] + xs[0] * 1
            b = a ** 2 + a / 2
            ok = True
            k = 3 * P["NOS.SIG_MAX"]
            c = a // 2
            return 0.5 * b + k + c
        """)
    _write(pi / "f2meas" / "tests" / "test_riser.py", "X = 12345\n")
    keys = check_nosing_params.load_file(ROOT / "params" / "f2_nosing_params.yaml")["keys"]
    n, errs = check_nosing_params.check_pi(pi, keys)
    vals = sorted(e.split("숫자 리터럴 ")[1].split(" ")[0] for e in errs if "숫자 리터럴" in e)
    assert n == 1
    assert vals == ["0.5", "2", "3"]          # 3σ의 3, // 2, 0.5는 위반. ** 2, / 2, −1, 0, 1은 허용


# ── §9.3 쓰기 특성 암호화(BTstack 키 길이 플래그) ──

def test_gatt_write_without_key_size_fails():
    import check_contract
    bad = check_contract.check_gatt_security(
        "CHARACTERISTIC, 05930101-ce51-418b-ab31-b87f0401c57d, WRITE_WITHOUT_RESPONSE | DYNAMIC | WRITE_ENCRYPTED,\n"
        "CHARACTERISTIC, 05930401-ce51-418b-ab31-b87f0401c57d, WRITE | READ | DYNAMIC,\n"
        "CHARACTERISTIC, 05930102-ce51-418b-ab31-b87f0401c57d, NOTIFY | DYNAMIC,\n")
    assert len(bad) == 2
    assert "ENCRYPTION_KEY_SIZE_16" in bad[0] and "05930101" in bad[0]
    assert "WRITE_ENCRYPTED·ENCRYPTION_KEY_SIZE_16" in bad[1]


def test_gatt_write_security_real_tree_passes():
    import check_contract
    assert check_contract.check_gatt_security() == []

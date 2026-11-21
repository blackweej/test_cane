"""check_owners(I9·I5) 시험: 위반 자료에서 두 규칙을 모두 잡고, 저장소 펌웨어는 통과한다."""
from pathlib import Path

import check_owners

ROOT = Path(__file__).resolve().parents[2]
FIX = Path(__file__).resolve().parent / "fixtures"


def test_firmware_passes():
    assert check_owners.scan(ROOT / "firmware") == []


def test_violations_found(capsys):
    bad = check_owners.scan(FIX / "owners_bad")
    assert any("I9 재생 엔진" in b and "hp_play" in b for b in bad)
    assert any("I5 모드 쓰기" in b and "md_apply" in b for b in bad)
    assert check_owners.main(["--root", str(FIX / "owners_bad")]) == 1


def test_owner_file_may_call(tmp_path):
    d = tmp_path / "src" / "core1"
    d.mkdir(parents=True)
    (d / "out_arb.c").write_text("void f(void) { hp_play(1, 0); hp_stop(); }\n", encoding="utf-8")
    (d / "mode_mgr.c").write_text("void g(void) { md_apply(0, 0, 0); }\n", encoding="utf-8")
    (d / "other.c").write_text("/* hp_play(1, 0) 주석은 보지 않는다 */ const char *s = \"md_apply(\";\n", encoding="utf-8")
    assert check_owners.scan(tmp_path) == []

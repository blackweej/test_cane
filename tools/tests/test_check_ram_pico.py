"""check_ram 실기 빌드 시험: pico-sdk로 최소 프로그램을 빌드해 맵과 디스어셈블리로 검사한다.
하드웨어는 필요 없다. 툴체인(PICO_SDK_PATH, arm-none-eabi-gcc, ninja)이 없으면 건너뛴다(그 사실이 결과에 남는다)."""
import os
import shutil
import subprocess
from pathlib import Path

import pytest

from conftest import ROOT, find_tool

import check_ram

FIX = ROOT / "tools" / "tests" / "fixtures" / "ram_pico"
BUILD = ROOT / "build" / "pytest_ram_pico"


@pytest.fixture(scope="module")
def built():
    sdk = os.environ.get("PICO_SDK_PATH")
    gcc = find_tool("arm-none-eabi-gcc")
    if not sdk or not gcc or not shutil.which("ninja") or not shutil.which("cmake"):
        pytest.skip("pico-sdk 툴체인이 없다")
    env = dict(os.environ)
    env["PATH"] = str(Path(gcc).parent) + os.pathsep + env["PATH"]
    kw = dict(capture_output=True, text=True, encoding="utf-8", errors="replace", env=env)
    cfg = subprocess.run(["cmake", "-S", str(FIX), "-B", str(BUILD), "-G", "Ninja", "-DPICO_BOARD=pico2_w",
                          "-DPICO_PLATFORM=rp2350-arm-s"], **kw)
    assert cfg.returncode == 0, cfg.stdout[-2000:] + cfg.stderr[-2000:]
    b = subprocess.run(["cmake", "--build", str(BUILD)], **kw)
    assert b.returncode == 0, b.stdout[-2000:] + b.stderr[-2000:]
    return BUILD / "ram_fixture.elf.map", BUILD / "ram_fixture.elf", str(Path(gcc).parent / "arm-none-eabi-objdump")


def _run(built, tmp_path, names):
    mp, elf, objdump = built
    req = tmp_path / "req.txt"
    req.write_text("\n".join(names) + "\n", encoding="utf-8")
    return check_ram.main([str(mp), str(req), "--elf", str(elf), "--objdump", objdump])


def test_ram_only_calls_pass(built, tmp_path):
    assert _run(built, tmp_path, ["core0_ok"]) == 0


def test_flash_call_fails(built, tmp_path):
    assert _run(built, tmp_path, ["core0_bad"]) == 1

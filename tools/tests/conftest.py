import os
import shutil
import uuid
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]


@pytest.fixture
def ascii_tmp():
    """영문 경로의 임시 폴더. MinGW ld는 한글 사용자 폴더(%TEMP%) 경로를 열지 못한다."""
    d = ROOT / "build" / "pytest" / uuid.uuid4().hex[:8]
    d.mkdir(parents=True)
    yield d
    shutil.rmtree(d, ignore_errors=True)


def find_tool(name):
    p = shutil.which(name)
    if p:
        return p
    for cand in (Path("C:/winlibs/mingw64/bin") / f"{name}.exe",
                 Path("C:/pico-sdk/toolchain/15_2_Rel1/bin") / f"{name}.exe"):
        if cand.exists():
            return str(cand)
    return None


@pytest.fixture
def gcc():
    p = find_tool("gcc")
    if not p:
        pytest.fail("gcc가 없다(호스트 C 컴파일러가 필요하다)")
    env_path = str(Path(p).parent) + os.pathsep + os.environ.get("PATH", "")
    os.environ["PATH"] = env_path
    return p

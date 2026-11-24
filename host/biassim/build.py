"""biassim DLL 빌드. STILL.TH·IMU.GYRO_ND를 바꾼 레지스트리 사본에서 상수를 생성하고 firmware/algo 원본과 함께 컴파일한다.
원본 레지스트리와 firmware/src/gen은 건드리지 않는다. 산출물은 build/biassim(영문 경로, gitignore)."""
from __future__ import annotations

import os
import re
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent.parent
HERE = Path(__file__).resolve().parent
OUT = ROOT / "build" / "biassim"
ALGO = ("still.c", "stopinit.c", "quat.c", "mathx.c")


def find_gcc() -> str | None:
    p = shutil.which("gcc")
    if p:
        return p
    cand = Path("C:/winlibs/mingw64/bin/gcc.exe")
    return str(cand) if cand.exists() else None


def _set_key(text: str, key: str, **fields) -> str:
    """레지스트리 사본에서 key 블록의 필드 값을 바꾼다. 블록·필드가 정확히 하나가 아니면 멈춘다."""
    m = re.search(rf"^  {re.escape(key)}:\n((?:    .*\n)+)", text, re.M)
    if not m:
        raise ValueError(f"레지스트리에 {key}가 없다")
    block = m.group(1)
    for name, val in fields.items():
        block, n = re.subn(rf"^    {name}:.*$", f"    {name}: {val}", block, count=1, flags=re.M)
        if n != 1:
            raise ValueError(f"{key}.{name}이 없다")
    return text[:m.start(1)] + block + text[m.end(1):]


def tag(th: float, nd: float | None) -> str:
    return f"th{th:g}_nd{'reg' if nd is None else format(nd, 'g')}"


def build(th: float, nd: float | None = None) -> Path:
    """nd = None이면 레지스트리의 IMU.GYRO_ND 그대로. 반환: DLL 경로"""
    gcc = find_gcc()
    if gcc is None:
        raise RuntimeError("gcc가 없다(호스트 C 컴파일러가 필요하다)")
    d = OUT / tag(th, nd)
    d.mkdir(parents=True, exist_ok=True)
    text = (ROOT / "params" / "registry.yaml").read_text(encoding="utf-8")
    text = _set_key(text, "STILL.TH", v=th)
    if nd is not None:
        text = _set_key(text, "IMU.GYRO_ND", v=nd)
    (d / "registry.yaml").write_text(text, encoding="utf-8")
    env = dict(os.environ, PYTHONUTF8="1", PATH=str(Path(gcc).parent) + os.pathsep + os.environ.get("PATH", ""))
    subprocess.run([sys.executable, str(ROOT / "tools" / "gen_params.py"), "--registry", str(d / "registry.yaml"),
                    "--out-c", str(d / "params.h"), "--out-py", str(d / "params_gen.py")],
                   check=True, env=env, capture_output=True, cwd=ROOT)

    def rel(p) -> str:   # 한글이 낀 절대 경로를 gcc에 넘기지 않는다
        return os.path.relpath(p, ROOT)

    dll = d / ("biassim.dll" if os.name == "nt" else "biassim.so")
    cmd = [gcc, "-std=c11", "-O2", "-Wall", "-Wextra", "-ffp-contract=off", "-fno-fast-math", "-fno-math-errno", "-shared"]
    cmd += ["-static"] if os.name == "nt" else ["-fPIC"]
    cmd += ["-I", rel(d), "-I", rel(ROOT / "firmware" / "algo"), "-I", rel(HERE), "-o", rel(dll),
            rel(HERE / "drv.c"), rel(HERE / "variants.c")]
    cmd += [rel(ROOT / "firmware" / "algo" / s) for s in ALGO] + ["-lm"]
    r = subprocess.run(cmd, cwd=ROOT, env=env, capture_output=True, text=True, encoding="utf-8", errors="replace")
    if r.returncode:
        raise RuntimeError(r.stderr)
    if r.stderr.strip():
        print(r.stderr, file=sys.stderr)
    return dll

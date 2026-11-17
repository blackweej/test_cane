#!/usr/bin/env python3
"""모든 검사를 한 번에: 검사 도구 → 호스트 빌드·ctest → pytest.

  python tools/check_all.py            # 전부
  python tools/check_all.py --fast     # 검사 도구만(빌드·ctest·pytest 생략)

펌웨어 빌드(build/fw)는 바이트 계약(check_contract, check_log_records)을 보지 않는다. 그 둘은 호스트 빌드의
contract_vec·log_vec 출력을 쓰기 때문이다. C 인코더(src/proto)를 고쳤으면 굽기 전에 이 도구를 돌린다.
build/host가 없으면 ctest를 건너뛰고 그 사실을 실패로 센다(계약 검사를 하지 못했으므로).
검사 목록은 firmware/cmake/precheck.cmake와 같아야 한다. 새 검사 로직은 여기에 넣지 않는다.
종료 코드: 모두 통과 0, 하나라도 실패 1.
"""
from __future__ import annotations

import argparse
import shutil
import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from _cli import setup_stdio  # noqa: E402

ROOT = Path(__file__).resolve().parent.parent
CHECKS = (
    ("gen_params --check", ["tools/gen_params.py", "--check"]),
    ("check_includes (I7)", ["tools/check_includes.py", "--root", "firmware"]),
    ("check_math_usage", ["tools/check_math_usage.py", "--root", "firmware"]),
    ("check_pins (I13)", ["tools/check_pins.py", "--root", "firmware"]),
    ("check_key_refs", ["tools/check_key_refs.py"]),
    ("check_src_lists", ["tools/check_src_lists.py", "--root", "firmware"]),
    ("check_nosing_params (I16)", ["tools/check_nosing_params.py"]),
)


def run(label: str, cmd: list[str]) -> bool:
    print(f"── {label}", flush=True)
    ok = subprocess.run(cmd, cwd=ROOT).returncode == 0
    if not ok:
        print(f"   실패: {label}", file=sys.stderr, flush=True)
    return ok


def main(argv=None) -> int:
    setup_stdio()
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--fast", action="store_true", help="검사 도구만 돌린다")
    args = ap.parse_args(argv)
    failed = [label for label, a in CHECKS if not run(label, [sys.executable, *a])]
    if not args.fast:
        host = ROOT / "build" / "host"
        cmake, ctest = shutil.which("cmake"), shutil.which("ctest")
        if not (host / "CMakeCache.txt").exists() or not cmake or not ctest:
            print("── 호스트 빌드·ctest: build/host 또는 cmake가 없다 "
                  "(cmake -S firmware -B build/host -G Ninja -DCANE_HOST=ON)", file=sys.stderr)
            failed.append("호스트 빌드·ctest(하지 못함)")
        elif not run("호스트 빌드", [cmake, "--build", str(host)]):
            failed.append("호스트 빌드")
        elif not run("ctest (기준 벡터·로그 레코드 포함)", [ctest, "--test-dir", str(host), "--output-on-failure"]):
            failed.append("ctest")
        if not run("pytest", [sys.executable, "-m", "pytest", "-q"]):
            failed.append("pytest")
    if failed:
        print(f"check_all: 실패 {len(failed)}개 — {', '.join(failed)}", file=sys.stderr)
        return 1
    print("check_all: 모두 통과" + (" (검사 도구만)" if args.fast else ""))
    return 0


if __name__ == "__main__":
    sys.exit(main())

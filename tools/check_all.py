#!/usr/bin/env python3
"""모든 검사를 한 번에: 검사 도구 → 호스트 빌드·ctest → 펌웨어 빌드(코어0 RAM 검사) → pytest.

  python tools/check_all.py            # 전부
  python tools/check_all.py --fast     # 검사 도구만(빌드·ctest·pytest 생략)
  python tools/check_all.py --no-fw    # 펌웨어 빌드를 건너뛴다(pico-sdk 없는 PC). 코어0 RAM을 보지 않았다고 끝에 알린다

펌웨어 빌드(build/fw)는 바이트 계약(check_contract, check_log_records)을 보지 않는다. 그 둘은 호스트 빌드의
contract_vec·log_vec 출력을 쓰기 때문이다. C 인코더(src/proto)를 고쳤으면 굽기 전에 이 도구를 돌린다.
build/host가 없으면 ctest를 건너뛰고 그 사실을 실패로 센다(계약 검사를 하지 못했으므로).
코어0 RAM 검사(check_ram, 규칙 5)는 펌웨어 빌드의 링크 뒤에 돈다. 그래서 build/fw를 빌드한다(바뀐 것이 없으면 몇 초).
build/fw가 구성되어 있지 않으면 실패로 센다(시험 3 T3-0.1이 RAM 검사를 포함하므로). --no-fw는 명시적으로 건너뛴다.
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
    ("check_owners (I9·I5)", ["tools/check_owners.py", "--root", "firmware"]),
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
    ap.add_argument("--no-fw", action="store_true", help="펌웨어 빌드(코어0 RAM 검사)를 건너뛴다")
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
        fw = ROOT / "build" / "fw"
        if args.no_fw:
            print("── 펌웨어 빌드·코어0 RAM: --no-fw로 건너뜀", flush=True)
        elif not (fw / "CMakeCache.txt").exists() or not cmake:
            print("── 펌웨어 빌드·코어0 RAM: build/fw가 없다(CLAUDE.md의 펌웨어 구성 명령)", file=sys.stderr)
            failed.append("펌웨어 빌드·코어0 RAM(하지 못함)")
        elif not run("펌웨어 빌드 + 코어0 RAM 검사(링크 뒤 check_ram)", [cmake, "--build", str(fw)]):
            failed.append("펌웨어 빌드·코어0 RAM")
        if not run("pytest", [sys.executable, "-m", "pytest", "-q"]):
            failed.append("pytest")
    if failed:
        print(f"check_all: 실패 {len(failed)}개 — {', '.join(failed)}", file=sys.stderr)
        return 1
    print("check_all: 모두 통과" + (" (검사 도구만)" if args.fast else " (펌웨어 빌드·코어0 RAM 제외)" if args.no_fw else ""))
    return 0


if __name__ == "__main__":
    sys.exit(main())

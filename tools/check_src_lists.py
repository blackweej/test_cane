#!/usr/bin/env python3
"""소스 목록 검사: 호스트 빌드와 펌웨어 빌드의 소스 목록이 어긋나지 않았는가 (CLAUDE.md 규칙 5·13).

  python tools/check_src_lists.py [--root firmware]

목록이 두 곳이다: <root>/CMakeLists.txt(호스트 cane_algo, PROTO_SRC)와 <root>/cmake/fw.cmake(ALGO_SRC, PROTO_SRC, CORE0_SRC).
  A. 호스트 cane_algo와 펌웨어 ALGO_SRC가 같은 파일을 담는다. 펌웨어에만 있는 algo 파일은 호스트 빌드
     (pico-sdk 없이 컴파일되는지, 규칙 13)와 호스트 시험을 건너뛴다.
  B. <root>/algo/*.c가 모두 두 목록에 있다(목록에 없는 파일은 어디서도 빌드되지 않는다).
  C. 펌웨어 PROTO_SRC는 호스트 PROTO_SRC의 부분집합이다(호스트에서 빌드되지 않는 인코더는 기준 벡터 검사 밖이다).
  D. 목록의 파일이 실제로 있다.
  E. ram_required.txt의 함수를 정의한 파일이 CORE0_SRC에 있다(-fno-tree-loop-distribute-patterns가 걸려야 한다).
     정의를 찾지 못한 이름은 넘어간다(없는 심볼은 check_ram이 잡는다).
CMake 파일은 글자 그대로 읽는다(set(이름 …), add_library(cane_algo STATIC …), ${FW}/ 접두, ${이름} 한 단계 펼침).
위반이면 종료 코드 1.
"""
from __future__ import annotations

import argparse
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from _cli import setup_stdio  # noqa: E402
from check_includes import strip_comments  # noqa: E402

SKIP_DIRS = ("third_party", "gen", "test", "build")


def _cmake_text(path: Path) -> str:
    return re.sub(r"#[^\n]*", "", path.read_text(encoding="utf-8"))


def _tokens(body: str, sets: dict[str, list[str]]) -> list[str]:
    out = []
    for tok in body.split():
        m = re.fullmatch(r"\$\{(\w+)\}", tok)
        if m and m.group(1) in sets:
            out += sets[m.group(1)]
        else:
            out.append(re.sub(r"^\$\{\w+\}/", "", tok))
    return out


def cmake_sets(text: str) -> dict[str, list[str]]:
    sets: dict[str, list[str]] = {}
    for m in re.finditer(r"\bset\(\s*(\w+)\s+([^)]*)\)", text):
        sets[m.group(1)] = _tokens(m.group(2), sets)
    return sets


def host_algo(text: str) -> list[str] | None:
    m = re.search(r"\badd_library\(\s*cane_algo\s+STATIC\s+([^)]*)\)", text)
    return _tokens(m.group(1), {}) if m else None


def find_definition(root: Path, name: str) -> Path | None:
    pat = re.compile(r"(?:\(\s*" + re.escape(name) + r"\s*\)|\b" + re.escape(name) + r")\s*\([^;{}]*\)\s*\{")
    for d in ("algo", "src"):
        base = root / d
        if not base.exists():
            continue
        for p in sorted(base.rglob("*.c")):
            if any(s in p.relative_to(root).parts for s in SKIP_DIRS):
                continue
            if pat.search(strip_comments(p.read_text(encoding="utf-8", errors="replace"))):
                return p
    return None


def check(root: Path) -> list[str]:
    host_path, fw_path = root / "CMakeLists.txt", root / "cmake" / "fw.cmake"
    for p in (host_path, fw_path):
        if not p.exists():
            return [f"{p} 가 없다"]
    host_text, fw_text = _cmake_text(host_path), _cmake_text(fw_path)
    host_sets, fw_sets = cmake_sets(host_text), cmake_sets(fw_text)
    h_algo = host_algo(host_text)
    bad = []
    for label, val in (("CMakeLists.txt의 add_library(cane_algo STATIC …)", h_algo),
                       ("CMakeLists.txt의 set(PROTO_SRC …)", host_sets.get("PROTO_SRC")),
                       ("fw.cmake의 set(ALGO_SRC …)", fw_sets.get("ALGO_SRC")),
                       ("fw.cmake의 set(PROTO_SRC …)", fw_sets.get("PROTO_SRC")),
                       ("fw.cmake의 set(CORE0_SRC …)", fw_sets.get("CORE0_SRC"))):
        if val is None:
            bad.append(f"{label}을 찾지 못했다(목록 이름이 바뀌었으면 이 검사도 고친다)")
    if bad:
        return bad

    h, f = set(h_algo), set(fw_sets["ALGO_SRC"])
    for x in sorted(f - h):
        bad.append(f"{x}: 펌웨어 ALGO_SRC에만 있다 — 호스트 cane_algo에도 넣는다(규칙 13)")
    for x in sorted(h - f):
        bad.append(f"{x}: 호스트 cane_algo에만 있다 — fw.cmake의 ALGO_SRC에도 넣는다")
    algo_dir = root / "algo"
    disk = {f"algo/{p.name}" for p in algo_dir.glob("*.c")} if algo_dir.exists() else set()
    for x in sorted(disk - (h | f)):
        bad.append(f"{x}: 어느 목록에도 없다 — 빌드되지 않는 파일이다")
    hp = set(host_sets["PROTO_SRC"])
    for x in sorted(set(fw_sets["PROTO_SRC"]) - hp):
        bad.append(f"{x}: 펌웨어 PROTO_SRC에만 있다 — 호스트 PROTO_SRC에도 넣는다(기준 벡터 검사 대상)")
    listed = h | f | hp | set(fw_sets["PROTO_SRC"]) | set(fw_sets["CORE0_SRC"])
    for x in sorted(listed):
        if not (root / x).exists():
            bad.append(f"{x}: 목록에 있지만 파일이 없다")

    core0 = set(fw_sets["CORE0_SRC"])
    req = root / "ram_required.txt"
    if req.exists():
        for line in req.read_text(encoding="utf-8").splitlines():
            name = line.split("#")[0].strip()
            if not name:
                continue
            src = find_definition(root, name)
            if src is not None and src.relative_to(root).as_posix() not in core0:
                bad.append(f"{src.relative_to(root).as_posix()}: 코어0 함수 {name}을 정의하지만 CORE0_SRC에 없다(규칙 5)")
    return bad


def main(argv=None) -> int:
    setup_stdio()
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--root", type=Path, default=Path(__file__).resolve().parent.parent / "firmware")
    args = ap.parse_args(argv)
    if not args.root.is_dir():
        print(f"check_src_lists: --root {args.root} 가 없다", file=sys.stderr)
        return 2
    bad = check(args.root)
    for b in bad:
        print(f"check_src_lists: {b}", file=sys.stderr)
    if bad:
        return 1
    print("check_src_lists: 통과 (algo 목록 일치, proto 부분집합, 코어0 함수 파일이 CORE0_SRC에 있음)")
    return 0


if __name__ == "__main__":
    sys.exit(main())

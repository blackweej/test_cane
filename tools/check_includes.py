#!/usr/bin/env python3
"""I7 검사: F1·F2 감지 경로는 Pi·폰 상태에 의존하지 않는다 (명세 §3.5, CLAUDE.md 규칙 1).

GUARDED 파일이 FORBIDDEN 헤더를 직접 또는 다른 헤더를 거쳐 포함하면 실패(종료 코드 1).
CMake 빌드 전 단계로 연결되어 있어 위반이면 빌드가 실패한다.
헤더는 --root 아래에서 파일 이름으로 찾는다. 찾지 못한 포함(시스템·SDK 헤더)은 따라가지 않는다.
헤더 없이 extern 선언으로 부르는 것도 막는다: GUARDED 파일과 그 파일이 포함한 헤더 안에 금지 모듈 이름으로
시작하는 식별자(pi_power_…, ble_svc_…, f1_nav_…, f3_coord_…)가 있으면 실패한다. 모듈 함수는 모듈 이름을
앞에 붙인다는 이 저장소의 이름 규칙에 기댄 검사라, 다른 이름으로 감싼 호출은 잡지 못한다(코드 검토 몫).
GUARDED 파일이 아직 없으면 그 이름을 "아직 없음"으로 따로 적는다(이름이 바뀌어 검사가 비는 것을 보이게).
전원은 예외다(5 V 버스 공유): I17로 막는다. 이 검사는 헤더만 본다.
"""
from __future__ import annotations

import argparse
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from _cli import setup_stdio  # noqa: E402

# dist_pipe.c·f1_alarm.c·f2_detect.c·theta_ctr.c: F1·F2 감지 판정 algo(f4_pipe·f2_pipe가 부른다, 세션 1)
GUARDED = ("f4_pipe.c", "f2_pipe.c", "tof_cols.c", "us_seq.c", "dist_usu.c", "dist_pipe.c", "f1_alarm.c",
           "f2_detect.c", "theta_ctr.c")
FORBIDDEN = ("pi_power.h", "ble_svc.h", "f1_nav.h", "f3_coord.h")
SKIP_DIRS = ("third_party", "build")

INCLUDE_RE = re.compile(r'^\s*#\s*include\s*[<"]([^>"]+)[>"]', re.M)
FORBIDDEN_ID_RE = re.compile(r"\b(?:" + "|".join(Path(h).stem for h in FORBIDDEN) + r")_\w+")


def strip_comments(src: str) -> str:
    src = re.sub(r"/\*.*?\*/", lambda m: "\n" * m.group(0).count("\n"), src, flags=re.S)
    return re.sub(r"//[^\n]*", "", src)


def index_files(root: Path) -> dict[str, list[Path]]:
    idx: dict[str, list[Path]] = {}
    for p in root.rglob("*"):
        # 상대 경로로 본다: 저장소가 build·third_party라는 폴더 아래에 있어도 검사가 비지 않게
        if p.is_file() and p.suffix in (".c", ".h") and not any(d in p.relative_to(root).parts for d in SKIP_DIRS):
            idx.setdefault(p.name, []).append(p)
    return idx


def includes_of(path: Path) -> list[str]:
    return INCLUDE_RE.findall(strip_comments(path.read_text(encoding="utf-8", errors="replace")))


def forbidden_ids(path: Path) -> list[str]:
    """금지 모듈 이름으로 시작하는 식별자(포함문·문자열 밖)."""
    text = strip_comments(path.read_text(encoding="utf-8", errors="replace"))
    text = INCLUDE_RE.sub("", text)
    text = re.sub(r'"(?:\\.|[^"\\])*"', '""', text)
    return sorted(set(FORBIDDEN_ID_RE.findall(text)))


def find_violations(root: Path):
    idx = index_files(root)
    violations = []
    checked = []
    for g in GUARDED:
        for start in idx.get(g, []):
            checked.append(start)
            seen = set()
            stack = [(start, [start.name])]
            while stack:
                cur, chain = stack.pop()
                for ident in forbidden_ids(cur):
                    violations.append((start, chain + [f"{ident}(헤더 없이 쓴 식별자)"]))
                for inc in includes_of(cur):
                    base = Path(inc).name
                    if base in FORBIDDEN:
                        violations.append((start, chain + [base]))
                        continue
                    for nxt in idx.get(base, []):
                        if nxt not in seen:
                            seen.add(nxt)
                            stack.append((nxt, chain + [base]))
    return checked, violations


def main(argv=None):
    setup_stdio()
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--root", type=Path, default=Path(__file__).resolve().parent.parent / "firmware")
    args = ap.parse_args(argv)
    checked, violations = find_violations(args.root)
    for start, chain in violations:
        print(f"I7 위반: {start} → {' → '.join(chain[1:])}", file=sys.stderr)
    if violations:
        return 1
    present = {p.name for p in checked}
    absent = [g for g in GUARDED if g not in present]
    print(f"check_includes: I7 통과 (검사 대상 {len(checked)}개: {', '.join(p.name for p in checked) or '없음'}"
          f"{'; 아직 없음: ' + ', '.join(absent) if absent else ''})")
    return 0


if __name__ == "__main__":
    sys.exit(main())

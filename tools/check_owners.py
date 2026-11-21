#!/usr/bin/env python3
"""소유자 검사: 액추에이터 구동(I9)과 시스템 모드 쓰기(I5)는 정해진 파일에서만 (명세 §3.5, CLAUDE.md 규칙 8·9).

  python tools/check_owners.py [--root firmware]

  I9  진동 모듈 구동 vib_gpio_play·vib_gpio_stop        → haptic_patterns.c (재생 엔진)
      재생 엔진 hp_play·hp_stop                          → out_arb.c (촉각 중재)
      포인터 서보 구동 ptr_drv_*(세션 2)                  → out_arb.c
  I5  모드 쓰기 도우미 md_apply                           → mode_mgr.c (모드는 그 파일의 static에만 있다)
정의와 선언(그 모듈 자기 파일·헤더)과 시험(test/)은 본다고 치지 않는다. 주석·문자열은 지운 뒤 본다.
기능 모듈은 arb_post·arb_f1(·arb_pointer)과 mode_mgr_event만 부른다. 위반이면 종료 코드 1.
CMake 빌드 전 단계(precheck)에 연결되어 있어 위반이면 빌드가 실패한다. 이름 규칙에 기댄 검사라 다른 이름으로 감싼
호출은 잡지 못한다(코드 검토 몫, check_includes와 같은 한계).
"""
from __future__ import annotations

import argparse
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from _cli import setup_stdio  # noqa: E402
from check_includes import strip_comments  # noqa: E402

SKIP_DIRS = ("third_party", "build", "gen", "test")
# (규칙, 호출 정규식, 부를 수 있는 파일, 정의·선언 파일)
RULES = (
    ("I9 진동 구동", re.compile(r"\bvib_gpio_(?:play|stop)\s*\("), {"haptic_patterns.c"}, {"vib_gpio.c", "vib_gpio.h"}),
    ("I9 재생 엔진", re.compile(r"\bhp_(?:play|stop)\s*\("), {"out_arb.c"}, {"haptic_patterns.c", "haptic_patterns.h"}),
    ("I9 포인터 구동", re.compile(r"\bptr_drv_\w+\s*\("), {"out_arb.c"}, {"ptr_drv.c", "ptr_drv.h"}),
    ("I5 모드 쓰기", re.compile(r"\bmd_apply\s*\("), {"mode_mgr.c"}, {"mode_rules.c", "mode_rules.h"}),
)


def scan(root: Path) -> list[str]:
    bad = []
    for p in sorted(root.rglob("*")):
        if not p.is_file() or p.suffix not in (".c", ".h"):
            continue
        if any(d in p.relative_to(root).parts for d in SKIP_DIRS):
            continue
        text = strip_comments(p.read_text(encoding="utf-8", errors="replace"))
        text = re.sub(r'"(?:\\.|[^"\\])*"', '""', text)
        for name, rx, allowed, owner in RULES:
            if p.name in allowed or p.name in owner:
                continue
            for m in rx.finditer(text):
                line = text.count("\n", 0, m.start()) + 1
                bad.append(f"{p.relative_to(root)}:{line}: {name}: {m.group(0).rstrip('(').strip()} "
                           f"(부를 수 있는 곳: {', '.join(sorted(allowed))})")
    return bad


def main(argv=None) -> int:
    setup_stdio()
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--root", default="firmware", type=Path)
    a = ap.parse_args(argv)
    if not a.root.is_dir():
        print(f"check_owners: 폴더가 없다: {a.root}", file=sys.stderr)
        return 2
    bad = scan(a.root)
    if bad:
        print("check_owners: 위반")
        for b in bad:
            print("  " + b)
        return 1
    print("check_owners: I9(구동은 out_arb·haptic_patterns 안에서만)·I5(모드 쓰기는 mode_mgr 안에서만) 통과")
    return 0


if __name__ == "__main__":
    sys.exit(main())

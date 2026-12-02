#!/usr/bin/env python3
"""I13 검사: 두 초음파 트리거 핀(GP10, GP4 — registry v22까지는 GP28)과 DEN(GP11)은 us_seq PIO만 쓴다 (명세 §3.5, CLAUDE.md 규칙 17).

  python tools/check_pins.py [--root firmware]

핀 번호는 레지스트리 생성 상수로만 쓸 수 있으므로(규칙 2), 그 상수 이름이 us_seq 밖에 나오면 실패(종료 코드 1).
허용: core1/us_seq.c(PIO 설정), drv/us_seq.pio. 생성 파일(gen)·서드파티·시험은 보지 않는다.
숫자 리터럴로 핀을 쓰는 것은 규칙 2 위반이라 이 검사가 잡지 못한다(코드 검토 몫).
CMake 빌드 전 단계(precheck)에 연결되어 있어 위반이면 빌드가 실패한다.

레지스트리 핀 배치도 본다(생성 헤더의 *_GPIO 상수):
  - GP23–25, GP29는 Pico 2 W에서 무선 칩(CYW43439)이 쓴다. 어떤 키도 이 핀을 가리키면 안 된다(사용자 확인 2026-11-03).
  - 한 GPIO를 두 키가 가리키면 안 된다. 같은 신호를 두 곳에 적은 별칭(ALIASES)만 예외다.
"""
from __future__ import annotations

import argparse
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from _cli import setup_stdio  # noqa: E402
from check_includes import strip_comments  # noqa: E402

OWNED = ("P_US_PINS_IO", "P_US_PINS_DEN", "P_USU_PINS_TRIG")
OWNER_FILES = ("us_seq.c", "us_seq.pio")
SKIP_DIRS = ("third_party", "build", "gen", "test")
TOKEN_RE = re.compile(r"\b(" + "|".join(OWNED) + r")\w*")
GPIO_RE = re.compile(r"^#define\s+(P_\w+)_GPIO\s+(\d+)\s*$", re.M)
WIRELESS_GPIO = (23, 24, 25, 29)
# 같은 신호를 두 키로 적은 것: 진동 게이트 GP27 (VIB.PIN, PWR.PINS.vib)
ALIASES = ({"P_VIB_PIN", "P_PWR_PINS_VIB"},)


def scan(root: Path) -> list[str]:
    bad = []
    for p in sorted(root.rglob("*")):
        if not p.is_file() or p.suffix not in (".c", ".h", ".pio"):
            continue
        rel = p.relative_to(root)
        if any(d in rel.parts for d in SKIP_DIRS) or p.name in OWNER_FILES:
            continue
        text = strip_comments(p.read_text(encoding="utf-8", errors="replace"))
        for m in TOKEN_RE.finditer(text):
            line = text.count("\n", 0, m.start()) + 1
            bad.append(f"{rel.as_posix()}:{line}: {m.group(0)} — 트리거·DEN 핀은 us_seq만 쓴다(I13)")
    return bad


def scan_registry_pins(params_h: Path) -> list[str]:
    bad = []
    by_pin: dict[int, set[str]] = {}
    for name, pin in GPIO_RE.findall(params_h.read_text(encoding="utf-8")):
        by_pin.setdefault(int(pin), set()).add(name)
    for pin, names in sorted(by_pin.items()):
        if pin in WIRELESS_GPIO:
            bad.append(f"GP{pin}: {sorted(names)} — 무선 칩 핀(GP23–25, GP29)은 쓰지 않는다")
        if len(names) > 1 and not any(names == a for a in ALIASES):
            bad.append(f"GP{pin}: {sorted(names)} — 한 핀을 여러 키가 가리킨다")
    return bad


def main(argv=None) -> int:
    setup_stdio()
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--root", type=Path, default=Path(__file__).resolve().parent.parent / "firmware")
    ap.add_argument("--params-h", type=Path, help="생성 헤더(기본: <root>/src/gen/params.h)")
    args = ap.parse_args(argv)
    if not args.root.is_dir():
        print(f"check_pins: --root {args.root} 가 없다", file=sys.stderr)
        return 2
    bad = scan(args.root)
    ph = args.params_h or args.root / "src" / "gen" / "params.h"
    if ph.exists():
        bad += scan_registry_pins(ph)
    for b in bad:
        print(f"check_pins: {b}", file=sys.stderr)
    if bad:
        return 1
    print("check_pins: I13 통과, 레지스트리 핀 배치 통과(무선 칩 핀 없음, 겹침 없음)")
    return 0


if __name__ == "__main__":
    sys.exit(main())

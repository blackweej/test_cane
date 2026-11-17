#!/usr/bin/env python3
"""코어0 RAM 검사 (명세 §3.1 "코어0 SRAM 규칙", CLAUDE.md 규칙 5).

  python tools/check_ram.py <맵 파일> <ram_required.txt> [--elf <elf>] [--objdump <arm-none-eabi-objdump>]

1. ram_required.txt의 함수(한 줄에 하나, # 주석)가 맵에서 RAM 구간에 있어야 한다.
   RAM 구간은 맵의 "Memory Configuration" 표에서 RAM_REGIONS 이름으로 읽는다(주소를 코드에 쓰지 않는다).
   이름 출처: pico-sdk 2.3.1 src/rp2350/pico_platform/script_include/default_locations.ld
   (RAM_ORIGIN_DEFAULT, SCRATCH_X_ORIGIN_DEFAULT, SCRATCH_Y_ORIGIN_DEFAULT)와 memmap_default.ld의 MEMORY 이름.
2. --elf를 주면 objdump 디스어셈블리로 호출(bl, blx, b.w 꼬리 호출)을 따라가, 불리는 함수도 모두 RAM에
   있어야 한다. 링커 veneer(*_veneer)는 .word 대상 주소로 따라간다. 레지스터 간접 호출(blx rN)은 따라갈 수
   없어 경고로 남긴다.
맵에 없는 함수는 실패다(인라인되었거나 링크되지 않음: 목록의 함수는 __noinline이어야 한다).
"""
from __future__ import annotations

import argparse
import re
import shutil
import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from _cli import setup_stdio  # noqa: E402

RAM_REGIONS = ("RAM", "SCRATCH_X", "SCRATCH_Y")

REGION_RE = re.compile(r"^(\S+)\s+0x([0-9a-fA-F]+)\s+0x([0-9a-fA-F]+)")
SYMBOL_RE = re.compile(r"^\s+0x([0-9a-fA-F]+)\s+([A-Za-z_][\w.$]*)\s*$")
FUNC_RE = re.compile(r"^([0-9a-fA-F]+) <([^>]+)>:\s*$")
CALL_RE = re.compile(r"\t(bl|blx|b\.w|b)(?:\.[nw])?\s+([0-9a-fA-F]+)\s+<([^>+]+)(\+0x[0-9a-fA-F]+)?>")
INDIRECT_RE = re.compile(r"\t(blx|bx)\s+(r\d+|ip|lr)\b")
WORD_RE = re.compile(r"\.word\s+0x([0-9a-fA-F]+)")


def parse_map(text: str):
    regions = {}
    symbols = {}
    lines = text.splitlines()
    i = 0
    while i < len(lines) and not lines[i].startswith("Memory Configuration"):
        i += 1
    i += 1
    while i < len(lines) and not lines[i].startswith("Linker script and memory map"):
        m = REGION_RE.match(lines[i])
        if m and m.group(1) not in ("Name",):
            regions[m.group(1)] = (int(m.group(2), 16), int(m.group(3), 16))
        i += 1
    for line in lines[i:]:
        m = SYMBOL_RE.match(line)
        if m:
            symbols.setdefault(m.group(2), int(m.group(1), 16))
    return regions, symbols


def in_ram(addr: int, regions: dict) -> bool:
    for name in RAM_REGIONS:
        if name in regions:
            org, ln = regions[name]
            if org <= addr < org + ln:
                return True
    return False


def parse_objdump(text: str):
    """함수 이름 → (주소, 호출 대상 이름 집합, veneer 대상 주소들, 간접 호출 수)"""
    funcs = {}
    cur = None
    for line in text.splitlines():
        m = FUNC_RE.match(line)
        if m:
            cur = m.group(2)
            funcs[cur] = [int(m.group(1), 16), set(), [], 0]
            continue
        if cur is None:
            continue
        c = CALL_RE.search(line)
        if c and c.group(3) != cur:
            funcs[cur][1].add(c.group(3))
        w = WORD_RE.search(line)
        if w and cur.endswith("_veneer"):
            funcs[cur][2].append(int(w.group(1), 16) & ~1)
        if INDIRECT_RE.search(line) and not re.search(r"\tbx\s+lr\b", line):
            funcs[cur][3] += 1
    return funcs


def check(map_text, required, objdump_text=None):
    regions, symbols = parse_map(map_text)
    errors, warnings, ok = [], [], []
    if not any(r in regions for r in RAM_REGIONS):
        errors.append(f"맵에 RAM 구간({', '.join(RAM_REGIONS)})이 없다")
        return ok, errors, warnings
    funcs = parse_objdump(objdump_text) if objdump_text else None
    by_addr = {v[0] & ~1: k for k, v in (funcs or {}).items()}

    for name in required:
        if name not in symbols:
            errors.append(f"{name}: 맵에 없음(인라인되었거나 링크되지 않음 — __noinline 필요)")
            continue
        if not in_ram(symbols[name], regions):
            errors.append(f"{name}: 0x{symbols[name]:08x} 가 RAM 구간 밖")
            continue
        if funcs is None:
            ok.append(name)
            continue
        if name not in funcs:
            errors.append(f"{name}: 디스어셈블리에 없음")
            continue
        bad = False
        seen = {name}
        stack = [(name, [name])]
        while stack:
            f, chain = stack.pop()
            addr, callees, veneer_targets, indirect = funcs[f]
            if indirect:
                warnings.append(f"{' → '.join(chain)}: 간접 호출 {indirect}개는 따라가지 못했다")
            nexts = list(callees) + [by_addr.get(a, f"0x{a:08x}") for a in veneer_targets]
            for cal in nexts:
                if cal in seen:
                    continue
                seen.add(cal)
                if cal.startswith("0x"):
                    a = int(cal, 16)
                elif cal in funcs:
                    a = funcs[cal][0]
                else:
                    a = symbols.get(cal)
                if a is None:
                    errors.append(f"{' → '.join(chain + [cal])}: 주소를 모른다")
                    bad = True
                    continue
                if not in_ram(a & ~1, regions) and not cal.endswith("_veneer"):
                    errors.append(f"{' → '.join(chain + [cal])}: 0x{a:08x} 가 RAM 밖(플래시 함수 호출)")
                    bad = True
                    continue
                if cal in funcs:
                    stack.append((cal, chain + [cal]))
        if not bad:
            ok.append(name)
    return ok, errors, warnings


def read_required(path: Path):
    out = []
    for line in path.read_text(encoding="utf-8").splitlines():
        s = line.split("#", 1)[0].strip()
        if s:
            out.append(s)
    return out


def main(argv=None):
    setup_stdio()
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("map", type=Path)
    ap.add_argument("required", type=Path)
    ap.add_argument("--elf", type=Path)
    ap.add_argument("--objdump", default=shutil.which("arm-none-eabi-objdump") or "arm-none-eabi-objdump")
    ap.add_argument("--objdump-text", type=Path, help="(시험용) 미리 만든 objdump -d 출력")
    args = ap.parse_args(argv)

    required = read_required(args.required)
    od = None
    if args.objdump_text:
        od = args.objdump_text.read_text(encoding="utf-8")
    elif args.elf:
        r = subprocess.run([args.objdump, "-d", "--no-show-raw-insn", str(args.elf)], capture_output=True, text=True)
        if r.returncode != 0:
            print(f"check_ram: objdump 실패: {r.stderr.strip()}", file=sys.stderr)
            return 2
        od = r.stdout
    ok, errors, warnings = check(args.map.read_text(encoding="utf-8", errors="replace"), required, od)
    for w in warnings:
        print(f"check_ram: 경고: {w}", file=sys.stderr)
    for e in errors:
        print(f"check_ram: {e}", file=sys.stderr)
    if errors:
        return 1
    print(f"check_ram: 통과 ({len(ok)}개{', 호출 추적 포함' if od else ''})")
    return 0


if __name__ == "__main__":
    sys.exit(main())

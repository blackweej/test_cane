#!/usr/bin/env python3
"""수학 함수 사용 검사 (명세 §3.4, CLAUDE.md 규칙 5·13).

  A. firmware/algo, firmware/src 안에서 libm 초월 함수(sin, cos, atan2, acos, exp, log, pow …와 f·l 변형)를
     부르지 않는다. 삼각함수는 algo/mathx를 쓴다.
  B. mx_acosf / mx_asinf로 벡터 사이 각이나 쿼터니언 회전각을 구하지 않는다(작은 각을 못 가린다).
     인자에 내적(dot, ·) 또는 쿼터니언 w 성분(.w, ->w, q[0], _w)이 보이면 위반으로 본다.
     mx_vec_angle, mx_quat_angle을 쓴다. 이 판정은 문자열 패턴이라 휴리스틱이다.

시험 코드(firmware/test)와 서드파티는 보지 않는다. 위반이면 종료 코드 1.
"""
from __future__ import annotations

import argparse
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from _cli import setup_stdio  # noqa: E402
from check_includes import strip_comments  # noqa: E402

SCAN_DIRS = ("algo", "src")
SKIP_DIRS = ("third_party", "test", "gen")

LIBM = ("sin", "cos", "tan", "asin", "acos", "atan", "atan2", "sinh", "cosh", "tanh", "exp", "exp2", "expm1",
        "log", "log2", "log10", "log1p", "pow", "fmod", "hypot", "cbrt")
LIBM_RE = re.compile(r"(?<![\w.>])(" + "|".join(LIBM) + r")[fl]?\s*\(")
ARC_RE = re.compile(r"\bmx_(acos|asin)f\s*\(")
ANGLE_ARG_RE = re.compile(r"dot|·|\.w\b|->w\b|\bq\w*\[0\]|_w\b|\bw\b|\bq\w*w\b", re.I)


def strip_strings(src: str) -> str:
    return re.sub(r'"(?:\\.|[^"\\])*"', '""', src)


def call_arg(src: str, open_idx: int) -> str:
    depth, i = 0, open_idx
    while i < len(src):
        if src[i] == "(":
            depth += 1
        elif src[i] == ")":
            depth -= 1
            if depth == 0:
                return src[open_idx + 1:i]
        i += 1
    return src[open_idx + 1:]


def scan_file(path: Path):
    text = strip_strings(strip_comments(path.read_text(encoding="utf-8", errors="replace")))
    findings = []
    for m in LIBM_RE.finditer(text):
        line = text.count("\n", 0, m.start()) + 1
        findings.append((path, line, f"libm {m.group(0).rstrip('(').strip()} 호출 — algo/mathx를 쓴다(§3.4)"))
    for m in ARC_RE.finditer(text):
        arg = call_arg(text, m.end() - 1)
        if ANGLE_ARG_RE.search(arg):
            line = text.count("\n", 0, m.start()) + 1
            findings.append((path, line, f"mx_{m.group(1)}f({arg.strip()}) — 벡터·쿼터니언 각은 "
                                         f"mx_vec_angle / mx_quat_angle(§3.4)"))
    return findings


def scan(root: Path):
    files, findings = [], []
    for d in SCAN_DIRS:
        base = root / d
        if not base.exists():
            continue
        for p in sorted(base.rglob("*")):
            if p.is_file() and p.suffix in (".c", ".h") and not any(s in p.relative_to(root).parts for s in SKIP_DIRS):
                files.append(p)
                findings += scan_file(p)
    return files, findings


def main(argv=None):
    setup_stdio()
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--root", type=Path, default=Path(__file__).resolve().parent.parent / "firmware")
    args = ap.parse_args(argv)
    files, findings = scan(args.root)
    for path, line, msg in findings:
        print(f"{path}:{line}: {msg}", file=sys.stderr)
    if findings:
        return 1
    print(f"check_math_usage: 통과 (파일 {len(files)}개)")
    return 0


if __name__ == "__main__":
    sys.exit(main())

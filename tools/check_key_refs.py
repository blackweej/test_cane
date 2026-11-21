#!/usr/bin/env python3
"""키 참조 검사: 코드와 문서가 부르는 파라미터 키가 실제로 있는가 (CLAUDE.md 규칙 2·3·18).

  python tools/check_key_refs.py [--root .]

  A. C(firmware/algo, src, test): P_ 로 시작하는 토큰이 생성 헤더 firmware/src/gen/params.h에 #define으로 있어야 한다.
     `#if P_<이름> == …`는 정의되지 않은 이름을 조용히 0으로 읽으므로 컴파일러가 잡지 못한다. 그래서 따로 본다.
     _PROVISIONAL·_MISSING 표시는 #ifdef로 묻는 것이라, 바탕 상수(또는 그 표시)가 있으면 된다.
     값이 null인 키는 <이름>_MISSING만 정의되므로, 그 표시가 있으면 바탕 이름 P_<이름>도 레지스트리 키로 본다
     (#ifdef P_<이름>_MISSING … #else P_<이름> #endif 꼴, 규칙 3).
  B. Python(host, tools, pi): P.<이름>, params.<이름> 속성이 생성 host/cane_log/params.py의 Params에 있어야 한다.
     없는 키를 일부러 부르는 시험(규칙 3의 AttributeError)은 그 줄에 `key-ref: missing-ok` 주석을 단다.
  C. 문서(CLAUDE.md, docs/*.md): 백틱 안의 `GROUP.KEY`(대문자.대문자) 이름이 params/registry.yaml의 키(또는 키.하위)나
     params/f2_nosing_params.yaml의 키여야 한다. 키를 지우거나 이름을 바꾼 뒤 문서가 옛 이름을 부르면 실패한다.
     지운 키를 기록으로 적을 때는 백틱 없이 쓴다.
생성 파일·서드파티·빌드 폴더는 보지 않는다. 위반이면 종료 코드 1.
"""
from __future__ import annotations

import argparse
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from _cli import setup_stdio  # noqa: E402
from check_includes import strip_comments  # noqa: E402
from yaml12 import load_file  # noqa: E402

SKIP = ("third_party", "build", "gen", "__pycache__", ".venv", "fixtures")
C_TOKEN = re.compile(r"\bP_[A-Z0-9_]+\b")
C_DEFINE = re.compile(r"^#define\s+(P_[A-Z0-9_]+)\b", re.M)
PY_TOKEN = re.compile(r"\b(?:P|params)\.([A-Z][A-Z0-9_]+)\b")
PY_ATTR = re.compile(r"^\s{4}([A-Z][A-Z0-9_]+)\s*:", re.M)
DOC_TOKEN = re.compile(r"`([A-Z][A-Z0-9]*\.[A-Z][A-Z0-9_]*(?:\.[A-Za-z_][A-Za-z0-9_]*)?)`")


def _files(root: Path, dirs, suffixes):
    for d in dirs:
        base = root / d
        if not base.exists():
            continue
        for p in sorted(base.rglob("*")):
            if p.is_file() and p.suffix in suffixes and not any(s in p.relative_to(root).parts for s in SKIP):
                yield p


def check(root: Path) -> list[str]:
    bad = []
    hdr = root / "firmware" / "src" / "gen" / "params.h"
    defined = set(C_DEFINE.findall(hdr.read_text(encoding="utf-8")))
    for p in _files(root, ("firmware/algo", "firmware/src", "firmware/test"), (".c", ".h", ".pio")):
        text = strip_comments(p.read_text(encoding="utf-8", errors="replace"))
        for m in C_TOKEN.finditer(text):
            name = m.group(0)
            base = re.sub(r"_(PROVISIONAL|MISSING)$", "", name)
            # 값이 null인 키(규칙 3)는 헤더에 <이름>_MISSING만 나온다. 그 키도 레지스트리에 있으므로 #ifndef … #else 쪽에서
            # 바탕 이름을 불러도 된다(값이 생기면 그 이름으로 정의된다)
            # 단위 변형(_SI, _US)도 같다: 값이 null이면 바탕 키의 _MISSING만 있고, 값이 생기면 그 변형이 정의된다
            unit_base = re.sub(r"_(SI|US)$", "", name)
            if name not in defined and name + "_MISSING" not in defined and unit_base + "_MISSING" not in defined and (
                    base == name or (base not in defined and base + "_MISSING" not in defined)):
                bad.append(f"{p.relative_to(root).as_posix()}:{text.count(chr(10), 0, m.start()) + 1}: "
                           f"{m.group(0)} — params.h에 없음")

    pyp = root / "host" / "cane_log" / "params.py"
    attrs = set(PY_ATTR.findall(pyp.read_text(encoding="utf-8")))
    for p in _files(root, ("host", "tools", "pi"), (".py",)):
        if p == pyp:
            continue
        text = p.read_text(encoding="utf-8", errors="replace")
        for m in PY_TOKEN.finditer(text):
            line = text[text.rfind(chr(10), 0, m.start()) + 1:text.find(chr(10), m.start())]
            if m.group(1) not in attrs and "key-ref: missing-ok" not in line:
                bad.append(f"{p.relative_to(root).as_posix()}:{text.count(chr(10), 0, m.start()) + 1}: "
                           f"{m.group(0)} — cane_log.params에 없음")

    keys = set()
    reg = load_file(root / "params" / "registry.yaml")["keys"]
    for key, e in reg.items():
        keys.add(key)
        for src in (e.get("v"), e.get("prov")):
            if isinstance(src, dict):
                keys.update(f"{key}.{s}" for s in src)
    for key, e in load_file(root / "params" / "f2_nosing_params.yaml")["keys"].items():
        keys.add(key)
        if isinstance(e, dict) and isinstance(e.get("v"), dict):
            keys.update(f"{key}.{s}" for s in e["v"])
    docs = [root / "CLAUDE.md"] + sorted((root / "docs").glob("*.md"))
    for p in docs:
        if not p.exists():
            continue
        text = p.read_text(encoding="utf-8", errors="replace")
        for m in DOC_TOKEN.finditer(text):
            name = m.group(1)
            if name not in keys:
                bad.append(f"{p.relative_to(root).as_posix()}:{text.count(chr(10), 0, m.start()) + 1}: "
                           f"`{name}` — 레지스트리·노징 파라미터에 없는 키")
    return bad


def main(argv=None) -> int:
    setup_stdio()
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--root", type=Path, default=Path(__file__).resolve().parent.parent)
    a = ap.parse_args(argv)
    if not a.root.is_dir():
        print(f"check_key_refs: --root {a.root} 가 없다", file=sys.stderr)
        return 2
    bad = check(a.root)
    for b in bad:
        print(f"check_key_refs: {b}", file=sys.stderr)
    if bad:
        return 1
    print("check_key_refs: 통과 (C 생성 상수, Python params 속성, 문서 키)")
    return 0


if __name__ == "__main__":
    sys.exit(main())

#!/usr/bin/env python3
"""f2_nosing_params.yaml 완전성과 Pi 코드의 숫자 리터럴 검사 (명세 §11, §12.1, I16).

  1. 모든 키에 v(null 금지, 맵이면 하위 값도), unit, status가 있고 status는 meta.status_codes 안이다.
  2. pi/ 코드가 문자열로 부르는 키("NOS.GATE_X" 등)가 파일에 있다.
  3. pi/ 코드(시험 파일 제외)에 조정값 숫자 리터럴이 없다. 허용: 0, 1, −1(인덱스),
     2는 `x ** 2`, `x / 2` 형태(오른쪽 피연산자)만. 그 밖의 배수(3σ의 3 등)는 조정값이라 yaml로 보낸다.
     불리언은 숫자로 보지 않는다.
  4. `mirror: registry`인 키(CAP.SEQ 등, Pico와 Pi가 함께 쓰는 촬영 값)는 params/registry.yaml의 같은 키와 값이 같다
     (2026-11-17 사용자 결정: Pi는 이 파일 하나만 읽고, 두 파일이 어긋나면 이 검사가 막는다).

S5의 Pi 로더(pi/f2meas/params.py)는 validate_params()를 import해서 같은 검사를 쓴다.
종료 코드 0 통과, 1 위반.
"""
from __future__ import annotations

import argparse
import ast
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from _cli import setup_stdio  # noqa: E402
from yaml12 import load_file  # noqa: E402

ROOT = Path(__file__).resolve().parent.parent
DEFAULT_PARAMS = ROOT / "params" / "f2_nosing_params.yaml"
DEFAULT_PI = ROOT / "pi"
DEFAULT_REGISTRY = ROOT / "params" / "registry.yaml"
KEY_REF_RE = re.compile(r"^(NOS|CAM|CAP)\.[A-Z0-9_]+(?:\.[a-z_][a-z0-9_]*)?$")


def validate_params(doc) -> list[str]:
    errs = []
    if not isinstance(doc, dict) or "meta" not in doc or "keys" not in doc:
        return ["meta와 keys가 있어야 한다"]
    meta = doc["meta"]
    if not isinstance(meta.get("params_version"), int):
        errs.append("meta.params_version이 정수가 아니다")
    codes = meta.get("status_codes") or []
    keys = doc["keys"]
    if not isinstance(keys, dict) or not keys:
        return errs + ["keys가 비었다"]
    for k, e in keys.items():
        if not isinstance(e, dict):
            errs.append(f"{k}: 맵이 아니다")
            continue
        if "v" not in e or e["v"] is None:
            errs.append(f"{k}: v가 null이다(값을 지어내 채우지 않는다)")
        elif isinstance(e["v"], dict):
            for s, sv in e["v"].items():
                if not isinstance(s, str):
                    errs.append(f"{k}: 하위 키 {s!r}가 문자열이 아니다")
                if sv is None:
                    errs.append(f"{k}.{s}: 값이 null이다")
        if not e.get("unit"):
            errs.append(f"{k}: unit이 없다")
        if not e.get("status"):
            errs.append(f"{k}: status가 없다")
        elif codes and e["status"] not in codes:
            errs.append(f"{k}: status {e['status']!r}가 status_codes에 없다")
    return errs


def check_mirrors(doc, registry) -> list[str]:
    """mirror: registry 키의 값이 레지스트리 값과 같은지. 단위도 같아야 한다."""
    errs = []
    reg = (registry or {}).get("keys", {})
    for k, e in doc.get("keys", {}).items():
        if not isinstance(e, dict) or e.get("mirror") is None:
            continue
        if e["mirror"] != "registry":
            errs.append(f"{k}: mirror {e['mirror']!r}는 알 수 없는 출처다")
        elif k not in reg:
            errs.append(f"{k}: registry.yaml에 같은 키가 없다")
        elif reg[k].get("v") != e.get("v") or reg[k].get("unit") != e.get("unit"):
            errs.append(f"{k}: registry.yaml 값 {reg[k].get('v')!r} {reg[k].get('unit')}과 다르다 "
                        f"({e.get('v')!r} {e.get('unit')})")
    return errs


def load_params(path=DEFAULT_PARAMS):
    """검사를 통과한 문서를 돌려준다. 실패하면 ValueError(서비스는 시작하지 않는다, I16)."""
    doc = load_file(path)
    errs = validate_params(doc)
    if errs:
        raise ValueError("; ".join(errs))
    return doc


def _is_test(p: Path) -> bool:
    return p.name.startswith("test_") or "tests" in p.parts


def scan_literals(tree: ast.AST):
    allowed_ids = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.UnaryOp) and isinstance(node.op, ast.USub) and isinstance(node.operand, ast.Constant):
            if node.operand.value == 1 and not isinstance(node.operand.value, bool):
                allowed_ids.add(id(node.operand))
        if isinstance(node, ast.BinOp) and isinstance(node.op, (ast.Pow, ast.Div)) and \
                isinstance(node.right, ast.Constant) and node.right.value == 2 and \
                not isinstance(node.right.value, bool):
            allowed_ids.add(id(node.right))
    bad = []
    for node in ast.walk(tree):
        if isinstance(node, ast.Constant) and isinstance(node.value, (int, float, complex)) and \
                not isinstance(node.value, bool):
            if node.value in (0, 1) or id(node) in allowed_ids:
                continue
            bad.append((node.lineno, node.value))
    return bad


def scan_key_refs(tree: ast.AST):
    refs = []
    for node in ast.walk(tree):
        if isinstance(node, ast.Constant) and isinstance(node.value, str) and KEY_REF_RE.match(node.value):
            refs.append((node.lineno, node.value))
    return refs


def check_pi(pi_root: Path, keys: dict) -> tuple[int, list[str]]:
    errs = []
    files = [p for p in sorted(pi_root.rglob("*.py")) if not _is_test(p.relative_to(pi_root))] \
        if pi_root.exists() else []
    for p in files:
        tree = ast.parse(p.read_text(encoding="utf-8"), filename=str(p))
        for line, val in scan_literals(tree):
            errs.append(f"{p}:{line}: 숫자 리터럴 {val!r} — 조정값은 f2_nosing_params.yaml에서 읽는다(I16)")
        for line, ref in scan_key_refs(tree):
            parts = ref.split(".")
            key = ".".join(parts[:2])
            if key not in keys:
                errs.append(f"{p}:{line}: 키 {ref!r}가 f2_nosing_params.yaml에 없다")
            elif len(parts) == 3 and not (isinstance(keys[key].get("v"), dict) and parts[2] in keys[key]["v"]):
                errs.append(f"{p}:{line}: 하위 키 {ref!r}가 없다")
    return len(files), errs


def main(argv=None):
    setup_stdio()
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--params", type=Path, default=DEFAULT_PARAMS)
    ap.add_argument("--pi-root", type=Path, default=DEFAULT_PI)
    ap.add_argument("--registry", type=Path, default=DEFAULT_REGISTRY)
    args = ap.parse_args(argv)
    doc = load_file(args.params)
    errs = validate_params(doc)
    if not errs:
        errs = check_mirrors(doc, load_file(args.registry))
    keys = doc.get("keys", {}) if isinstance(doc, dict) else {}
    nfiles, pi_errs = check_pi(args.pi_root, keys)
    for e in errs + pi_errs:
        print(f"check_nosing_params: {e}", file=sys.stderr)
    if errs or pi_errs:
        return 1
    print(f"check_nosing_params: 통과 (키 {len(keys)}개, params_version {doc['meta']['params_version']}, "
          f"pi/ 파이썬 {nfiles}개)")
    return 0


if __name__ == "__main__":
    sys.exit(main())

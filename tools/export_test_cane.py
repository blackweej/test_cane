#!/usr/bin/env python3
"""시험 저장소 test_cane을 원본에서 다시 만든다.

  python tools/export_test_cane.py --dest C:/dev/test_cane --release s3-2026-11-22 [--check]

- 원본의 git 추적 파일(작업 폴더가 깨끗해야 한다: 옮긴 커밋을 EXPORT_SOURCE.txt에 적는다)에서 EXCLUDE를 뺀 것을 --dest에 복사한다.
- --dest의 기존 파일은 .git과 submissions/(시험 결과, 시험한 PC가 올린 것)만 남기고 지운다.
- README.md는 docs/test_cane/README.md의 {{SRC_COMMIT}}·{{DATE}}·{{RELEASE}}·{{REG_VER}}를 채워 쓴다.
- --check면 --dest에서 gen_params --check와 pytest를 돌린다(옮긴 것만으로 시험이 도는지).
커밋·푸시·릴리스는 이 도구가 하지 않는다(사람이 확인한 뒤).
"""
from __future__ import annotations

import argparse
import datetime
import os
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
EXCLUDE_FILES = {"CLAUDE.md", "firmware/CLAUDE.md", "host/CLAUDE.md", "firmware/src/proto/CLAUDE.md",
                 "docs/firmware_spec.md", "docs/dev_sessions.md",
                 "docs/code_guide.md", "docs/repo_layout.md", "docs/formula_map.md"}
EXCLUDE_PREFIX = ("results/", "docs/test_cane/")
KEEP_IN_DEST = {".git", "submissions"}
GITIGNORE_EXTRA = """
# test_cane: 시험한 PC의 기록·결과(올릴 것은 tools/pack_results.py가 submissions/로 묶는다)
results/
"""


def git(*args, cwd=ROOT) -> str:
    return subprocess.run(["git", *args], cwd=cwd, capture_output=True, text=True, encoding="utf-8", check=True).stdout


def files() -> list[str]:
    out = []
    for f in git("ls-files", "-z").split("\0"):
        if not f or f in EXCLUDE_FILES or f.startswith(EXCLUDE_PREFIX):
            continue
        out.append(f)
    return out


def registry_version() -> int:
    for line in (ROOT / "params" / "registry.yaml").read_text(encoding="utf-8").splitlines():
        if line.strip().startswith("registry_version:"):
            return int(line.split(":", 1)[1])
    raise SystemExit("registry_version을 찾지 못했다")


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--dest", type=Path, required=True)
    ap.add_argument("--release", required=True, help="README가 가리키는 펌웨어 릴리스 태그")
    ap.add_argument("--check", action="store_true")
    ap.add_argument("--allow-dirty", action="store_true", help="작업 폴더가 깨끗하지 않아도(시험용)")
    a = ap.parse_args(argv)
    dest = a.dest.resolve()
    if not (dest / ".git").exists():
        print(f"export_test_cane: {dest}가 git 저장소가 아니다(test_cane을 먼저 clone)", file=sys.stderr)
        return 2
    if git("status", "--porcelain").strip() and not a.allow_dirty:
        print("export_test_cane: 원본 작업 폴더가 깨끗하지 않다(먼저 커밋)", file=sys.stderr)
        return 2
    commit = git("rev-parse", "--short", "HEAD").strip()
    for p in dest.iterdir():
        if p.name in KEEP_IN_DEST:
            continue
        shutil.rmtree(p) if p.is_dir() else p.unlink()
    fl = files()
    for f in fl:
        src, dst = ROOT / f, dest / f
        dst.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(src, dst)
    readme = (ROOT / "docs" / "test_cane" / "README.md").read_text(encoding="utf-8")
    today = datetime.date.today().isoformat()
    readme = (readme.replace("{{SRC_COMMIT}}", commit).replace("{{DATE}}", today).replace("{{RELEASE}}", a.release)
              .replace("{{REG_VER}}", str(registry_version())))
    (dest / "README.md").write_text(readme, encoding="utf-8")
    gi = (ROOT / ".gitignore").read_text(encoding="utf-8").rstrip("\n") + "\n" + GITIGNORE_EXTRA
    (dest / ".gitignore").write_text(gi, encoding="utf-8")
    (dest / "submissions").mkdir(exist_ok=True)
    keep = dest / "submissions" / ".gitkeep"
    if not any((dest / "submissions").iterdir()):
        keep.write_text("", encoding="utf-8")
    (dest / "EXPORT_SOURCE.txt").write_text(
        f"원본 커밋 {commit} (브랜치 {git('rev-parse', '--abbrev-ref', 'HEAD').strip()}), {today}\n"
        f"펌웨어 릴리스 {a.release}, 레지스트리 v{registry_version()}\n"
        f"뺀 것: {', '.join(sorted(EXCLUDE_FILES))}, {', '.join(EXCLUDE_PREFIX)}\n"
        f"파일 {len(fl)}개\n", encoding="utf-8")
    print(f"export_test_cane: {len(fl)}개 파일 → {dest} (원본 {commit})")
    if a.check:
        env = dict(os.environ, PYTHONUTF8="1")
        for cmd in ([sys.executable, "tools/gen_params.py", "--check"], [sys.executable, "-m", "pytest", "-q"]):
            r = subprocess.run(cmd, cwd=dest, env=env)
            if r.returncode != 0:
                print(f"export_test_cane: {' '.join(cmd[1:])} 실패", file=sys.stderr)
                return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())

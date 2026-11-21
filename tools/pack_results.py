#!/usr/bin/env python3
"""시험 결과를 submissions/<이름>/로 묶는다 (test_cane README §5). 시험한 PC에서 돌린다.

  python tools/pack_results.py --name 2026-11-25_bench1 [--manifest data/s1/manifest.json …] [--extra 파일 …]
                               [--notes "한 줄 메모"] [--upload]

만드는 것(submissions/<이름>/):
  report.md, report.json     매니페스트의 기록으로 돌린 시험 1·2 리포트(s1.report --test all)
  manifests/                 쓴 매니페스트 원본
  LOGS.md                    기록마다 크기·SHA-256과 어디에 있는지(logs/ 또는 릴리스 results-<이름>)
  logs/                      작은 기록(SMALL_MAX 이하) 그대로
  extra/                     --extra로 준 파일(pisim 출력, truth.json, f3acc.json, 앱 기록, 사진 …)
  NOTES.md                   시험자가 채우는 틀(이미 있으면 그대로 둔다)
큰 기록은 build/submissions/<이름>_logs.zip으로 묶는다(git에 넣지 않는다). --upload면 gh로 릴리스 results-<이름>에 올린다.
종료 코드 0 = 묶음, 2 = 입력 오류. 리포트의 PASS/FAIL과 무관하다(FAIL이어도 올린다).
"""
from __future__ import annotations

import argparse
import datetime
import hashlib
import json
import re
import shutil
import subprocess
import sys
import zipfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "host"))
sys.path.insert(0, str(Path(__file__).resolve().parent))

SMALL_MAX = 25 * 1024 * 1024    # 25 MB: GitHub의 파일 한도(100 MB)보다 넉넉히 작게
NAME_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_.-]{2,80}$")
CHUNK = 1 << 20

NOTES_TEMPLATE = """# 시험 메모 — {name}

- 날짜·장소:
- 시험한 사람:
- PC(OS, Python 버전):
- 펌웨어 릴리스(예: s3-2026-11-22, cane_fw.uf2 / cane_fw_replay.uf2):
- 배선·장착(센서, 포인터, Pi, USB-UART 어댑터):
- 기록마다 한 일과 시각(예: "S1_…bin 120 s 손으로 축을 막음", "pisim --mode no_result"):
- 계기로 잰 값(전압, 전류, 토크, 시간 …):
- 이상했던 것, 질문:

메모: {notes}
"""


def sha256(p: Path) -> str:
    h = hashlib.sha256()
    with p.open("rb") as f:
        for b in iter(lambda: f.read(CHUNK), b""):
            h.update(b)
    return h.hexdigest()


def load_manifest(p: Path) -> list[dict]:
    doc = json.loads(p.read_text(encoding="utf-8"))
    return doc.get("logs", [])


def run_report(manifests: list[Path], out: Path) -> int:
    """여러 매니페스트를 하나로 합쳐 s1.report --test all. 반환: 리포트 종료 코드(판정 결과, 묶기와 무관)"""
    from s1 import report
    tmp = out / "_manifest_all.json"
    entries = []
    for m in manifests:
        for e in load_manifest(m):
            e = dict(e)
            e["file"] = str((m.parent / e["file"]).resolve())
            entries.append(e)
    tmp.write_text(json.dumps({"logs": entries}, ensure_ascii=False, indent=1), encoding="utf-8")
    try:
        return report.main(["--manifest", str(tmp), "--out", str(out / "report.md"), "--test", "all"])
    finally:
        tmp.unlink(missing_ok=True)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--name", required=True, help="결과 이름(영문·숫자·_.-, 예: 2026-11-25_bench1)")
    ap.add_argument("--manifest", action="append", type=Path, help="기록 매니페스트(기본 data/s1/manifest.json)")
    ap.add_argument("--extra", nargs="*", type=Path, default=[])
    ap.add_argument("--notes", default="")
    ap.add_argument("--upload", action="store_true", help="큰 기록 zip을 gh로 릴리스 results-<이름>에 올린다")
    ap.add_argument("--no-report", action="store_true", help="리포트를 만들지 않는다(기록이 없는 측정만 올릴 때)")
    ap.add_argument("--root", type=Path, default=ROOT, help=argparse.SUPPRESS)   # 시험용: submissions/·build/를 둘 곳
    a = ap.parse_args(argv)
    base = a.root
    if not NAME_RE.match(a.name):
        print("pack_results: --name은 영문·숫자·_.-로 3–81자", file=sys.stderr)
        return 2
    manifests = a.manifest or ([ROOT / "data" / "s1" / "manifest.json"] if (ROOT / "data" / "s1" / "manifest.json").exists()
                               else [])
    for m in manifests:
        if not m.exists():
            print(f"pack_results: 매니페스트 {m}가 없다", file=sys.stderr)
            return 2
    for x in a.extra:
        if not x.exists():
            print(f"pack_results: --extra {x}가 없다", file=sys.stderr)
            return 2
    out = base / "submissions" / a.name
    (out / "manifests").mkdir(parents=True, exist_ok=True)
    big, rows = [], []
    for i, m in enumerate(manifests):
        shutil.copy2(m, out / "manifests" / f"{i}_{m.parent.name}_{m.name}")
        for e in load_manifest(m):
            p = m.parent / e["file"]
            if not p.exists():
                rows.append((e["file"], None, None, "없음(매니페스트에만 있다)"))
                continue
            size = p.stat().st_size
            digest = sha256(p)
            if size <= SMALL_MAX:
                (out / "logs").mkdir(exist_ok=True)
                shutil.copy2(p, out / "logs" / p.name)
                where = f"logs/{p.name}"
            else:
                big.append(p)
                where = f"릴리스 results-{a.name}의 {a.name}_logs.zip"
            rows.append((e["file"], size, digest, where))
    if a.extra:
        (out / "extra").mkdir(exist_ok=True)
        for x in a.extra:
            (shutil.copytree if x.is_dir() else shutil.copy2)(x, out / "extra" / x.name)
    rc = None
    if manifests and not a.no_report:
        rc = run_report(manifests, out)
    zip_path = None
    if big:
        zdir = base / "build" / "submissions"
        zdir.mkdir(parents=True, exist_ok=True)
        zip_path = zdir / f"{a.name}_logs.zip"
        with zipfile.ZipFile(zip_path, "w", zipfile.ZIP_DEFLATED) as z:
            for p in big:
                z.write(p, p.name)
    uploaded = False
    if zip_path and a.upload:
        tag = f"results-{a.name}"
        r = subprocess.run(["gh", "release", "create", tag, str(zip_path), "--title", tag,
                            "--notes", f"시험 결과 {a.name}의 큰 기록(submissions/{a.name}/LOGS.md)"],
                           cwd=base, capture_output=True, text=True, encoding="utf-8")
        uploaded = r.returncode == 0
        if not uploaded:
            print(f"pack_results: gh 업로드 실패: {r.stderr.strip()}", file=sys.stderr)
    lines = [f"# 기록 — {a.name}", "", f"묶은 때 {datetime.datetime.now().isoformat(timespec='seconds')}", "",
             "| 기록 | 크기 B | SHA-256 | 있는 곳 |", "| --- | --- | --- | --- |"]
    lines += [f"| {f} | {s if s is not None else '—'} | {d or '—'} | {w} |" for f, s, d, w in rows]
    if zip_path:
        lines += ["", f"큰 기록 zip: `{zip_path.relative_to(base).as_posix()}` "
                  + ("(릴리스에 올림)" if uploaded else
                     f"— **할 일**: GitHub Releases → Draft a new release, 태그 `results-{a.name}`, 이 zip을 올린다")]
    (out / "LOGS.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    notes = out / "NOTES.md"
    if not notes.exists():
        notes.write_text(NOTES_TEMPLATE.format(name=a.name, notes=a.notes), encoding="utf-8")
    print(f"pack_results: {out.relative_to(base).as_posix()} — 기록 {len(rows)}개(작은 것 {len(rows) - len(big)}, 큰 것 {len(big)})"
          + (f", 리포트 종료 코드 {rc}" if rc is not None else ""))
    print("다음: NOTES.md를 채우고")
    print(f"  git add submissions/{a.name} && git commit -m \"시험 결과: {a.name}\" && git push")
    if zip_path and not uploaded:
        print(f"  그리고 {zip_path.relative_to(base).as_posix()}를 릴리스 results-{a.name}에 올린다(LOGS.md)")
    return 0


if __name__ == "__main__":
    sys.exit(main())

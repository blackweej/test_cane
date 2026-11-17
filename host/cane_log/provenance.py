"""결과물 출처 기록: 어떤 커밋·레지스트리로 만든 결과인지 결과 폴더에 남긴다.

합성 실험(host/ref, host/f2sim)이 결과 폴더에 provenance.json을 쓴다. 결과 JSON의 배치는 바꾸지 않는다.
registry_*는 생성 파일(cane_log/params.py)이 만들어질 때의 레지스트리다. 실험이 Params를 주입해 값을 바꿨다면
그 내용은 이 파일에 없다(실험의 인자·코드가 정한다).
같은 폴더에 여러 번 쓰면(diag_v3의 단계별 실행) 이름이 다른 항목은 남기고 같은 이름만 덮어쓴다.
"""
from __future__ import annotations

import json
import subprocess
from datetime import datetime, timezone
from pathlib import Path

from .params import REGISTRY_SHA256, REGISTRY_VERSION

ROOT = Path(__file__).resolve().parent.parent.parent
FILE_NAME = "provenance.json"


def _git(*args: str) -> str | None:
    try:
        r = subprocess.run(["git", *args], cwd=ROOT, capture_output=True, text=True, encoding="utf-8", errors="replace")
    except OSError:
        return None
    return r.stdout.strip() if r.returncode == 0 else None


def provenance(tool: str, args: dict | None = None, extra: dict | None = None) -> dict:
    status = _git("status", "--porcelain")
    return {
        "tool": tool,
        "args": {k: (str(v) if isinstance(v, Path) else v) for k, v in (args or {}).items()},
        "created_utc": datetime.now(timezone.utc).isoformat(timespec="seconds"),
        "git_commit": _git("rev-parse", "HEAD"),
        "git_dirty": None if status is None else bool(status),
        "registry_version": REGISTRY_VERSION,
        "registry_sha256": REGISTRY_SHA256,
        **(extra or {}),
    }


def write_provenance(out_dir: Path, tool: str, args: dict | None = None, extra: dict | None = None,
                     name: str | None = None) -> Path:
    """out_dir/provenance.json의 `name`(기본: tool) 항목을 쓴다."""
    path = Path(out_dir) / FILE_NAME
    doc = {}
    if path.exists():
        try:
            doc = json.loads(path.read_text(encoding="utf-8"))
        except ValueError:
            doc = {}
    doc[name or tool] = provenance(tool, args, extra)
    path.write_text(json.dumps(doc, ensure_ascii=False, indent=1, default=str), encoding="utf-8")
    return path

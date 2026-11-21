"""측정 원본 기록 (명세 §11 record.py). 선행, 실기 미검증.

한 측정 = 폴더 하나: 노출마다 Y 채널 PNG(무손실 8비트) + meta.json.
meta.json에는 노출 순서, 카메라, 시각, 노출·이득, 파라미터 파일 버전, calib_id, 자세 출처를 적는다.
서비스가 생기면 CAPTURE_REQ·POSES·RESULT도 같은 meta.json에 더한다. 최근 CAP.KEEP_N회만 남기는 일은 서비스 몫이다.
같은 원본 + 같은 파라미터 파일 버전이면 같은 결과가 나와야 한다(최종 v3 §1.1).
"""
from __future__ import annotations

import json
from dataclasses import dataclass, field
from pathlib import Path

import cv2
import numpy as np

FORMAT = 1
META = "meta.json"


@dataclass(frozen=True)
class Frame:
    """노출 하나. name은 CAP.SEQ의 이름(A1, B, A2), camera는 "U"(위) 또는 "L"(아래)."""
    name: str
    camera: str
    image: np.ndarray           # Y 채널, uint8, (h, w)
    meta: dict = field(default_factory=dict)


def save(folder, frames, info: dict) -> Path:
    """frames를 folder에 쓴다. 폴더가 이미 있고 비어 있지 않으면 덮어쓰지 않고 FileExistsError."""
    out = Path(folder)
    if out.exists() and any(out.iterdir()):
        raise FileExistsError(f"{out}가 비어 있지 않다")
    out.mkdir(parents=True, exist_ok=True)
    entries = []
    for f in frames:
        img = np.asarray(f.image)
        if img.dtype != np.uint8 or img.ndim != 1 + 1:
            raise ValueError(f"{f.name}: Y 채널 uint8 2차원 배열이어야 한다")
        name = f"{f.name}.png"
        ok, buf = cv2.imencode(".png", img)     # cv2.imwrite는 Windows의 한글 경로를 열지 못한다
        if not ok:
            raise OSError(f"{out / name}를 인코딩하지 못했다")
        (out / name).write_bytes(buf.tobytes())
        entries.append({"name": f.name, "camera": f.camera, "file": name, **f.meta})
    doc = {"format": FORMAT, **info, "frames": entries}
    (out / META).write_text(json.dumps(doc, ensure_ascii=False, indent=1), encoding="utf-8")
    return out


def load(folder) -> tuple[list, dict]:
    """save의 역. 돌려주는 값 (Frame 목록(노출 순서), frames를 뺀 meta)."""
    src = Path(folder)
    doc = json.loads((src / META).read_text(encoding="utf-8"))
    if doc.get("format") != FORMAT:
        raise ValueError(f"{src}: 알 수 없는 형식 {doc.get('format')!r}")
    frames = []
    for e in doc.pop("frames"):
        img = cv2.imdecode(np.fromfile(src / e["file"], dtype=np.uint8), cv2.IMREAD_UNCHANGED)
        if img is None:
            raise OSError(f"{src / e['file']}를 읽지 못했다")
        meta = {k: v for k, v in e.items() if k not in ("name", "camera", "file")}
        frames.append(Frame(e["name"], e["camera"], img, meta))
    return frames, doc


def by_name(frames) -> dict:
    return {f.name: f for f in frames}

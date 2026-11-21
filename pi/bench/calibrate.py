"""체커보드 보정 → calib.json (명세 §11 calib.py의 입력). PC·Pi 공용. 선행, 실기 미검증.

  python pi/bench/calibrate.py --boards data/f2real/calib_boards --floor data/f2real/calib_floor \
      --cols 9 --rows 6 --square-mm 25 --calib-id 1 --out data/f2real/calib.json

--boards: shoot.py로 찍은 측정 원본. 지그는 그대로 두고 보드를 여러 자세로 옮겨 가며 찍는다(보드는 한 측정 동안 멈춰 있어야
    한다. A1과 B가 차례로 찍히기 때문이다). 위(A1·A2)·아래(B) 카메라마다 cv2.calibrateCamera로 내부·왜곡,
    A1과 B 모두에서 보드가 보인 측정으로 cv2.stereoCalibrate(내부 고정) → R_LU, T_LU (X_L = R_LU X_U + T_LU, m).
--floor: 보드를 바닥에 평평하게 눕히고 위 카메라로 찍은 측정 원본. solvePnP로 보드 법선 → 위 카메라 좌표의 중력 방향.
    여러 장의 평균과, 각 장이 평균에서 벗어난 최대 각도를 함께 적는다.
코너 검출은 cv2.findChessboardCornersSB(서브픽셀 정밀도, 별도 정밀화 없음). --cols·--rows는 안쪽 코너 수.
공통 모드 공분산은 내지 않는다(식이 명세에 없다).
"""
from __future__ import annotations

import argparse
import datetime
import json
import math
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from f2meas import params as fparams  # noqa: E402
from f2meas import record  # noqa: E402
from bench.run_set import find_records  # noqa: E402


def board_points(cols: int, rows: int, square: float) -> np.ndarray:
    xx, yy = np.meshgrid(np.arange(cols, dtype=np.float32), np.arange(rows, dtype=np.float32))
    return np.column_stack([xx.ravel(), yy.ravel(), np.zeros(cols * rows, dtype=np.float32)]) * np.float32(square)


def corners(img, cols: int, rows: int):
    ok, c = cv2.findChessboardCornersSB(img, (cols, rows))
    return c if ok else None


def collect(root: Path, cols: int, rows: int):
    """측정마다 {이름: 코너 또는 None}과 영상 크기."""
    out, size = [], None
    for rec in find_records(root):
        frames, _ = record.load(rec)
        found = {}
        for f in frames:
            found[f.name] = (f.camera, corners(f.image, cols, rows))
            size = (f.image.shape[1], f.image.shape[0])
        out.append((rec, found))
    return out, size


def calib_one(obj, pts, size):
    rms, k, dist, _, _ = cv2.calibrateCamera([obj] * len(pts), pts, size, None, None)
    return rms, k, dist


def gravity_from_floor(obj, pts, k, dist):
    """보드 법선(보드 z축)을 카메라 좌표로. 카메라에서 보드로 가는 쪽(아래)을 중력으로 고른다."""
    gs = []
    for p in pts:
        ok, rvec, tvec = cv2.solvePnP(obj, p, k, dist)
        if not ok:
            continue
        n = cv2.Rodrigues(rvec)[0][:, -1]
        gs.append(n if float(n @ tvec.ravel()) > 0 else -n)
    if not gs:
        raise SystemExit("바닥 보드를 하나도 풀지 못했다")
    m = np.mean(gs, axis=0)
    m = m / np.linalg.norm(m)
    spread = max(math.degrees(math.acos(min(float(g @ m), 1.0))) for g in gs)
    return m, spread, len(gs)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--boards", type=Path, required=True)
    ap.add_argument("--floor", type=Path, required=True)
    ap.add_argument("--cols", type=int, required=True)
    ap.add_argument("--rows", type=int, required=True)
    ap.add_argument("--square-mm", type=float, required=True)
    ap.add_argument("--calib-id", type=int, required=True)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--params", type=Path, default=fparams.DEFAULT_PATH)
    args = ap.parse_args(argv)
    prm = fparams.load(args.params)
    obj = board_points(args.cols, args.rows, args.square_mm * prm.unit("mm"))

    recs, size = collect(args.boards, args.cols, args.rows)
    pts = {"U": [], "L": []}
    pairs_u, pairs_l = [], []
    for _, found in recs:
        for cam, c in found.values():
            if c is not None:
                pts[cam].append(c)
        if found.get("A1", (None, None))[1] is not None and found.get("B", (None, None))[1] is not None:
            pairs_u.append(found["A1"][1])
            pairs_l.append(found["B"][1])
    if not pairs_u:
        raise SystemExit("위·아래 모두에서 보드가 보인 측정이 없다")
    rms_u, k_u, d_u = calib_one(obj, pts["U"], size)
    rms_l, k_l, d_l = calib_one(obj, pts["L"], size)
    rms_s, _, _, _, _, r, t, _, _ = cv2.stereoCalibrate([obj] * len(pairs_u), pairs_u, pairs_l, k_u, d_u, k_l, d_l, size,
                                                       flags=cv2.CALIB_FIX_INTRINSIC)
    floor_recs, _ = collect(args.floor, args.cols, args.rows)
    floor_pts = [found["A1"][1] for _, found in floor_recs if found.get("A1", (None, None))[1] is not None]
    g, spread, n_floor = gravity_from_floor(obj, floor_pts, k_u, d_u)

    doc = {
        "calib_id": args.calib_id,
        "created": datetime.datetime.now().isoformat(timespec="seconds"),
        "params_version": prm.version,
        "board": {"cols": args.cols, "rows": args.rows, "square_mm": args.square_mm},
        "image_size": list(size),
        "upper": {"K": k_u.tolist(), "dist": d_u.ravel().tolist(), "rms_px": rms_u, "n": len(pts["U"])},
        "lower": {"K": k_l.tolist(), "dist": d_l.ravel().tolist(), "rms_px": rms_l, "n": len(pts["L"])},
        "R_LU": r.tolist(), "T_LU": t.ravel().tolist(), "stereo_rms_px": rms_s, "stereo_n": len(pairs_u),
        "gravity_u": g.tolist(), "gravity_source": "floor_board", "gravity_n": n_floor, "gravity_spread_deg": spread,
    }
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(doc, indent=1), encoding="utf-8")
    base = float(np.linalg.norm(t))
    print(f"위 RMS {rms_u:.3f} px ({len(pts['U'])}장), 아래 RMS {rms_l:.3f} px ({len(pts['L'])}장), "
          f"스테레오 RMS {rms_s:.3f} px ({len(pairs_u)}쌍)")
    print(f"기저선 {base:.4f} m (CAM.BASELINE {prm.si('CAM.BASELINE'):.3f} m), "
          f"중력 {n_floor}장 최대 벗어남 {spread:.2f}°")
    print(f"→ {args.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())

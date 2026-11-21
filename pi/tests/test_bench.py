"""벤치 도구(pi/bench): 합성 계단 영상을 측정 원본으로 저장해 run_set으로 끝까지 돌린다. 선행, 실기 미검증.

합성 영상은 test_nosing_image의 단순 렌더링(절반 해상도)이다. 실측 영상 폴더에 쓰기 전에, 같은 선과 단높이가 나오는지 본다.
"""
import json
import math

import cv2
import numpy as np
import pytest

from bench import calibrate, run_set
from f2meas import calib as fcalib
from f2meas import params as fparams
from f2meas import record
from test_nosing_image import CAM_L, CAM_U, INTR, R_L, R_U, pair_images

PRM = fparams.load()
RISES = [0.17, 0.19, 0.17, 0.17, 0.17, 0.17]


def _to_u8(img):
    return np.clip(np.rint(img), 0, 255).astype(np.uint8)


def _write_record(folder, rises, dist=0.9, psi=0.0, seed=0):
    _, _, iu, il = pair_images(dist, rises, psi, seed)
    iu2 = pair_images(dist, rises, psi, seed + 7)[2]      # A2: 같은 장면, 다른 잡음
    frames = [record.Frame("A1", "U", _to_u8(iu)), record.Frame("B", "L", _to_u8(il)),
              record.Frame("A2", "U", _to_u8(iu2))]
    record.save(folder, frames, {"seq": "A1-B-A2", "info": {"h_u_m": PRM.si("CAM.H_U"), "stair": "syn"}})


def _calib_file(path):
    k = [[INTR.f_px, 0.0, INTR.cx], [0.0, INTR.f_px, INTR.cy], [0.0, 0.0, 1.0]]
    c_l = np.array([0.0, 0.0, CAM_L.z0 - CAM_U.z0])
    doc = {"calib_id": 7, "upper": {"K": k, "dist": [0.0] * 5}, "lower": {"K": k, "dist": [0.0] * 5},
           "R_LU": (R_L.T @ R_U).tolist(), "T_LU": (-R_L.T @ c_l).tolist(),
           "gravity_u": (R_U.T @ np.array([0.0, 0.0, -1.0])).tolist()}
    path.write_text(json.dumps(doc), encoding="utf-8")
    return path


def test_calib_file_reproduces_synthetic_rotations(tmp_path):
    c = fcalib.load(_calib_file(tmp_path / "calib.json"))
    ru, rl = c.rotations()
    assert ru == pytest.approx(R_U, abs=1e-12) and rl == pytest.approx(R_L, abs=1e-12)


def test_image_stage(tmp_path):
    _write_record(tmp_path / "set" / "s0" / "000", RISES)
    out = tmp_path / "r.jsonl"
    assert run_set.main(["--set", str(tmp_path / "set"), "--stage", "image", "--out", str(out)]) == 0
    doc = json.loads(out.read_text(encoding="utf-8").splitlines()[0])
    assert doc["record"] == "s0/000" and set(doc["frames"]) == {"A1", "B", "A2"}
    a1 = doc["frames"]["A1"]
    assert abs(a1["psi"]) <= PRM.si("NOS.PSI_STEP") and len(a1["lines"]) >= 1 + 1
    assert doc["motion"] and max(abs(m["dbeta"]) for m in doc["motion"]) < math.radians(0.02)


def test_full_stage_recovers_risers(tmp_path):
    _write_record(tmp_path / "set" / "s0" / "000", RISES)
    out = tmp_path / "r.jsonl"
    argv = ["--set", str(tmp_path / "set"), "--stage", "full", "--calib", str(_calib_file(tmp_path / "c.json")),
            "--floor-sigma-mm", "5", "--out", str(out)]
    assert run_set.main(argv) == 0
    doc = json.loads(out.read_text(encoding="utf-8").splitlines()[0])
    assert doc["status"] == "OK" and doc["calib_id"] == 7 and doc["h_u_source"] == "info"
    h = [s["h"] for s in doc["steps"]]
    assert len(h) >= 1 + 1
    assert h == pytest.approx(RISES[:len(h)], abs=0.005)        # 셋째가 아닌 둘째 단 19 mm도 살아남는다(I14)
    assert doc["cam_l"]["z0"] == pytest.approx(CAM_L.z0) and doc["cam_l"]["x0"] == pytest.approx(0.0, abs=1e-12)
    assert doc["timing"]["total_ms"] > 0


def test_full_stage_needs_calib(tmp_path):
    with pytest.raises(SystemExit):
        run_set.main(["--set", str(tmp_path), "--stage", "full", "--out", str(tmp_path / "r.jsonl")])


def test_floor_gravity_from_projected_board():
    """바닥 보드를 알려진 자세에서 투영한 코너로 중력을 복원한다."""
    obj = calibrate.board_points(9, 6, 0.025)
    k = np.array([[1357.0, 0, 819.5], [0, 1357.0, 615.5], [0, 0, 1]])
    tilt = math.radians(45)
    g_true = np.array([0.0, math.cos(tilt), math.sin(tilt)])
    r_cw = fcalib.world_from_gravity(g_true).T          # 세계 → 카메라
    pts = []
    for shift in ((0.0, 1.4), (0.2, 1.2), (-0.3, 1.6)):
        board_w = np.column_stack([obj[:, 0] + shift[0], obj[:, 1] + shift[1], np.full(len(obj), -1.17)])
        cam = board_w @ r_cw.T
        pts.append(cv2.projectPoints(cam, np.zeros(3), np.zeros(3), k, None)[0].astype(np.float32))
    g, spread, n = calibrate.gravity_from_floor(obj, pts, k, None)
    assert n == len(pts) and spread < 0.01
    assert g == pytest.approx(g_true, abs=1e-4)

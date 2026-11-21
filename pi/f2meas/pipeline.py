"""F2 측정 계산 한 번 (명세 §11 나–라): 영상 단계 → 대응·구조 단계 → 단별 출력. pi/bench/run_set.py(지그 시험)와
pi/f2meas/service.py(Pico 연동)가 같은 함수를 쓴다. 선행, 실기 미검증.

지그 경로: 보정 파일의 중력·내부·외부 파라미터, 바닥은 위 카메라 높이 h_u(z = 0 기준, Floor FLOOR_IMU, σ = floor_sigma).
  상승(s = +1)만 푼다(하강 계단은 실험에서 뺐다, 10-31). 광도 항(호모그래피 변환이 아직 없다)은 0,
  공통 모드 공분산(식이 명세에 없다)은 0, A1–A2 평균(§11 나 4, 문턱 없음)은 하지 않고 A1 선만 쓴다. MOTION 판정도 없다(Δβ만 남긴다).
[임시: 세션 3] 서비스도 이 경로를 쓴다. Pico가 보낸 g_B·m_B·POSES를 쓰려면 카메라↔몸체 외부 파라미터가 보정 파일에 있어야 한다.
"""
from __future__ import annotations

import math
import time

import numpy as np

from . import record
from .calib import Intrinsics
from .nosing import detect_edges, find_lines, make_view, motion_pairs, point_betas, stair_direction, vote_psi
from .riser import FLOOR_IMU, NOSING, steps
from .stereo import E_Z, Camera, Floor, section_ex, solve

FWD = np.array([0.0, 1.0, 0.0])
ZERO_COV = ((0.0, 0.0), (0.0, 0.0))
ASCENT = 1


def _ms(prm, t0: int) -> float:
    return (time.perf_counter_ns() - t0) * prm.unit("ns") / prm.unit("ms")


def line_doc(c) -> dict:
    return {"beta": c.line.beta, "sigma": c.line.sigma, "lo": c.line.lo, "hi": c.line.hi,
            "polarity": c.polarity, "band": c.band}


def dup_pairs(cands, intr: Intrinsics, prm) -> int:
    """β가 비닝 픽셀 하나에 해당하는 각도보다 가까운 이웃 후보 쌍의 수([미결] 2의 발생 집계용)."""
    tol = math.atan(prm.raw("NOS.BINNING") / intr.f_px)
    b = sorted(c.line.beta for c in cands)
    return int(np.count_nonzero(np.diff(b) < tol)) if len(b) > 1 else 0


def _lines(img, intr, r_c, d, prm, timing, name):
    t = time.perf_counter_ns()
    v = make_view(detect_edges(img, prm), intr, r_c)
    timing[f"{name}_edges_ms"] = _ms(prm, t)
    t = time.perf_counter_ns()
    cands = find_lines(img, v, intr, d, prm)
    timing[f"{name}_lines_ms"] = _ms(prm, t)
    return v, cands


def beta_range(intr: Intrinsics, r_c, d, shape) -> tuple[float, float]:
    """세로 시야: 영상 맨 위·맨 아래 가운데 픽셀의 단면 β. [제안] 시험의 기울기 ± VFOV/2 대신 실제 보정값에서 구한다."""
    h = shape[0]
    uv = intr.normalize(np.array([[intr.cx, 0.0], [intr.cx, h - 1.0]]))
    b = point_betas(uv, r_c, d)
    return float(b.min()), float(b.max())


def solve_full(frames, info, prm, cal, floor_sigma: float) -> dict:
    fr = record.by_name(frames)
    a1, b = fr["A1"], fr["B"]
    r_u, r_l = cal.rotations()
    timing = {}
    t = time.perf_counter_ns()
    v_u = make_view(detect_edges(a1.image, prm), cal.upper, r_u)
    v_l = make_view(detect_edges(b.image, prm), cal.lower, r_l)
    timing["edges_ms"] = _ms(prm, t)
    t = time.perf_counter_ns()
    psi, grid, score = vote_psi((v_u, v_l), FWD, prm)
    timing["vote_ms"] = _ms(prm, t)
    d = stair_direction(psi, FWD)
    t = time.perf_counter_ns()
    up = find_lines(a1.image, v_u, cal.upper, d, prm)
    low = find_lines(b.image, v_l, cal.lower, d, prm)
    timing["lines_ms"] = _ms(prm, t)
    motion = []
    if "A2" in fr:
        _, a2 = _lines(fr["A2"].image, cal.upper, r_u, d, prm, timing, "A2")
        motion = [vars(p) for p in motion_pairs([c.line for c in up], [c.line for c in a2])]

    h_u = info.get("h_u_m")
    h_src = "info" if h_u is not None else "CAM.H_U"
    h_u = float(h_u) if h_u is not None else prm.si("CAM.H_U")
    off = cal.lower_offset_world()
    cam_u = Camera(0.0, h_u, *beta_range(cal.upper, r_u, d, a1.image.shape))
    cam_l = Camera(float(off @ section_ex(d)), h_u + float(off @ E_Z), *beta_range(cal.lower, r_l, d, b.image.shape))
    t = time.perf_counter_ns()
    sol = solve([c.line for c in up], [c.line for c in low], cam_u, cam_l, ASCENT,
                Floor(0.0, FLOOR_IMU, floor_sigma), prm)
    timing["solve_ms"] = _ms(prm, t)
    st = steps(list(sol.edges), ASCENT, prm, ZERO_COV) if sol.edges else []
    return {
        "psi": psi, "psi_grid": grid.tolist(), "psi_score": score.tolist(),
        "lines_u": [line_doc(c) for c in up], "lines_l": [line_doc(c) for c in low],
        "dup_pairs_u": dup_pairs(up, cal.upper, prm), "dup_pairs_l": dup_pairs(low, cal.lower, prm),
        "cam_u": vars(cam_u), "cam_l": vars(cam_l), "h_u_source": h_src,
        "status": sol.status.name, "margin": None if math.isinf(sol.margin) else sol.margin,
        "edges": [{"x": e.point.x, "z": e.point.z, "cov_zz": e.point.cov_zz, "kind": e.kind, "gap_before": e.gap_before}
                  for e in sol.edges],
        "steps": [{"h": s.h, "w": s.w, "sigma_h": s.sigma_h, "flags": int(s.flags)} for s in st],
        "motion": motion, "timing": timing,
    }


def first_nosing_x(edges) -> float | None:
    """가장 가까운 노징의 단면 수평거리 x [m] (RESULT 첫 노징 수평거리)."""
    xs = [e["x"] for e in edges if e.get("kind") == NOSING]
    return min(xs) if xs else None

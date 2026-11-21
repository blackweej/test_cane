"""영상 단계 (명세 §11 나, 설계 v0.1 §3.4): 에지, ψ–β 투표, 선 후보, 서브픽셀 정밀화. 움직임 점검은 아직 없다.

노징인지는 여기서 정하지 않는다. MOTION·OFF_AXIS 문턱은 실측 뒤에 정한다(2026-11-05 사용자 결정).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, replace

import cv2
import numpy as np

from .calib import Intrinsics
from .params import Params
from .stereo import E_Z, Line, section_ex


@dataclass(frozen=True)
class LineFit:
    beta: float     # rad
    sigma: float    # rad, σ_β
    vp_dev: float   # rad, 제약 없는 직선 방향과 소실점 방향의 차


def subpixel_edge(profile, sigma: float, half: int) -> float | None:
    """가우시안 미분 최대점의 포물선 보간. 프로파일 가운데 기준 서브픽셀 위치, 끝에 걸리면 None."""
    x = np.arange(-half, half + 1, dtype=float)
    kernel = x * np.exp(-x ** 2 / sigma ** 2 / 2)
    g = np.abs(np.convolve(np.pad(np.asarray(profile, dtype=float), half, mode="edge"), kernel, mode="valid"))
    i = int(np.argmax(g))
    if i == 0 or i == len(g) - 1:
        return None
    a, b, c = g[i - 1], g[i], g[i + 1]
    den = a - b - b + c
    off = 0.0 if den == 0 else (a - c) / den / 2
    return i - (len(g) - 1) / 2 + off


def point_betas(uv, r_c, d):
    """에지점마다 d를 포함하는 평면의 β. 세계 광선 w의 단면 성분으로 β = atan2(−w·e_z, w·e_x)."""
    uv = np.asarray(uv, dtype=float)
    w = np.column_stack([uv, np.ones(len(uv))]) @ np.asarray(r_c, dtype=float).T
    return np.arctan2(-(w @ E_Z), w @ section_ex(d))


def tukey_beta(betas, params: Params) -> tuple[float, float]:
    """β 하나를 Tukey 가중 최소제곱으로 맞추고, 잔차 산포를 유효 표본 수로 나눠 σ_β를 낸다(v0.1 §3.4).

    척도는 중앙 절대 편차. 유효 표본 수 n_eff = (Σw)²/Σw²는 [제안]: v0.1이 식을 적지 않았다.
    """
    b = np.asarray(betas, dtype=float)
    c = params.raw("NOS.TUKEY_C")
    est = float(np.median(b))
    w = np.ones(len(b))
    for _ in range(params.raw("NOS.IRLS_MAX")):
        r = b - est
        scale = params.raw("NOS.MAD_SCALE") * float(np.median(np.abs(r)))
        if scale == 0:
            break
        u = r / (c * scale)
        w = np.where(np.abs(u) < 1, (1 - u ** 2) ** 2, 0.0)
        new = float(np.sum(w * b) / np.sum(w))
        if new == est:
            break
        est = new
    r = b - est
    spread = float(np.sum(w * r ** 2) / np.sum(w))
    n_eff = float(np.sum(w) ** 2 / np.sum(w ** 2))
    return est, math.sqrt(spread / n_eff)


def vp_deviation(uv, r_c, d) -> float:
    """제약 없이 맞춘 직선 방향과, 그 선 가운데에서 d의 소실점으로 가는 방향의 각도 차(0…π/2)."""
    uv = np.asarray(uv, dtype=float)
    m = uv.mean(axis=0)
    t = np.linalg.svd(uv - m)[-1][0]
    h = np.asarray(r_c, dtype=float).T @ np.asarray(d, dtype=float)
    v = np.array([h[0] - m[0] * h[-1], h[1] - m[1] * h[-1]])
    return math.atan2(abs(t[0] * v[1] - t[1] * v[0]), abs(t[0] * v[0] + t[1] * v[1]))


def refine_line(uv, r_c, d, params: Params) -> LineFit | None:
    """서브픽셀 에지점(정규화 좌표)에서 β, σ_β. 소실점에서 NOS.VP_TOL 넘게 벗어나면 수평선이 아니라 None."""
    dev = vp_deviation(uv, r_c, d)
    if dev > params.si("NOS.VP_TOL"):
        return None
    beta, sigma = tukey_beta(point_betas(uv, r_c, d), params)
    return LineFit(beta=beta, sigma=sigma, vp_dev=dev)


# ───────────── 에지 (§11 나 1) ─────────────


@dataclass(frozen=True)
class Edges:
    """에지 픽셀. px는 전체 해상도 좌표(N, 2), grad는 기울기(N, 2), mag는 크기(N)."""
    px: np.ndarray
    grad: np.ndarray
    mag: np.ndarray
    width: int      # 비닝 영상 폭


def detect_edges(image, params: Params) -> Edges:
    """NOS.BINNING 비닝, 가우시안 NOS.EDGE_SIGMA, 소벨, 비최대 억제, 크기 상위 NOS.EDGE_PCT 백분위."""
    b = params.raw("NOS.BINNING")
    img = cv2.resize(np.asarray(image, dtype=np.float32), None, fx=1 / b, fy=1 / b, interpolation=cv2.INTER_AREA)
    img = cv2.GaussianBlur(img, (0, 0), params.raw("NOS.EDGE_SIGMA"))
    gx, gy = cv2.Sobel(img, cv2.CV_32F, 1, 0), cv2.Sobel(img, cv2.CV_32F, 0, 1)
    mag = np.hypot(gx, gy)
    safe = np.where(mag > 0, mag, 1)
    v, u = np.indices(mag.shape, dtype=np.float32)
    ux, uy = gx / safe, gy / safe
    ahead = cv2.remap(mag, u + ux, v + uy, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
    behind = cv2.remap(mag, u - ux, v - uy, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
    peak = (mag > 0) & (mag >= ahead) & (mag >= behind)
    if not peak.any():
        return Edges(np.zeros((0, 1 + 1)), np.zeros((0, 1 + 1)), np.zeros(0), img.shape[1])
    peak &= mag >= np.percentile(mag[peak], params.raw("NOS.EDGE_PCT"))
    rows, cols = np.nonzero(peak)
    px = np.column_stack([(cols + 1 / 2) * b - 1 / 2, (rows + 1 / 2) * b - 1 / 2])
    return Edges(px, np.column_stack([gx[peak], gy[peak]]), mag[peak], img.shape[1])


# ───────────── ψ–β 투표 (§11 나 2) ─────────────


def stair_direction(psi: float, forward):
    """d(ψ): ψ = 0이면 앞쪽 forward에 수직인 수평 방향이고, ψ가 양수면 위에서 볼 때 시계방향으로 돈다(규약 §2)."""
    d0 = np.cross(np.asarray(forward, dtype=float), E_Z)
    return math.cos(psi) * d0 - math.sin(psi) * np.cross(E_Z, d0)


@dataclass(frozen=True)
class View:
    """카메라 한 대의 투표 입력."""
    edges: Edges
    uv: np.ndarray      # 정규화 좌표
    rays: np.ndarray    # 세계 광선
    r_c: np.ndarray


def make_view(edges: Edges, intr: Intrinsics, r_c) -> View:
    uv = intr.normalize(edges.px)
    r_c = np.asarray(r_c, dtype=float)
    return View(edges, uv, np.column_stack([uv, np.ones(len(uv))]) @ r_c.T, r_c)


def _voters(view: View, d, tan_tol: float):
    """이 d에서 투표하는 픽셀의 마스크. 기울기가 평면의 영상 선 방향과 NOS.VOTE_ANGLE_TOL 넘게 어긋나면 투표하지 않는다."""
    h = view.r_c.T @ d
    vx, vy = h[0] - view.uv[:, 0] * h[-1], h[1] - view.uv[:, 1] * h[-1]
    gx, gy = view.edges.grad[:, 0], view.edges.grad[:, 1]
    # 에지 방향(기울기에 수직)과 소실점 방향의 각도: 기울기와 소실점 방향의 내적이 sin, 외적이 cos이다
    return np.abs(gx * vx + gy * vy) <= tan_tol * np.abs(gx * vy - gy * vx)


def beta_histogram(view: View, d, params: Params):
    """β 히스토그램. 돌려주는 값 (H, 빈 번호 첫 값, 투표 마스크, 픽셀별 빈 번호. 빈 번호는 투표한 픽셀만 뜻이 있다)."""
    keep = _voters(view, d, math.tan(params.si("NOS.VOTE_ANGLE_TOL")))
    idx = np.zeros(len(keep), dtype=np.int64)
    if not keep.any():
        return np.zeros(1), 0, keep, idx
    rays = view.rays[keep]
    beta = np.arctan2(-(rays @ E_Z), rays @ section_ex(d))
    bins = np.floor(beta / params.si("NOS.BETA_BIN")).astype(np.int64)
    idx[keep] = bins
    first = int(bins.min())
    return np.bincount(bins - first, weights=view.edges.mag[keep]), first, keep, idx


def vote_psi(views, forward, params: Params):
    """ψ* = argmax_ψ Σ_c Σ_b H_c,ψ(b)². 돌려주는 값 (ψ*, ψ 격자, 점수).

    범위 밖 판정(OFF_AXIS)은 하지 않는다. 문턱은 실측 뒤에 정한다(2026-11-05 사용자 결정). 호출자가 점수로 판단한다.
    """
    rng, step = params.si("NOS.PSI_RANGE"), params.si("NOS.PSI_STEP")
    grid = np.arange(-round(rng / step), round(rng / step) + 1) * step
    score = np.array([sum(float(np.sum(beta_histogram(v, stair_direction(p, forward), params)[0] ** 2)) for v in views)
                      for p in grid])
    return float(grid[int(np.argmax(score))]), grid, score


# ───────────── 선 후보 (§11 나 3, v0.1 §3.4) ─────────────


@dataclass(frozen=True)
class Candidate:
    """선 후보. 노징인지는 여기서 정하지 않는다. polarity: 영상 아래쪽이 밝으면 +1. above·below: 광도 항용 밝기(표본 × half)."""
    line: Line
    polarity: int
    band: bool
    above: np.ndarray
    below: np.ndarray


def histogram_peaks(hist, gap: int) -> list:
    """봉우리(최소 간격 gap빈). 높은 것부터 고르고 가까운 것은 뺀다."""
    h = np.asarray(hist, dtype=float)
    left = np.concatenate([[-np.inf], h[:-1]])
    right = np.concatenate([h[1:], [-np.inf]])
    order = np.nonzero((h > 0) & (h >= left) & (h >= right))[0]
    kept = []
    blocked = np.zeros(len(h), dtype=bool)
    for i in order[np.argsort(-h[order], kind="stable")].tolist():
        if not blocked[i]:
            kept.append(i)
            blocked[max(i - gap + 1, 0):i + gap] = True
    return kept


def longest_run(px, gap: float):
    """지지 픽셀을 선을 따라 이어 구간을 만들고(빈틈 > gap이면 끊음) 가장 긴 구간의 픽셀 번호를 돌려준다.

    [제안] v0.1 §3.4는 구간이 여럿일 때를 적지 않았다. 좌우 범위를 하나만 넘기므로 가장 긴 구간을 쓴다.
    """
    p = np.asarray(px, dtype=float)
    t = np.linalg.svd(p - p.mean(axis=0))[-1][0]
    s = (p - p.mean(axis=0)) @ t
    order = np.argsort(s)
    breaks = np.nonzero(np.diff(s[order]) > gap)[0] + 1
    runs = np.split(order, breaks)
    return max(runs, key=lambda r: s[r].max() - s[r].min())


def sample_profiles(image, px, params: Params):
    """구간을 따라 NOS.PROFILE.step px마다 법선 ±NOS.PROFILE.half px 프로파일을 원본에서 뽑는다(법선은 영상 아래쪽).

    돌려주는 값 (중심 (N, 2), 법선, 프로파일 (N, 2·half + 1)).
    """
    step, half = params.raw("NOS.PROFILE", "step"), params.raw("NOS.PROFILE", "half")
    p = np.asarray(px, dtype=float)
    m = p.mean(axis=0)
    t = np.linalg.svd(p - m)[-1][0]
    s = (p - m) @ t
    centers = m + np.arange(s.min(), s.max(), step)[:, None] * t
    n = np.array([-t[1], t[0]])
    if n[1] < 0:
        n = -n
    off = np.arange(-half, half + 1, dtype=np.float32)
    mx = (centers[:, 0, None] + off * n[0]).astype(np.float32)
    my = (centers[:, 1, None] + off * n[1]).astype(np.float32)
    prof = cv2.remap(np.asarray(image, dtype=np.float32), mx, my, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
    return centers, n, prof


def side_range(uv, r_c, d) -> tuple[float, float]:
    """좌우 범위: d 방향 거리 ÷ 단면 거리의 최소·최대 (stereo.Line.lo, hi)."""
    uv = np.asarray(uv, dtype=float)
    w = np.column_stack([uv, np.ones(len(uv))]) @ np.asarray(r_c, dtype=float).T
    t = (w @ d) / np.hypot(w @ section_ex(d), w @ E_Z)
    return float(t.min()), float(t.max())


def _refine(image, px, intr: Intrinsics, r_c, d, params: Params) -> Candidate | None:
    half, sigma = params.raw("NOS.PROFILE", "half"), params.raw("NOS.PROFILE", "sigma")
    centers, n, prof = sample_profiles(image, px, params)
    points, rows = [], []
    for c, row in zip(centers, prof):
        off = subpixel_edge(row, sigma, half)
        if off is not None:
            points.append(c + off * n)
            rows.append(row)
    if len(points) < 1 + 1:
        return None
    uv = intr.normalize(np.array(points))
    fit = refine_line(uv, r_c, d, params)
    if fit is None:
        return None
    rows = np.array(rows)
    above, below = rows[:, :half], rows[:, half + 1:]
    lo, hi = side_range(uv, r_c, d)
    return Candidate(Line(fit.beta, fit.sigma, lo, hi), 1 if below.mean() >= above.mean() else -1, False, above, below)


def mark_bands(cands, half_rad: float) -> list:
    """극성이 반대인 두 선이 붙어 있으면 "띠" 표시. 지우지 않는다.

    [제안] 명세·v0.1이 "가까이"의 값을 적지 않았다. 프로파일 반폭(NOS.PROFILE.half)을 각도로 바꿔 쓴다. 지금 대응 단계는 이 표시를 쓰지 않는다.
    """
    out = []
    for c in cands:
        near = any(o is not c and o.polarity != c.polarity and abs(o.line.beta - c.line.beta) <= half_rad for o in cands)
        out.append(replace(c, band=near))
    return out


def find_lines(image, view: View, intr: Intrinsics, d, params: Params) -> list:
    """ψ*의 히스토그램에서 선 후보를 고르고 정밀화한다. 가까운 선부터(β 내림차순)."""
    hist, first, keep, idx = beta_histogram(view, d, params)
    gap = params.raw("NOS.PEAK_GAP")
    need = params.raw("NOS.MIN_LEN") * view.edges.width
    cands = []
    for peak in histogram_peaks(hist, gap):
        sel = keep & (np.abs(idx - (first + peak)) < gap)
        if np.count_nonzero(sel) < need:
            continue
        px = view.edges.px[sel]
        run = longest_run(px / params.raw("NOS.BINNING"), params.raw("NOS.GAP"))
        if len(run) < need:
            continue
        c = _refine(image, px[run], intr, view.r_c, d, params)
        if c is not None:
            cands.append(c)
    half_rad = math.atan(params.raw("NOS.PROFILE", "half") / intr.f_px)
    return sorted(mark_bands(cands, half_rad), key=lambda c: -c.line.beta)


@dataclass(frozen=True)
class Detection:
    psi: float
    d: np.ndarray
    upper: list
    lower: list
    psi_grid: np.ndarray
    psi_score: np.ndarray


def detect(img_u, img_l, r_u, r_l, intr_u: Intrinsics, intr_l: Intrinsics, forward, params: Params) -> Detection:
    """영상 단계 전체(위 A1, 아래 B). A1–A2 움직임 점검은 없다. 문턱을 실측 뒤에 정한다(2026-11-05 사용자 결정)."""
    v_u = make_view(detect_edges(img_u, params), intr_u, r_u)
    v_l = make_view(detect_edges(img_l, params), intr_l, r_l)
    psi, grid, score = vote_psi((v_u, v_l), forward, params)
    d = stair_direction(psi, forward)
    return Detection(psi, d, find_lines(img_u, v_u, intr_u, d, params), find_lines(img_l, v_l, intr_l, d, params),
                     grid, score)


# ───────────── 움직임 점검 자료 (§11 나 4) ─────────────


@dataclass(frozen=True)
class MotionPair:
    beta_1: float       # A1 선 β
    beta_2: float       # A2 선 β
    dbeta: float        # β_2 − β_1
    sigma: float        # √(σ_1² + σ_2²)


def motion_pairs(lines_1, lines_2) -> list:
    """A1·A2 위 카메라 선을 맞대어 Δβ를 낸다. MOTION 판정은 하지 않는다(문턱은 실측 뒤, 2026-11-05 사용자 결정).

    [제안, 2026-11-17 사용자 결정] 서로 가장 가까운 β끼리만 짝짓는다(상호 최근접). 명세는 "같은 선 β가 일치해야
    한다"고만 적었다. lines는 stereo.Line 목록. 두 노출의 R_c가 같다고 본다(벤치: 자이로 회전 보정 없음).
    """
    if not lines_1 or not lines_2:
        return []
    b1 = np.array([ln.beta for ln in lines_1])
    b2 = np.array([ln.beta for ln in lines_2])
    near_12 = np.argmin(np.abs(b1[:, None] - b2[None, :]), axis=1)
    near_21 = np.argmin(np.abs(b2[:, None] - b1[None, :]), axis=1)
    out = []
    for i, j in enumerate(near_12.tolist()):
        if near_21[j] == i:
            a, b = lines_1[i], lines_2[j]
            out.append(MotionPair(a.beta, b.beta, b.beta - a.beta, math.hypot(a.sigma, b.sigma)))
    return out

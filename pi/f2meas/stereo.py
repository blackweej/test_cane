"""F2 측정 단면 기하와 대응·구조 단계 (명세 §11 가·다, 최종 v3 §5.2.3). 광도 항의 호모그래피 변환은 아직 없다.

단면 좌표: e_z = 세계 연직 위, e_x = e_z × d. d는 노징의 수평 방향이다.
"""
from __future__ import annotations

import math
import sys
from dataclasses import dataclass

import numpy as np

from .params import Params
from .riser import FLOOR_IMU, FLOOR_LINE, NOSING, Edge, Status, few_status

E_Z = np.array([0.0, 0.0, 1.0])


def section_ex(d):
    """e_x = e_z × d (단면 앞쪽). d는 수평 단위 벡터."""
    return np.cross(E_Z, np.asarray(d, dtype=float))


@dataclass(frozen=True)
class Ray:
    """단면 위의 광선 하나. 카메라 중심 (x0, z0), 내림각 beta, 표준편차 sigma(rad)."""
    x0: float
    z0: float
    beta: float
    sigma: float


@dataclass(frozen=True)
class Point:
    """두 광선의 교점. jx, jz = (∂/∂β_U, ∂/∂β_L). 공통 모드 계산(riser)이 이 야코비안을 쓴다."""
    x: float
    z: float
    jx: tuple
    jz: tuple
    cov_xx: float
    cov_xz: float
    cov_zz: float


def line_beta(line, r_c, d) -> float:
    """(식 11-1) β = atan2(−Δz, Δx), (Δx, Δz) ∝ ±(ν·e_z, −ν·e_x), ν = R_c ℓ.

    line: 정규화 영상 좌표의 선 ℓ(동차 3-벡터). r_c: 카메라→세계 회전. 부호는 광선이 앞쪽(Δx > 0)을 향하게 고른다.
    """
    nu = np.asarray(r_c, dtype=float) @ np.asarray(line, dtype=float)
    dx = float(nu @ E_Z)
    dz = -float(nu @ section_ex(d))
    if dx < 0:
        dx, dz = -dx, -dz
    return math.atan2(-dz, dx)


def triangulate(up: Ray, low: Ray) -> Point | None:
    """(식 11-2) x = [(z_U − z_L) + x_U tan β_U − x_L tan β_L] / (tan β_U − tan β_L), z = z_U − (x − x_U) tan β_U,
    Σ_xz = J diag(σ_βU², σ_βL²) Jᵀ.

    두 광선이 평행하면 None이다.
    """
    t_u, t_l = math.tan(up.beta), math.tan(low.beta)
    den = t_u - t_l
    if den == 0:
        return None
    x = ((up.z0 - low.z0) + up.x0 * t_u - low.x0 * t_l) / den
    z = up.z0 - (x - up.x0) * t_u
    # ∂x/∂t_U = (x_U − x)/D, ∂x/∂t_L = (x − x_L)/D. ∂t/∂β = 1 + t²
    dt_u, dt_l = 1 + t_u ** 2, 1 + t_l ** 2
    dxu = (up.x0 - x) / den * dt_u
    dxl = (x - low.x0) / den * dt_l
    dzu = -dxu * t_u - (x - up.x0) * dt_u
    dzl = -dxl * t_u
    v_u, v_l = up.sigma ** 2, low.sigma ** 2
    return Point(
        x=x, z=z, jx=(dxu, dxl), jz=(dzu, dzl),
        cov_xx=dxu ** 2 * v_u + dxl ** 2 * v_l,
        cov_xz=dxu * dzu * v_u + dxl * dzl * v_l,
        cov_zz=dzu ** 2 * v_u + dzl ** 2 * v_l,
    )


# ───────────── 대응·구조 단계 (명세 §11 다) ─────────────
# 짝 하나는 광선 둘·미지수 둘이라 짝마다의 잔차가 없다. 옳고 그름은 짝들이 만드는 계단 전체가 두 영상을 설명하는지로만 가린다.
# 공통 단높이·단너비 모델로 거르지 않는다(I14). 제약은 이웃 단 사이의 범위뿐이다.

DOUBLE = 1 + 1      # 두 단 건너뛰기의 범위 배수
TOUCH = math.sqrt(sys.float_info.epsilon)   # 구간 끝에 정확히 닿는 광선을 놓치지 않게 하는 수치 여유


@dataclass(frozen=True)
class Camera:
    """단면 위 카메라. beta_lo, beta_hi = 시야(내림각 범위, 하향각 ± 세로 화각/2)."""
    x0: float
    z0: float
    beta_lo: float
    beta_hi: float

    def sees(self, beta: float) -> bool:
        return self.beta_lo <= beta <= self.beta_hi

    def beta_to(self, x: float, z: float) -> float:
        return math.atan2(self.z0 - z, x - self.x0)


@dataclass(frozen=True)
class Line:
    """영상 단계가 넘긴 선 후보. lo, hi = 좌우 범위(d 방향 거리 ÷ 단면 거리)."""
    beta: float
    sigma: float
    lo: float
    hi: float


@dataclass(frozen=True)
class Pair:
    i: int      # 위 카메라 선 번호 (β 내림차순)
    j: int      # 아래 카메라 선 번호
    point: Point


@dataclass(frozen=True)
class Floor:
    """z_floor. kind = riser.FLOOR_LINE 또는 FLOOR_IMU. sigma: 그 높이의 표준편차(m)."""
    z: float
    kind: str
    sigma: float


@dataclass(frozen=True)
class Hypothesis:
    pairs: tuple
    score: float


@dataclass(frozen=True)
class Solution:
    """status가 OK가 아니면 edges는 비어 있다(I15)."""
    status: Status
    edges: tuple = ()
    margin: float = math.inf


def sorted_lines(lines) -> list:
    """가까운 선부터(β 내림차순). 짝의 i·j가 이 순서의 번호다."""
    return sorted(lines, key=lambda ln: -ln.beta)


def _overlap_ok(a: Line, cam_a: Camera, b: Line, cam_b: Camera, x: float, z: float, min_ratio: float) -> bool:
    """두 선 구간 중 짧은 쪽 길이에 대한 겹친 비율(그 깊이에서) ≥ NOS.OVERLAP."""
    ra, rb = math.hypot(x - cam_a.x0, z - cam_a.z0), math.hypot(x - cam_b.x0, z - cam_b.z0)
    a_lo, a_hi, b_lo, b_hi = a.lo * ra, a.hi * ra, b.lo * rb, b.hi * rb
    short = min(a_hi - a_lo, b_hi - b_lo)
    if short <= 0:
        return False
    return (min(a_hi, b_hi) - max(a_lo, b_lo)) / short >= min_ratio


def make_pairs(lines_u, lines_l, cam_u: Camera, cam_l: Camera, params: Params) -> list:
    """1. 짝 생성: 모든 (i, j)를 삼각측량, NOS.GATE_X·NOS.GATE_Z 밖 버림, 좌우 범위 NOS.OVERLAP 이상."""
    x_lo, x_hi = params.si("NOS.GATE_X", "min"), params.si("NOS.GATE_X", "max")
    z_lo, z_hi = params.si("NOS.GATE_Z", "min"), params.si("NOS.GATE_Z", "max")
    overlap = params.raw("NOS.OVERLAP")
    out = []
    for i, u in enumerate(lines_u):
        ray_u = Ray(cam_u.x0, cam_u.z0, u.beta, u.sigma)
        for j, low in enumerate(lines_l):
            p = triangulate(ray_u, Ray(cam_l.x0, cam_l.z0, low.beta, low.sigma))
            if p is None or not (x_lo <= p.x <= x_hi and z_lo <= p.z <= z_hi):
                continue
            if _overlap_ok(u, cam_u, low, cam_l, p.x, p.z, overlap):
                out.append(Pair(i, j, p))
    return out


def step_ok(a: Pair, b: Pair, s: int, params: Params, mult: int = 1) -> bool:
    """2. 단별 제약: s(z_{k+1} − z_k) ∈ NOS.DZ, x_{k+1} − x_k ∈ NOS.DX. mult = DOUBLE이면 두 단 건너뛰기."""
    dz, dx = s * (b.point.z - a.point.z), b.point.x - a.point.x
    return (mult * params.si("NOS.DZ", "min") <= dz <= mult * params.si("NOS.DZ", "max")
            and mult * params.si("NOS.DX", "min") <= dx <= mult * params.si("NOS.DX", "max"))


def _ordered(a: Pair, b: Pair) -> bool:
    return a.i < b.i and a.j < b.j


def next_ok(a: Pair, b: Pair, s: int, pairs, params: Params) -> bool:
    """이웃 순서 보존 + 단별 제약. 두 단 건너뛰기는 사이에 쓸 수 있는 중간 짝이 없을 때만."""
    if not _ordered(a, b):
        return False
    if step_ok(a, b, s, params):
        return True
    if not step_ok(a, b, s, params, DOUBLE):
        return False
    return not any(_ordered(a, m) and _ordered(m, b) and step_ok(a, m, s, params) and step_ok(m, b, s, params)
                   for m in pairs)


def anchor_ok(p: Pair, s: int, z_floor: float, params: Params) -> bool:
    """3. 절대 앵커: 상승 z_0 − z_floor ∈ NOS.ANCHOR_UP, 하강 |z_0 − z_floor| ≤ NOS.ANCHOR_DOWN."""
    dz = p.point.z - z_floor
    if s > 0:
        return params.si("NOS.ANCHOR_UP", "min") <= dz <= params.si("NOS.ANCHOR_UP", "max")
    return abs(dz) <= params.si("NOS.ANCHOR_DOWN")


def pick_floor(m_b_z: float, m_b_sigma: float, floor_lines, quality_ok: bool, params: Params) -> Floor | None:
    """z_floor: 스테레오 바닥 선이 m_B 예측의 ±NOS.FLOOR_AGREE 안이면 그 값, 아니면 m_B. 품질이 낮으면 바닥 선만.

    floor_lines는 Point 목록. 후보가 여럿이면 m_B에 가장 가까운 것을 쓴다 [제안: 명세에 없다].
    품질이 낮은데 바닥 선이 없으면 None이다. 앵커를 세울 수 없어 계단 해가 없다.
    """
    near = sorted(floor_lines, key=lambda p: abs(p.z - m_b_z))
    if quality_ok:
        if near and abs(near[0].z - m_b_z) <= params.si("NOS.FLOOR_AGREE"):
            return Floor(near[0].z, FLOOR_LINE, math.sqrt(near[0].cov_zz))
        return Floor(m_b_z, FLOOR_IMU, m_b_sigma)
    return Floor(near[0].z, FLOOR_LINE, math.sqrt(near[0].cov_zz)) if near else None


def surface(nos, s: int, z_floor: float, params: Params):
    """4. 가설 표면 S(H): 디딤판 수평, 챌면 연직, 노징 돌출 NOS.OVERHANG, 앞에 바닥·층계참.

    돌려주는 값 (수평 구간 [(z, x0, x1)], 연직 구간 [(x, z0, z1)]). nos는 [(x, z)] 앞에서 뒤 순서.
    """
    over, lip, tail = params.si("NOS.OVERHANG"), params.si("NOS.LIP"), params.si("NOS.TAIL")
    flat, wall = [], []
    if s > 0:
        flat.append((z_floor, -math.inf, nos[0][0] + over))
        prev = z_floor
        for k, (x, z) in enumerate(nos):
            wall.append((x + over, prev, z - lip))
            wall.append((x, z - lip, z))
            end = nos[k + 1][0] + over if k + 1 < len(nos) else x + tail
            flat.append((z, x, end))
            prev = z
    else:
        flat.append((nos[0][1], -math.inf, nos[0][0]))
        for (xp, zp), (x, z) in zip(nos, nos[1:]):
            wall.append((xp + over, z, zp))
            flat.append((z, xp + over, x))
        x_last, z_last = nos[-1]
        wall.append((x_last + over, z_last - tail, z_last))
        flat.append((z_last - tail, x_last + over, math.inf))
    return flat, wall


def cast(cam: Camera, beta: float, flat, wall):
    """광선을 표면에 쏘아 처음 맞는 점 (x, z). 없으면 None."""
    c, sn = math.cos(beta), -math.sin(beta)
    best, hit = math.inf, None
    if sn < 0:
        for z, x0, x1 in flat:
            t = (z - cam.z0) / sn
            x = cam.x0 + t * c
            if 0 < t < best and x0 - TOUCH <= x <= x1 + TOUCH:
                best, hit = t, (x, z)
    if c > 0:
        for xv, z0, z1 in wall:
            t = (xv - cam.x0) / c
            z = cam.z0 + t * sn
            if 0 < t < best and z0 - TOUCH <= z <= z1 + TOUCH:
                best, hit = t, (xv, z)
    return hit


def explain(nos, s: int, z_floor: float, lines_u, lines_l, cam_u: Camera, cam_l: Camera, params: Params) -> float:
    """4. 생성적 설명 점수 S_geo(H). A의 선마다 광선을 S(H)에 쏘아 처음 맞는 점을 B에 투영한다.

    B 시야 밖·가림이면 0, NOS.TOL_K·σ_β 안에 선이 있으면 +1, 없으면 −1. A↔B 바꿔 한 번 더.
    채점 범위는 각도로(NOS.SCOPE): 가설 끝 위치가 아니라 같은 각도 경계를 모든 가설에 쓴다.
    """
    flat, wall = surface(nos, s, z_floor, params)
    x_last, z_last = nos[-1]
    tol_k, vis = params.raw("NOS.TOL_K"), params.si("NOS.VIS_TOL")
    scope = params.si("NOS.SCOPE")
    score = 0.0
    for lines_a, cam_a, lines_b, cam_b in ((lines_u, cam_u, lines_l, cam_l), (lines_l, cam_l, lines_u, cam_u)):
        b_min = cam_a.beta_to(x_last + scope, z_last)
        for ln in lines_a:
            if ln.beta < b_min:
                continue
            hit = cast(cam_a, ln.beta, flat, wall)
            if hit is None:
                continue
            pb = cam_b.beta_to(*hit)
            if not cam_b.sees(pb):
                continue
            back = cast(cam_b, pb, flat, wall)
            if back is None or math.hypot(back[0] - hit[0], back[1] - hit[1]) > vis:
                continue
            score += 1 if any(abs(m.beta - pb) < tol_k * m.sigma for m in lines_b) else -1
    return score


def ncc_term(a, b, params: Params) -> float:
    """5. g_ℓ·NCC_ℓ(H) 한 창. 창 밝기 SD < NOS.TEX_MIN이면 g = 0. 양끝 NOS.NCC_TRIM은 뺀다.

    a, b는 선을 따라 같은 길이로 옮긴 밝기 창(행 = 선 방향). 평면 호모그래피로 옮기는 일은 아직 없다.
    """
    a, b = np.asarray(a, dtype=float), np.asarray(b, dtype=float)
    cut = int(len(a) * params.raw("NOS.NCC_TRIM"))
    a, b = a[cut:len(a) - cut], b[cut:len(b) - cut]
    sa, sb = a.std(), b.std()
    if sa < params.raw("NOS.TEX_MIN") or sb < params.raw("NOS.TEX_MIN"):
        return 0.0
    return float(np.mean((a - a.mean()) * (b - b.mean())) / (sa * sb))


def ncc_half_width(neighbour_px: float, params: Params) -> float:
    """창 수직 반폭 = 이웃 선 거리 × NOS.NCC_PERP_FRAC을 [NOS.NCC_PERP_MIN, NOS.NCC_PERP_MAX]로 자른다."""
    return min(max(neighbour_px * params.raw("NOS.NCC_PERP_FRAC"), params.raw("NOS.NCC_PERP_MIN")),
               params.raw("NOS.NCC_PERP_MAX"))


def beam_search(pairs, s: int, z_floor: float, lines_u, lines_l, cam_u, cam_l, params: Params, photo=None) -> list:
    """6. 빔 탐색: 앵커를 만족하는 짝마다 빔 하나, 단계마다 상위 NOS.BEAM개. 최종 순위는 (점수, 노징 수) 사전순.

    Score(H) = S_geo(H) + NOS.W_PHOTO · photo(H). photo는 Σ g·NCC를 돌려주는 함수이고, 영상이 없으면 None(그 항 0)이다.
    """
    width = params.raw("NOS.BEAM")
    w_photo = params.raw("NOS.W_PHOTO")

    def score(seq) -> float:
        nos = [(p.point.x, p.point.z) for p in seq]
        v = explain(nos, s, z_floor, lines_u, lines_l, cam_u, cam_l, params)
        return v if photo is None else v + w_photo * photo(seq)

    done = []
    for start in pairs:
        if not anchor_ok(start, s, z_floor, params):
            continue
        beam = [Hypothesis((start,), score((start,)))]
        while beam:
            done.extend(beam)
            grown = [Hypothesis(h.pairs + (p,), score(h.pairs + (p,)))
                     for h in beam for p in pairs if next_ok(h.pairs[-1], p, s, pairs, params)]
            grown.sort(key=lambda h: (h.score, len(h.pairs)), reverse=True)
            beam = grown[:width]
    done.sort(key=lambda h: (h.score, len(h.pairs)), reverse=True)
    return done


def guard_margin(ranked, params: Params) -> float:
    """7. 모호성 가드: 최고 가설과 노징 높이가 하나라도 NOS.AMBIG_DH 넘게 다른 가설 중 최고를 경쟁 해로. 없으면 무한대."""
    dh = params.si("NOS.AMBIG_DH")
    best = ranked[0]
    for h in ranked[1:]:
        if any(abs(a.point.z - b.point.z) > dh for a, b in zip(best.pairs, h.pairs)):
            return best.score - h.score
    return math.inf


def solve(lines_u, lines_l, cam_u: Camera, cam_l: Camera, s: int, floor: Floor | None, params: Params,
          photo=None) -> Solution:
    """대응·구조 단계 전체. 상태가 OK가 아니면 값을 내지 않는다(I15). 재촬영이나 값 바꿔 내기는 없다."""
    if floor is None:
        return Solution(Status.NO_STAIR)
    lines_u, lines_l = sorted_lines(lines_u), sorted_lines(lines_l)
    pairs = make_pairs(lines_u, lines_l, cam_u, cam_l, params)
    ranked = beam_search(pairs, s, floor.z, lines_u, lines_l, cam_u, cam_l, params, photo)
    if not ranked:
        return Solution(Status.NO_STAIR)
    margin = guard_margin(ranked, params)
    if margin < params.raw("NOS.MARGIN_MIN"):
        return Solution(Status.AMBIGUOUS, margin=margin)
    best = [p for p in ranked[0].pairs if p.point.x <= params.si("NOS.XREP")]
    if len(best) < 1 + 1:
        return Solution(few_status(best[0].point.x if best else None, params), margin=margin)
    edges = []
    if s > 0:
        first = best[0].point
        edges.append(Edge(Point(first.x, floor.z, (0.0, 0.0), (0.0, 0.0), 0.0, 0.0, floor.sigma ** 2), floor.kind))
    for k, p in enumerate(best):
        gap = k > 0 and not step_ok(best[k - 1], p, s, params)
        edges.append(Edge(p.point, NOSING, gap))
    return Solution(Status.OK, tuple(edges), margin)

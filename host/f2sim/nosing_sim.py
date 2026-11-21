"""
Cross-section simulation of the F2 nosing stage (design doc §3–§6).
An image line is reduced to beta = depression angle of its back-projected plane
about the shared horizontal stair direction d (§2.3).  Pipeline under test:
  pairs (§4.1) -> per-start DP proposals (§4.2) -> surface explain score (§4.3)
  -> nosing snap (§4.4) -> per-step risers, no shared riser model.
"""
import numpy as np
import os, sys
_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(_ROOT, 'tools'))
from yaml12 import load_file
_PF = os.environ.get('F2_PARAMS', os.path.join(_ROOT, 'params', 'f2_nosing_params.yaml'))
def _load(path):
    # 명세 §11: Pi와 같은 파일을 읽는다. 맵 값은 [min, max] 순서 목록으로, mm는 m로 바꾼다(이 시뮬레이션은 m 단위)
    doc = load_file(path); out = {}
    for k, e in doc['keys'].items():
        f = doc['meta']['unit_si'].get(e['unit'], 1)
        v = e['v']
        out[k] = [x * f for x in v.values()] if isinstance(v, dict) else v * f
    return out
PRM = _load(_PF)
HU, HL, VFOV, O = PRM['CAM.H_U'], PRM['CAM.H_L'], PRM['CAM.VFOV'], PRM['NOS.OVERHANG']
def dep(h, x, z): return np.degrees(np.arctan2(h - z, x))

# ---------------- truth scene ----------------
def scene(up, D, hr, wt, n, bump=None, slip=True, base=True, grout=2):
    hr = np.full(n, float(hr))
    if bump: hr[bump[0]] += bump[1]
    nos, lines = [], []
    if up:
        z = np.cumsum(hr)
        for k in range(n):
            x = D + k * wt; nos.append((x, z[k])); lines.append((x, z[k], 'N', k))
            if slip: lines.append((x + 0.035, z[k], 'S', k))
            if base: lines.append((x + O, z[k] - hr[k], 'B', k))
        for c in range(grout): lines.append((D - 0.15 - 0.3 * c, 0.0, 'G', -1))
    else:
        z = -np.concatenate([[0], np.cumsum(hr[:n - 1])])
        for k in range(n):
            x = D + k * wt; nos.append((x, z[k])); lines.append((x, z[k], 'N', k))
            if slip: lines.append((x - 0.035, z[k], 'S', k))
        for c in range(grout): lines.append((D - 0.12 - 0.3 * c, 0.0, 'G', 0))
    return np.array(nos), lines

# ---------------- staircase surface & ray casting (§4.3) ----------------
def surface(up, nos, zf):
    """horizontal segments (z, x0, x1) and vertical segments (x, z0, z1)."""
    H, V = [], []
    if up:
        H.append((zf, -1.0, nos[0][0] + O))
        prev = zf
        for k, (x, z) in enumerate(nos):
            V.append((x + O, prev, z - 0.004)); V.append((x, z - 0.004, z))  # riser + nosing lip
            xe = nos[k + 1][0] + O if k + 1 < len(nos) else x + 0.6
            H.append((z, x, xe)); prev = z
    else:
        H.append((nos[0][1], -1.0, nos[0][0]))
        for k in range(1, len(nos)):
            (xp, zp), (x, z) = nos[k - 1], nos[k]
            V.append((xp + O, z, zp)); H.append((z, xp + O, x))
        xl, zl = nos[-1]; V.append((xl + O, zl - 0.6, zl)); H.append((zl - 0.6, xl + O, xl + 2))
    return H, V
def cast(h, beta, H, V):
    c, s = np.cos(np.radians(beta)), -np.sin(np.radians(beta))
    best = (np.inf, None)
    for (z, x0, x1) in H:
        if s >= 0: continue
        t = (z - h) / s; x = t * c
        if t > 0 and x0 - 1e-9 <= x <= x1 + 1e-9 and t < best[0]: best = (t, ('H', x, z))
    for (xv, z0, z1) in V:
        t = xv / c; z = h + t * s
        if t > 0 and z0 - 1e-9 <= z <= z1 + 1e-9 and t < best[0]: best = (t, ('V', xv, z))
    return best[1]

def observe(rng, lines, nos, up, zf, h, tilt, sb, pmiss):
    Hs, Vs = surface(up, [tuple(n) for n in nos], zf)
    lo, hi = tilt - VFOV / 2, tilt + VFOV / 2; out = []
    for (x, z, kind, lev) in lines:
        b = dep(h, x, z)
        if not (lo <= b <= hi): continue
        hit = cast(h, b, Hs, Vs)                               # occlusion test against true surface
        if hit is None or np.hypot(hit[1] - x, hit[2] - z) > 0.006: continue
        if rng.random() < pmiss: continue
        out.append((b + rng.normal(0, sb), kind, lev))
    out.sort(key=lambda t: -t[0]); return out

# ---------------- §4.1 pairs ----------------
def tri(bU, bL):
    tU, tL = np.tan(np.radians(bU)), np.tan(np.radians(bL))
    if abs(tU - tL) < 1e-9: return None
    x = (HU - HL) / (tU - tL); return x, HU - x * tU
def pairs(U, L):
    P = []
    for i, u in enumerate(U):
        for j, l in enumerate(L):
            r = tri(u[0], l[0])
            if r and PRM['NOS.GATE_X'][0] <= r[0] <= PRM['NOS.GATE_X'][1] and PRM['NOS.GATE_Z'][0] <= r[1] <= PRM['NOS.GATE_Z'][1]: P.append(dict(i=i, j=j, x=r[0], z=r[1]))
    return P

# ---------------- §4.2 DP proposals: one best monotone path per admissible start ----------------
DZ, DX = tuple(PRM['NOS.DZ']), tuple(PRM['NOS.DX'])
def step_ok(p, q, s, m=1):
    dz, dx = s * (q['z'] - p['z']), q['x'] - p['x']
    return m * DZ[0] <= dz <= m * DZ[1] and m * DX[0] <= dx <= m * DX[1]
def anchor_ok(p, s, zf):
    a = PRM['NOS.ANCHOR_UP']
    return a[0] <= p['z'] - zf <= a[1] if s > 0 else abs(p['z'] - zf) <= PRM['NOS.ANCHOR_DOWN']
def paths_from(P, s, a):
    order = sorted(range(len(P)), key=lambda k: (P[k]['i'], P[k]['j']))
    best, prev = {a: 1.0}, {a: None}
    for k in order:
        if k == a: continue
        p = P[k]; cand = []
        for m in list(best):
            q = P[m]
            if q['i'] < p['i'] and q['j'] < p['j']:
                if step_ok(q, p, s): cand.append((best[m] + 1.0, m))
                elif step_ok(q, p, s, 2): cand.append((best[m] + 0.5, m))
        if cand: best[k], prev[k] = max(cand)
    k = max(best, key=best.get); path = []
    while k is not None: path.append(k); k = prev[k]
    return path[::-1]

# ---------------- §4.3 explain score (generative, per-step independent) ----------------
SCOPE = PRM['NOS.SCOPE']; XREP = PRM['NOS.XREP']; MARGIN_MIN = PRM['NOS.MARGIN_MIN']   # m beyond the last hypothesised nosing that the hypothesis must still explain
def explain(nosxz, up, zf, U, L, tilt_L, tol, xmax=None):
    Hs, Vs = surface(up, nosxz, zf); sc = 0.0
    xl, zl = nosxz[-1]
    for (A, hA, B, hB, tB) in [(U, HU, L, HL, tilt_L), (L, HL, U, HU, PRM['CAM.TILT_U'])]:
        bB = np.array([b[0] for b in B]) if B else np.zeros(0)
        lo, hi = tB - VFOV / 2, tB + VFOV / 2
        bmin = dep(hA, xl + SCOPE, zl)                      # angular scope: same for every hypothesis family
        for (b, *_ ) in A:
            if b < bmin: continue                             # beyond scope: neutral
            hit = cast(hA, b, Hs, Vs)
            if hit is None: continue
            pb = dep(hB, hit[1], hit[2])
            if not (lo <= pb <= hi): continue
            back = cast(hB, pb, Hs, Vs)                          # visible from the other camera?
            if back is None or np.hypot(back[1] - hit[1], back[2] - hit[2]) > 0.006: continue
            sc += 1.0 if (bB.size and np.min(np.abs(bB - pb)) < tol) else -1.0
    return sc

# ---------------- §4.4 snap ----------------
def snap(sel, P, s):
    out = []
    for p in sel:
        same = [q for q in P if abs(q['z'] - p['z']) < 0.012 and abs(q['x'] - p['x']) < 0.06]
        out.append(min(same, key=lambda q: q['x']) if s > 0 else max(same, key=lambda q: q['x']))
    return out


def refine(sel_idx, P, s, zf, up, U, L, tilt_L, tol):
    """§4.4 ICM: replace one nosing at a time by the pair that most improves the explain score,
    keeping per-step bounds with its neighbours (no shared riser model)."""
    cur = list(sel_idx)
    def sc(idx): return explain([(P[k]['x'], P[k]['z']) for k in idx], up, zf, U, L, tilt_L, tol)
    best = sc(cur)
    for _ in range(4):
        changed = False
        for n in range(len(cur)):
            for k in range(len(P)):
                if k in cur: continue
                p = P[k]
                if n == 0 and not anchor_ok(p, s, zf): continue
                if n > 0:
                    q = P[cur[n-1]]
                    if not (q['i'] < p['i'] and q['j'] < p['j'] and (step_ok(q, p, s) or step_ok(q, p, s, 2))): continue
                if n + 1 < len(cur):
                    r = P[cur[n+1]]
                    if not (p['i'] < r['i'] and p['j'] < r['j'] and (step_ok(p, r, s) or step_ok(p, r, s, 2))): continue
                trial_idx = cur[:n] + [k] + cur[n+1:]
                v = sc(trial_idx)
                if v > best + 1e-9: best, cur, changed = v, trial_idx, True
        if not changed: break
    return cur, best

def measure(U, L, up, zf, tilt_L, sb, W=None):
    W = W or PRM['NOS.BEAM']
    """§4.3 beam search over monotone nosing sequences; score = explain() of the partial staircase.
    Expansion obeys per-step bounds only (no shared riser model)."""
    s = 1 if up else -1; P = pairs(U, L); tol = PRM['NOS.TOL_K'] * sb
    def score(idx):
        nx = [(P[k]['x'], P[k]['z']) for k in idx]
        return explain(nx, up, zf, U, L, tilt_L, tol, xmax=nx[-1][0] + 0.02)
    beams = [([a], score([a])) for a in range(len(P)) if anchor_ok(P[a], s, zf)]
    done = []
    while beams:
        nxt = []
        for idx, v in beams:
            q = P[idx[-1]]; ext = False
            for k, p in enumerate(P):
                if not (q['i'] < p['i'] and q['j'] < p['j']): continue
                if step_ok(q, p, s): pass
                elif step_ok(q, p, s, 2):
                    # §4.2 double step only when no admissible intermediate nosing exists
                    if any(q['i'] < m['i'] < p['i'] and q['j'] < m['j'] < p['j'] and step_ok(q, m, s) and step_ok(m, p, s) for m in P):
                        continue
                else: continue
                ni = idx + [k]; nxt.append((ni, score(ni))); ext = True
            done.append((idx, v))
        nxt.sort(key=lambda t: (t[1], len(t[0])), reverse=True)
        seen, beams = set(), []
        for idx, v in nxt:
            key = tuple(idx)
            if key in seen: continue
            seen.add(key); beams.append((idx, v))
            if len(beams) >= W: break
    # final: full-extent score
    final = {}
    for idx, _ in done:
        nx = [(P[k]['x'], P[k]['z']) for k in idx]
        v = explain(nx, up, zf, U, L, tilt_L, tol, xmax=nx[-1][0] + 0.02)
        key = tuple(round(P[k]['z'], 2) for k in idx)
        if key not in final or (v, len(idx)) > final[key][:2]: final[key] = (v, len(idx), [P[k] for k in idx])
    if not final: return None
    ranked = sorted(final.values(), key=lambda t: (t[0], t[1]), reverse=True)
    best = ranked[0]
    rivals = [r for r in ranked[1:] if round(r[2][0]['z'], 2) != round(best[2][0]['z'], 2) or
              any(abs(a['z'] - b['z']) > 0.01 for a, b in zip(r[2], best[2]))]
    margin = best[0] - (rivals[0][0] if rivals else -99)
    return best[2], margin, len(P)

def trial(rng, up, D, hr, wt, n, bump=None, sb=0.005, pmiss=0.0, tiltL=None, zf_err=0.0, slip=True, base=True):
    tiltL = PRM['CAM.TILT_L'] if tiltL is None else tiltL
    nos, lines = scene(up, D, hr, wt, n, bump, slip, base)
    global LINES; LINES = lines
    U = observe(rng, lines, nos, up, 0.0, HU, PRM['CAM.TILT_U'], sb, pmiss)
    L = observe(rng, lines, nos, up, 0.0, HL, tiltL, sb, pmiss)
    res = measure(U, L, up, zf_err, tiltL, sb)
    if res is None: return dict(status='fail')
    sel, margin, nP = res
    sel = [q for q in sel if q['x'] <= XREP]
    if margin < MARGIN_MIN: return dict(status='ambiguous', margin=margin)
    if len(sel) < 2: return dict(status='fail')
    ok = all(U[q['i']][1] == L[q['j']][1] and U[q['i']][2] == L[q['j']][2] for q in sel)
    same_level = all(U[q['i']][2] == L[q['j']][2] for q in sel)
    ks = [U[q['i']][2] for q in sel]
    lvl_z = lambda q: next(z for (x, z, kd, lv) in [(x,z,kd,lv) for (x,z,kd,lv) in LINES] if kd == U[q['i']][1] and lv == U[q['i']][2])
    zt = np.array([lvl_z(q) for q in sel]); zm = np.array([q['z'] for q in sel])
    s = 1 if up else -1
    rm, rt = s * np.diff(zm), s * np.diff(zt)
    if up: rm, rt = np.r_[zm[0] - zf_err, rm], np.r_[zt[0], rt]
    return dict(status='ok', correct=ok, sel=sel, kinds=[U[q['i']][1]+L[q['j']][1] for q in sel], ks=ks, err_mm=(rm - rt) * 1e3, rise_mm=rm * 1e3, margin=margin)

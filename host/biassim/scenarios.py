"""장면 S0–S6. 칸(cell) 하나 × 시드 하나 → 모든 안의 측정값. 시드는 안끼리 공유한다(같은 입력을 넣는다).

장면의 수치(회전 크기·길이·보행 시간)는 시험 입력이다. 판정 문턱은 식 4-5와 레지스트리 키에서만 나온다."""
from __future__ import annotations

import itertools
import math

import numpy as np

from cane_log.params import params as P

from . import engine as E

DEG = math.radians(1.0)


def _axis(rng, seed):
    """짝수 시드 z축(연직에 가장 가까운 몸체 축), 홀수 시드 임의 축"""
    if seed % 2 == 0:
        return np.array([0.0, 0.0, 1.0])
    v = rng.standard_normal(3)
    return v / np.linalg.norm(v)


# ── 칸 목록

def cells(sc: str, small: bool = False) -> list[dict]:
    g = lambda **kw: [dict(zip(kw, v)) for v in itertools.product(*kw.values())]   # noqa: E731
    if sc == "S1":
        if small:
            return g(w=(0.1, 0.5, 1.0), dur=(5, 20), dt=(10,), prof=("step", "ramp"))
        return g(w=(0.02, 0.05, 0.1, 0.3, 0.5, 1.0, 1.4, 2.0), dur=(1.5, 3, 5, 10, 20, 30, 60), dt=(2, 10, 60),
                 prof=("step", "ramp", "calm3"))   # 도는 중에 멈춤 / 멈추자마자 1 s로 돌기 시작 / 3 s 조용한 뒤 돌기 시작
    if sc == "S2":
        if small:
            return g(w=(0.3, 1.0), r=(1.0, 0.9), gap=(30,))
        return g(w=(0.1, 0.3, 1.0), r=(0.8, 0.9, 1.0, 1.1, 1.2, -1.0), gap=(3, 10, 30, 120))
    if sc == "S3":
        if small:
            return g(w=(0.3, 1.0), fl=(0.3, 1.0), n=(1, 3))
        return g(w=(0.1, 0.3, 1.0), fl=(0.3, 1.0, 3.0), n=(1, 3, 5))
    if sc == "S4a":
        return g(step=(0.05, 0.1, 0.3, 1.0), ts=(1.5, 3), tg=(5, 30))
    if sc == "S4b":
        return g(step=(0.05, 0.1, 0.3, 1.0))
    if sc == "S5":
        return g(rate=(0.0005, 0.001, 0.002, 0.005), tg=(10, 60))
    if sc == "S6":
        return g(w=(0.1, 0.5, 1.0), tg=(5, 30))
    raise ValueError(sc)


ALL = ("S1", "S2", "S3", "S4a", "S4b", "S5", "S6")
S4_CYCLES = 40        # S4a·S6 정지·보행 반복 수. 시험 입력
S4B_LONG = 300.0      # S4b 긴 정지 [s]


def _pre(tl):
    """첫 정지 5 s(COLD 탈출, 정상)"""
    tl.still(5.0)


def run_cell(sc: str, cell: dict, seed: int, noise: E.Noise, dll, nd_si=None, cell_id: int = 0, configs=E.CONFIGS) -> dict:
    """반환 {안 이름: 측정값}"""
    rng = np.random.default_rng([int.from_bytes(sc.encode(), "little"), cell_id, seed])
    ax = _axis(rng, seed)
    sgn = 1.0 if rng.random() < 0.5 else -1.0
    fs, dt = noise.fs, 1.0 / noise.fs
    tl = E.Timeline(fs)
    rots, rec_from, db = [], None, None
    if sc == "S1":
        _pre(tl)
        tl.walk(cell["dt"])
        lead = 3.0 if cell["prof"] == "calm3" else 0.0
        a, b = tl.still(lead + cell["dur"] + 20.0,
                        rot=E.trapezoid(sgn * cell["w"] * DEG, cell["dur"], ax, t0=lead, step_on=cell["prof"] == "step"))
        rots = [(a + lead, b)]
        rot_end = a + lead + cell["dur"]
    elif sc == "S2":
        _pre(tl)
        tl.walk(30.0)
        for om, g in ((cell["w"], cell["gap"]), (cell["w"] * cell["r"], None)):
            a, b = tl.still(8.0, rot=E.trapezoid(sgn * om * DEG, 5.0, ax, step_on=True))
            rots.append((a, b))
            if g is not None:
                tl.walk(g)
    elif sc == "S3":
        _pre(tl)
        tl.walk(10.0)
        T = 20.0
        pos = [3.0 + (T - 5.0) * (k + rng.random() * 0.5) / cell["n"] for k in range(cell["n"])]
        a, b = tl.still(T + 5.0, rot=E.trapezoid(sgn * cell["w"] * DEG, T, ax, step_on=True), shocks=[(p, cell["fl"]) for p in pos])
        rots = [(a, b)]
    elif sc in ("S4a", "S4b", "S6"):
        if sc == "S6":   # 첫 정지(게이트 없음) 내내 회전
            a, b = tl.still(5.0, rot=E.trapezoid(sgn * cell["w"] * DEG, 1e6, ax, ramp=1e-3, t0=-5e5))
            rec_from = b
        else:
            _pre(tl)
            ts_ = tl.t + 1.0
            amp = sgn * cell["step"] * DEG * ax
            db = lambda t: np.where(np.asarray(t)[:, None] >= ts_, amp, 0.0)   # noqa: E731
            rec_from = ts_
        if sc == "S4b":
            tl.walk(10.0, db=db)
            tl.still(S4B_LONG, db=db)
        else:
            for _ in range(S4_CYCLES):
                tl.walk(cell["tg"], db=db)
                tl.still(cell.get("ts", 3.0), db=db)
    elif sc == "S5":
        _pre(tl)
        t_d = tl.t
        rate = sgn * cell["rate"] * DEG * ax
        db = lambda t: np.maximum(np.asarray(t) - t_d, 0.0)[:, None] * rate   # noqa: E731
        for _ in range(int(600 / (cell["tg"] + 3.0))):
            tl.walk(cell["tg"], db=db)
            tl.still(3.0, db=db)
        rec_from = t_d
    w, f, t, truth = tl.arrays(noise, rng)
    out = {}
    tol = E.gate0(2.0 * P.STILL_WIN_SI, nd_si)
    for cfg in configs:
        r = E.run(dll, cfg, w, f, t, dt)
        ev = r.ev
        m = {"share": r.still_share}
        if rots:
            rm = [E.rot_metrics(ev, truth, a, b, nd_si) for a, b in rots]
            over = [x["excess"] > 0.0 for x in rm]
            m["rule"] = any(o and x["agree"] for o, x in zip(over, rm))
            m["gate"] = (not m["rule"]) and any(over)
            m["still"] = all(x["still"] for x in rm)
            m["max"] = max(x["max"] for x in rm)
            m["excess"] = max(x["excess"] for x in rm)
            m["agree"] = any(x["agree"] for x in rm)
            m["be"] = max(rm, key=lambda x: x["max"])["be"].tolist()
            if sc == "S1":
                for d in (0.0, 5.0, 19.5):
                    m[f"e{d:g}"] = float(np.abs(E.b_at(ev, rot_end + d) - truth).max())
        if rec_from is not None:
            tf = (lambda x: truth) if db is None else (lambda x: truth + db(x))
            if sc == "S5":
                q = (ev["t"] >= rec_from * E.US) & (ev["type"] != E.MOVING)
                # 보행 끝(다음 정지 직전)의 오차가 최악이므로 사건 직전 b̂로 본다
                e = ev[q]
                prev = np.vstack([E.b_at(ev, rec_from)[None], e["b"][:-1].astype(float)]) if len(e) else np.zeros((0, 3))
                er = np.abs(prev - tf(e["t"] / E.US)).max(1) if len(e) else np.zeros(1)
                m["max"] = float(er.max())
                m["end"] = float(er[-1])
                m["rej"] = float(np.mean((e["flags"] & E.REJECT) != 0)) if len(e) else 1.0
            else:
                m["rt"], m["rn"] = E.recovery(ev, tf, rec_from, tol)
                m["agree_n"] = int(np.sum((ev["flags"] & E.AGREE) != 0))
        out[cfg.name] = m
    return out


def s0(noise: E.Noise, dll, ts: float, tg: float, mode: str, configs=E.CONFIGS) -> dict:
    """정상 정지·보행 반복. mode 'reset' = 정지 창을 비우고 잇는다(직전 시뮬 방식), 'walk' = 보행 흉내를 앞뒤에 넣는다"""
    fs, dt = noise.fs, 1.0 / noise.fs
    if noise.w is None:
        rng = np.random.default_rng(0)
        W, F, _ = noise.take(rng, int(600 * fs))
    else:
        W, F = noise.w, noise.f
    per, L = int((ts + tg) * fs), int(ts * fs)
    off = np.arange(0, len(W) - L, per)
    if mode == "reset":
        idx = (off[:, None] + np.arange(L)).ravel()
        w = np.ascontiguousarray(W[idx], np.float32)
        f = np.ascontiguousarray(np.asarray(F[idx], np.float64) * noise.f_scale, np.float32)
        t = np.round((1.0 + idx / fs) * E.US).astype(np.uint64)
        rs = np.zeros(len(idx), np.uint8)
        rs[::L] = 1
    else:
        edge = min(int(E.EDGE_S * fs), int(tg * fs))
        n = len(off)
        st = np.arange(-edge, L + edge)
        idx = (off[1:-1, None] + st).ravel() if n > 2 else off[:0]
        tau = np.tile(st / fs, max(n - 2, 0))
        mv = (tau < 0) | (tau >= L / fs)
        w = np.asarray(W[idx], np.float64)
        f = np.asarray(F[idx], np.float64) * noise.f_scale
        w[mv, 2] += E.WALK_W * np.sin(2 * np.pi * tau[mv] + 1.0)
        f[mv, 0] += E.WALK_F * np.sin(2 * np.pi * 1.8 * tau[mv])
        # 이웃 조각이 겹치면(짧은 보행) 시각이 뒤로 간다: 겹친 표본을 뺀다
        keep = np.concatenate([[True], np.diff(np.maximum.accumulate(idx)) > 0]) if len(idx) else np.zeros(0, bool)
        w, f, idx = w[keep], f[keep], idx[keep]
        w, f = np.ascontiguousarray(w, np.float32), np.ascontiguousarray(f, np.float32)
        t = np.round((1.0 + idx / fs) * E.US).astype(np.uint64)
        rs = None
    out = {}
    for cfg in configs:
        r = E.run(dll, cfg, w, f, t, dt, rs)
        e = r.ev
        en, re_ = e[e["type"] == E.ENTER], e[e["type"] == E.REAPPLY]
        out[cfg.name] = {"stops": len(off), "enter": len(en), "rej": int(np.sum((en["flags"] & E.REJECT) != 0)),
                         "reapply": len(re_), "rej2": int(np.sum((re_["flags"] & E.REJECT) != 0)),
                         "agree": int(np.sum((e["flags"] & E.AGREE) != 0))}
    return out

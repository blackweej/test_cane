"""S2 사전 반증 진단 — 구현 정지 중, 진단만(명세·레지스트리 변경 없음). S2 선행, 실기 미검증.

모형
- 에코: "point" = 원뿔 중심 광선의 교점. "cone_low" = 원뿔(중심 c, 반각 β_참) 안에서 면에 가장 가까운 점
  (레지스트리 US.R_GROUND = h/sin(α + β)와 같은 모형). β_참은 상수 또는 시간 함수(노면 산포).
- 예측: "center" = c, "effective" = c를 몸체 x축 둘레로 β만큼 내린 고정 벡터(지난 D1 초안),
  "ustar" = 표본마다 u*(c, n̂; β_가정) (D1 승인안, ref.ground_est.u_star). 표본에 c와 β_가정을 싣고 judge가 계산한다.
- 지형(Terrain): 평지, 오르막(y ≥ y0), 앞 벽(y = wall_y), 옆 벽(x = side_x). 원뿔 최근접점은 각 면을 무한 평면으로 보고
  구한 뒤 그 점이 면의 영역 안일 때만 받는다(영역 밖이면 그 면의 중심 광선 교점으로 대신 — 경계 근사).

D4 `[제안, 개념 승인 2026-11-03, 값 미정]`
- 발동: WALK 중 그 채널 LOCKED가 lost_t 이어지고, 같은 창에서 그 채널 경보 듀티 ≥ duty_min.
  동작: 그 채널을 F1 출력에서 빼고 알림(HP_FAULT + FAULT(채널)).
- 복귀: 그 채널이 LOCKED를 벗어나고(재획득) ρ ≥ GND.RHO_LOCK가 GND.LOCK_T 이어지면 다시 넣고 알림을 푼다.
- lost_t·duty_min은 레지스트리 값이 없다(로그 분포로 정함). 여기서는 장면 입력으로 훑어 맞바꿈만 보인다.

사용: cd host && python -m ref.diag --out ../results/s2_pre/diag_v2
"""
from __future__ import annotations

import argparse
import json
import math
import os
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass
from pathlib import Path
from typing import Callable

import numpy as np

from cane_log.params import Params, params as P_DEFAULT
from cane_log.provenance import write_provenance

from . import f1_alarm as f1
from . import walk as W
from .geom import angle_between, q_from_axis_angle, q_mul, q_rotate, q_to_R, ray_world, unit
from .ground_est import Cls, Sample, u_star
from .synth import Q_ID, _cross_axis_R, intersect

E_X = [1.0, 0.0, 0.0]


# ── 지형 ──

@dataclass(frozen=True)
class Terrain:
    """세계 좌표 지형. 사람은 +y로 v [m/s] 전진, 발은 지면 위. wall_y가 있으면 wall_y − stop_dist에서 멈춘다(STOP)."""
    y0: float = 20.0               # 경사 시작
    slope_deg: float = 0.0         # y ≥ y0 경사(+ 오르막, − 내리막)
    v: float = 1.0
    wall_y: float | None = None    # 앞 벽(면 y = wall_y, 높이 wall_h)
    side_x: float | None = None    # 옆 벽(면 x = side_x, 진행 방향과 나란함)
    wall_h: float = 2.0
    stop_dist: float = 0.6
    wall_rel: bool = False         # wall_h를 벽 자리 지면 기준으로 본다(경사 위 낮은 장애물). 꼭대기 모서리 에코도 켠다

    def wall_top(self) -> float:
        """벽 꼭대기의 세계 z."""
        return self.wall_h + (self.zg(self.wall_y) if self.wall_rel else 0.0)

    def zg(self, y: float) -> float:
        return 0.0 if y < self.y0 else (y - self.y0) * math.tan(math.radians(self.slope_deg))

    def y_person(self, t: float) -> float:
        y = self.v * t
        return min(y, self.wall_y - self.stop_dist) if self.wall_y is not None else y

    def walking(self, t: float) -> bool:
        return self.wall_y is None or self.v * t < self.wall_y - self.stop_dist

    def planes(self):
        """(바깥 법선 n, 면 위 한 점 p0, 영역 판정 fn(p)) 목록."""
        s = math.radians(self.slope_deg)
        out = [(np.array([0.0, 0.0, 1.0]), np.zeros(3), lambda p: p[1] < self.y0 and self._before_wall(p)),
               (np.array([0.0, -math.sin(s), math.cos(s)]), np.array([0.0, self.y0, 0.0]),
                lambda p: p[1] >= self.y0 and self._before_wall(p))]
        if self.wall_y is not None:
            out.append((np.array([0.0, -1.0, 0.0]), np.array([0.0, self.wall_y, 0.0]),
                        lambda p: self.zg(p[1]) - 1e-9 <= p[2] <= self.wall_top()))
        if self.side_x is not None:
            sx = self.side_x
            out.append((np.array([-math.copysign(1.0, sx), 0.0, 0.0]), np.array([sx, 0.0, 0.0]),
                        lambda p: self.zg(p[1]) - 1e-9 <= p[2] <= self.wall_h and self._before_wall(p)))
        return out

    def _before_wall(self, p) -> bool:
        return self.wall_y is None or p[1] <= self.wall_y

    def edge_hit(self, o, c, beta: float) -> float | None:
        """벽 꼭대기 모서리 에코 거리. 중심 광선 방위가 벽과 만나는 x의 꼭대기 점이 원뿔 안이면 그 거리, 아니면 None.
        낮은 장애물은 u* 점(원뿔에서 벽 법선에 가장 가까운 광선)이 벽 위로 벗어나도 원뿔이 모서리를 맞힌다."""
        dy = self.wall_y - float(o[1])
        if dy <= 0 or c[1] <= 0 or o[2] <= self.wall_top():
            return None
        v = np.array([float(o[0]) + float(c[0]) / float(c[1]) * dy, self.wall_y, self.wall_top()]) - o
        r = float(np.linalg.norm(v))
        return r if angle_between(v / r, c) <= beta else None

    def hit(self, o, c, beta: float | None):
        """첫 에코 (거리, 그 면의 법선). beta가 None이면 중심 광선 교점, 아니면 원뿔 최근접점. 없으면 (None, None)."""
        best = (None, None)
        for n, p0, ok in self.planes():
            hs = float(np.dot(n, o - p0))
            if hs <= 0:
                continue
            m = -n / hs                                     # 센서 원점 기준 평면 m·p = 1
            cand = None
            if beta is not None:
                u = u_star(m, c, beta)
                cos_ = float(np.dot(u, -n))
                if cos_ > 1e-9:
                    r = hs / cos_
                    if ok(o + r * u):
                        cand = r
            if cand is None:
                nc = float(np.dot(n, c))
                if nc < 0:
                    r = hs / -nc
                    if ok(o + r * c):
                        cand = r
            if cand is not None and (best[0] is None or cand < best[0]):
                best = (cand, n)
        if self.wall_rel and self.wall_y is not None and beta is not None:
            r = self.edge_hit(o, c, beta)
            if r is not None and (best[0] is None or r < best[0]):
                best = (r, np.array([0.0, -1.0, 0.0]))
        return best


Ramp = Terrain   # 지난 진단의 이름


# ── 사건 생성 ──

def simulate(channel: str, duration: float, walk: W.Walk = W.Walk(), *, terrain: Terrain | None = None,
             echo: str = "point", beta_deg: float | None = None, beta_fn: Callable[[float], float] | None = None,
             predict: str = "center", beta_pred_deg: float | None = None,
             q_world=Q_ID, q_body=Q_ID, cross_axis: float = 0.0, drift_dps: float = 0.0, err_from: float = 0.0,
             seed: int = 0, P: Params = P_DEFAULT) -> list[W.Event]:
    """일반 사건 생성기. echo="point"·terrain=None·predict="center"·오차 하나면 walk.simulate_walk와 같다.
    q_est = q_world ⊗ q ⊗ q_body (t ≥ err_from). drift_dps: 주입과 같은 좌표계에서 x축 둘레로 시간에 비례하는 오차.
    beta_deg: β_참 [°] (없으면 US.BETA), beta_fn(t): β_참(t) [°]. beta_pred_deg: 예측 β (없으면 β_참의 상수값).
    echo·predict의 원뿔 모형은 아래 초음파에만 의미가 있다(ToF 존, 위 초음파는 점)."""
    if channel != "us" and (echo != "point" or predict != "center"):
        raise ValueError("원뿔 모형은 아래 초음파에만")
    rng = np.random.default_rng(seed)
    rate, e_list, t_body, sig, r_max = W._channel(channel, P)
    beta0 = P.US_BETA_SI if beta_deg is None else math.radians(beta_deg)
    beta_pred = beta0 if beta_pred_deg is None else math.radians(beta_pred_deg)
    if predict == "effective":
        e_pred = [q_rotate(q_from_axis_angle(E_X, -beta_pred), e) for e in e_list]
    elif predict in ("center", "ustar"):
        e_pred = e_list
    else:
        raise ValueError(predict)
    Rx = _cross_axis_R(cross_axis)
    n_g = walk.n_ground()
    shaft = unit(P.MNT_CANE_AXIS_SHAFT_BODY)
    body_err = not np.allclose(q_body, Q_ID)
    events = []
    for k in range(int(duration * rate)):
        t = k / rate
        q = walk.q(t)
        if t >= err_from:
            q_est = q_mul(q_mul(q_world, q), q_body)
            if drift_dps:
                qd = q_from_axis_angle(E_X, math.radians(drift_dps * (t - err_from)))
                q_est = q_mul(q_est, qd) if body_err else q_mul(qd, q_est)
        else:
            q_est = q
        beta_t = beta0 if beta_fn is None else math.radians(beta_fn(t))
        walking = True
        if terrain is None:
            m_true = -n_g / walk.h(t, q, P)
        else:
            y_p = terrain.y_person(t)
            walking = terrain.walking(t)
            grip = P.MNT_USER_GRIP_H_SI + walk.bob_amp * math.sin(2 * math.pi * walk.f_bob * t)
            p_imu = np.array([0.0, y_p, terrain.zg(y_p) + grip]) + P.MNT_D_PIVOT_SI * (q_to_R(q) @ shaft)
            m_true = None
        samples, u_true, normals = [], [], []
        for e, ep in zip(e_list, e_pred):
            tt, uu = ray_world(q, e, t_body)
            n_hit = n_g
            if terrain is None:
                r = intersect(m_true, tt, uu)
                if r is not None and echo == "cone_low":
                    h = 1.0 / float(np.linalg.norm(m_true))
                    sin_a = h * float(np.dot(m_true, uu))
                    h_s = h * (1.0 - float(np.dot(m_true, tt)))
                    r = h_s / math.sin(min(math.asin(sin_a) + beta_t, math.pi / 2))
            else:
                r, nh = terrain.hit(p_imu + tt, uu, beta_t if echo == "cone_low" else None)
                n_hit = n_g if nh is None else nh
            if r is not None:
                r = r + sig * rng.standard_normal()
                if r_max is not None and r > r_max:
                    r = None
            te, ue = ray_world(q_est, unit(Rx @ ep), t_body)
            samples.append(Sample(te, ue, r, sig, beta_pred if predict == "ustar" else None))
            u_true.append(uu)
            normals.append(n_hit)
        n_ev = normals[len(normals) // 2] if terrain is not None else n_g
        ev = W.Event(t, samples, m_true, u_true, n_ev)
        ev.walking = walking
        ev.normals = normals
        events.append(ev)
    return events


# ── 지표: 포착, F1 헛양성, I8, D4 ──

@dataclass
class D4Cfg:
    lost_t: float
    duty_min: float


def run_diag(channel: str, events, walk: W.Walk, P: Params = P_DEFAULT, warmup: float = 0.0,
             d4: D4Cfg | None = None) -> dict:
    """ChannelSim + 식 6-1 양성 + 채널 경보 유지 + (선택) D4 배제·복귀. T̂_sw = 스윕 반주기."""
    sim = W.ChannelSim(channel, P)
    hold = f1.F1Hold(P)
    T_sw = 1.0 / (2.0 * walk.f_sweep)
    rec = []
    lk_start, excl, ok_since, t_alert = None, False, None, None
    alerts, recoveries = [], 0
    for ev in events:
        toks = sim.step(ev)
        npos = 0
        for tok in toks:
            if tok.cls != Cls.INVALID and f1.sample_positive(tok, channel, sim.sig_th, P=P):
                npos += 1
                hold.positive(channel, ev.t, tok.x)
        rho = sim.rho_now
        alarm = hold.active(ev.t, True, T_sw)
        walking = getattr(ev, "walking", True)
        locked = sim.mode == W.Mode.LOCKED
        ok = not locked and rho is not None and rho >= P.GND_RHO_LOCK
        lk_start = (ev.t if lk_start is None else lk_start) if (walking and locked) else None
        rec.append({"t": ev.t, "mode": int(sim.mode), "walking": walking, "alarm": alarm, "pos": npos,
                    "valid": sum(tok.cls != Cls.INVALID for tok in toks),
                    "ground": sum(tok.cls == Cls.GROUND for tok in toks),
                    "lost": locked or (rho is not None and rho < P.GND_RHO_LOCK), "ok": ok,
                    "r": [s.r for s in ev.samples]})
        if d4 is not None:
            if not excl:
                if lk_start is not None and ev.t - lk_start >= d4.lost_t:
                    win = [e["alarm"] for e in rec if e["t"] > ev.t - d4.lost_t]
                    if np.mean(win) >= d4.duty_min:
                        excl, t_alert, ok_since = True, ev.t, None
                        alerts.append(ev.t - lk_start)
            else:
                ok_since = (ev.t if ok_since is None else ok_since) if ok else None
                if ok_since is not None and ev.t - ok_since >= P.GND_LOCK_T_SI:
                    excl, ok_since = False, None
                    recoveries += 1
        rec[-1]["excluded"] = excl
        rec[-1]["alarm_out"] = alarm and not excl
    out = summarize_diag(rec, P, warmup)
    out["locked_runs"] = locked_runs(rec)
    if d4 is not None:
        out["d4"] = {"alerts": alerts, "recoveries": recoveries,
                     "excluded_frac": float(np.mean([e["excluded"] for e in rec if e["t"] > warmup])),
                     "alarm_out": float(np.mean([e["alarm_out"] for e in rec if e["t"] > warmup])),
                     "end_excluded": rec[-1]["excluded"]}
    return out


def locked_runs(rec) -> list[dict]:
    """WALK 중 LOCKED 연속 구간마다 길이와 그 구간의 경보 듀티(D4 값을 로그 분포로 정하기 위한 원자료)."""
    runs, cur = [], []
    for e in rec + [{"mode": -1, "walking": False}]:
        if e["walking"] and e["mode"] == int(W.Mode.LOCKED):
            cur.append(e)
        elif cur:
            runs.append({"t0": cur[0]["t"], "len": cur[-1]["t"] - cur[0]["t"],
                         "duty": float(np.mean([x["alarm"] for x in cur]))})
            cur = []
    return runs


def _i8_check(rec, P: Params) -> dict:
    """§6.1 아래 초음파 무효: 고착(FLT.US_STUCK: HOLD 동안 r 변동 ≤ DR) 또는 무에코 FLT.US_NOECHO_INVALID 지속."""
    ts = [e["t"] for e in rec]
    r0 = [e["r"][0] for e in rec]
    stuck = noecho = False
    j = 0
    run_start = None
    for i, (t, r) in enumerate(zip(ts, r0)):
        if r is None:
            run_start = t if run_start is None else run_start
            if t - run_start >= P.FLT_US_NOECHO_INVALID_SI:
                noecho = True
        else:
            run_start = None
        while ts[j] < t - P.FLT_US_STUCK_HOLD_SI:
            j += 1
        win = [x for x in r0[j:i + 1] if x is not None]
        if t - ts[j] >= P.FLT_US_STUCK_HOLD_SI * 0.99 and win and max(win) - min(win) <= P.FLT_US_STUCK_DR_SI:
            stuck = True
    return {"stuck": stuck, "noecho": noecho, "i8_alert": stuck or noecho}


def summarize_diag(rec, P: Params, warmup: float) -> dict:
    rec_w = [e for e in rec if e["t"] > warmup]
    lost = [e for e in rec_w if e["lost"]]
    ok = [e for e in rec_w if not e["lost"]]
    share = lambda xs, k: (sum(e[k] for e in xs) / sum(e["valid"] for e in xs)) if xs and sum(e["valid"] for e in xs) else None
    alarm = lambda xs: (sum(e["alarm"] for e in xs) / len(xs)) if xs else None
    t_cap, start = None, None
    for e in rec:
        if e["ok"]:
            start = e["t"] if start is None else start
            if e["t"] - start >= P.GND_LOCK_T_SI:
                t_cap = start
                break
        else:
            start = None
    modes = [e["mode"] for e in rec]
    entered = int(W.Mode.LOCKED) in modes
    exited = entered and any(m != int(W.Mode.LOCKED) for m in modes[modes.index(int(W.Mode.LOCKED)):])
    out = {
        "lost_frac": len(lost) / len(rec_w) if rec_w else None,
        "ground_share": share(rec_w, "ground"),
        "pos_share_lost": share(lost, "pos"), "pos_share_ok": share(ok, "pos"),
        "alarm_lost": alarm(lost), "alarm_ok": alarm(ok), "alarm_all": alarm(rec_w),
        "t_capture": t_cap, "locked_entered": entered, "locked_exited": exited,
        "locked_frac": sum(m == int(W.Mode.LOCKED) for m in modes) / len(modes),
        "end_ok": rec[-1]["ok"],
    }
    if rec and len(rec[0]["r"]) == 1:
        out.update(_i8_check(rec, P))
    return out


# ── 작업 ──

def q_up(deg: float, frame_axis=E_X):
    return q_from_axis_angle(frame_axis, math.radians(deg)) if deg else Q_ID


D1 = {"echo": "cone_low", "predict": "ustar"}     # D1 승인안 모형(아래 초음파)


def _inj(inj: str):
    if inj == "world":
        return {"q_world": W.q_v1(), "cross_axis": P_DEFAULT.IMU_CROSS_AXIS_FRAC}
    if inj == "body":
        return {"q_body": W.q_v1(), "cross_axis": P_DEFAULT.IMU_CROSS_AXIS_FRAC}
    return {}


def job_mm(args):
    """모형 불일치: β_가정 vs β_참(상수 또는 노면 교대). walk 장면 기본(피치 ±3°, 스윕 ±30°), 평지."""
    beta_a, beta_t, alt, seed, inj, dur, n_seeds, roll, predict = args
    w = W.seeded(W.Walk(roll_deg=roll), seed, n_seeds)
    fn = None
    if alt:   # 노면 교대: alt_T s마다 β_참이 beta_t ± alt
        fn = lambda t, b=beta_t, s=alt: b + (s if int(t // 4.0) % 2 == 0 else -s)
    kw = dict(echo="cone_low", beta_deg=beta_t, beta_fn=fn, predict=predict, beta_pred_deg=beta_a)
    base = W.run("us", simulate("us", dur, w, seed=seed, **kw))
    ev = simulate("us", dur, w, seed=seed, **kw, **_inj(inj))
    inj_r = W.run("us", ev) if inj != "none" else base
    d = run_diag("us", ev, w, warmup=5.0)
    return {"beta_a": beta_a, "beta_t": beta_t, "alt": alt, "seed": seed, "inj": inj, "roll": roll, "predict": predict,
            "base": base.__dict__, "run": inj_r.__dict__,
            "v1": W.v1_judge(base, inj_r) if inj != "none" else None, "diag": d}


def job_ramp(args):
    channel, seed, dur, terrain, n_seeds = args
    w = W.seeded(W.Walk(), seed, n_seeds)
    kw = D1 if channel == "us" else {}
    ev = simulate(channel, dur, w, terrain=terrain, seed=seed, **kw)
    t0 = terrain.y0 / terrain.v
    return {"channel": channel, "seed": seed, "slope": terrain.slope_deg,
            "all": run_diag(channel, ev, w),
            "pre": run_diag(channel, [e for e in ev if e.t < t0 - 3.0], w, warmup=5.0),
            "post": run_diag(channel, ev, w, warmup=t0 + 5.0)}


def job_v1b(args):
    channel, db, slope, seed, dur, n_seeds = args
    w = W.seeded(W.Walk(yaw_amp_deg=15.0, pitch_amp_deg=1.0, slope_deg=float(slope)), seed, n_seeds)
    kw = D1 if channel == "us" else {}
    ev = simulate(channel, dur, w, q_world=q_up(0.3), q_body=q_up(db), seed=seed, **kw)
    return {"channel": channel, "db": db, "slope": slope, "seed": seed, "diag": run_diag(channel, ev, w)}


D4_GRID = [(lt, dm) for lt in (2.0, 3.0, 5.0, 8.0) for dm in (0.5, 0.8, 0.95)]


def job_d4(args):
    """D4 분포·맞바꿈. kind: 정상 장면(앞 벽 1.0·0.4 m/s, 옆 벽 0.5 m) 또는 놓침 장면(β 불일치, 급경사)."""
    name, kind, channel, seed, dur, scene, n_seeds = args
    w = W.seeded(W.Walk(), seed, n_seeds)
    ev = simulate(channel, dur, w, seed=seed, **scene)
    res = {"name": name, "kind": kind, "channel": channel, "seed": seed, "runs": None, "grid": {}}
    for lt, dm in D4_GRID:
        d = run_diag(channel, ev, w, d4=D4Cfg(lt, dm))
        res["runs"] = d["locked_runs"]
        res["grid"][f"{lt:g}/{dm:g}"] = d["d4"] | {"alarm_all": d["alarm_all"]}
    return res


def d4_scenes():
    us = D1
    return [
        ("앞 벽 1.0 m/s", "정상", "us", dict(terrain=Terrain(wall_y=8.0, v=1.0), **us)),
        ("앞 벽 0.4 m/s", "정상", "us", dict(terrain=Terrain(wall_y=8.0, v=0.4), **us)),
        ("옆 벽 0.5 m", "정상", "us", dict(terrain=Terrain(side_x=0.5), **us)),
        ("β 불일치(참 0°·가정 22°)", "놓침", "us", dict(echo="cone_low", beta_deg=0.0, predict="ustar", beta_pred_deg=22.0)),
        ("오르막 8° 출발", "놓침", "us", dict(terrain=Terrain(y0=-5.0, slope_deg=8.0), **us)),
        ("앞 벽 1.0 m/s", "정상", "tof", dict(terrain=Terrain(wall_y=8.0, v=1.0))),
        ("옆 벽 0.5 m", "정상", "tof", dict(terrain=Terrain(side_x=0.5))),
    ]


def pool_map(fn, jobs, workers=None):
    with ProcessPoolExecutor(max_workers=workers or os.cpu_count()) as ex:
        return list(ex.map(fn, jobs, chunksize=1))


# ── 표 ──

def _med(xs, fmt="{:.2f}", scale=1.0):
    xs = [x * scale for x in xs if x is not None and not (isinstance(x, float) and math.isnan(x))]
    if not xs:
        return "—"
    md, lo, hi = float(np.median(xs)), min(xs), max(xs)
    return fmt.format(md) if fmt.format(lo) == fmt.format(hi) else f"{fmt.format(md)} [{fmt.format(lo)}–{fmt.format(hi)}]"


def _k(flags):
    k, n = sum(bool(f) for f in flags), len(flags)
    return f"{k}/{n}" + (" **갈림**" if 0 < k < n else "")


def table_mm(rows) -> str:
    out = ["| 예측 | 롤 ° | β 가정 ° | β 참 ° | 노면 교대 ± ° | 주입 | ground_share | 지면 놓침 % | 잔차 RMS cm | V1 통과 | 헛경보 켜짐 % |",
           "|" + "---|" * 11]
    keys = sorted({(r["predict"], r["roll"], r["beta_a"], r["beta_t"], r["alt"], r["inj"]) for r in rows},
                  key=lambda k: (k[0] != "ustar", k[1], k[2], k[3], k[4], ["none", "world", "body"].index(k[5])))
    for pr, roll, ba, bt, alt, inj in keys:
        rs = [r for r in rows if (r["predict"], r["roll"], r["beta_a"], r["beta_t"], r["alt"], r["inj"]) == (pr, roll, ba, bt, alt, inj)]
        out.append(f"| {dict(ustar='u*', effective='고정 실효', center='중심')[pr]} | {roll:g} | {ba:g} | {bt:g} | {alt:g} | "
                   f"{dict(none='없음', world='세계 3°', body='몸체 3°')[inj]} | {_med([r['run']['ground_share'] for r in rs])} | "
                   f"{_med([r['diag']['lost_frac'] for r in rs], '{:.0f}', 100)} | {_med([r['run']['resid_rms'] for r in rs], '{:.1f}', 100)} | "
                   f"{'—' if inj == 'none' else _k([r['v1']['pass'] for r in rs])} | {_med([r['diag']['alarm_all'] for r in rs], '{:.0f}', 100)} |")
    return "\n".join(out) + "\n"


def table_v1b(rows) -> str:
    out = ["| 채널 | 몸체 δ_b ° | 출발 경사 ° | 포착 시드 | 포착까지 s | LOCKED 진입 | LOCKED 탈출 | LOCKED % | 끝에 포착 상태 |",
           "|" + "---|" * 9]
    keys = sorted({(r["channel"], r["db"], r["slope"]) for r in rows}, key=lambda k: (k[0] != "us", k[1], k[2]))
    for ch, db, sl in keys:
        rs = [r["diag"] for r in rows if (r["channel"], r["db"], r["slope"]) == (ch, db, sl)]
        out.append(f"| {ch} | {db:g} | {sl:+g} | {_k([d['t_capture'] is not None for d in rs])} | "
                   f"{_med([d['t_capture'] for d in rs], '{:.1f}')} | {_k([d['locked_entered'] for d in rs])} | "
                   f"{_k([d['locked_exited'] for d in rs])} | {_med([d['locked_frac'] for d in rs], '{:.0f}', 100)} | "
                   f"{_k([d['end_ok'] for d in rs])} |")
    return "\n".join(out) + "\n"


def table_ramp(rows) -> str:
    out = ["| 채널 | 경사 ° | 구간 | ground_share | 지면 놓침 % | 헛경보 켜짐 % | LOCKED 진입 | LOCKED 탈출 | 끝에 포착 상태 | I8 알림 |",
           "|" + "---|" * 10]
    for ch in ("us", "tof"):
        for sl in sorted({r["slope"] for r in rows}):
            rs = [r for r in rows if r["channel"] == ch and r["slope"] == sl]
            if not rs:
                continue
            for part, name in (("pre", "평지"), ("post", "경사 진입 뒤")):
                ds = [r[part] for r in rs]
                out.append(f"| {ch} | {sl:+g} | {name} | {_med([d['ground_share'] for d in ds])} | "
                           f"{_med([d['lost_frac'] for d in ds], '{:.0f}', 100)} | {_med([d['alarm_all'] for d in ds], '{:.0f}', 100)} | "
                           f"{_k([r['all']['locked_entered'] for r in rs]) if part == 'post' else '—'} | "
                           f"{_k([r['all']['locked_exited'] for r in rs]) if part == 'post' else '—'} | "
                           f"{_k([d['end_ok'] for d in ds])} | {_k([r['all'].get('i8_alert') for r in rs]) if ch == 'us' else '—'} |")
    return "\n".join(out) + "\n"


def table_d4(rows) -> str:
    out = ["### LOCKED 연속 구간 분포 (WALK 중, 시드 전체)\n",
           "| 채널 | 장면 | 종류 | 구간 수 | 길이 s p50 [p95, 최대] | 듀티 p50 [최소] |", "|" + "---|" * 6]
    names = []
    for r in rows:
        if (r["channel"], r["name"]) not in names:
            names.append((r["channel"], r["name"]))
    for ch, nm in names:
        rs = [r for r in rows if (r["channel"], r["name"]) == (ch, nm)]
        runs = [x for r in rs for x in r["runs"]]
        L = [x["len"] for x in runs]
        D = [x["duty"] for x in runs]
        lstr = "—" if not L else f"{np.median(L):.1f} [{np.percentile(L, 95):.1f}, {max(L):.1f}]"
        dstr = "—" if not D else f"{np.median(D):.2f} [{min(D):.2f}]"
        out.append(f"| {ch} | {nm} | {rs[0]['kind']} | {len(runs)} | {lstr} | {dstr} |")
    out += ["\n### 후보 (lost_t, duty_min) 맞바꿈 — 값 결정 아님\n",
            "정상 장면: 배제가 일어난 시드 수(낮을수록 좋음). 놓침 장면: 알림까지(LOCKED 시작부터) s와 배제 뒤 남은 경보 %.\n",
            "| lost_t s / duty_min | " + " | ".join(f"{ch} {nm}" for ch, nm in names) + " |",
            "|" + "---|" * (len(names) + 1)]
    for lt, dm in D4_GRID:
        key = f"{lt:g}/{dm:g}"
        cells = []
        for ch, nm in names:
            rs = [r for r in rows if (r["channel"], r["name"]) == (ch, nm)]
            g = [r["grid"][key] for r in rs]
            if rs[0]["kind"] == "정상":
                cells.append(f"배제 {_k([len(x['alerts']) > 0 for x in g])}")
            else:
                al = [x["alerts"][0] for x in g if x["alerts"]]
                cells.append(f"알림 {_k([len(x['alerts']) > 0 for x in g])}, {_med(al, '{:.1f}')} s, 경보 {_med([x['alarm_out'] for x in g], '{:.0f}', 100)} %")
        out.append(f"| {key} | " + " | ".join(cells) + " |")
    return "\n".join(out) + "\n"


def main(argv=None) -> int:
    from . import walk_plot as WP
    ap = argparse.ArgumentParser(description="S2 사전 반증 진단 v2: D1 모형 불일치, A3·B(D1), D4 분포 (S2 선행, 실기 미검증)")
    ap.add_argument("--out", type=Path, default=Path("../results/s2_pre/diag_v2"))
    ap.add_argument("--seeds", type=int, default=10)
    a = ap.parse_args(argv)
    a.out.mkdir(parents=True, exist_ok=True)
    write_provenance(a.out, "ref.diag", vars(a))
    S, NS = range(a.seeds), a.seeds

    mm_jobs = []
    for ba in (7.5, 15.0, 22.0):
        for bt in sorted({0.0, max(ba - 5.0, 0.0), ba, ba + 5.0, ba + 10.0}):
            for inj in ("none", "world", "body"):
                mm_jobs += [(ba, bt, 0.0, s, inj, 40.0, NS, 0.0, "ustar") for s in S]
        for alt in (2.5, 5.0):
            for inj in ("none", "body"):
                mm_jobs += [(ba, ba, alt, s, inj, 40.0, NS, 0.0, "ustar") for s in S]
    for roll in (10.0, 20.0):
        for pr in ("ustar", "effective"):
            for inj in ("none", "body"):
                mm_jobs += [(22.0, 22.0, 0.0, s, inj, 40.0, NS, roll, pr) for s in S]
    mm = pool_map(job_mm, mm_jobs)
    ramps = [Terrain(y0=20.0, slope_deg=sl) for sl in (5.0, 8.0, -5.0, -8.0)]
    a3 = pool_map(job_ramp, [(ch, s, 50.0, tr, NS) for ch in ("us", "tof") for tr in ramps for s in S])
    v1b = pool_map(job_v1b, [(ch, db, sl, s, 60.0, NS) for ch in ("us", "tof") for db in (0.0, 0.5, 1.0)
                             for sl in range(-6, 7) for s in S])
    d4 = pool_map(job_d4, [(nm, kind, ch, s, 40.0, sc, NS) for nm, kind, ch, sc in d4_scenes() for s in S])
    (a.out / "diag_v2.json").write_text(json.dumps({"mm": mm, "a3": a3, "v1b": v1b, "d4": d4}, ensure_ascii=False,
                                                   default=float), encoding="utf-8")
    figs = []
    for sl in (5.0, 8.0):
        tr = []
        W.run("us", simulate("us", 50.0, W.Walk(), terrain=Terrain(y0=20.0, slope_deg=sl), seed=0, **D1), trace=tr)
        p = a.out / f"a3_ramp{sl:g}_us_d1.svg"
        p.write_text(WP.figure(tr, f"아래 초음파(D1 u*), 평지 → 오르막 {sl:g}° (t0 = 20 s)",
                               "S2 선행·실기 미검증, 시드 0, 오차 없음, 1.0 m/s(장면 입력). ③은 중심 광선 기준"), encoding="utf-8")
        figs.append(p)
    md = ["# S2 사전 반증 진단 v2 — D1 모형 불일치, A3·B(D1), D4 분포. S2 선행, 실기 미검증\n\n",
          f"시드 {a.seeds}개(잡음 + 피치 위상). 값은 중앙값 [최소–최대], 'k/n'은 해당 시드 수. 명세·레지스트리 변경 없음.\n",
          "아래 초음파는 D1 모형(원뿔 아래 끝 에코, 표본마다 u*(c, n̂; β_가정)). ToF는 그대로.\n\n",
          "## 1. D1 모형 불일치 (평지, 피치 ±3°, 스윕 ±30°)\n",
          "β 참 0°는 '에코가 원뿔 중심에서 옴'(아래 끝 모형이 틀린 경우). 노면 교대는 4 s마다 β 참이 β ± 값으로 바뀜.\n",
          "롤 행은 u*와 지난 초안(몸체 x축으로 내린 고정 실효 벡터)의 비교.\n\n", table_mm(mm),
          "\n## 2. 평지 → 경사 전환 (D1, y0 = 20 m, 1.0 m/s, 오차 없음)\n", table_ramp(a3),
          "\n## 3. V1b 포착 (D1, 스윕 ±15°, 피치 1°, 세계 0.3° + 몸체 δ_b, 출발 경사 −6…+6°, 60 s)\n", table_v1b(v1b),
          "\n## 4. D4 분포와 맞바꿈 (40 s)\n", table_d4(d4),
          "\n## 그림\n", *[f"- `{p.name}`\n" for p in figs]]
    (a.out / "diag_v2.md").write_text("".join(md), encoding="utf-8")
    print(a.out / "diag_v2.md")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

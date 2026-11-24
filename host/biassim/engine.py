"""DLL 호출, 잡음 자료, 장면 시간표(정지·보행 조각을 이어 ω·f·시각 배열을 만든다)."""
from __future__ import annotations

import ctypes as C
import math
from dataclasses import dataclass, field
from functools import lru_cache
from pathlib import Path

import numpy as np

from cane_log.params import G_STD, params as P

BATCH = 17                    # FIFO 묶음 표본 수(IMU.FIFO_WATERMARK_T 약 10 ms × 실측 1713 Hz). 시험 입력
US = 1e6                      # 단위 정의
EV_DTYPE = np.dtype([("t", "<u8"), ("type", "<i4"), ("flags", "<i4"), ("b", "<f4", 3), ("bc", "<f4", 3),
                     ("T", "<f4"), ("lam", "<f4")], align=True)
ENTER, REAPPLY, MOVING = 0, 1, 2
ACCEPT, FIRST, AGREE, REJECT = 1, 2, 4, 8
V_CUR, V_A, V_B, V_C, V_FW = 0, 1, 2, 3, 4


@dataclass(frozen=True)
class Config:
    name: str
    variant: int
    gap_min: float = 0.0
    t_agree: float = 0.0


CONFIGS = ([Config("0", V_CUR)] + [Config(f"A gap{g}", V_A, gap_min=g) for g in (0, 2, 5, 10)]
           + [Config(f"B T{t}", V_B, t_agree=t) for t in (5, 10, 20, 30, 60)] + [Config("C", V_C)])


FW = Config("FW", V_FW)      # 지금 펌웨어(stopinit.c 원본)


@lru_cache(maxsize=None)
def _dll(path: str):
    d = C.CDLL(path)
    d.bs_run.restype = C.c_int
    return d


def _ptr(a, ty):
    return a.ctypes.data_as(C.POINTER(ty))


@dataclass
class Result:
    ev: np.ndarray
    still_share: float


def run(dll: Path, cfg: Config, w, f, t, dt: float, reset=None) -> Result:
    n = len(t)
    cap = 4096 + n // 200
    ev = np.zeros(cap, EV_DTYPE)
    sn, ln = C.c_int(), C.c_int()
    ne = _dll(str(dll)).bs_run(
        _ptr(w, C.c_float), _ptr(f, C.c_float), _ptr(t, C.c_uint64), _ptr(reset, C.c_uint8) if reset is not None else None,
        n, BATCH, C.c_float(dt), cfg.variant, C.c_float(cfg.gap_min), C.c_float(cfg.t_agree),
        ev.ctypes.data_as(C.c_void_p), cap, C.byref(sn), C.byref(ln))
    if ne < 0:
        raise RuntimeError("사건 배열이 넘쳤다")
    return Result(ev[:ne], sn.value / max(ln.value, 1))


def walk_yaw_err_deg(dll: Path, b_err, T: float, dt: float, amp: float = math.radians(190.0), freq: float = 1.0) -> float:
    """바이어스 오차 b_err(b̂ − 참, rad/s)로 T초 걸은 뒤 방위 오차 [°](±180 안). 스윕은 명세 §4.3의 최대 190 °/s, 1 Hz"""
    q = (C.c_float * 4)()
    be = (C.c_float * 3)(*[float(x) for x in b_err])
    _dll(str(dll)).bs_walk_err(be, C.c_float(T), C.c_float(dt), C.c_float(amp), C.c_float(freq), q)
    a = math.degrees(2.0 * math.atan2(q[3], q[0]))
    return (a + 180.0) % 360.0 - 180.0


# ───────────────────────── 잡음

@dataclass
class Noise:
    """w [rad/s], f [m/s²] (보정 전). white면 축별 앨런 N의 백색 잡음을 만든다."""
    w: np.ndarray | None
    f: np.ndarray | None
    fs: float
    f_scale: float = 1.0        # 가속도 크기 보정 배율(S7, STILL.TH = 3일 때만 1이 아니다)

    def take(self, rng, n: int):
        if self.w is None:
            bias = np.radians([0.58, -0.68, -0.31])
            nd = np.full(3, P.IMU_GYRO_ND_SI) * math.sqrt(self.fs)
            fm = np.array([0.0, 0.0, -0.9704 * G_STD])
            return (bias + nd * rng.standard_normal((n, 3)), (fm + 0.018 * rng.standard_normal((n, 3))) * self.f_scale,
                    bias)
        o = int(rng.integers(0, len(self.w) - n))
        w = np.asarray(self.w[o:o + n], np.float64)
        return w, np.asarray(self.f[o:o + n], np.float64) * self.f_scale, w.mean(0)


def load_log(path: Path, cache: Path) -> Path:
    """로그의 IMU 레코드를 SI 배열로 뽑아 cache(.npz 아님: w.npy, f.npy, meta.npy)에 둔다. 이미 있으면 그대로."""
    cache.mkdir(parents=True, exist_ok=True)
    key = np.array([path.stat().st_size, path.stat().st_mtime_ns])
    if (cache / "meta.npy").exists() and np.array_equal(np.load(cache / "key.npy"), key):
        return cache
    from array import array

    from cane_log.reader import iter_records
    raw, t = array("h"), array("Q")
    for r in iter_records(path.read_bytes()):
        if r.name == "IMU":
            raw.frombytes(r.payload[:12])
            t.append(r.t_us)
    a = np.array(raw, np.int16).reshape(-1, 6)
    np.save(cache / "w.npy", (a[:, :3] * P.IMU_SENS_G_SI).astype(np.float32))
    np.save(cache / "f.npy", (a[:, 3:] * P.IMU_SENS_XL_SI).astype(np.float32))
    tt = np.array(t, np.uint64)
    np.save(cache / "t.npy", tt)
    np.save(cache / "meta.npy", np.array([(len(tt) - 1) * US / float(tt[-1] - tt[0])]))
    np.save(cache / "key.npy", key)
    return cache


def open_noise(cache: Path | None, f_scale: float = 1.0) -> Noise:
    if cache is None:
        return Noise(None, None, 1713.0, f_scale)
    return Noise(np.load(cache / "w.npy", mmap_mode="r"), np.load(cache / "f.npy", mmap_mode="r"),
                 float(np.load(cache / "meta.npy")[0]), f_scale)


# ───────────────────────── 시간표

EDGE_S = 1.2                  # 보행 조각의 앞뒤에 넣는 움직임(정지 창 1 s보다 길게). 시험 입력
WALK_W = 1.0                  # rad/s, 보행 흉내 각속도 진폭. 시험 입력
WALK_F = 2.0                  # m/s², 보행 흉내 가속도 진폭. 시험 입력
SHOCK_F = 3.0                 # m/s², STILL 깜빡임을 만드는 흔들림. 시험 입력


@dataclass
class Timeline:
    """조각 목록 → 배열. 시각은 조각 시작 기준 초."""
    fs: float
    pieces: list = field(default_factory=list)   # (종류, 길이 s, 기록할 길이 s, 건너뛸 시간 s, 덧붙임)
    t: float = 1.0

    def still(self, T: float, rot=None, db=None, shocks=()):
        """rot: f(τ배열) → (n, 3) rad/s 회전, db: 참 바이어스 변화 f(절대 시각 배열) → (n, 3), shocks: [(τ0, 길이)]. 반환 (시작, 끝) 절대 s"""
        t0 = self.t
        self.pieces.append(("still", T, t0, rot, db, tuple(shocks)))
        self.t += T
        return t0, self.t

    def walk(self, T: float, db=None):
        t0 = self.t
        if T <= 2 * EDGE_S:
            self.pieces.append(("walk", T, t0, None, db, ()))
        else:
            self.pieces.append(("walk", EDGE_S, t0, None, db, ()))
            self.pieces.append(("walk", EDGE_S, t0 + T - EDGE_S, None, db, ()))
        self.t += T
        return t0, self.t

    def arrays(self, noise: Noise, rng):
        ns = [int(round(p[1] * self.fs)) for p in self.pieces]
        n = sum(ns)
        w, f, truth = noise.take(rng, n)
        w, f = w.copy(), f.copy()
        t = np.empty(n)
        i = 0
        for (kind, _, t0, rot, db, shocks), m in zip(self.pieces, ns):
            tau = np.arange(m) / self.fs
            sl = slice(i, i + m)
            t[sl] = t0 + tau
            if kind == "walk":
                w[sl, 2] += WALK_W * np.sin(2 * np.pi * tau + 1.0)
                f[sl, 0] += WALK_F * np.sin(2 * np.pi * 1.8 * tau)
            if rot is not None:
                w[sl] += rot(tau)
            if db is not None:
                w[sl] += db(t0 + tau)
            for a, d in shocks:
                q = (tau >= a) & (tau < a + d)
                f[sl, 0] += np.where(q, SHOCK_F * np.sin(2 * np.pi * 8.0 * tau), 0.0)
            i += m
        return (np.ascontiguousarray(w, np.float32), np.ascontiguousarray(f, np.float32),
                np.ascontiguousarray(np.round(t * US), np.uint64), truth)


def trapezoid(omega: float, T: float, axis, ramp: float = 1.0, t0: float = 0.0, step_on: bool = False):
    """[t0, t0 + T]에서 omega까지 ramp초로 오르내리는 회전(짧으면 세모). step_on = 처음부터 omega(도는 중에 멈춤). omega rad/s"""
    axis = np.asarray(axis, float)
    r = min(ramp, T / 2.0)

    def fn(tau):
        x = tau - t0
        up = np.where(x >= 0.0, 1.0, 0.0) if step_on else x / r
        s = np.clip(np.minimum(up, (T - x) / r), 0.0, 1.0)
        return omega * s[:, None] * axis
    return fn


# ───────────────────────── 측정값

def gate0(T: float, nd_si: float = None) -> float:
    nd = P.IMU_GYRO_ND_SI if nd_si is None else nd_si
    return P.GND_BIAS_GATE_K_SIGMA * nd / math.sqrt(T) + P.GND_BIAS_GATE_ABS_SI


def err_of(ev, truth) -> np.ndarray:
    """사건마다 축 최대 |b̂ − 참| [rad/s]. truth: (3,) 또는 사건 수 × 3"""
    return np.abs(ev["b"].astype(np.float64) - truth).max(1) if len(ev) else np.zeros(0)


def at(ev, t_s: float) -> int:
    """시각 t_s까지의 마지막 사건 번호(없으면 −1)"""
    return int(np.searchsorted(ev["t"], int(round(t_s * US)), side="right")) - 1


def b_at(ev, t_s: float) -> np.ndarray:
    i = at(ev, t_s)
    return ev["b"][i].astype(np.float64) if i >= 0 else np.zeros(3)


def still_between(ev, t0: float, t1: float) -> bool:
    """[t0, t1] 안에 STILL 판정(진입·재적용)이 있었나"""
    s = ev["type"] != MOVING
    q = (ev["t"] >= t0 * US) & (ev["t"] <= t1 * US)
    return bool(np.any(s & q))


def rot_metrics(ev, truth, t0: float, t1: float, nd_si: float | None = None) -> dict:
    """회전이 든 정지 [t0, t1](t0 = 회전 시작, t1 = 정지 끝). 사건마다 오차와, 그때 게이트가 원래 허용하는 폭을 비교한다.
    폭 = k·σ_b̂(T = 2·STILL.WIN) + abs + D·(t − 회전 전 마지막 수용) + 회전 전 오차. 연속 일치로 바꾼 것은 이 폭과 상관이 없어야 한다"""
    pre = b_at(ev, t0)
    pre_err = float(np.abs(pre - truth).max())
    acc = (ev["flags"] & (ACCEPT | FIRST | AGREE)) != 0
    i = np.nonzero(acc & (ev["t"] < t0 * US))[0]
    t_acc = float(ev["t"][i[-1]]) / US if len(i) else t0
    q = (ev["t"] >= t0 * US) & (ev["t"] <= t1 * US)
    v = ev[q]
    if not len(v):
        return {"max": pre_err, "excess": -1.0, "agree": False, "be": pre - truth, "still": False}
    e = err_of(v, truth)
    bound = gate0(2.0 * P.STILL_WIN_SI, nd_si) + P.STILL_BIAS_DRIFT_SI * (v["t"] / US - t_acc) + pre_err
    k = int(np.argmax(e))
    j = int(np.argmax(e > bound)) if np.any(e > bound) else -1
    # 폭을 넘긴 첫 사건까지 일치 교체가 있었으면 일치 규칙 탓, 아니면 게이트가 조금씩 따라간 것(안과 무관)
    agree = bool(np.any((v["flags"][: (j + 1) if j >= 0 else len(v)] & AGREE) != 0))
    return {"max": float(e.max()), "excess": float((e - bound).max()), "agree": agree,
            "be": v["b"][k].astype(float) - truth, "still": still_between(ev, t0, t1)}


def recovery(ev, truth_fn, t_from: float, tol: float) -> tuple[float, int]:
    """t_from 뒤 오차가 tol 안으로 들어와 끝까지 유지되기 시작한 시각까지 [s]와 그때까지의 정지 수. 못 하면 (inf, 전체 정지 수)"""
    q = (ev["t"] >= t_from * US) & (ev["type"] != MOVING)
    e = ev[q]
    if not len(e):
        return math.inf, 0
    err = np.abs(e["b"].astype(float) - truth_fn(e["t"] / US)).max(1)
    bad = np.nonzero(err > tol)[0]
    ent = np.cumsum(e["type"] == ENTER)
    if not len(bad):
        return float(e["t"][0] / US - t_from), int(ent[0])
    if bad[-1] == len(e) - 1:
        return math.inf, int(ent[-1])
    j = bad[-1] + 1
    return float(e["t"][j] / US - t_from), int(ent[j])

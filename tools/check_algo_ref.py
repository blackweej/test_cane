#!/usr/bin/env python3
"""algo C 구현 ↔ Python 기준 구현 비교 (시험 3 T3-3.1의 앞 단계, 명세 §12.2 "host/ref ↔ replay 허용 오차").

  python tools/check_algo_ref.py --harness build/host/ge_vec.exe

지금 보는 것: 지면 추정(식 5-1a·5-1–5-9)과 분류(§5.7). host/ref/synth.py로 만든 합성 사건을 같은 순서(§3.3)로
C 하네스(firmware/test/ge_vec.c)와 host/ref.GroundEst에 넣고 비교한다.
  - 표본마다: 분류가 같다(다르면 d가 문턱에서 TOL_BORDER 안일 때만 허용), z·x·d·z_g 차 ≤ TOL_LEN
  - 사건마다: m의 상대 차 ≤ TOL_M_REL, σ_θ·σ_h의 상대 차 ≤ TOL_Q_REL
C는 판정을 float32로, 기준 구현은 float64로 하므로 비트 일치가 아니라 허용 오차 비교다(명세 §12.2 표 둘째 줄).
허용 오차는 이 비교 도구의 정의라 레지스트리 키가 아니다(판정 문턱이 아니다). 위반이면 종료 코드 1.
"""
from __future__ import annotations

import argparse
import subprocess
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "host"))
sys.path.insert(0, str(Path(__file__).resolve().parent))
from _cli import setup_stdio  # noqa: E402
from cane_log.params import params as P  # noqa: E402
from ref import synth  # noqa: E402
from ref.geom import q_from_axis_angle  # noqa: E402
from ref.f1_alarm import beta as f1_beta, half_width, sample_positive  # noqa: E402
from ref.ground_est import Cls, GroundEst, Sample  # noqa: E402

TOL_LEN = 2e-4        # m. float32 판정의 거리·높이 차
TOL_BORDER = 2e-4     # m. 분류가 다를 때 d가 문턱에서 이만큼 안이면 경계 사례로 본다
TOL_M_REL = 2e-4      # ‖Δm‖/‖m‖
TOL_Q_REL = 2e-3      # σ_θ, σ_h 상대 차
US_PER_S = 1_000_000  # 단위 정의


def scenarios():
    """(이름, 채널, 사건 목록, 회전 사건 번호→q_C). 장면 수치는 시험 입력이다."""
    rng = np.random.default_rng(7)
    flat = synth.plane_m([0.0, 0.0, 1.0], 0.93)
    tilt = synth.plane_m([0.05, -0.03, 1.0], 0.93)
    out = []
    ev = synth.simulate("tof", 12.0, flat, rng=rng)
    out.append(("ToF 평지", "tof", ev, {}))
    ev = synth.simulate("tof", 12.0, tilt, rng=rng)
    out.append(("ToF 기운 평면 + 회전", "tof", ev, {60: q_from_axis_angle([1.0, 0.2, 0.0], np.radians(1.5))}))
    ev = synth.simulate("us", 40.0, flat, rng=rng)
    ev = [(t, [Sample(s.t, s.u, s.r, s.sigma_r, P.US_BETA_SI) for s in ss]) for t, ss in ev]   # D1
    out.append(("아래 초음파 D1", "us", ev, {}))
    # 장애물: 앞 WALL_Y m 연직 벽(광선이 벽에 먼저 닿으면 그 거리). F1 양성이 나오는 장면
    ev = synth.simulate("tof", 12.0, flat, rng=rng)
    out.append(("ToF 앞 벽 1.2 m", "tof", [(t, [_wall(s, WALL_TOF) for s in ss]) for t, ss in ev], {}))
    ev = synth.simulate("us", 40.0, flat, rng=rng)
    ev = [(t, [_wall(Sample(s.t, s.u, s.r, s.sigma_r, P.US_BETA_SI), WALL_US) for s in ss]) for t, ss in ev]
    # D1에서 아래 초음파는 지면 예상 거리(u* 방향, 약 US.R_GROUND)보다 GND.M 넘게 가까운 물체만 NEAR로 본다
    out.append(("아래 초음파 D1 앞 벽 0.8 m", "us", ev, {}))
    return out


WALL_TOF, WALL_US = 1.2, 0.8   # m. 시험 장면


def _wall(s: Sample, wall_y: float) -> Sample:
    if s.u[1] <= 0.0:
        return s
    r_w = (wall_y - s.t[1]) / s.u[1]
    if r_w <= 0.0 or (s.r is not None and s.r <= r_w):
        return s
    return Sample(s.t, s.u, r_w, s.sigma_r, s.beta)


def build_script(channel: str, events, rot) -> str:
    lines = [f"I {0 if channel == 'us' else 1} {P.GND_PRIOR_H_INIT_SI:.9g}"]
    for k, (t, samples) in enumerate(events):
        if k in rot:
            q = rot[k]
            lines.append("R " + " ".join(f"{x:.9g}" for x in q))
        lines.append("B")
        for s in samples:
            r = 0.0 if s.r is None else s.r
            beta = 0.0 if s.beta is None else s.beta
            vals = list(s.t) + list(s.u) + [r, s.sigma_r, beta]
            lines.append("S " + " ".join(f"{x:.9g}" for x in vals) + f" {0 if s.r is None else 1}")
        lines.append("A")
        lines.append(f"E {int(round(t * US_PER_S)) + US_PER_S}")
    return "\n".join(lines) + "\n"


def run_ref(channel: str, events, rot):
    """반환: 사건마다 [(토큰, F1 양성, 그 사건 앞 σ_θ)], [(m, 품질)]"""
    est = GroundEst(channel, P)
    toks_all, evs = [], []
    for k, (t, samples) in enumerate(events):
        if k in rot:
            est.rotate(rot[k])
        sig = est.quality()[0]   # 이 사건 앞의 σ_θ (C 하네스와 같다)
        est.begin()
        toks = [est.judge(s) for s in samples]
        f1 = [tok.cls != Cls.INVALID and sample_positive(tok, channel, sig, P=P) for tok in toks]
        for tok in toks:
            if tok.cls == Cls.GROUND:
                est.add(tok)
        est.solve()
        toks_all.append([(tok, pos, sig) for tok, pos in zip(toks, f1)])
        evs.append((est.m.copy(), est.quality()))
    return toks_all, evs


def compare(name, channel, events, rot, harness) -> list[str]:
    script = build_script(channel, events, rot)
    res = subprocess.run([str(Path(harness).resolve())], input=script, capture_output=True, text=True)
    if res.returncode != 0:
        return [f"{name}: 하네스 종료 코드 {res.returncode} {res.stderr.strip()}"]
    lines = res.stdout.split("\n")
    s_lines = [ln.split() for ln in lines if ln.startswith("S ")]
    e_lines = [ln.split() for ln in lines if ln.startswith("E ")]
    toks_all, evs = run_ref(channel, events, rot)
    bad = []
    flat = [tok for toks in toks_all for tok in toks]
    if len(s_lines) != len(flat) or len(e_lines) != len(evs):
        return [f"{name}: 줄 수가 다르다(S {len(s_lines)}/{len(flat)}, E {len(e_lines)}/{len(evs)})"]
    n_cls_diff = n_border = 0
    n_f1_diff = n_f1_border = n_f1_pos = 0
    max_len = max_m = max_q = 0.0
    for sl, (tok, f1_ref, sig) in zip(s_lines, flat):
        cls, d, z, x, _se, zg, _w = int(sl[1]), *map(float, sl[2:8])
        pos = int(sl[8])
        n_f1_pos += pos
        if pos != int(f1_ref) and cls == int(tok.cls):
            w = half_width(tok.r, tok.sin_eps, f1_beta(channel, P), sig)
            edges = (tok.z - w - P.F1_BAND_Z_HI_SI, tok.z + w - P.F1_BAND_Z_LO_SI, tok.x - P.F1_BAND_X_MAX_SI)
            if any(abs(e) <= TOL_BORDER for e in edges):
                n_f1_border += 1
            else:
                n_f1_diff += 1
        if cls != int(tok.cls):
            if tok.d is not None and any(abs(tok.d - lim) <= TOL_BORDER for lim in
                                         (P.GND_M_SI, P.GND_G_R_SI, -P.GND_G_R_SI)):
                n_border += 1
            else:
                n_cls_diff += 1
            continue
        if tok.z is not None:
            max_len = max(max_len, abs(z - tok.z), abs(x - tok.x), abs(zg - tok.z_g))
        if tok.d is not None:
            max_len = max(max_len, abs(d - tok.d))
    for el, (m, (st, sh)) in zip(e_lines, evs):
        mc = np.array([float(v) for v in el[1:4]])
        max_m = max(max_m, float(np.linalg.norm(mc - m) / np.linalg.norm(m)))
        max_q = max(max_q, abs(float(el[4]) - st) / st, abs(float(el[5]) - sh) / sh)
    print(f"  {name}: 표본 {len(flat)}, 사건 {len(evs)}, 분류 차 {n_cls_diff}(경계 {n_border}), "
          f"F1 양성 {n_f1_pos}·차 {n_f1_diff}(경계 {n_f1_border}), "
          f"거리·높이 차 최대 {max_len:.2e} m, m 상대 차 최대 {max_m:.2e}, 품질 상대 차 최대 {max_q:.2e}")
    if n_cls_diff:
        bad.append(f"{name}: 경계가 아닌 분류 차 {n_cls_diff}")
    if n_f1_diff:
        bad.append(f"{name}: 경계가 아닌 F1 양성 차 {n_f1_diff}")
    if max_len > TOL_LEN:
        bad.append(f"{name}: 거리·높이 차 {max_len:.2e} > {TOL_LEN}")
    if max_m > TOL_M_REL:
        bad.append(f"{name}: m 상대 차 {max_m:.2e} > {TOL_M_REL}")
    if max_q > TOL_Q_REL:
        bad.append(f"{name}: 품질 상대 차 {max_q:.2e} > {TOL_Q_REL}")
    return bad


def main(argv=None) -> int:
    setup_stdio()
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--harness", required=True, help="build/host의 ge_vec 실행 파일")
    a = ap.parse_args(argv)
    print("check_algo_ref: 지면 추정 C ↔ host/ref")
    bad = []
    for name, ch, ev, rot in scenarios():
        bad += compare(name, ch, ev, rot, a.harness)
    for b in bad:
        print(f"  위반: {b}")
    print("check_algo_ref: " + ("위반 있음" if bad else "통과"))
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())

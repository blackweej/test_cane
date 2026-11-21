"""V1 주입 시계열 그림 (SVG, 의존성 없음). S2 선행, 실기 미검증.

패널(시간축 공유, 패널마다 축 하나):
1. ground_share (1 s 창) = 창 안 GROUND / 유효 표본
2. 추정기 모드 (§5.5, walk.ChannelSim 해석)
3. 실효 피치 오차 = α_참 − α_추정 [°]. 양수면 추정 광선이 더 얕다 → r̂가 길어져 NEAR 쪽
4. d = r̂ − r [m]과 분류 게이트: +GND.M(NEAR), ±GND.G_R(GROUND), −GND.Z_D/sin α(FAR)
5. 참 광선 내림각 α [°] (피치 진동이 광선을 얼마나 눕히는지)

사용: python -m ref.walk_plot --out ../results/s2_pre
"""
from __future__ import annotations

import argparse
from pathlib import Path

from cane_log.params import params as P

from . import walk as W
from .ground_est import Cls

WIDTH, LEFT, RIGHT, PANEL_H, GAP, TOP = 960, 78, 150, 120, 34, 56

STYLE = """
<style>
.viz-root { --surface-1:#fcfcfb; --text-primary:#0b0b0b; --text-secondary:#52514e; --grid:#e4e3df; --axis:#8a8984;
  --s1:#2a78d6; --s2:#eb6834; --s3:#1baf7a; --s4:#eda100; --s5:#e87ba4; --s6:#008300; --s7:#6250d6; }
@media (prefers-color-scheme: dark) { :root:where(:not([data-theme="light"])) .viz-root {
  --surface-1:#1a1a19; --text-primary:#f0efec; --text-secondary:#c3c2b7; --grid:#2e2e2c; --axis:#6d6c66;
  --s1:#3987e5; --s2:#d95926; --s3:#199e70; --s4:#c98500; --s5:#d55181; --s6:#008300; --s7:#9085e9; } }
:root[data-theme="dark"] .viz-root { --surface-1:#1a1a19; --text-primary:#f0efec; --text-secondary:#c3c2b7;
  --grid:#2e2e2c; --axis:#6d6c66; --s1:#3987e5; --s2:#d95926; --s3:#199e70; --s4:#c98500; --s5:#d55181; --s6:#008300; --s7:#9085e9; }
text { font-family: system-ui, "Malgun Gothic", sans-serif; fill: var(--text-secondary); font-size: 12px; }
.title { fill: var(--text-primary); font-size: 15px; font-weight: 600; }
.ptitle { fill: var(--text-primary); font-size: 12.5px; font-weight: 600; }
.grid { stroke: var(--grid); stroke-width: 1; }
.axis { stroke: var(--axis); stroke-width: 1; }
.gate { stroke: var(--text-secondary); stroke-width: 1.2; stroke-dasharray: 5 4; fill: none; }
.line { fill: none; stroke-width: 2; stroke-linejoin: round; }
</style>"""

CLS_COLOR = {Cls.GROUND: "var(--s1)", Cls.NEAR: "var(--s2)", Cls.FAR: "var(--s3)", Cls.DEAD: "var(--s4)"}
MODE_COLOR = {W.Mode.NORMAL: "var(--s5)", W.Mode.PRIOR: "var(--s6)", W.Mode.LOCKED: "var(--s7)", W.Mode.COLD: "var(--axis)"}


def _esc(s: str) -> str:
    return s.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")


class Panel:
    def __init__(self, idx: int, title: str, y0: float, y1: float, t1: float, unit: str, ticks):
        self.top = TOP + idx * (PANEL_H + GAP)
        self.title, self.y0, self.y1, self.t1, self.unit, self.ticks = title, y0, y1, t1, unit, ticks
        self.w = WIDTH - LEFT - RIGHT

    def X(self, t):
        return LEFT + self.w * t / self.t1

    def Y(self, v):
        v = min(max(v, self.y0), self.y1)
        return self.top + PANEL_H * (1 - (v - self.y0) / (self.y1 - self.y0))

    def frame(self) -> list[str]:
        s = [f'<text class="ptitle" x="{LEFT}" y="{self.top - 8}">{_esc(self.title)}</text>']
        for v in self.ticks:
            y = self.Y(v)
            s.append(f'<line class="grid" x1="{LEFT}" x2="{LEFT + self.w}" y1="{y:.1f}" y2="{y:.1f}"/>')
            s.append(f'<text x="{LEFT - 8}" y="{y + 4:.1f}" text-anchor="end">{v:g}</text>')
        s.append(f'<text x="{LEFT - 8}" y="{self.top - 8}" text-anchor="end">{_esc(self.unit)}</text>')
        s.append(f'<line class="axis" x1="{LEFT}" x2="{LEFT + self.w}" y1="{self.top + PANEL_H}" y2="{self.top + PANEL_H}"/>')
        return s

    def polyline(self, ts, vs, color, cls="line", extra="") -> str:
        pts = " ".join(f"{self.X(t):.1f},{self.Y(v):.1f}" for t, v in zip(ts, vs) if v is not None)
        return f'<polyline class="{cls}" stroke="{color}" points="{pts}" {extra}/>'

    def label(self, v, text, color="var(--text-secondary)") -> str:
        return f'<text x="{LEFT + self.w + 8}" y="{self.Y(v) + 4:.1f}" style="fill:{color}">{_esc(text)}</text>'


def window_share(trace, win: float) -> list[float | None]:
    out, j, g, v = [], 0, 0, 0
    for i, e in enumerate(trace):
        g += e["ground"]
        v += e["valid"]
        while trace[j]["t"] <= e["t"] - win:
            g -= trace[j]["ground"]
            v -= trace[j]["valid"]
            j += 1
        out.append(g / v if v else None)
    return out


def figure(trace, title: str, subtitle: str, d_stride: int = 1) -> str:
    ts = [e["t"] for e in trace]
    t1 = ts[-1]
    gs = window_share(trace, P.GND_RHO_WIN_SI)
    eff = [e["eff_pitch"] for e in trace]
    alpha = [e["alpha_true"] for e in trace]
    lo_e, hi_e = min(min(eff), -1.0), max(max(eff), 4.0)
    a_lo, a_hi = min(alpha) - 1, max(alpha) + 1
    panels = [
        Panel(0, "① ground_share (1 s 창)", 0, 1, t1, "", [0, 0.5, 1]),
        Panel(1, "② 추정기 모드 (§5.5)", 0, 1, t1, "", []),
        Panel(2, "③ 실효 피치 오차 α참 − α추정 (양수 = 추정 광선이 더 얕음)", lo_e, hi_e, t1, "°",
              [v for v in range(int(lo_e), int(hi_e) + 1)]),
        Panel(3, "④ d = r̂ − r 와 분류 게이트", -0.5, 0.8, t1, "m", [-0.4, -0.2, 0, 0.2, 0.4, 0.6, 0.8]),
        Panel(4, "⑤ 참 광선 내림각 α", a_lo, a_hi, t1, "°",
              [v for v in range(int(a_lo) + 1, int(a_hi) + 1) if v % 2 == 0]),
    ]
    H = TOP + len(panels) * (PANEL_H + GAP) + 30
    s = [f'<svg xmlns="http://www.w3.org/2000/svg" class="viz-root" viewBox="0 0 {WIDTH} {H}" width="{WIDTH}" height="{H}"'
         f' role="img" aria-label="{_esc(title)}">', STYLE,
         f'<rect width="{WIDTH}" height="{H}" style="fill:var(--surface-1)"/>',
         f'<text class="title" x="{LEFT}" y="24">{_esc(title)}</text>',
         f'<text x="{LEFT}" y="42">{_esc(subtitle)}</text>']
    for p in panels:
        s += p.frame()
    p0, p1, p2, p3, p4 = panels
    s.append(p0.polyline(ts, gs, "var(--s1)"))
    s.append(f'<line class="gate" x1="{LEFT}" x2="{LEFT + p0.w}" y1="{p0.Y(P.GND_RHO_LOCK):.1f}" y2="{p0.Y(P.GND_RHO_LOCK):.1f}"/>')
    s.append(p0.label(P.GND_RHO_LOCK, f"RHO_LOCK {P.GND_RHO_LOCK:g}"))
    # 모드 띠
    i = 0
    seen = []
    while i < len(trace):
        m = trace[i]["mode"]
        j = i
        while j + 1 < len(trace) and trace[j + 1]["mode"] == m:
            j += 1
        x0, x1 = p1.X(ts[i]), p1.X(ts[j] + (ts[1] - ts[0]))
        name = W.Mode(m).name
        s.append(f'<rect x="{x0:.1f}" y="{p1.top + 20}" width="{max(x1 - x0 - 1, 1):.1f}" height="{PANEL_H - 40}" rx="2" '
                 f'style="fill:{MODE_COLOR[W.Mode(m)]}"><title>{name} {ts[i]:.1f}–{ts[j]:.1f} s</title></rect>')
        if m not in seen:
            seen.append(m)
        i = j + 1
    for k, m in enumerate([W.Mode.NORMAL, W.Mode.PRIOR, W.Mode.LOCKED]):
        y = p1.top + 22 + k * 22
        s.append(f'<rect x="{LEFT + p1.w + 8}" y="{y}" width="12" height="12" rx="2" style="fill:{MODE_COLOR[m]}"/>')
        s.append(f'<text x="{LEFT + p1.w + 26}" y="{y + 10}">{m.name}</text>')
    # 실효 피치 오차
    s.append(f'<line class="axis" x1="{LEFT}" x2="{LEFT + p2.w}" y1="{p2.Y(0):.1f}" y2="{p2.Y(0):.1f}"/>')
    s.append(p2.polyline(ts, eff, "var(--s1)"))
    # d 점과 게이트
    for g, txt in ((P.GND_M_SI, "+M (NEAR)"), (P.GND_G_R_SI, "+G_R"), (-P.GND_G_R_SI, "−G_R")):
        y = p3.Y(g)
        s.append(f'<line class="gate" x1="{LEFT}" x2="{LEFT + p3.w}" y1="{y:.1f}" y2="{y:.1f}"/>')
        s.append(p3.label(g, txt))
    s.append(p3.polyline(ts, [e["far_gate"] for e in trace], "var(--text-secondary)", cls="gate"))
    s.append(p3.label(max(trace[-1]["far_gate"], -0.5), "−Z_D/sin α (FAR)"))
    for e in trace[::d_stride]:
        for d, c in e["d"]:
            if Cls(c) in CLS_COLOR:
                s.append(f'<circle cx="{p3.X(e["t"]):.1f}" cy="{p3.Y(d):.1f}" r="2.2" style="fill:{CLS_COLOR[Cls(c)]}" opacity="0.8"/>')
    for k, c in enumerate([Cls.GROUND, Cls.NEAR, Cls.FAR, Cls.DEAD]):
        y = p3.top + PANEL_H - 70 + k * 18
        s.append(f'<circle cx="{LEFT + p3.w + 14}" cy="{y}" r="4" style="fill:{CLS_COLOR[c]}"/>')
        s.append(f'<text x="{LEFT + p3.w + 24}" y="{y + 4}">{c.name}</text>')
    s.append(p4.polyline(ts, alpha, "var(--s1)"))
    s.append(f'<text x="{LEFT + p4.w / 2}" y="{p4.top + PANEL_H + 24}" text-anchor="middle">시간 [s]</text>')
    for p in panels:
        for tt in range(0, int(t1) + 1, 5):
            s.append(f'<text x="{p.X(tt):.1f}" y="{p.top + PANEL_H + 13}" text-anchor="middle" font-size="10">{tt}</text>')
    s.append("</svg>")
    return "\n".join(s)


CASES = [("p1_y30", 1.0, 30.0), ("p3_y30", 3.0, 30.0), ("p3_y45", 3.0, 45.0)]


def make(out: Path, duration: float = 40.0, frame: str = "world", seed: int = 0) -> list[Path]:
    out.mkdir(parents=True, exist_ok=True)
    paths = []
    for name, pa, ya in CASES:
        w = W.seeded(W.Walk(pitch_amp_deg=pa, yaw_amp_deg=ya), seed)
        ev = W.simulate_walk("us", duration, w, q_err=W.q_v1(), err_frame=frame,
                             cross_axis=P.IMU_CROSS_AXIS_FRAC, seed=seed)
        trace: list = []
        r = W.run("us", ev, trace=trace)
        title = f"아래 초음파, V1 주입 {W.DELTA_V1_DEG:g}° ({'세계' if frame == 'world' else '몸체'} 좌표) — 피치 ±{pa:g}°, 스윕 ±{ya:g}°"
        sub = (f"S2 선행·실기 미검증, 시드 {seed}. ground_share {r.ground_share:.2f}, NORMAL {100 * r.normal_share:.0f} %, "
               f"LOCKED {100 * r.locked_share:.0f} %, 전체 표본 잔차 RMS {100 * r.resid_rms:.1f} cm")
        p = out / f"v1_ts_us_{name}_{frame}.svg"
        p.write_text(figure(trace, title, sub), encoding="utf-8")
        paths.append(p)
    return paths


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", type=Path, default=Path("../results/s2_pre"))
    ap.add_argument("--frame", default="world", choices=["world", "body"])
    ap.add_argument("--duration", type=float, default=40.0)
    a = ap.parse_args(argv)
    for p in make(a.out, a.duration, a.frame):
        print(p)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

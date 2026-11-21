"""균일성 3상태 기준 구현 (식 6-8, 명세 §6.6). 단위는 mm. Pico algo/f5_compare.c는 아직 없다."""
from __future__ import annotations

import math

import numpy as np

SEVERE, UNIFORM, UNDECIDED = "severe", "uniform", "undecided"
K_SIGMA = 3     # 식 6-8의 계수. 레지스트리에 키가 없어 식 그대로 쓴다


def _sigma_med(h, s):
    """med를 준 단의 σ. n이 짝수면 가운데 둘을 √((σ_a² + σ_b²)/4)로 합친다 [제안]."""
    order = np.argsort(h)
    n = len(h)
    if n % 2:
        return s[order[n // 2]]
    a, b = s[order[n // 2 - 1]], s[order[n // 2]]
    return math.sqrt((a * a + b * b) / 4)


def judge(h, s, tau, rule_n2=True) -> str:
    """(식 6-8) n ≥ 3: max_k |h_k − med(h)| > max(τ, 3√(σ_k² + σ_med²)). n = 2: |h1 − h2| > max(τ, 3√(σ1² + σ2²))."""
    h, s = np.asarray(h, dtype=float), np.asarray(s, dtype=float)
    n = len(h)
    if n <= 1 or (n == 2 and not rule_n2):
        return UNDECIDED
    if n == 2:
        return SEVERE if abs(h[0] - h[1]) > max(tau, K_SIGMA * math.hypot(s[0], s[1])) else UNIFORM
    med, s_med = float(np.median(h)), _sigma_med(h, s)
    for hk, sk in zip(h, s):
        if abs(hk - med) > max(tau, K_SIGMA * math.hypot(sk, s_med)):
            return SEVERE
    return UNIFORM


def judge_median_n2(h, s, tau) -> str:
    """반례용: n = 2에도 중앙값 편차를 쓰는 옛 규칙. 20 mm 차이가 10 mm 편차로 보여 놓친다."""
    h, s = np.asarray(h, dtype=float), np.asarray(s, dtype=float)
    if len(h) != 2:
        return judge(h, s, tau)
    dev = abs(h[0] - h[1]) / 2
    return SEVERE if dev > max(tau, K_SIGMA * math.hypot(s[0], s[1])) else UNIFORM

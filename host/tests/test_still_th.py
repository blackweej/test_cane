"""s1.still_th: 정답을 아는 합성 데이터로 영점·배율 복원과 Λ(식 4-4) 확인."""
import numpy as np

from cane_log.params import G_STD, params as P
from s1.still_th import BLOCK, fit_ok, lam, worst_pose


def test_fit_recovers_offset_and_scale_with_tilted_faces():
    o, k = np.array([-0.003, -0.024, 0.034]), np.array([1.004, 0.997, 1.005])
    u = np.vstack([np.eye(3), -np.eye(3)]) + np.random.default_rng(1).uniform(-0.15, 0.15, (6, 3))   # 약 8° 기운 면
    u /= np.linalg.norm(u, axis=1)[:, None]
    oh, kh, _ = fit_ok(u * k + o)
    assert np.allclose(oh, o, atol=1e-6) and np.allclose(kh, k, atol=1e-6)


def test_worst_pose_is_offset_direction():
    o = np.array([0.0, 0.03, 0.0])
    t, u = worst_pose(o, np.ones(3))
    assert abs(t - (0.03 * G_STD / P.STILL_SIG_F_SI) ** 2) < 1e-2 and u[1] ** 2 > 0.99


def test_lambda_matches_eq_4_4_directly():
    rng = np.random.default_rng(2)
    fs = 1713.0
    k = int(round(2.0 * P.STILL_WIN_SI * fs / BLOCK)) * BLOCK
    w = np.radians([0.5, -0.7, -0.3]) + np.radians(0.2) * rng.standard_normal((4 * k, 3))
    f = np.array([0.3, -1.5, 10.1]) + 0.05 * rng.standard_normal((4 * k, 3))
    pose, mot, _ = lam(w, f, fs)
    for i in (0, 37, len(pose) - 1):
        fi, wi = f[i * BLOCK:i * BLOCK + k], w[i * BLOCK:i * BLOCK + k]
        a = fi.sum(0) / np.linalg.norm(fi.sum(0))
        direct = (((fi - G_STD * a) ** 2).sum(1) / P.STILL_SIG_F_SI ** 2 + (wi ** 2).sum(1) / P.STILL_SIG_W_SI ** 2).mean()
        assert abs(pose[i] + mot[i] - direct) < 1e-8 * direct

"""ik_finish 누운 물체 중심 (시선 방향). 2026-12-10: 시선과 가로로 누운 병의 중심을 9 cm 가깝게 잡던 문제."""
import math
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import ik_finish as ikf  # noqa: E402

L, R, C = ikf.LENGTH["pet"], 0.033, 0.25  # 페트 길이, 반지름, 카메라(원점)에서 병 중심까지 시선 거리
RAY = np.array([1.0, 0.0])


def visible_points(theta, near_hidden=False, n=2000, seed=0):
    """바닥 평면에 투영한, 카메라 쪽에서 보이는 누운 원통 점들. theta = 장축과 시선(+x)의 각."""
    rng = np.random.default_rng(seed)
    s = rng.uniform(-L / 2, L / 2, n)        # 장축 방향
    t = rng.uniform(-R, R, n)                # 단면 폭
    axis, perp = np.array([math.cos(theta), math.sin(theta)]), np.array([-math.sin(theta), math.cos(theta)])
    P = np.array([C, 0.0]) + np.outer(s, axis) + np.outer(t, perp)
    # 위에서 약 45° 로 내려다봄: 단면의 시선 방향 성분이 +0.7 R 넘는 뒤쪽은 안 보임
    P = P[t * (perp @ RAY) <= 0.7 * R]
    if near_hidden:                          # 손가락이 앞쪽 절반을 가림
        P = P[P @ RAY >= C]
    return P


def centre(P):
    along = P @ RAY
    return ikf.lying_mid(along, L, ikf.axis_cos(P, RAY), R)


def test_crosswise_bottle_centre_not_pulled_in():
    P = visible_points(math.pi / 2)
    assert centre(P) == pytest.approx(C, abs=0.02)
    assert ikf.lying_mid(P @ RAY, L) < C - 0.06  # 예전 규칙 (θ = 0 가정): 9 cm 가깝게


def test_lengthwise_bottle_fully_visible():
    assert centre(visible_points(0.0)) == pytest.approx(C, abs=0.02)


def test_lengthwise_bottle_near_end_hidden():
    assert centre(visible_points(0.0, near_hidden=True)) == pytest.approx(C, abs=0.02)


def test_oblique_bottle():
    assert centre(visible_points(math.radians(45))) == pytest.approx(C, abs=0.025)


def test_round_blob_keeps_old_assumption():
    rng = np.random.default_rng(1)
    P = np.array([C, 0.0]) + rng.normal(0, 0.01, (500, 2))
    assert ikf.axis_cos(P, RAY) == 1.0


@pytest.mark.parametrize("deg", [0, 15, 30, 45, 60, 75, 90])
@pytest.mark.parametrize("hidden", [False, True])
def test_any_angle_within_3cm(deg, hidden):
    for seed in range(3):
        assert centre(visible_points(math.radians(deg), near_hidden=hidden, seed=seed)) == pytest.approx(C, abs=0.03)

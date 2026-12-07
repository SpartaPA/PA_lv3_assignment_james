"""act_pick_server 의 바닥 투영 (ROS 없이)."""
import math
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
pytest.importorskip("rclpy")
pytest.importorskip("recycle_interfaces")
import act_pick_server as s  # noqa: E402

K = [600.0, 0.0, 320.0, 0.0, 600.0, 240.0, 0.0, 0.0, 1.0]


def camera_looking_down(height, pitch_down):
    """odom 원점 위 height 에서 +x 를 보며 pitch_down 만큼 아래를 보는 광학 좌표계 (z 앞, x 오른쪽, y 아래)."""
    c, sn = math.cos(pitch_down), math.sin(pitch_down)
    z = np.array([c, 0.0, -sn])        # 광학축
    x = np.array([0.0, -1.0, 0.0])     # 화면 오른쪽 = 로봇 오른쪽 (−y)
    y = np.cross(z, x)                 # 화면 아래
    return np.column_stack([x, y, z]), np.array([0.0, 0.0, height])


def test_center_pixel_hits_floor_ahead():
    R, t = camera_looking_down(0.4, math.radians(45))
    p, depth = s.floor_point(K, R, t, 320, 240)
    assert p[:2] == pytest.approx([0.4, 0.0], abs=1e-9)
    assert depth == pytest.approx(0.4 * math.sqrt(2), abs=1e-9)


def test_looking_up_gives_none():
    R, t = camera_looking_down(0.4, math.radians(-10))
    assert s.floor_point(K, R, t, 320, 240) == (None, None)


def test_box_bottom_center_plus_half_depth():
    R, t = camera_looking_down(0.4, math.radians(45))
    # 아래 가장자리가 화면 가운데에 오는 상자, 폭 60 px
    c, w, h, dist = s.box_to_object(K, R, t, [290, 180, 350, 240], 0.02)
    assert c == pytest.approx([0.42, 0.0], abs=1e-9)   # 바닥 닿는 점 0.40 + 반 깊이 0.02
    assert dist == pytest.approx(0.4, abs=1e-9)
    assert w == pytest.approx(60 * 0.4 * math.sqrt(2) / 600, abs=1e-9)


def test_box_right_of_center_is_right_of_robot():
    R, t = camera_looking_down(0.4, math.radians(45))
    c, *_ = s.box_to_object(K, R, t, [400, 200, 440, 240], 0.0)
    assert c[1] < 0.0  # 화면 오른쪽 = 로봇 오른쪽

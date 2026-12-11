"""2026-12-07 --aim-geom tests (CPU, no ROS): round trip through the URDF camera model."""
import math

import numpy as np
import pytest

import act_runner as ar

TABLE = ar.load_urdf(ar.DEFAULT_URDF)
K = [607.0, 0.0, 320.0, 0.0, 607.0, 240.0, 0.0, 0.0, 1.0]
REST = [-2.36, -2.85, 0.72, 0.65]


def project(q4, point):
    cam = ar.frame_pose(TABLE, q4, "camera_color_optical_frame")
    local = cam[:3, :3].T @ (np.asarray(point, float) - cam[:3, 3])
    return K[0] * local[0] / local[2] + K[2], K[4] * local[1] / local[2] + K[5]


def joint1_axis_xy(q4):
    child = next(link for link, entry in TABLE.items() if entry[1] == "joint1")
    return ar.frame_pose(TABLE, q4, child)[:2, 3]


@pytest.mark.parametrize("q1", [-2.36, -2.86, -1.86])
@pytest.mark.parametrize("point", [(0.20, 0.0, 0.04), (0.18, -0.10, 0.04), (0.22, 0.08, 0.04)])
def test_geom_aim_points_arm_plane_at_target(q1, point):
    q4 = [q1, *REST[1:]]
    u, v = project(q4, point)
    if not (0 <= u < 640 and 0 <= v < 480):
        pytest.skip("target outside this view")
    j1, target = ar.geom_aim_j1(TABLE, q4, u, v, K, point[2])
    assert np.allclose(target, point, atol=1e-6)
    axis = joint1_axis_xy(q4)
    bearing = math.atan2(point[1] - axis[1], point[0] - axis[0])
    assert j1 == pytest.approx(bearing + ar.AIM_J1_ZERO, abs=1e-9)


def test_geom_aim_differs_from_pixel_aim_by_camera_offset():
    # target straight ahead of the camera axis is NOT straight ahead of the arm plane
    q4 = list(REST)
    j1, target = ar.geom_aim_j1(TABLE, q4, 320.0, 300.0, K, 0.04)
    assert j1 is not None
    assert abs(j1 - q4[0]) > math.radians(2)  # pixel aim would give 0


def test_geom_aim_rejects_ray_above_horizon():
    assert ar.geom_aim_j1(TABLE, REST, 320.0, -5000.0, K, 0.04) == (None, None)


def test_options_present():
    src = open(ar.__file__, encoding="utf-8").read()
    assert '"--aim-geom"' in src and '"--aim-z"' in src

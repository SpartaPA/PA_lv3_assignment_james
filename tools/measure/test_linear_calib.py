"""linear_calib 계산 테스트 (ROS 없이): python3 -m unittest tools/measure/test_linear_calib.py"""
import math
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from linear_calib import (base_motion, corrections, odom_progress, parse_plan, profile_speed,  # noqa: E402
                          should_stop, summarize)
from rotation_calib import icp2d, rot  # noqa: E402


def room_scan(pose, n=360):
    """3 × 2 m 방 + 기둥 하나를 레이저 pose(x, y, yaw) 에서 본 점 (레이저 좌표)."""
    walls = [((-1.5, -1.0), (1.5, -1.0)), ((1.5, -1.0), (1.5, 1.0)), ((1.5, 1.0), (-1.5, 1.0)),
             ((-1.5, 1.0), (-1.5, -1.0)), ((0.6, 0.3), (0.8, 0.3)), ((0.8, 0.3), (0.8, 0.5))]
    x, y, th = pose
    pts = []
    for k in range(n):
        a = th + 2 * math.pi * k / n
        d = np.array([math.cos(a), math.sin(a)])
        best = None
        for p, q in walls:
            p, q = np.array(p), np.array(q)
            m = np.array([d, p - q]).T
            if abs(np.linalg.det(m)) < 1e-9:
                continue
            t, u = np.linalg.solve(m, p - np.array([x, y]))
            if t > 0 and 0 <= u <= 1 and (best is None or t < best):
                best = t
        if best:
            pts.append([best * math.cos(a - th), best * math.sin(a - th)])
    return np.array(pts)


class TestLinear(unittest.TestCase):
    def test_parse_plan(self):
        self.assertEqual(parse_plan("0.5,-0.5x2"), [0.5, -0.5, -0.5])

    def test_icp_recovers_forward_move_of_base(self):
        scan_xy = (-0.024, 0.0)
        # base 가 (0, 0, 0) → (0.48, 0.02, 1°) 로 이동. 레이저 pose = base pose ∘ scan_xy
        b0, b1 = np.array([0.0, 0.0, 0.0]), np.array([0.48, 0.02, math.radians(1.0)])

        def laser(b):
            return (*(b[:2] + rot(b[2]) @ np.array(scan_xy)), b[2])
        prev, cur = room_scan(laser(b0)), room_scan(laser(b1))
        icp = icp2d(cur, prev, init=(0.0, 0.47, 0.0))
        x, y, yaw = base_motion(icp["theta"], (icp["tx"], icp["ty"]), scan_xy)
        self.assertAlmostEqual(x, 0.48, delta=0.003)
        self.assertAlmostEqual(y, 0.02, delta=0.003)
        self.assertAlmostEqual(math.degrees(yaw), 1.0, delta=0.1)

    def test_odom_progress_along_start_heading(self):
        self.assertAlmostEqual(odom_progress(1, 1, math.pi / 2, 1.1, 1.5), 0.5)
        self.assertAlmostEqual(odom_progress(0, 0, 0, -0.3, 0.05), -0.3)

    def test_profile_slows_down_and_stops_before_target(self):
        a, delay, dec = 0.45, 0.11, 0.5
        self.assertEqual(profile_speed(1.0, 0.0, a, delay, 0.02, 0.26), 0.26)
        self.assertLess(profile_speed(0.02, 0.1, a, delay, 0.02, 0.26), 0.1)
        self.assertTrue(should_stop(0.026 * 0.11 + 0.026 ** 2 / 1.0 + 0.0005, 0.026, delay, dec, 0.001))
        self.assertFalse(should_stop(0.2, 0.26, delay, dec, 0.001))

    def test_corrections_from_known_wheels(self):
        # 실제 바퀴가 설정보다 2 % 작고 (실제/odom 0.98), 오른쪽이 0.4 % 커서 전진 때 왼쪽으로 휜다
        k, dr, sep = 0.98, 0.004, 0.288
        phi = math.degrees(dr / sep)               # 1 m 당 실제 방향 변화
        rows = []
        for sgn in (1, -1) * 3:
            rows.append({"target_mm": sgn * 500, "odom_mm": sgn * 500, "lidar_mm": sgn * 500 * k,
                         "lateral_mm": 0, "lidar_yaw_deg": sgn * phi * 0.5 * k, "imu_yaw_deg": sgn * phi * 0.5 * k,
                         "odom_yaw_deg": 0, "stop_err_mm": 1, "coast_mm": 5, "v_at_stop": 0.05, "peak_v": 0.1,
                         "move_s": 5, "finish_n": 0})
        s = summarize(rows)
        self.assertAlmostEqual(s["forward"]["scale"], k, places=6)
        c = corrections(s, rot_actual_over_odom=0.904)
        self.assertAlmostEqual(c["wheel_radius_multiplier"], k, places=6)
        self.assertAlmostEqual(c["right_wheel_radius_multiplier"] / c["left_wheel_radius_multiplier"], 1 + dr,
                               delta=2e-4)
        self.assertAlmostEqual(c["wheel_separation_multiplier"], k / 0.904, places=6)


if __name__ == "__main__":
    unittest.main()

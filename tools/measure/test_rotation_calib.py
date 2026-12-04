"""회전 보정 계산 테스트 (표준 unittest, ROS 불필요). 가상 방에서 스캔을 만들어 ICP·회전 중심을 검증한다.

  python3 -m unittest tools/measure/test_rotation_calib.py -v
"""
import math
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import rotation_calib as rc  # noqa: E402

# 비대칭 방 (4 × 3 m) + 상자 두 개. 선분 [(x1,y1,x2,y2)]
ROOM = [(-1.5, -1.2, 2.5, -1.2), (2.5, -1.2, 2.5, 1.8), (2.5, 1.8, -1.5, 1.8), (-1.5, 1.8, -1.5, -1.2),
        (0.8, 0.6, 1.2, 0.6), (1.2, 0.6, 1.2, 1.0), (1.2, 1.0, 0.8, 1.0), (0.8, 1.0, 0.8, 0.6),
        (-1.0, -0.6, -0.6, -0.9)]


def cast(pose, n=720, noise=0.0, seed=0):
    """레이저 자세 (x, y, th) 에서 본 거리 배열 (angle_min 0, inc 2π/n)."""
    x, y, th = pose
    a = th + 2 * math.pi * np.arange(n) / n
    d = np.c_[np.cos(a), np.sin(a)]
    best = np.full(n, np.inf)
    for x1, y1, x2, y2 in ROOM:
        e = np.array([x2 - x1, y2 - y1])
        den = d[:, 0] * e[1] - d[:, 1] * e[0]
        with np.errstate(all="ignore"):
            t = ((x1 - x) * e[1] - (y1 - y) * e[0]) / den
            u = ((x1 - x) * d[:, 1] - (y1 - y) * d[:, 0]) / den
        hit = (t > 0) & (u >= 0) & (u <= 1)
        best = np.where(hit & (t < best), t, best)
    return best + np.random.default_rng(seed).normal(0, noise, n)


def pts(r):
    return rc.scan_points(r, 0.0, 2 * math.pi / len(r), 0.05, 8.0)


def laser_pose(base_xy, base_th, scan_xy=rc.SCAN_XY_URDF):
    p = np.asarray(base_xy) + rc.rot(base_th) @ np.asarray(scan_xy)
    return (p[0], p[1], base_th)


def rotate_about(center_body, th, start=((0.2, 0.1), 0.3)):
    """base 가 몸체 기준 점 center_body 를 중심으로 th 만큼 돈 뒤의 base 자세."""
    (bx, by), b0 = start
    c = np.array([bx, by]) + rc.rot(b0) @ np.asarray(center_body)
    b = c + rc.rot(th) @ (np.array([bx, by]) - c)
    return (b[0], b[1]), b0 + th


class ICP(unittest.TestCase):
    def test_recovers_180_with_noise(self):
        start = ((0.2, 0.1), 0.3)
        end = rotate_about((-0.01, 0.02), math.pi + 0.03, start)
        r0 = cast(laser_pose(*start), noise=0.005, seed=1)
        r1 = cast(laser_pose(*end), noise=0.005, seed=2)
        out = rc.icp2d(pts(r1), pts(r0), init=(math.pi, 0, 0))   # IMU 가 1.7° 덜 셌다고 가정
        self.assertAlmostEqual(out["theta"], math.pi + 0.03, delta=math.radians(0.1))

    def test_360_keeps_turn_count(self):
        start = ((0.2, 0.1), 0.3)
        end = rotate_about((0.0, 0.0), 2 * math.pi + 0.02, start)
        out = rc.icp2d(pts(cast(laser_pose(*end))), pts(cast(laser_pose(*start))), init=(2 * math.pi - 0.01, 0, 0))
        self.assertAlmostEqual(out["theta"], 2 * math.pi + 0.02, delta=math.radians(0.05))

    def test_static_is_zero(self):
        r = cast(laser_pose((0.2, 0.1), 0.3), noise=0.005)
        out = rc.icp2d(pts(cast(laser_pose((0.2, 0.1), 0.3), noise=0.005, seed=9)), pts(r))
        self.assertLess(math.hypot(out["tx"], out["ty"]), 0.002)
        self.assertLess(abs(out["theta"]), math.radians(0.1))


class Geometry(unittest.TestCase):
    def test_icr_from_180(self):
        true_c = (-0.008, 0.017)                     # 바퀴축 중심 기준 뒤 8 mm, 왼쪽 17 mm
        start = ((0.2, 0.1), 0.3)
        end = rotate_about(true_c, math.pi + 0.02, start)
        out = rc.icp2d(pts(cast(laser_pose(*end))), pts(cast(laser_pose(*start))), init=(math.pi, 0, 0))
        c = rc.icr_in_base(out["theta"], (out["tx"], out["ty"]))
        np.testing.assert_allclose(c, true_c, atol=0.002)
        shift = rc.base_shift(out["theta"], (out["tx"], out["ty"]))
        self.assertAlmostEqual(shift, 2 * math.hypot(*true_c) * abs(math.cos(0.01)), delta=0.003)

    def test_icr_undefined_near_full_turn(self):
        self.assertIsNone(rc.icr_in_base(2 * math.pi + 0.01, (0.001, 0.0)))

    def test_plan_and_summary(self):
        self.assertEqual(rc.parse_plan("360x2,-180"), [360, 360, -180])
        rows = [{"target_deg": 360, "imu_deg": 360.0, "lidar_deg": 361.8, "odom_deg": 361.5, "gyro_scale": 1.0,
                 "icr_x_mm": "", "icr_y_mm": "", "base_shift_mm": 5.0},
                {"target_deg": -180, "imu_deg": -180.0, "lidar_deg": -180.9, "odom_deg": -181.2, "gyro_scale": 1.0,
                 "icr_x_mm": -5.0, "icr_y_mm": 8.0, "base_shift_mm": 19.0}]
        s = rc.summarize(rows)
        self.assertAlmostEqual(s["ccw"]["gyro_scale_new"], 361.8 / 360, places=6)
        self.assertAlmostEqual(s["cw"]["gyro_scale_new"], 180.9 / 180, places=6)
        self.assertEqual(s["cw"]["icr_mm"], [-5.0, 8.0])


class MedianScans(unittest.TestCase):
    """LDS-03 처럼 스캔마다 점 개수가 달라도 중앙값을 낸다 (12-03 실물 check 에서 길이 불일치로 멈춤)."""

    def test_variable_length_scans(self):
        pose = (0.3, 0.1, 0.4)
        scans = [(cast(pose, n, 0.004, seed=n), 0.0, 2 * math.pi / n) for n in (720, 718, 723, 719, 721)]
        med = rc.median_ranges(scans)  # 첫 스캔(720) 격자
        self.assertEqual(med.size, 720)
        ref = cast(pose, 720)
        ok = np.isfinite(med) & np.isfinite(ref)
        self.assertGreater(ok.mean(), 0.97)
        # 모서리 빔 몇 개를 빼면 잡음 수준: 중앙값 오차 2 cm 이내가 99 % 이상
        self.assertGreater((np.abs(med[ok] - ref[ok]) < 0.02).mean(), 0.99)

    def test_wraps_across_start(self):
        # angle_min 이 -π 인 스캔을 0 기준 격자로 옮겨도 한 바퀴 이음매에 구멍이 없다
        r = np.arange(360, dtype=float)
        out = rc.resample_ranges(r, -math.pi, 2 * math.pi / 360, 0.0, 2 * math.pi / 360, 360)
        self.assertTrue(np.isfinite(out).all())
        self.assertEqual(out[0], 180.0)
        self.assertEqual(out[180], 0.0)

    def test_same_grid_unchanged(self):
        r = np.array([1.0, np.inf, 2.0, 3.0])
        out = rc.median_ranges([r, r.copy()])
        self.assertEqual(out[0], 1.0)
        self.assertTrue(np.isnan(out[1]))

    def test_icp_on_resampled(self):
        n0, n1 = 720, 711
        a = rc.median_ranges([(cast((0, 0, 0), n0, 0.003, 1), 0.0, 2 * math.pi / n0)])
        b = rc.median_ranges([(cast((0, 0, math.radians(30)), n1, 0.003, 2), 0.0, 2 * math.pi / n1)],
                             ref=(0.0, 2 * math.pi / n0, n0))
        icp = rc.icp2d(pts(b), pts(a), init=(math.radians(28), 0.0, 0.0))
        self.assertAlmostEqual(math.degrees(icp["theta"]), 30.0, delta=0.3)


if __name__ == "__main__":
    unittest.main()

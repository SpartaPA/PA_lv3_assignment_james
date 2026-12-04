"""측정 도구 테스트 (표준 unittest, ROS 불필요).

  python3 -m unittest discover -s tools/measure -v
"""
import copy
import math
import os
import sys
import unittest

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import check_measurements as cm  # noqa: E402
import measure_ros as mr  # noqa: E402

# 지금 코드·URDF 값과 같게 채운 실측표 (모두 "일치" 가 나와야 함)
MATCHING = {
    "robot": {"wheel_diameter_mm": 66.0, "wheel_center_distance_mm": 288.0, "wheel_outer_y_mm": 153.0,
              "body_front_mm": 125.0, "body_rear_mm": 205.0, "body_half_width_mm": 160.0},
    "camera": {"lens_x_mm": 121.1, "lens_y_mm": 32.5, "lens_z_mm": 87.5, "pitch_down_deg": 0.0,
               "depth_min_mm": 280.0,
               "depth_samples": [{"tape_x_mm": 500, "tape_y_mm": 0, "read_x_mm": 505, "read_y_mm": -5}]},
    "lidar": {"center_x_mm": -24.0, "center_z_mm": 132.0, "yaw_offset_deg": 0.0},
    "arm": {"joint1_x_mm": -80.0, "joint1_y_mm": 0.0},
    "gripper": {"samples": []},
    "odometry": {"straight": [{"odom_mm": 1000, "tape_mm": 1000}],
                 "rotation": [{"odom_deg": 360, "actual_deg": 360}]},
    "objects": {
        # 2026-12-03 실물 (코카콜라 250 ml, 몬스터볼 소다 220 ml, 초코에몽 190 ml) — 설정이 이 값으로 바뀜
        "can": {"diameter_mm": 50.0, "height_mm": 130.0, "mass_g": 15},
        "pet": {"diameter_mm": 48.0, "height_mm": 170.0, "cap_diameter_mm": 28.0, "mass_g": 20},
        "carton": {"width_mm": 45.0, "depth_mm": 33.0, "height_mm": 120.0, "mass_g": 12},
    },
}


class TestCheck(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.code = cm.load_code(cm.DEFAULT_URDF)

    def rows(self, meas):
        return cm.run_checks(meas, self.code)

    def find(self, rows, group, item_prefix):
        hits = [r for r in rows if r.group == group and r.item.startswith(item_prefix)]
        self.assertTrue(hits, f"{group}/{item_prefix} 없음")
        return hits[0]

    def test_template_all_missing(self):
        # measurements.yaml 에는 실측이 채워져 있으므로 같은 구조의 값만 비운 틀로 확인
        def blank(v):
            if isinstance(v, dict):
                return {k: blank(x) for k, x in v.items()}
            return [] if isinstance(v, list) else None
        with open(os.path.join(HERE, "measurements.yaml")) as f:
            rows = self.rows(blank(yaml.safe_load(f)))
        self.assertTrue(rows)
        self.assertTrue(all(r.verdict == cm.MISSING for r in rows), [r for r in rows if r.verdict != cm.MISSING])

    def test_matching_values_agree(self):
        rows = self.rows(MATCHING)
        bad = [r.item for r in rows if r.verdict == cm.DIFF]
        # 팀 URDF(12-02) 는 카메라가 손목 → 데크 카메라 항목(렌즈 x/y/z, localizer min_depth_m)은 비교하지 않는다
        # (min_depth 비교는 손목 카메라 wrist_camera.depth_min_mm 로 한다)
        self.assertEqual(bad, [])
        # 누운 물체가 LiDAR 높이 아래라는 경고는 지금 설계의 사실 (todo 9절) → 위험으로 나와야 함
        self.assertEqual(self.find(rows, "LiDAR", "누운 물체").verdict, cm.DANGER)

    def test_footprint_smaller_than_robot_is_danger(self):
        m = copy.deepcopy(MATCHING)
        m["robot"]["body_front_mm"] = 160.0
        self.assertEqual(self.find(self.rows(m), "차체", "앞 끝").verdict, cm.DANGER)

    def test_wheel_radius_diff(self):
        m = copy.deepcopy(MATCHING)
        m["robot"]["wheel_diameter_mm"] = 64.0
        self.assertEqual(self.find(self.rows(m), "차체", "바퀴 반지름").verdict, cm.DIFF)

    def test_camera_mount_suggestion(self):
        if cm._urdf_has_wrist_camera(self.code.robot):
            self.skipTest("URDF 카메라가 손목 (팀 URDF 12-02) — 데크 카메라 마운트 제안은 wrist_d435:=false 에서만")
        m = copy.deepcopy(MATCHING)
        m["camera"]["lens_z_mm"] = 107.5  # 20 mm 높음 → mount z 0.065 + 0.020
        r = self.find(self.rows(m), "D435", "렌즈 z")
        self.assertEqual(r.verdict, cm.DIFF)
        self.assertIn("0.0850", r.note)

    def test_lidar_yaw_sign(self):
        m = copy.deepcopy(MATCHING)
        m["lidar"]["yaw_offset_deg"] = 5.0  # 정면 물체가 +5° 로 보임 → offset = -5°
        r = self.find(self.rows(m), "LiDAR", "정면 물체")
        self.assertEqual(r.verdict, cm.DIFF)
        self.assertIn(f"{-math.radians(5):.4f}", r.note)

    def test_gripper_offset_and_fit(self):
        robot = self.code.robot
        off = 0.0188  # 팀 URDF(12-02) Onshape 손가락: 패드 안쪽 면이 링크 원점에서 18.8 mm 안쪽 (CAD)
        m = copy.deepcopy(MATCHING)
        m["gripper"]["samples"] = [{"joint_m": q, "inner_gap_mm": (mr_gap(robot, q) - 2 * off) * 1000}
                                   for q in (-0.003, 0.005, 0.020)]
        mean, spread = cm.finger_offset(m["gripper"]["samples"], robot)
        self.assertAlmostEqual(mean, off, places=6)
        self.assertLess(spread, 1e-9)
        rows = self.rows(m)
        # 최대 안쪽 간격 96.8 - 37.6 = 59.2 mm: 캔 66 + 여유 10 > 59 → 위험, 뚜껑 30 → 가능
        self.assertEqual(self.find(rows, "그리퍼", "can diameter").verdict, cm.DANGER)
        self.assertEqual(self.find(rows, "그리퍼", "pet cap_diameter").verdict, cm.OK)

    def test_odometry_error(self):
        m = copy.deepcopy(MATCHING)
        m["odometry"]["rotation"] = [{"odom_deg": 360, "actual_deg": 350}]  # +2.9 %
        rows = self.rows(m)
        self.assertEqual(self.find(rows, "오도메트리", "회전 오차").verdict, cm.DIFF)
        self.assertIn(self.find(rows, "오도메트리", "파지 자리").verdict, (cm.DIFF, cm.DANGER))

    def test_overweight(self):
        m = copy.deepcopy(MATCHING)
        m["objects"]["can"]["mass_g"] = 600
        self.assertEqual(self.find(self.rows(m), "물체 can", "무게").verdict, cm.DANGER)

    def test_depth_sample_recomputed_with_new_urdf(self):
        """측정 때 URDF 와 비교 URDF 가 달라도 카메라 원값으로 다시 계산 (다시 잴 필요 없음)."""
        import tempfile
        robot = self.code.robot
        frame = "camera_color_optical_frame"
        t = robot.fk("base_footprint", frame)
        truth = np.array([0.500, 0.000, 0.050])               # 줄자로 잰 물체 앞면 (base_footprint)
        cam = t[:3, :3].T @ (truth - t[:3, 3])                # 카메라가 본 원값
        sample = {"tape_x_mm": 500, "tape_y_mm": 0, "read_x_mm": 500, "read_y_mm": 0,
                  "cam_mm": [float(v * 1000) for v in cam], "frame": frame}
        rx, ry = cm.recompute_read(sample, robot)
        self.assertAlmostEqual(rx, 500, delta=0.5)
        self.assertAlmostEqual(ry, 0, delta=0.5)
        # 새 URDF: 카메라 장착 joint 를 앞으로 20 mm → 같은 원값이 20 mm 앞으로 계산돼야 함
        chain = robot.chain("base_footprint", frame)
        mount = next(j for j in chain if j.type == "fixed" and "camera" in j.child)
        with open(cm.DEFAULT_URDF) as f:
            text = f.read()
        old_xyz = " ".join(f"{v:g}" for v in mount.xyz)
        import re
        pat = re.compile(r'(<joint name="%s"[^>]*>.*?<origin[^>]*xyz=")([^"]*)(")' % re.escape(mount.name), re.S)
        m = pat.search(text)
        self.assertIsNotNone(m, old_xyz)
        xyz = [float(v) for v in m.group(2).split()]
        moved = pat.sub(lambda g: g.group(1) + f"{xyz[0] + 0.02} {xyz[1]} {xyz[2]}" + g.group(3), text, count=1)
        with tempfile.NamedTemporaryFile("w", suffix=".urdf", delete=False) as f:
            f.write(moved)
        try:
            new_robot = cm.Robot.from_file(f.name)
            rx2, ry2 = cm.recompute_read(sample, new_robot)
        finally:
            os.unlink(f.name)
        self.assertAlmostEqual(rx2 - rx, 20, delta=0.5)
        self.assertAlmostEqual(ry2, ry, delta=0.5)
        # 원값이 없거나 프레임이 없는 URDF 면 측정 때 읽은 값 그대로
        self.assertEqual(cm.recompute_read({"read_x_mm": 7, "read_y_mm": 8}, robot), (7.0, 8.0))
        self.assertEqual(cm.recompute_read(dict(sample, frame="no_such_frame"), robot), (500.0, 0.0))

    def test_wrist_camera_mount_and_samples(self):
        """손목 카메라: 기준 자세 실측 → link5 장착 위치, 다른 자세의 원값이 줄자 위치로 돌아와야 함."""
        robot = self.code.robot
        ref = [0.0, -1.0, 0.7, 0.3]
        # 가상의 실제 장착: link5 에서 x 0.05, z 0.04, 아래로 0.5 rad
        true_mount = np.eye(4)
        true_mount[:3, :3] = cm.rpy_matrix(0.0, 0.5, 0.0)
        true_mount[:3, 3] = [0.05, 0.0, 0.04]
        base_cam = robot.fk("base_footprint", cm.WRIST_LINK, cm._arm_q(ref)) @ true_mount
        pitch = math.degrees(math.asin(-base_cam[2, 0]))
        cam = {"ref_joints": ref, "lens_x_mm": base_cam[0, 3] * 1000, "lens_y_mm": base_cam[1, 3] * 1000,
               "lens_z_mm": base_cam[2, 3] * 1000, "pitch_down_deg": pitch, "depth_min_mm": 280.0}
        mount = cm.wrist_mount(cam, robot)
        self.assertTrue(np.allclose(mount, true_mount, atol=1e-6))
        # 바닥을 보는 자세에서 바닥 물체 (x 0.40, y 0.02, z 0.03)
        look = [0.1, 0.0, 0.0, 0.9]
        base_opt = robot.fk("base_footprint", cm.WRIST_LINK, cm._arm_q(look)) @ true_mount @ cm._optical_from_camera_link()
        truth = np.array([0.40, 0.02, 0.03])
        cam_pt = (np.linalg.inv(base_opt) @ np.append(truth, 1))[:3]
        self.assertGreater(cam_pt[2], 0)  # 카메라 앞
        sample = {"tape_x_mm": 400, "tape_y_mm": 20, "cam_mm": list(cam_pt * 1000), "joints": look}
        self.assertTrue(np.allclose(cm.wrist_point(sample, mount, robot), truth, atol=1e-6))
        m = {"wrist_camera": dict(cam, depth_samples=[sample])}
        rows = self.rows(m)
        # 팀 URDF(12-02) 에는 손목 카메라가 있으므로 가상 장착(link5 x 0.05 z 0.04)과의 차이로 나온다
        expect = cm.DIFF if cm._urdf_has_wrist_camera(robot) else cm.NEW
        self.assertEqual(self.find(rows, "손목 D435", "장착 위치").verdict, expect)
        self.assertEqual(self.find(rows, "손목 D435", "위치 오차").verdict, cm.OK)
        # 렌즈 높이를 30 mm 틀리게 적으면 오차로 드러나야 함
        m["wrist_camera"]["lens_z_mm"] += 30
        self.assertNotEqual(self.find(self.rows(m), "손목 D435", "위치 오차").verdict, cm.OK)
        # 비어 있으면 미측정
        empty = self.rows({"wrist_camera": {"depth_samples": []}})
        self.assertEqual(self.find(empty, "손목 D435", "장착 위치").verdict, cm.MISSING)

    def test_wrist_samples_use_urdf_camera_without_lens(self):
        """렌즈 실측이 비어 있으면 URDF 의 카메라 위치로 depth_samples 를 판정 (손목 카메라가 있는 URDF)."""
        robot = self.code.robot
        if not cm._urdf_has_wrist_camera(robot):
            self.skipTest("URDF 에 손목 카메라 없음")
        frame = "camera_color_optical_frame"
        look = [0.0, -0.6, 0.3, 0.8]
        base_opt = robot.fk("base_footprint", cm.WRIST_LINK, cm._arm_q(look)) @ cm.urdf_wrist_optical(robot, frame)
        truth = np.array([0.25, 0.03, 0.05])
        cam_pt = (np.linalg.inv(base_opt) @ np.append(truth, 1))[:3]
        sample = {"tape_x_mm": 250, "tape_y_mm": 30, "cam_mm": list(cam_pt * 1000), "frame": frame, "joints": look}
        rows = self.rows({"wrist_camera": {"depth_samples": [sample]}})
        row = self.find(rows, "손목 D435", "위치 오차")
        self.assertEqual(row.verdict, cm.OK)
        self.assertIn("URDF 카메라 위치", row.item)
        # 줄자를 30 mm 틀리게 적으면 오차로 드러나야 함
        bad = dict(sample, tape_y_mm=60)
        self.assertNotEqual(self.find(self.rows({"wrist_camera": {"depth_samples": [bad]}}), "손목 D435", "위치 오차").verdict,
                            cm.OK)

    def test_main_runs(self):
        import contextlib
        import io
        with contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(cm.main(["--hide-missing"]), 0)


def mr_gap(robot, q):
    from grip_check import finger_gap
    return finger_gap(robot, q)


class TestRosMath(unittest.TestCase):
    def test_arm_positions(self):
        class JS:
            name = ["gripper_left_joint", "joint4", "joint3", "joint2", "joint1"]
            position = [0.01, 0.4, 0.3, 0.2, 0.1]
        self.assertEqual(mr.arm_positions(JS), [0.1, 0.2, 0.3, 0.4])
        JS.name = ["joint1", "joint2"]
        self.assertIsNone(mr.arm_positions(JS))

    def test_depth_roi(self):
        d = np.zeros((10, 10), np.uint16)
        d[4:7, 4:7] = 500
        z, ratio = mr.depth_roi_stats(d, 5, 5, 1, 0.001)
        self.assertAlmostEqual(z, 0.5)
        self.assertEqual(ratio, 1.0)
        z, ratio = mr.depth_roi_stats(np.zeros((10, 10), np.uint16), 5, 5, 1, 0.001)
        self.assertIsNone(z)
        self.assertEqual(ratio, 0.0)

    def test_deproject_center(self):
        k = [600, 0, 320, 0, 600, 240, 0, 0, 1]
        np.testing.assert_allclose(mr.deproject(320, 240, 1.0, k), [0, 0, 1])
        np.testing.assert_allclose(mr.deproject(380, 240, 1.0, k), [0.1, 0, 1])

    def test_optical_to_base(self):
        # 광학 프레임 z(앞) → base x(앞): URDF optical rpy (-pi/2, 0, -pi/2) 의 쿼터니언 (-0.5, 0.5, -0.5, 0.5)
        q = (-0.5, 0.5, -0.5, 0.5)
        np.testing.assert_allclose(mr.quat_rotate(q, np.array([0, 0, 1.0])), [1, 0, 0], atol=1e-9)
        np.testing.assert_allclose(mr.quat_rotate(q, np.array([1.0, 0, 0])), [0, -1, 0], atol=1e-9)

    def test_yaw_accumulator_full_turn(self):
        acc = mr.YawAccumulator(0.0)
        for i in range(1, 73):  # 5° 씩 360°
            acc.add(mr.wrap(math.radians(5 * i)))
        self.assertAlmostEqual(math.degrees(acc.total), 360.0, places=6)

    def test_front_object_angle(self):
        n = 360
        inc = 2 * math.pi / n
        ranges = [float("inf")] * n
        for i in (3, 4, 5):  # 3~5° 에 0.5 m 물체
            ranges[i] = 0.5
        ranges[180] = 0.2  # 뒤쪽 (창 밖)
        ang, r = mr.front_object_angle(ranges, 0.0, inc, 0.12, 3.5, math.radians(30))
        self.assertAlmostEqual(math.degrees(ang), 4.0, places=6)
        self.assertAlmostEqual(r, 0.5)
        # 0° 를 가로지르는 물체 (359, 0, 1)
        ranges = [float("inf")] * n
        for i in (359, 0, 1):
            ranges[i] = 0.5
        ang, _ = mr.front_object_angle(ranges, 0.0, inc, 0.12, 3.5, math.radians(30))
        self.assertAlmostEqual(math.degrees(ang), 0.0, places=6)


if __name__ == "__main__":
    unittest.main()

"""분석 도구 회귀 테스트 (표준 unittest, ROS 불필요).

  python3 -m unittest discover -s analysis -v
"""
import math
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from arm_ik import ARM_JOINTS, ArmModel  # noqa: E402
from grip_check import gripper_range, judge  # noqa: E402
from urdf_kin import Robot  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))  # 저장소 최상위
URDF = os.path.join(ROOT, "models", "robot", "turtlebot3_manipulation_wrist_d435.urdf")


class TestPinnedUrdf(unittest.TestCase):
    """고정 커밋 9fbf0c1 의 관절 한계가 그대로인지 (미커밋 한계 확장이 섞이지 않았는지)."""

    @classmethod
    def setUpClass(cls):
        cls.robot = Robot.from_file(URDF)

    def test_arm_limits_match_main(self):
        expect = {
            "joint1": (-math.pi * 0.9, math.pi * 0.9),
            "joint2": (-2.15, math.pi * 0.5),   # #21: 토크 OFF 휴식 자세(-2.066)에서 기동되도록 하한 확장
            "joint3": (-math.pi * 0.3, 1.65),   # #21: 휴식 자세(1.517) 포함하도록 상한 확장
            "joint4": (-1.30, math.pi * 0.65),  # 팀 URDF(12-02): 손목 D435 브라켓 때문에 하한 -1.30
        }
        for name, (lo, hi) in expect.items():
            j = self.robot.joints[name]
            self.assertAlmostEqual(j.lower, lo, places=9, msg=name)
            self.assertAlmostEqual(j.upper, hi, places=9, msg=name)

    def test_gripper_mimic(self):
        self.assertEqual(self.robot.joints["gripper_right_joint"].mimic[0], "gripper_left_joint")


class TestIK(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.robot = Robot.from_file(URDF)
        cls.arm = ArmModel(cls.robot)

    def test_link_lengths_match_sim_teacher(self):
        # sim/color_teacher.py 의 평면 IK 링크 길이 (.024/.128, .124, .126) 와 독립 대조
        np.testing.assert_allclose(self.arm.a, [0.024, 0.128])
        np.testing.assert_allclose(self.arm.b, [0.124, 0.0])
        np.testing.assert_allclose(self.arm.c, [0.135289393, -0.001558486])  # 팀 URDF(12-02) end_effector (CAD)

    def test_roundtrip_random(self):
        rng = np.random.default_rng(1)
        for _ in range(500):
            q = {n: rng.uniform(self.robot.joints[n].lower, self.robot.joints[n].upper)
                 for n in ARM_JOINTS}
            T = self.robot.fk("base_footprint", "end_effector_link", q)
            tool = T[:3, 0]
            pitch = math.atan2(-tool[2], math.hypot(tool[0], tool[1]))
            sols = self.arm.solve(T[:3, 3], pitch, outward_only=False)
            self.assertTrue(any(
                max(abs(math.remainder(s.q[n] - q[n], 2 * math.pi)) for n in ARM_JOINTS) < 1e-6
                for s in sols), q)

    def test_solutions_respect_limits(self):
        for x in np.linspace(-0.3, 0.4, 15):
            for sol in self.arm.solve([x, 0.2, 0.03], math.pi / 2):
                self.assertTrue(self.robot.within_limits(sol.q))
                self.assertLess(sol.position_error, 1e-4)

    def test_unreachable_far_point(self):
        self.assertEqual(self.arm.solve([1.0, 0.0, 0.03], math.pi / 2), [])


class TestGrip(unittest.TestCase):
    def test_gap_from_urdf(self):
        lo, hi = gripper_range(Robot.from_file(URDF))
        # 팀 URDF(12-02): 손가락 원점 y +0.0283 / -0.0285, 한계 -0.015 (#21 확장) ~ 0.020 (관절 프레임 간격)
        self.assertAlmostEqual(lo, 0.056800506 + 2 * -0.015, places=9)
        self.assertAlmostEqual(hi, 0.056800506 + 2 * 0.020, places=9)

    def test_judge(self):
        g = {"finger_inner_offset_m": None, "required_margin_m": 0.01, "payload_kg": 0.5}
        self.assertEqual(judge(0.03, 0.02, 0.08, g), "실측 필요")
        self.assertEqual(judge(0.09, 0.02, 0.08, g), "불가(폭)")
        self.assertEqual(judge(0.03, 0.60, 0.08, g), "불가(무게)")
        g["finger_inner_offset_m"] = 0.005
        self.assertEqual(judge(0.03, 0.02, 0.08, g), "가능")
        self.assertEqual(judge(0.065, 0.02, 0.08, g), "여유 부족")


if __name__ == "__main__":
    unittest.main()

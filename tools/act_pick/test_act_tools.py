"""ACT 데이터·평가 도구 검사 (ROS·lerobot 불필요).  python3 -m unittest tools/act_pick/test_act_tools.py"""
import os
import sys
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, "data_tools"), os.path.join(HERE, "eval")]
import episodes_to_lerobot as e  # noqa: E402
import summarize_runs as s  # noqa: E402


class Tools(unittest.TestCase):
    def test_trim_idle(self):
        st = np.zeros((10, 5), np.float32)
        st[3:7, 0] = np.linspace(0.1, 0.4, 4)
        st[7:, 0] = 0.4
        c = e.trim_idle(st, 0.01)          # 정지 0~1 과 7~9 를 버리고, 움직이기 직전 1 프레임부터 도착 프레임까지
        self.assertEqual((c.start, c.stop), (2, 7))
        self.assertEqual(e.trim_idle(np.zeros((4, 5)), 0.01), slice(0, 4))

    def test_wilson(self):
        lo, hi = s.wilson(18, 20)
        self.assertTrue(0.68 < lo < 0.70 and 0.97 < hi < 0.99)
        self.assertEqual(s.wilson(0, 0), (0.0, 0.0))


if __name__ == "__main__":
    unittest.main()

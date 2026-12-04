"""dxl_check 비교·쓰기 계획 시험 (하드웨어 없이).  python3 -m unittest tools/dxl/test_dxl_check.py"""
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import dxl_check as d  # noqa: E402


def motor(**kw):
    base = {f[2]: 0 for f in d.FIELDS}
    base.update({'Velocity Limit': 230, 'Current Limit': 1193, 'Drive Mode': 0, 'Homing Offset': 0})
    base.update({k.replace('_', ' '): v for k, v in kw.items()})
    return base


class Check(unittest.TestCase):
    def test_signed(self):
        self.assertEqual(d.to_signed(0xFFFFFFFF, 4), -1)
        self.assertEqual(d.to_signed(100, 4), 100)

    def test_diff_only_differences(self):
        robots = {'papimon': {'11': motor()}, 'b': {'11': motor(Velocity_Limit=300)}, 'c': {'11': motor(), '12': motor()}}
        rows = d.diff_table(robots)
        names = {(i, n) for i, n, _ in rows}
        self.assertIn((11, 'Velocity Limit'), names)
        self.assertIn((12, 'Current Limit'), names)          # 12 는 c 에만 있음 → '없음' 과 다름
        self.assertNotIn((11, 'Current Limit'), names)

    def test_plan_eeprom_only_and_homing_opt_in(self):
        ref = {'11': motor(), '15': motor()}
        mine = {'11': motor(Velocity_Limit=300, Homing_Offset=-20, Position_P_Gain=900), '1': motor()}
        plan = d.plan_writes(ref, mine)
        self.assertEqual(plan, [(11, 'Velocity Limit', 300, 230)])  # RAM 게인·영점·한쪽에만 있는 모터 제외
        self.assertIn((11, 'Homing Offset', -20, 0), d.plan_writes(ref, mine, with_homing=True))


if __name__ == '__main__':
    unittest.main()

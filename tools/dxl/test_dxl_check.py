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

    def test_check_against_standard(self):
        std = {'11': {'Velocity Limit': 230, 'Return Delay Time': 0}, '15': {'Position P Gain': 4700}}
        robot = {'11': motor(Velocity_Limit=300, Return_Delay_Time=0), '15': motor(Position_P_Gain=4700)}
        self.assertEqual(d.check_against(std, robot), [(11, 'Velocity Limit', 300, 230)])
        self.assertEqual(d.check_against(std, {'11': robot['11'] | {'Velocity Limit': 230}}), [(15, '모터 없음', None, None)])

    def test_committed_standard(self):
        import json
        std = json.load(open(d.STANDARD))
        self.assertEqual(sorted(std, key=int), ['1', '2', '11', '12', '13', '14', '15'])
        self.assertEqual((std['15']['Position P Gain'], std['15']['Position D Gain']), (4700, 0))
        self.assertEqual(std['15']['Startup Configuration'] & 2, 2)   # 그리퍼 게인은 켤 때 복원
        self.assertTrue(all(set(v) - set(d.GAINS) <= d.WRITABLE | {'Baud Rate'} for v in std.values()))

    def test_zero_report(self):
        # papimon 처럼 HO 0, ㄱ자에서 2048 근처 → OK / ACT 로봇 가설처럼 HO 512 면 +0.785 rad 로 읽히고 HO→0 변화 -0.785
        rows = d.zero_report({11: 2048 + 512, 12: 2050, 13: 2048, 14: 2020}, {11: 512, 12: 0, 13: 0, 14: 0})
        self.assertFalse(rows[0][2])
        self.assertAlmostEqual(rows[0][1], 0.7854, places=3)
        self.assertAlmostEqual(rows[0][3], -0.7854, places=3)
        self.assertEqual([r[2] for r in rows[1:]], [True, True, True])

    def test_backup_packet(self):
        pkt = d.backup_packet(15)
        self.assertEqual(pkt[4:13], [15, 8, 0, 0x20, 0x01, ord('C'), ord('T'), ord('R'), ord('L')])
        self.assertEqual(len(pkt), 15)   # SDK 가 헤더·CRC 를 채움 (길이 8 = 명령 1 + 파라미터 5 + CRC 2)


if __name__ == '__main__':
    unittest.main()

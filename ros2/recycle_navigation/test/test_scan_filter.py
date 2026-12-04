import math

from recycle_navigation.scan_filter import drop_near, to_fixed_bins


def test_points_closer_than_min_range_become_no_reading():
    assert drop_near([0.04, 0.07, 0.12, 0.6, math.inf], 0.12) == [math.inf, math.inf, 0.12, 0.6,
                                                                  math.inf]


def test_scans_with_different_point_counts_become_the_same_length():
    for count in (398, 400, 402):
        ranges = [float(i) for i in range(count)]
        fixed = to_fixed_bins(ranges, 2 * math.pi / count, 400)
        assert len(fixed) == 400
        assert fixed[0] == 0.0
        # 180° 칸에는 원래 스캔의 180° 근처 점이 온다
        assert abs(fixed[200] - count / 2) <= 1


def test_missing_points_at_the_end_become_no_reading():
    fixed = to_fixed_bins([1.0] * 10, 2 * math.pi / 20, 20)
    assert fixed[:10] == [1.0] * 10
    assert fixed[10:] == [math.inf] * 10

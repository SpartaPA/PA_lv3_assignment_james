import math

from recycle_navigation.scan_filter import drop_inside, drop_near, inside_polygon, to_fixed_bins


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


ROBOT = [(-0.205, -0.16), (0.125, -0.16), (0.125, 0.16), (-0.205, 0.16)]


def test_inside_polygon():
    assert inside_polygon(0.0, 0.0, ROBOT)
    assert inside_polygon(-0.2, 0.1, ROBOT)
    assert not inside_polygon(0.2, 0.0, ROBOT)
    assert not inside_polygon(-0.3, 0.0, ROBOT)


def test_points_on_the_robot_body_are_dropped():
    # pa05: 라이다가 base_footprint (-0.024, 0) 에서 +90° 돌아 있다 (scan_yaw 1.5708).
    # 라이다 90° = 차체 뒤쪽. 2026-12-04 실측 자기 부품 0.178 m → x -0.202 (차체 안)
    step = math.radians(1)
    ranges = [math.inf] * 360
    ranges[90] = 0.178     # 차체 뒤 끝 → 지움
    ranges[118] = 0.218    # 뒤 오른쪽 모서리 x -0.215 (차체 밖 1 cm, 여유 2 cm 안) → 지움
    ranges[270] = 0.30     # 앞 0.30 m (차체 앞면 0.125 밖) → 남김
    ranges[0] = 0.10       # 오른쪽 0.10 m (차체 안) → 지움
    ranges[180] = 0.25     # 왼쪽 0.25 m (차체 밖) → 남김
    out = drop_inside(ranges, 0.0, step, (-0.024, 0.0, math.pi / 2), ROBOT, margin=0.02)
    assert out[90] == math.inf
    assert out[118] == math.inf
    assert out[270] == 0.30
    assert out[0] == math.inf
    assert out[180] == 0.25


def test_no_footprint_keeps_all_points():
    ranges = [0.05, 0.3, math.inf]
    assert drop_inside(ranges, 0.0, 0.1, (0.0, 0.0, 0.0), [], margin=0.02) == ranges

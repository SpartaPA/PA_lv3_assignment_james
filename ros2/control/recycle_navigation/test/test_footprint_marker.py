"""footprint_marker.py의 순수 함수 시험 (ROS 없이)."""
import pytest
from recycle_navigation.footprint_marker import (circle_points, circumradius, closed_loop, pad_footprint, parse_footprint,
                                                 triangles)

WAFFLE = '[[-0.205,-0.16],[0.125,-0.16],[0.125,0.16],[-0.205,0.16]]'


def test_parse_footprint():
    assert parse_footprint(WAFFLE) == [
        (-0.205, -0.16), (0.125, -0.16), (0.125, 0.16), (-0.205, 0.16)]


def test_parse_footprint_too_few_points():
    with pytest.raises(ValueError):
        parse_footprint('[[0, 0], [1, 0]]')


def test_pad_footprint_pushes_each_point_outward():
    padded = pad_footprint(parse_footprint(WAFFLE), 0.01)
    assert padded == pytest.approx(
        [(-0.215, -0.17), (0.135, -0.17), (0.135, 0.17), (-0.215, 0.17)])


def test_pad_zero_keeps_footprint():
    points = parse_footprint(WAFFLE)
    assert pad_footprint(points, 0.0) == points


def test_closed_loop_repeats_first_point():
    loop = closed_loop(parse_footprint(WAFFLE))
    assert len(loop) == 5
    assert (loop[0].x, loop[0].y) == (loop[-1].x, loop[-1].y)


def test_triangles_cover_rectangle():
    tris = triangles(parse_footprint(WAFFLE))
    assert len(tris) == 6  # 사각형 = 삼각형 2개


def test_circle_covers_farthest_corner():
    r = circumradius(pad_footprint(parse_footprint('[[-0.19,-0.15],[0.15,-0.15],[0.15,0.15],[-0.19,0.15]]'), 0.01))
    assert r == pytest.approx(0.2561, abs=1e-3)
    pts = circle_points(r)
    assert len(pts) == 49 and (pts[0].x, pts[0].y) == pytest.approx((pts[-1].x, pts[-1].y), abs=1e-9)

"""bin_tags_core: 합성 태그 사진 → 수거함 위치, 추적기 (고정·옮겨짐 판단)."""
import math

import cv2
import numpy as np
import pytest

from recycle_perception_py import bin_tags_core as core

K = np.array([[600.0, 0, 320.0], [0, 600.0, 240.0], [0, 0, 1]])
D = np.zeros(5)
# 경기장 사각형 x -2.2~0.1, y -0.75~1.28 (실물 mission yaml 과 비슷)
POLY = [-2.2, -0.75, 0.1, -0.75, 0.1, 1.28, -2.2, 1.28]


def marker_image(tag_id, px):
    aruco = cv2.aruco
    dic = aruco.getPredefinedDictionary(aruco.DICT_APRILTAG_36h11)
    if hasattr(aruco, 'generateImageMarker'):
        m = aruco.generateImageMarker(dic, tag_id, px)
    else:
        m = aruco.drawMarker(dic, tag_id, px)
    return m


def render_tag(tag_id, dist, size=core.TAG_SIZE):
    """카메라 정면 dist [m] 에 태그 한 장을 그린 640×480 회색 사진 (흰 여백 포함)."""
    img = np.full((480, 640), 255, np.uint8)
    side = int(round(K[0, 0] * size / dist))     # 검은 사각 한 변 [px]
    # 36h11 은 6+2 칸 = 8 칸 중 검은 테두리 포함 8 칸 → generateImageMarker 크기 = 검은 사각 한 변
    m = marker_image(tag_id, side)
    y0, x0 = 240 - side // 2, 320 - side // 2
    img[y0:y0 + side, x0:x0 + side] = m
    return img


def camera_looking_minus_x(x, y, z):
    """map 에서 (x, y, z) 에 있고 −x 방향(수평)을 보는 광학 좌표 카메라 (z 앞, x 오른쪽, y 아래)."""
    T = np.eye(4)
    # 광학 z → map −x, 광학 x(오른쪽) → map +y, 광학 y(아래) → map −z
    T[:3, :3] = np.array([[0, 0, -1], [1, 0, 0], [0, -1, 0]], dtype=float)
    T[:3, 3] = [x, y, z]
    return T


@pytest.mark.parametrize('dist', [0.7, 1.5])
def test_synthetic_tag_to_bin(dist):
    gray = render_tag(32, dist)
    tags = core.detect_tags(gray, K, D)
    assert [t[0] for t in tags] == [32]
    tag, rvec, tvec, corners = tags[0]
    assert np.linalg.norm(tvec) == pytest.approx(dist, abs=0.03)
    # 태그는 벽 x = -2.1 에 있고 로봇 카메라는 그 앞 dist 에서 −x 를 본다
    T = camera_looking_minus_x(-2.1 + dist, 0.5, 0.15)
    b = core.bin_from_tag(T, rvec, tvec, POLY)
    assert b['tag_xy'][0] == pytest.approx(-2.1, abs=0.03)
    assert b['tag_xy'][1] == pytest.approx(0.5, abs=0.02)
    assert b['facing_from'] == 'wall'
    assert b['facing'] == pytest.approx(0.0, abs=1e-6)            # 서쪽 벽에서 안쪽(+x)
    assert b['xy'][0] == pytest.approx(-2.1 + core.TAG_TO_BIN_CENTER, abs=0.03)


def test_tag_facing_without_polygon():
    gray = render_tag(30, 0.8)
    tag, rvec, tvec, _ = core.detect_tags(gray, K, D)[0]
    b = core.bin_from_tag(camera_looking_minus_x(-1.3, 0.0, 0.15), rvec, tvec, None)
    assert b['facing_from'] == 'tag'
    assert abs(core.wrap(b['facing'])) < math.radians(15)          # 태그 면이 카메라 쪽(+x)


def test_no_tag():
    assert core.detect_tags(np.full((480, 640), 200, np.uint8), K, D) == []


def test_inside_polygon():
    assert core.inside_polygon((-1.0, 0.0), POLY)
    assert not core.inside_polygon((-3.0, 0.0), POLY)
    assert core.inside_polygon((-2.4, 0.0), POLY, margin=0.3)
    assert core.inside_polygon((5.0, 5.0), [])


def test_tracker_weighted_and_fixed():
    tr = core.BinTracker(window=12, jump_m=0.3, jump_count=3)
    tr.add('carton', 1.0, (-2.0, 0.70), 0.0, dist=2.0)
    tr.add('carton', 2.0, (-2.02, 0.68), 0.0, dist=0.5)   # 가까이서 본 것이 더 무겁다
    e = tr.estimate('carton')
    assert e['n'] == 2 and e['last_t'] == 2.0 and e['near_m'] == 0.5
    assert e['x'] == pytest.approx(-2.0188, abs=1e-3)
    # 한두 번 튀는 관측은 무시 (고정)
    assert not tr.add('carton', 3.0, (-1.0, 0.0), 0.0, dist=1.0)
    assert not tr.add('carton', 4.0, (-1.0, 0.0), 0.0, dist=1.0)
    assert tr.estimate('carton')['x'] == pytest.approx(-2.0188, abs=1e-3)
    # 정상 관측이 끼면 튄 것은 잊는다
    tr.add('carton', 5.0, (-2.01, 0.69), 0.0, dist=1.0)
    assert not tr.add('carton', 6.0, (-1.0, 0.0), 0.0, dist=1.0)
    assert not tr.add('carton', 7.0, (-1.0, 0.0), 0.0, dist=1.0)
    assert tr.estimate('carton')['n'] == 3


def test_tracker_moved_after_consistent_observations():
    tr = core.BinTracker(window=12, jump_m=0.3, jump_count=3)
    for t in range(5):
        tr.add('pet', t, (-2.1, 0.2), 0.0, dist=1.5)
    for t in range(5, 7):
        assert not tr.add('pet', t, (0.0, 0.9), math.pi, dist=1.0)
    assert tr.add('pet', 7, (0.0, 0.9), math.pi, dist=1.0)          # 세 번째 → 옮겨짐
    e = tr.estimate('pet')
    assert (e['x'], e['y'], e['n']) == (pytest.approx(0.0), pytest.approx(0.9), 3)
    assert abs(core.wrap(e['facing'] - math.pi)) < 1e-6


def test_tracker_window():
    tr = core.BinTracker(window=3)
    for t in range(6):
        tr.add('can', t, (-2.0, -0.2), 0.0, dist=1.0)
    assert tr.estimate('can')['n'] == 3
    assert tr.estimate('unknown') is None


def test_tracker_save_load_drops_old():
    tr = core.BinTracker(window=5)
    tr.add('pet', 100.0, (-0.05, 0.33), math.pi, dist=2.0)
    tr.add('can', 10.0, (-0.05, -0.2), math.pi, dist=2.0)
    back = core.BinTracker(window=5)
    assert back.load(tr.to_dict(), now=200.0, max_age=150.0) == 1     # can (190 s 전) 은 버림
    assert back.classes() == ['pet']
    assert back.estimate('pet')['last_t'] == 100.0                    # 관측 시각 그대로

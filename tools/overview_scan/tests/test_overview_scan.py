"""전체 스캔 계산 시험 (ROS·카메라·Ollama 없이). python3 -m pytest tools/overview_scan/tests -q"""
import json
import math
import os
import sys

import cv2
import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
import overview_scan as ov  # noqa: E402
import scan_geometry as geo  # noqa: E402

K = [[615.0, 0.0, 320.0], [0.0, 615.0, 240.0], [0.0, 0.0, 1.0]]
POLYGON = [-2.186, -0.755, 0.093, -0.644, -0.001, 1.282, -2.280, 1.170]   # mission.yaml 실물 경기장
START = (-1.721, -0.218, 0.049)


def look_at(eye, target, up=(0, 0, 1)):
    """카메라 광학 좌표(x 오른쪽, y 아래, z 앞)를 eye 에서 target 을 보게 놓은 T_map_cam."""
    z = np.subtract(target, eye).astype(float)
    z /= np.linalg.norm(z)
    x = np.cross(z, up)
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    T = np.eye(4)
    T[:3, 0], T[:3, 1], T[:3, 2], T[:3, 3] = x, y, z, eye
    return T


def project(T_map_cam, p):
    q = np.linalg.inv(T_map_cam) @ np.append(p, 1.0)
    return K[0][0] * q[0] / q[2] + K[0][2], K[1][1] * q[1] / q[2] + K[1][2]


# ---------------------------------------------------------------- 둘러볼 각도

def test_sweep_from_start_covers_arena_within_joint_limit():
    hfov = 2 * math.atan(320 / 615)
    angles = geo.sweep_angles(START, POLYGON, hfov)
    assert 2 <= len(angles) <= 4
    assert all(abs(a) <= geo.JOINT1_LIMIT for a in angles)
    assert angles == sorted(angles)
    # joint1 이 닿는 방향의 경기장 점은 거의 모두 어느 한 장의 시야 안
    # (벽 가까이 점이 조금뿐인 쪽은 min_share 로 일부러 건너뜀: 시작 자리 바로 뒤 왼쪽 구석)
    pts = np.array(POLYGON).reshape(-1, 2)
    gx, gy = np.meshgrid(np.arange(-2.2, 0.1, 0.1), np.arange(-0.7, 1.25, 0.1))
    grid = np.stack([gx.ravel(), gy.ravel()], 1)
    grid = grid[geo.points_in_polygon(grid, pts) & (np.hypot(grid[:, 0] - START[0], grid[:, 1] - START[1]) > 0.45)]
    missed = reachable = 0
    for x, y in grid:
        b = geo.wrap(math.atan2(y - START[1], x - START[0]) - START[2])
        if abs(b) < geo.JOINT1_LIMIT:
            reachable += 1
            missed += min(abs(geo.wrap(b - a)) for a in angles) > hfov / 2
    assert missed / reachable < 0.05


def test_sweep_in_middle_needs_more_shots_than_corner():
    hfov = 1.0
    corner = geo.sweep_angles(START, POLYGON, hfov)
    middle = geo.sweep_angles((-1.1, 0.25, 0.0), POLYGON, hfov)
    assert len(middle) > len(corner)


def test_targeted_sweep_looks_at_known_bins_first_and_skips_low_value_wall_edge():
    hfov = 2 * math.atan(320 / 615)
    bins = [(-0.07, -0.19), (-0.09, 0.31), (-0.12, 0.81)]
    angles = geo.targeted_sweep_angles(START, POLYGON, bins, hfov)
    assert 3 <= len(angles) <= 4
    # 세 수거함 슬롯은 첫 장 시야 안쪽에 모두 들어온다.
    for x, y in bins:
        bearing = geo.wrap(math.atan2(y - START[1], x - START[0]) - START[2])
        assert abs(geo.wrap(bearing - angles[0])) < hfov / 2 * 0.85
    # 기존 끝점 순회는 129°까지 갔지만, 좁은 벽 모서리만 더 보는 장은 생략한다.
    assert max(angles) < math.radians(115)

    poly = np.array(POLYGON).reshape(-1, 2)
    gx, gy = np.meshgrid(np.arange(poly[:, 0].min(), poly[:, 0].max(), 0.05),
                         np.arange(poly[:, 1].min(), poly[:, 1].max(), 0.05))
    grid = np.stack([gx.ravel(), gy.ravel()], axis=1)
    grid = grid[geo.points_in_polygon(grid, poly) &
                (np.hypot(grid[:, 0] - START[0], grid[:, 1] - START[1]) > 0.45)]
    bearings = np.arctan2(grid[:, 1] - START[1], grid[:, 0] - START[0]) - START[2]
    half = hfov / 2 * 0.85
    covered = np.zeros(len(bearings), dtype=bool)
    for angle in angles:
        covered |= np.abs(np.arctan2(np.sin(bearings - angle), np.cos(bearings - angle))) <= half
    assert covered.mean() > 0.94


def test_targeted_sweep_without_known_targets_falls_back_to_full_sweep():
    hfov = 2 * math.atan(320 / 615)
    assert geo.targeted_sweep_angles(START, POLYGON, [], hfov) == geo.sweep_angles(START, POLYGON, hfov)


def test_shortest_sweep_order_avoids_returning_across_full_range():
    angles = [math.radians(18), math.radians(-29), math.radians(65), math.radians(113)]
    ordered = geo.shortest_sweep_order(angles, 0.0)
    assert [round(math.degrees(a)) for a in ordered] == [-29, 18, 65, 113]


# ---------------------------------------------------------------- 태그 → 수거함

def tag_pose_in_cam(T_map_cam, center, normal):
    """지도 위 태그 (가운데, 앞 방향) → solvePnP 와 같은 꼴의 rvec, tvec (태그 z = 앞, y = 위)."""
    z = np.array(normal, float)
    y = np.array([0, 0, 1.0])
    x = np.cross(y, z)
    R_map_tag = np.stack([x, y, z], 1)
    T_cam_map = np.linalg.inv(T_map_cam)
    R = T_cam_map[:3, :3] @ R_map_tag
    t = T_cam_map[:3, :3] @ np.array(center) + T_cam_map[:3, 3]
    return cv2.Rodrigues(R)[0].ravel(), t


def test_bin_from_tag_offsets_center_along_tag_normal():
    T = look_at((-1.7, -0.2, 0.48), (-0.5, -0.2, 0.0))
    rvec, tvec = tag_pose_in_cam(T, (-0.45, -0.2, 0.10), (-1, 0, 0))      # 동쪽 수거함, 태그가 서쪽을 봄
    b = geo.bin_from_tag(T, rvec, tvec)
    assert b['tag_xy'] == pytest.approx([-0.45, -0.2], abs=1e-3)
    assert b['tag_z'] == pytest.approx(0.10, abs=1e-3)
    assert b['xy'] == pytest.approx([-0.45 - geo.TAG_TO_BIN_CENTER, -0.2], abs=1e-3)
    assert abs(geo.wrap(b['facing'] - math.pi)) < 1e-3
    assert b['approach'][:2] == pytest.approx([-0.45 - geo.TAG_TO_BIN_CENTER - geo.BIN_STANDOFF, -0.2], abs=1e-3)
    assert abs(b['approach'][2]) < 1e-3                                    # 동쪽(수거함)을 본다


def render_tag(T_map_cam, tag_id, center, normal, size=(640, 480), ss=4):
    """
    tag36h11 을 지도 위 자세대로 합성 사진에 그린다 (흰 여백 1 칸 포함, 검은 사각 = TAG_SIZE).

    실제 카메라처럼 보이게 ss 배로 크게 그린 뒤 평균으로 줄인다 (그냥 그리면 계단 무늬로 태그가 깨짐).
    """
    cells = 10                                                  # 흰 여백 1 + 검은 테두리 1 + 데이터 6 + ... (8 칸 검은 사각)
    marker = cv2.aruco.drawMarker(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11), tag_id, 80)
    tex = cv2.copyMakeBorder(marker, 10, 10, 10, 10, cv2.BORDER_CONSTANT, value=255)   # 80 px = 8 칸, 여백 1 칸
    half = geo.TAG_SIZE / 2 * cells / 8
    z = np.array(normal, float)
    up = np.array([0, 0, 1.0])
    right = np.cross(up, z)                                      # 태그를 정면에서 볼 때 오른쪽
    c = np.array(center)
    corners3 = [c - right * half + up * half, c + right * half + up * half,
                c + right * half - up * half, c - right * half - up * half]
    dst = np.float32([project(T_map_cam, p) for p in corners3]) * ss
    src = np.float32([[0, 0], [100, 0], [100, 100], [0, 100]])
    big = (size[0] * ss, size[1] * ss)
    H = cv2.getPerspectiveTransform(src, dst)
    img = np.full((big[1], big[0]), 120, np.uint8)
    warped = cv2.warpPerspective(tex, H, big, flags=cv2.INTER_NEAREST)
    mask = cv2.warpPerspective(np.full_like(tex, 255), H, big, flags=cv2.INTER_NEAREST)
    img[mask > 0] = warped[mask > 0]
    return cv2.resize(img, size, interpolation=cv2.INTER_AREA)


@pytest.mark.parametrize('dist', [0.9, 1.4])
def test_detect_rendered_tag_and_locate_bin(dist):
    eye = np.array([-1.7, -0.2, 0.48])
    tag = eye + [dist, 0.15, 0.0]
    tag[2] = 0.10
    T = look_at(eye, (tag[0], tag[1], 0.0))
    img = render_tag(T, 31, tag, (-1, 0, 0))
    found = ov.detect_tags(img, K, [0.0] * 5)
    assert [f[0] for f in found] == [31]
    _, rvec, tvec, _ = found[0]
    b = geo.bin_from_tag(T, rvec, tvec)
    assert b['tag_xy'] == pytest.approx(tag[:2].tolist(), abs=0.02)
    assert b['xy'] == pytest.approx([tag[0] - geo.TAG_TO_BIN_CENTER, tag[1]], abs=0.03)
    assert abs(geo.wrap(b['facing'] - math.pi)) < math.radians(8)


def test_real_bins_have_tag_on_inner_back_wall():
    # 12-05 실물: 태그가 상자 안쪽 뒷벽 → 가운데는 태그 앞 (카메라 쪽)
    assert 0.07 < geo.TAG_TO_BIN_CENTER < 0.12


def test_item_size_from_depth():
    depth = np.full((480, 640), 1.0, np.float32)
    w, h = ov.item_size((100, 100, 100 + 61.5, 100 + 123), depth, K)       # 1 m 앞 61.5 px = 0.1 m
    assert w == pytest.approx(0.1, abs=1e-3) and h == pytest.approx(0.2, abs=1e-3)
    assert ov.item_size((100, 100, 200, 200), None, K) is None
    assert ov.item_size((100, 100, 200, 200), np.zeros((480, 640), np.float32), K) is None


def test_wall_facing_points_into_arena():
    square = [0, 0, 2, 0, 2, 2, 0, 2]
    assert geo.wall_facing((1.95, 1.0), square) == pytest.approx(math.pi)       # 동쪽 벽 → 서쪽을 봄
    assert geo.wall_facing((1.0, 0.1), square) == pytest.approx(math.pi / 2)    # 남쪽 벽 → 북쪽
    assert geo.wall_facing((1.0, 1.0), square) is None                          # 가운데는 벽 없음


def test_bin_facing_snaps_to_nearby_wall_only():
    T = look_at((-1.7, -0.2, 0.48), (-0.5, -0.2, 0.0))
    rvec, tvec = tag_pose_in_cam(T, (0.0, -0.2, 0.10), (-0.8, 0.6, 0))         # 태그 방향이 37° 틀린 답
    near = geo.bin_from_tag(T, rvec, tvec, POLYGON)                             # 동쪽 벽 바로 앞
    assert near['facing_from'] == 'wall'
    assert abs(geo.wrap(near['facing'] - math.pi)) < math.radians(4)            # 벽이 2.8° 기울어 있음
    rvec, tvec = tag_pose_in_cam(T, (-1.0, 0.2, 0.10), (-0.8, 0.6, 0))
    far = geo.bin_from_tag(T, rvec, tvec, POLYGON)                              # 경기장 가운데
    assert far['facing_from'] == 'tag'
    assert far['facing'] == pytest.approx(math.atan2(0.6, -0.8), abs=1e-3)


def test_merge_bins_averages_facing_across_pi():
    seen = [{'tag': 30, 'xy': [1.0, 0.0], 'facing': math.pi - 0.05},
            {'tag': 30, 'xy': [1.02, 0.0], 'facing': -math.pi + 0.05},
            {'tag': 99, 'xy': [0.0, 0.0], 'facing': 0.0}]
    bins = geo.merge_bins(seen)
    assert set(bins) == {'can'}
    assert bins['can']['xy'] == pytest.approx([1.01, 0.0])
    assert abs(geo.wrap(bins['can']['facing'] - math.pi)) < 1e-3
    assert bins['can']['seen'] == 2
    assert bins['can']['approach'][0] == pytest.approx(1.01 - geo.BIN_STANDOFF, abs=1e-3)


# ---------------------------------------------------------------- 화소 → 지도

def test_floor_ray_and_depth_agree_with_projection():
    T = look_at((-1.7, -0.2, 0.48), (-0.9, 0.1, 0.0))
    p = np.array([-1.0, 0.05, 0.0])
    u, v = project(T, p)
    assert ov.geo.floor_ray(u, v, K, T) == pytest.approx(p, abs=1e-6)
    depth = (np.linalg.inv(T) @ np.append(p, 1))[2]
    assert geo.pixel_to_map(u, v, depth, K, T) == pytest.approx(p, abs=1e-6)
    assert geo.floor_ray(320, 0, K, look_at((0, 0, 0.5), (1, 0, 0.6))) is None    # 위를 보는 화소


def test_box_depth_ignores_holes():
    d = np.zeros((100, 100), np.float32)
    d[40:60, 40:60] = 1.25
    d[45, 45] = 0.0
    assert geo.box_depth(d, (30, 30, 70, 70)) == pytest.approx(1.25)
    assert geo.box_depth(np.zeros((50, 50)), (0, 0, 50, 50)) is None


def test_locate_item_prefers_depth_then_floor():
    T = look_at((-1.7, -0.2, 0.48), (-0.9, 0.1, 0.0))
    top = np.array([-1.0, 0.05, 0.10])                      # 높이 10 cm 물품 윗면 가운데
    u, v = project(T, top)
    box = (u - 15, v - 15, u + 15, v + 15)
    depth = np.zeros((480, 640), np.float32)
    depth[:, :] = (np.linalg.inv(T) @ np.append(top, 1))[2]
    xy, how = ov.locate_item(box, depth, K, T)
    assert how == 'depth' and xy == pytest.approx(top[:2], abs=0.01)
    xy, how = ov.locate_item(box, None, K, T)               # 깊이 없음 → 상자 아래쪽 바닥 교점 (조금 어긋남)
    assert how == 'floor' and math.dist(xy, top[:2]) < 0.25


def test_decode_compressed_depth():
    mm = (np.arange(12, dtype=np.uint16).reshape(3, 4) * 100 + 500)
    data = b'\x00' * 12 + cv2.imencode('.png', mm)[1].tobytes()
    m = ov.decode_depth('16UC1; compressedDepth png', data)
    assert m.shape == (3, 4) and m[0, 0] == pytest.approx(0.5) and m[2, 3] == pytest.approx(1.6)
    assert ov.decode_depth('32FC1; compressedDepth', data) is None
    assert ov.decode_depth('16UC1; compressedDepth png', b'broken') is None


# ---------------------------------------------------------------- VLM 답·합치기

def test_parse_vlm_objects():
    text = json.dumps({'objects': [{'class': 'can', 'box': [100, 200, 300, 400]},
                                   {'class': 'pet', 'box': [500, 600, 450, 550]},        # 뒤집힌 순서
                                   {'class': 'cup', 'box': [0, 0, 10, 10]},              # 모르는 종류
                                   {'class': 'carton', 'box': [1, 2, 3]},               # 깨진 상자
                                   {'class': 'carton', 'box': [10, 10, 11, 11]}]})      # 너무 작음
    out = geo.parse_vlm_objects(text, 640, 480)
    assert out == [('can', (64.0, 96.0, 192.0, 192.0)), ('pet', (288.0, 264.0, 320.0, 288.0))]
    assert geo.parse_vlm_objects('not json', 640, 480) == []
    assert geo.parse_vlm_objects('[]', 640, 480) == []


def test_merge_items_joins_same_class_nearby_only():
    dets = [{'class': 'can', 'xy': [0.0, 0.0], 'shot': 'shot0'},
            {'class': 'can', 'xy': [0.1, 0.0], 'shot': 'shot1'},
            {'class': 'pet', 'xy': [0.05, 0.0], 'shot': 'shot1'},
            {'class': 'can', 'xy': [1.0, 0.0], 'shot': 'shot2'}]
    out = geo.merge_items(dets)
    assert out[0] == {'class': 'can', 'xy': [0.05, 0.0], 'seen': 2, 'shots': ['shot0', 'shot1']}
    assert len(out) == 3


# ---------------------------------------------------------------- 경로 순서

def test_item_approaches_face_item_from_where_robot_comes():
    c = geo.item_approaches((1.0, 0.0), (0.0, 0.0))
    assert len(c) == 8 and len(set(c)) == 8
    assert c[0] == pytest.approx((1.0 - geo.ITEM_STANDOFF, 0.0, 0.0), abs=1e-3)
    for x, y, yaw in c:
        assert math.dist((x, y), (1.0, 0.0)) == pytest.approx(geo.ITEM_STANDOFF, abs=2e-3)
        assert abs(geo.wrap(math.atan2(0.0 - y, 1.0 - x) - yaw)) < 2e-3     # 물품을 본다


def test_plan_order_nearest_first_and_skips_unknown_bins():
    bins = {'can': {'approach': [0.0, 2.0, 0.0]}, 'pet': {'approach': [3.0, 0.0, 0.0]}}
    items = [{'class': 'pet', 'xy': [2.0, 0.0]}, {'class': 'can', 'xy': [0.5, 0.0]},
             {'class': 'carton', 'xy': [0.1, 0.0]}, {'class': 'can', 'xy': [0.2, 1.8]}]
    order = ov.plan_order([0.0, 0.0], items, bins)
    # 가장 가까운 캔 (0.5) → 캔 수거함 (0, 2) 에서 가까운 캔 (0.2, 1.8) → 페트. 종이팩은 수거함을 못 찾아 뺌
    assert [it['xy'] for it in order] == [[0.5, 0.0], [0.2, 1.8], [2.0, 0.0]]


def test_draw_map_writes_image(tmp_path):
    summary = {'pose': {'x': START[0], 'y': START[1], 'yaw': START[2]},
               'bins': {'can': {'tag': 30, 'xy': [-0.52, -0.2], 'facing': math.pi, 'approach': [-0.97, -0.2, 0.0]}},
               'items': [{'class': 'can', 'xy': [-1.2, 0.3], 'seen': 2}],
               'expected_bins': {'can': [-0.07, -0.19]}}
    paths = {'legs': [{'class': 'can', 'path': [[-1.7, -0.2], [-1.2, 0.0], [-0.97, -0.2]]}]}
    ov.draw_map(str(tmp_path), summary, paths)
    img = cv2.imread(str(tmp_path / 'map.png'))
    assert img is not None and img.shape[0] > 300


def test_arena_polygon_from_mission_yaml():
    assert ov.arena_polygon() == POLYGON


def test_analyze_tags_only_end_to_end(tmp_path):
    """합성 촬영 폴더 (시작 자리에서 캔 수거함 태그 한 장) → analyze --no-vlm → summary·그림."""
    pose = {'x': START[0], 'y': START[1], 'yaw': START[2]}
    T_map_base = geo.pose_to_T(*START)
    T_base_cam = np.linalg.inv(T_map_base) @ look_at((-1.71, -0.21, 0.48), (-0.6, -0.19, 0.0))
    tag = np.array([-0.17, -0.19, 0.10])                                 # 동쪽 벽에 붙은 캔 수거함 앞면
    img = render_tag(T_map_base @ T_base_cam, 30, tag, (-1, 0, 0))
    cv2.imwrite(str(tmp_path / 'shot0.jpg'), cv2.cvtColor(img, cv2.COLOR_GRAY2BGR), [cv2.IMWRITE_JPEG_QUALITY, 95])
    cap = {'pose': pose, 'camera_info': {'width': 640, 'height': 480, 'K': K, 'D': [0.0] * 5},
           'shots': [{'name': 'shot0', 'joint1': 0.0, 'q': [0.0, *geo.SCAN_Q234], 'T_base_cam': T_base_cam.tolist(),
                      'depth': False}]}
    (tmp_path / 'capture.json').write_text(json.dumps(cap))
    assert ov.main(['analyze', '--dir', str(tmp_path), '--no-vlm']) == 0
    summary = json.loads((tmp_path / 'summary.json').read_text())
    assert set(summary['bins']) == {'can'} and summary['missing_bins'] == ['pet', 'carton']
    b = summary['bins']['can']
    assert b['tag'] == 30 and math.dist(b['xy'], (tag[0] - geo.TAG_TO_BIN_CENTER, tag[1])) < 0.04
    assert (tmp_path / 'map.png').exists() and (tmp_path / 'contact.jpg').exists()


def test_tag_position_uses_pnp_unless_depth_asked():
    corners = np.array([[300.0, 220.0], [340.0, 220.0], [340.0, 260.0], [300.0, 260.0]])   # 가운데 (320, 240)
    tvec = np.array([0.0, 0.0, 1.85])
    depth = np.full((480, 640), 1.79, np.float32)
    t, how, d = ov.tag_position(corners, tvec, depth, K)                  # 기본: PnP, 깊이는 기록만
    assert how == 'pnp' and t == pytest.approx(tvec) and d == pytest.approx(1.79)
    t, how, _ = ov.tag_position(corners, tvec, depth, K, use_depth=True)
    assert how == 'depth' and t == pytest.approx([(320 - K[0][2]) * 1.79 / K[0][0], 0.0, 1.79], abs=1e-6)
    t, how, _ = ov.tag_position(corners, tvec, np.full((480, 640), 0.9, np.float32), K, use_depth=True)  # 앞을 가림
    assert how == 'pnp' and t == pytest.approx(tvec)
    assert ov.tag_position(corners, tvec, None, K, use_depth=True)[1:] == ('pnp', None)


# ---------------------------------------------------------------- 두 번째 관측 자리

SQUARE = [0, 0, 2, 0, 2, 2, 0, 2]


def test_walls_normals_point_inside_and_nearest_wall():
    ws = geo.walls(SQUARE)
    assert [tuple(n.round(6)) for _, _, n in ws] == [(0, 1), (-1, 0), (0, -1), (1, 0)]
    assert geo.nearest_wall((1.9, 1.0), SQUARE) == 1                       # 동쪽 벽 (2,0)-(2,2)
    assert geo.distance_to_segment((3.0, 1.0), np.array([2.0, 0.0]), np.array([2.0, 2.0])) == pytest.approx(1.0)


def test_bin_row_spans_points_with_margin_inside_wall():
    a, b = geo.bin_row(SQUARE, 1, [(1.8, 0.5), (1.7, 1.2)], margin=0.1)
    assert a == pytest.approx([2.0, 0.4]) and b == pytest.approx([2.0, 1.3])
    a, b = geo.bin_row(SQUARE, 1, [(1.8, 0.05)], margin=0.2)              # 벽 끝에서 자름
    assert a == pytest.approx([2.0, 0.0]) and b == pytest.approx([2.0, 0.25])
    a, b = geo.bin_row(SQUARE, 1, [])
    assert a == pytest.approx([2.0, 0.0]) and b == pytest.approx([2.0, 2.0])


def test_vantage_candidates_face_wall_nearest_first():
    row = (np.array([2.0, 0.5]), np.array([2.0, 1.5]))
    c = geo.vantage_candidates(SQUARE, 1, row, dists=(1.0, 0.8), shifts=(0.0, 0.3))
    assert len(c) == 4
    assert c[0] == pytest.approx((1.2, 1.0, 0.0))                          # 가운데 0.8 m 앞, 동쪽(벽)을 봄
    far = [max(math.dist(v[:2], row[0]), math.dist(v[:2], row[1])) for v in c]
    assert far == sorted(far)


def test_far_from_and_path_clear():
    assert geo.far_from((0, 0), [(1, 0), (0, 0.5)], 0.4)
    assert not geo.far_from((0, 0), [(0.3, 0)], 0.4)
    assert geo.path_clear([[0, 0], [1, 0]], [(0.5, 0.3)], 0.25)
    assert not geo.path_clear([[0, 0], [0.5, 0.1], [1, 0]], [(0.5, 0.3)], 0.25)


def test_cover_angles_cover_row_ends():
    hfov = math.radians(55)
    robot = (1.0, 1.0, 0.0)                                                 # 벽에서 1 m, 수거함 줄 ±0.8 m
    a, b = (2.0, 0.2), (2.0, 1.8)
    ang = geo.cover_angles(robot, a, b, hfov)
    assert ang == sorted(ang) and len(ang) >= 2
    for end in (a, b):
        bearing = math.atan2(end[1] - 1.0, end[0] - 1.0)
        assert min(abs(bearing - t) for t in ang) < hfov / 2 - math.radians(5)   # 끝도 시야 안쪽
    assert len(geo.cover_angles(robot, (2.0, 0.9), (2.0, 1.1), hfov)) == 1   # 좁으면 한 장


def test_merge_bins_trusts_closer_sighting_more():
    seen = [{'tag': 31, 'xy': [1.0, 0.0], 'facing': math.pi, 'dist': 2.0},
            {'tag': 31, 'xy': [1.3, 0.0], 'facing': math.pi, 'dist': 1.0}]
    assert geo.merge_bins(seen)['pet']['xy'][0] == pytest.approx((1.0 / 4 + 1.3) / (1 / 4 + 1), abs=1e-3)


def test_pick_vantages_uses_tags_and_avoids_items():
    summary = {'bin_sightings': [{'tag_xy': [1.85, 1.0]}], 'expected_bins': {'can': [1.8, 0.5]},
               'items': [{'xy': [1.0, 0.9]}]}
    cands, row = ov.pick_vantages(summary, np.array(SQUARE, float).reshape(-1, 2))
    assert row[0][0] == pytest.approx(2.0) and row[1][0] == pytest.approx(2.0)   # 동쪽 벽
    assert cands and all(math.dist(v[:2], (1.0, 0.9)) > ov.ITEM_CLEARANCE for v in cands)
    assert all(abs(v[2]) < 1e-6 for v in cands)                                 # 벽(동쪽)을 봄
    assert ov.pick_vantages({'bin_sightings': [], 'expected_bins': {}, 'items': []}, SQUARE) == ([], None)


def test_scan_views_lists_start_then_subfolders(tmp_path):
    (tmp_path / 'capture.json').write_text('{}')
    (tmp_path / 'view2').mkdir()
    (tmp_path / 'view2' / 'capture.json').write_text('{}')
    (tmp_path / 'other').mkdir()                                            # capture.json 없음 → 빼기
    assert ov.scan_views(str(tmp_path)) == [('', str(tmp_path)), ('view2', str(tmp_path / 'view2'))]


def write_view(folder, robot, cam_target, tag_id, tag):
    """합성 촬영 자리 하나 (태그 한 장)."""
    folder.mkdir(exist_ok=True)
    T_map_base = geo.pose_to_T(*robot)
    T_base_cam = np.linalg.inv(T_map_base) @ look_at((robot[0], robot[1], 0.48), cam_target)
    img = render_tag(T_map_base @ T_base_cam, tag_id, tag, (-1, 0, 0))
    cv2.imwrite(str(folder / 'shot0.jpg'), cv2.cvtColor(img, cv2.COLOR_GRAY2BGR), [cv2.IMWRITE_JPEG_QUALITY, 95])
    cap = {'pose': {'x': robot[0], 'y': robot[1], 'yaw': robot[2]},
           'camera_info': {'width': 640, 'height': 480, 'K': K, 'D': [0.0] * 5},
           'shots': [{'name': 'shot0', 'joint1': 0.0, 'q': [0.0, *geo.SCAN_Q234], 'T_base_cam': T_base_cam.tolist(),
                      'depth': False}]}
    (folder / 'capture.json').write_text(json.dumps(cap))


def test_analyze_merges_two_views(tmp_path):
    """시작 자리 (캔 태그) + view2 (페트 태그) → 수거함 둘, 경로 시작점은 view2 자리."""
    write_view(tmp_path, START, (-0.6, -0.19, 0.0), 30, np.array([-0.17, -0.19, 0.10]))
    view2 = (-1.14, 0.3, 0.05)
    write_view(tmp_path / 'view2', view2, (-0.2, 0.31, 0.0), 31, np.array([-0.19, 0.31, 0.10]))
    assert ov.main(['analyze', '--dir', str(tmp_path), '--no-vlm']) == 0
    summary = json.loads((tmp_path / 'summary.json').read_text())
    assert set(summary['bins']) == {'can', 'pet'} and summary['missing_bins'] == ['carton']
    assert [v['view'] for v in summary['views']] == ['start', 'view2']
    assert (summary['pose']['x'], summary['pose']['y']) == pytest.approx(view2[:2])
    assert {b['shot'] for b in summary['bin_sightings']} == {'shot0', 'view2/shot0'}


def test_move_waits_for_trajectory_time_and_gate():
    # 2026-12-05 실물: 가까운 목표는 궤적 시간 전에 tol 안에 들어와, 바로 보낸 다음 명령을 Gate 가 거부했다
    assert not ov.move_finished(0.01, 0.04, elapsed=0.6, dur=1.5, gate_busy=None)    # 시간 전
    assert not ov.move_finished(0.10, 0.04, elapsed=3.0, dur=1.5, gate_busy=False)   # 아직 멂
    assert not ov.move_finished(0.01, 0.04, elapsed=1.6, dur=1.5, gate_busy=True)    # Gate 아직 실행 중
    assert ov.move_finished(0.01, 0.04, elapsed=1.6, dur=1.5, gate_busy=False)       # Gate 끝남
    assert not ov.move_finished(0.01, 0.04, elapsed=1.7, dur=1.5, gate_busy=None)    # 상태 없음 → 0.5 s 더
    assert ov.move_finished(0.01, 0.04, elapsed=2.0, dur=1.5, gate_busy=None)


def test_missing_topics_lists_topics_without_publishers():
    class FakeNode:
        def get_publishers_info_by_topic(self, topic):
            return ['pub'] if topic == '/color' else []
    assert ov.missing_topics(FakeNode(), ['/color', '/depth']) == ['/depth']

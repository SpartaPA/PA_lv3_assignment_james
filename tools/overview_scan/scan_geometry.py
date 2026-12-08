"""전체 스캔 계산 (ROS 없이 시험할 수 있는 부분).

팔 스캔 자세, 둘러볼 joint1 각도, AprilTag → 수거함 위치, 화소 → 지도 좌표, VLM 답 읽기, 같은 물체 합치기.
좌표: 지도(map) 는 x·y [m]·yaw [rad], 4×4 동차 변환 T_a_b 는 b 좌표를 a 좌표로 바꾼다.
"""
import itertools
import json
import math

import numpy as np

# 팔을 위로 뻗은 스캔 자세 (joint2, joint3, joint4) [rad].
# URDF FK: 손목 카메라 높이 0.49 m, 18.6° 내려다봄 (pa05 실측은 FK 보다 1.5° 더 숙임 → 약 20°).
# 640×480 세로 시야 43° → 바닥 약 0.55 m 부터 수평선 조금 위까지 보인다.
# 12-04 첫 실물 스캔은 joint4 1.24 (31.7° 숙임) 라 2 m 앞 수거함 윗부분과 태그가 사진 위로 잘렸다.
# joint3 은 URDF 하한 -0.94 에 Safety Gate 여유 0.05 를 더한 값보다 안쪽 (-0.85).
SCAN_Q234 = (-0.35, -0.85, 1.04)
JOINT1_LIMIT = 2.827 - 0.15      # URDF ±0.9π 에서 여유
DEFAULT_HFOV = 1.21              # D435 컬러 수평 시야 약 69° (camera_info 가 없을 때)

# 발제 에셋 (models/arena/tools/build_usd.py BIN_TAG): tag36h11 30 = 캔, 31 = 페트, 32 = 종이(팩)
TAG_CLASS = {30: 'can', 31: 'pet', 32: 'carton'}
TAG_SIZE = 0.048                 # 검은 테두리 바깥 한 변 [m] (Isaac 에셋: 흰 여백 포함 60 mm 중 8/10 칸).
                                 # 실물은 50 mm (12-07 실측) → 실물 스캔은 SCAN_TAG_SIZE=0.050 (sim/sim.local.env)
# 태그 면이 보는 방향(앞)으로 태그 → 수거함 가운데 거리 [m]. 양수 = 가운데가 태그 앞, 음수 = 태그 뒤.
# 실물(12-05 오후 다시 붙임)은 에셋과 같이 상자 안쪽 뒷벽에 태그가 있다 → 가운데는 상자 깊이 절반만큼 앞.
# (12-04 에는 바깥 앞면이라 -0.098 이었다.) 실물 안쪽 깊이 200 mm (12-07 실측) 의 절반.
# 에셋 D = 0.196 m 와 2 mm 차이라 Isaac 에도 같은 값을 쓴다.
TAG_TO_BIN_CENTER = 0.100
BIN_STANDOFF = 0.45              # 수거함 가운데에서 이만큼 앞에 서서 수거함을 본다 (say.py BIN_STANDOFF 와 같게)
ITEM_STANDOFF = 0.35             # 물품 가운데에서 이만큼 앞에 서서 물품을 본다 (say.py SPOT_STANDOFF 와 같게)
CLASSES = ('can', 'pet', 'carton')


def wrap(a):
    """각도를 -π ~ π 로."""
    return math.atan2(math.sin(a), math.cos(a))


def pose_to_T(x, y, yaw):
    """지도 위 로봇 자세 (x, y, yaw) → T_map_base."""
    c, s = math.cos(yaw), math.sin(yaw)
    T = np.eye(4)
    T[:2, :2] = [[c, -s], [s, c]]
    T[0, 3], T[1, 3] = x, y
    return T


def tf_to_T(translation, quaternion):
    """TF 의 이동 (x, y, z) 와 회전 (x, y, z, w) → 4×4."""
    x, y, z, w = quaternion
    T = np.eye(4)
    T[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                 [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                 [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    T[:3, 3] = translation
    return T


def sweep_angles(robot, polygon, hfov=DEFAULT_HFOV, overlap=0.15, min_dist=0.45, limit=JOINT1_LIMIT,
                 min_share=0.03):
    """
    경기장 안을 덮도록 joint1 각도 목록 [rad] 을 정한다 (작은 각부터).

    robot = 지도 위 (x, y, yaw), polygon = 경기장 외벽 [x0, y0, x1, y1, ...].
    경기장 안 점(5 cm 간격, 로봇에서 min_dist 넘게 떨어진 것)의 방향(로봇 앞 기준)을 모아,
    가장 작은 방향부터 한 장이 덮는 폭(시야 × (1 - overlap))씩 차례로 덮는다.
    joint1 은 ±limit 까지만 돌므로 바로 뒤쪽 일부는 시야 가장자리로만 덮인다.
    """
    x, y, yaw = robot
    pts = np.array(polygon, dtype=float).reshape(-1, 2)
    xs = np.arange(pts[:, 0].min(), pts[:, 0].max(), 0.05)
    ys = np.arange(pts[:, 1].min(), pts[:, 1].max(), 0.05)
    gx, gy = np.meshgrid(xs, ys)
    inside = points_in_polygon(np.stack([gx.ravel(), gy.ravel()], axis=1), pts)
    px, py = gx.ravel()[inside], gy.ravel()[inside]
    far = np.hypot(px - x, py - y) > min_dist
    if not far.any():
        return [0.0]
    bearings = np.arctan2(py[far] - y, px[far] - x) - yaw
    remaining = sorted(np.arctan2(np.sin(bearings), np.cos(bearings)))   # -π ~ π
    half = hfov / 2 * (1 - overlap)          # 한 장이 확실히 덮는 반폭
    total = len(remaining)
    angles = []
    while remaining:
        a = min(max(remaining[0] + half, -limit), limit)
        covered = [b for b in remaining if b <= a + half]
        remaining = [b for b in remaining if b > a + half]
        # 벽 가까이 몇 점만 덮는 장(전체의 min_share 미만)과 바로 앞 장과 거의 같은 장은 찍지 않는다
        too_few = len(covered) < min_share * total
        too_close = bool(angles) and a - angles[-1] < half
        if not too_few and not too_close:
            angles.append(round(a, 3))
        if a >= limit:                       # 더 돌 수 없음 (남은 것은 바로 뒤쪽)
            break
    return angles


def targeted_sweep_angles(robot, polygon, targets, hfov=DEFAULT_HFOV, overlap=0.15, min_dist=0.45,
                          limit=JOINT1_LIMIT, min_share=0.08):
    """알려진 표적을 먼저 보고, 경기장 면적을 많이 추가하는 방향만 보완한다.

    ``targets`` 는 지도 좌표의 수거함 슬롯처럼 위치를 이미 아는 표적이다. 첫 촬영들은 표적 방향을 시야 안쪽에
    넣고, 나머지는 5 cm 경기장 격자 중 아직 안 보인 면적이 전체의 ``min_share`` 이상인 경우만 추가한다.
    표적 좌표를 못 쓰거나 관절 범위에서 볼 수 없으면 기존 :func:`sweep_angles` 로 안전하게 돌아간다.
    반환 순서는 표적 촬영이 먼저이며, 보완 촬영은 joint1 총 이동이 가장 짧은 순서다.
    """
    x, y, yaw = robot
    pts = np.array(polygon, dtype=float).reshape(-1, 2)
    target_bearings = []
    for target in targets or []:
        if target is None or len(target) < 2:
            continue
        b = wrap(math.atan2(float(target[1]) - y, float(target[0]) - x) - yaw)
        if abs(b) <= limit + hfov / 2:
            target_bearings.append(b)
    if not target_bearings:
        return sweep_angles(robot, polygon, hfov, overlap, min_dist, limit)

    half = hfov / 2 * (1 - overlap)
    # 표적 수가 작으므로 각 표적 방향과 두 방향의 중간을 후보로 두고, 아직 안 본 표적을 가장 많이 담는 장을 고른다.
    candidates = list(target_bearings)
    for a, b in itertools.combinations(target_bearings, 2):
        candidates.append(wrap(a + wrap(b - a) / 2))
    candidates = [min(max(a, -limit), limit) for a in candidates]
    unseen = set(range(len(target_bearings)))
    priority = []
    while unseen:
        scored = []
        for a in candidates:
            covered = {i for i in unseen if abs(wrap(target_bearings[i] - a)) <= half}
            scored.append((len(covered), -max((abs(wrap(target_bearings[i] - a)) for i in covered), default=math.inf), a,
                           covered))
        count, _, angle, covered = max(scored, key=lambda s: (s[0], s[1], -abs(s[2])))
        if count == 0:
            return sweep_angles(robot, polygon, hfov, overlap, min_dist, limit)
        priority.append(angle)
        unseen -= covered

    xs = np.arange(pts[:, 0].min(), pts[:, 0].max(), 0.05)
    ys = np.arange(pts[:, 1].min(), pts[:, 1].max(), 0.05)
    gx, gy = np.meshgrid(xs, ys)
    grid = np.stack([gx.ravel(), gy.ravel()], axis=1)
    inside = points_in_polygon(grid, pts)
    far = np.hypot(grid[:, 0] - x, grid[:, 1] - y) > min_dist
    grid = grid[inside & far]
    if not len(grid):
        return [round(a, 3) for a in priority]
    bearings = np.arctan2(grid[:, 1] - y, grid[:, 0] - x) - yaw
    bearings = np.arctan2(np.sin(bearings), np.cos(bearings))
    remaining = np.ones(len(bearings), dtype=bool)

    def covered_by(angle):
        return np.abs(np.arctan2(np.sin(bearings - angle), np.cos(bearings - angle))) <= half

    for angle in priority:
        remaining &= ~covered_by(angle)
    dense = np.linspace(-limit, limit, 321)
    additions = []
    while remaining.any():
        gains = np.array([np.count_nonzero(remaining & covered_by(a)) for a in dense])
        best = int(np.argmax(gains))
        if gains[best] < min_share * len(bearings):
            break
        angle = float(dense[best])
        additions.append(angle)
        remaining &= ~covered_by(angle)

    # 첫 표적 촬영 뒤 보완 각도 수(보통 2~3)는 작다. 모든 순서를 비교해 팔 이동이 가장 짧은 것을 택한다.
    if 1 < len(additions) <= 7:
        start = priority[-1]
        additions = list(min(itertools.permutations(additions),
                             key=lambda seq: abs(seq[0] - start) + sum(abs(b - a) for a, b in zip(seq, seq[1:]))))
    elif additions:
        # 비정상적으로 좁은 시야에서도 순열 폭증을 피하고, 매번 현재 각도에 가장 가까운 것을 고른다.
        ordered, left, at = [], list(additions), priority[-1]
        while left:
            nxt = min(left, key=lambda a: abs(a - at))
            ordered.append(nxt)
            left.remove(nxt)
            at = nxt
        additions = ordered
    return [round(a, 3) for a in priority + additions]


def shortest_sweep_order(angles, start=0.0):
    """같은 각도를 모두 방문하되 ``start``에서 joint1 총 이동이 가장 짧은 순서."""
    angles = list(angles)
    if len(angles) < 2:
        return angles
    # 한 축 위의 점을 모두 방문하는 최단 경로는 한쪽 끝에서 다른 끝으로 한 번 훑는 두 경우 중 하나다.
    ascending = sorted(angles)
    descending = list(reversed(ascending))

    def travel(seq):
        return abs(seq[0] - start) + sum(abs(b - a) for a, b in zip(seq, seq[1:]))

    return ascending if travel(ascending) <= travel(descending) else descending


def points_in_polygon(pts, poly):
    """점 (N, 2) 이 다각형 (M, 2) 안에 있는지 (짝홀 규칙)."""
    inside = np.zeros(len(pts), dtype=bool)
    x, y = pts[:, 0], pts[:, 1]
    for i in range(len(poly)):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % len(poly)]
        cross = (y1 > y) != (y2 > y)
        with np.errstate(divide='ignore', invalid='ignore'):
            xi = x1 + (y - y1) * (x2 - x1) / (y2 - y1)
        inside ^= cross & (x < xi)
    return inside


def bin_from_tag(T_map_cam, rvec, tvec, polygon=None, wall_dist=0.3):
    """
    태그 자세 (카메라 기준, solvePnP 결과) → 수거함 dict.

    tag_xy = 태그 가운데, xy = 수거함 가운데 (태그 면 방향으로 TAG_TO_BIN_CENTER), facing = 수거함 앞 방향 [rad],
    approach = 수거함 앞 BIN_STANDOFF 에서 수거함을 보는 로봇 자세 (x, y, yaw).
    작은 태그(10 px 안팎)는 면 방향이 60° 넘게 틀릴 때가 있다 (위치는 1~2 cm 로 정확).
    그래서 polygon(경기장 벽)을 주면 벽에서 wall_dist 안의 태그는 그 벽에서 안쪽을 보는 방향을 쓴다
    (수거함은 벽에 등을 대고 놓임). facing_from = 'wall' 또는 'tag'.
    """
    import cv2
    R_cam_tag, _ = cv2.Rodrigues(np.asarray(rvec, dtype=float).reshape(3))
    p = T_map_cam[:3, :3] @ np.asarray(tvec, dtype=float).reshape(3) + T_map_cam[:3, 3]
    n = T_map_cam[:3, :3] @ R_cam_tag[:, 2]                 # 태그 면이 보는 방향 (카메라 쪽)
    facing, source = math.atan2(n[1], n[0]), 'tag'
    if polygon is not None:
        wall = wall_facing(p[:2], polygon, wall_dist)
        if wall is not None:
            facing, source = wall, 'wall'
    nh = np.array([math.cos(facing), math.sin(facing)])
    center = p[:2] + TAG_TO_BIN_CENTER * nh
    return {'tag_xy': [round(float(v), 3) for v in p[:2]], 'tag_z': round(float(p[2]), 3),
            'xy': [round(float(v), 3) for v in center], 'facing': round(facing, 3), 'facing_from': source,
            'approach': bin_approach(center, facing)}


def bin_approach(xy, facing):
    """수거함 가운데 xy 에서 앞(facing) 으로 BIN_STANDOFF 나가 수거함을 보는 로봇 자세 [x, y, yaw]."""
    x = xy[0] + BIN_STANDOFF * math.cos(facing)
    y = xy[1] + BIN_STANDOFF * math.sin(facing)
    return [round(float(x), 3), round(float(y), 3), round(wrap(facing + math.pi), 3)]


def wall_facing(xy, polygon, max_dist=0.3):
    """xy 가 경기장 벽(다각형 변)에서 max_dist 안이면 가장 가까운 벽에서 경기장 안쪽을 보는 방향 [rad], 아니면 None."""
    pts = np.array(polygon, dtype=float).reshape(-1, 2)
    center = pts.mean(axis=0)
    best = None
    for i in range(len(pts)):
        a, b = pts[i], pts[(i + 1) % len(pts)]
        ab = b - a
        t = np.clip(np.dot(np.asarray(xy) - a, ab) / np.dot(ab, ab), 0.0, 1.0)
        d = np.linalg.norm(np.asarray(xy) - (a + t * ab))
        if d <= max_dist and (best is None or d < best[0]):
            normal = np.array([-ab[1], ab[0]]) / np.linalg.norm(ab)
            if np.dot(center - a, normal) < 0:               # 안쪽을 보게
                normal = -normal
            best = (d, math.atan2(normal[1], normal[0]))
    return None if best is None else best[1]


def pixel_to_map(u, v, depth, K, T_map_cam):
    """화소 (u, v) 와 깊이 [m] → 지도 위 3D 점."""
    fx, fy, cx, cy = K[0][0], K[1][1], K[0][2], K[1][2]
    p_cam = np.array([(u - cx) * depth / fx, (v - cy) * depth / fy, depth, 1.0])
    return (T_map_cam @ p_cam)[:3]


def floor_ray(u, v, K, T_map_cam, z=0.0):
    """화소 (u, v) 를 지나는 빛줄기가 높이 z 바닥과 만나는 지도 점 (위를 보면 None)."""
    fx, fy, cx, cy = K[0][0], K[1][1], K[0][2], K[1][2]
    d = T_map_cam[:3, :3] @ np.array([(u - cx) / fx, (v - cy) / fy, 1.0])
    o = T_map_cam[:3, 3]
    if d[2] >= -1e-6:
        return None
    t = (z - o[2]) / d[2]
    return o + t * d


def box_depth(depth_m, box, shrink=0.3, near=0.2, far=4.0):
    """상자 (x1, y1, x2, y2) 가운데 부분 깊이의 중앙값 [m] (유효한 값이 없으면 None)."""
    x1, y1, x2, y2 = box
    w, h = x2 - x1, y2 - y1
    rows = slice(int(y1 + h * shrink), int(math.ceil(y2 - h * shrink)))
    cols = slice(int(x1 + w * shrink), int(math.ceil(x2 - w * shrink)))
    a = depth_m[rows, cols]
    a = a[(a > near) & (a < far)]
    return float(np.median(a)) if a.size else None


def parse_vlm_objects(text, width, height, scale=1000.0):
    """
    VLM 답 (JSON {"objects": [{"class", "box": [x1, y1, x2, y2]}]}, 좌표는 0 ~ scale) → [(class, 화소 상자)].

    모르는 종류·깨진 상자는 버린다.
    """
    try:
        data = json.loads(text)
    except ValueError:
        return []
    if not isinstance(data, dict):
        return []
    out = []
    for o in data.get('objects') or []:
        c, box = o.get('class'), o.get('box')
        if c not in CLASSES or not isinstance(box, list) or len(box) != 4:
            continue
        try:
            x1, y1, x2, y2 = (float(v) for v in box)
        except (TypeError, ValueError):
            continue
        x1, x2 = sorted((x1, x2))
        y1, y2 = sorted((y1, y2))
        box_px = (max(0.0, x1) * width / scale, max(0.0, y1) * height / scale,
                  min(scale, x2) * width / scale, min(scale, y2) * height / scale)
        if box_px[2] - box_px[0] < 2 or box_px[3] - box_px[1] < 2:
            continue
        out.append((c, tuple(round(v, 1) for v in box_px)))
    return out


def merge_items(dets, radius=0.15):
    """
    여러 장에서 찾은 물품 [{'class', 'xy', 'shot'}] 을 같은 종류·radius 안끼리 합친다.

    결과 [{'class', 'xy' (평균), 'seen' (본 장 수), 'shots'}], 많이 본 순.
    """
    groups = []
    for d in dets:
        match = None                                   # 먼저 만든 무리 중 같은 종류·radius 안인 첫 무리
        for g in groups:
            if g['class'] == d['class'] and math.dist(g['xy'], d['xy']) <= radius:
                match = g
                break
        if match is None:
            groups.append({'class': d['class'], 'xy': list(d['xy']), 'pts': [d['xy']], 'shots': {d['shot']}})
        else:
            match['pts'].append(d['xy'])
            match['shots'].add(d['shot'])
            match['xy'] = mean_xy(match['pts'])
    out = [{'class': g['class'], 'xy': [round(v, 3) for v in g['xy']], 'seen': len(g['pts']),
            'shots': sorted(g['shots'])} for g in groups]
    return sorted(out, key=lambda g: -g['seen'])


def mean_xy(points):
    """점 [(x, y), ...] 의 평균 [x, y]."""
    n = len(points)
    return [sum(p[0] for p in points) / n, sum(p[1] for p in points) / n]


def merge_bins(found):
    """같은 태그를 여러 장에서 본 수거함 [{'tag', ...}] → 태그별 평균 하나씩 {class: bin}."""
    by_tag = {}
    for b in found:
        by_tag.setdefault(b['tag'], []).append(b)
    out = {}
    for tag, bs in sorted(by_tag.items()):
        cls = TAG_CLASS.get(tag)
        if cls is None:
            continue
        # 가까이서 본 것을 더 믿는다: 무게 1/거리² (태그가 작을수록 PnP 거리 오차가 커짐). 거리가 없으면 같은 무게
        weights = [1.0 / max(b.get('dist', 1.0), 0.1) ** 2 for b in bs]
        total = sum(weights)
        x = sum(w * b['xy'][0] for w, b in zip(weights, bs)) / total
        y = sum(w * b['xy'][1] for w, b in zip(weights, bs)) / total
        xy = [round(x, 3), round(y, 3)]
        # 각도를 그냥 평균하면 ±π 근처에서 반대 방향이 나오므로 sin·cos 를 따로 더해 평균 방향을 구한다
        sin_sum = sum(w * math.sin(b['facing']) for w, b in zip(weights, bs))
        cos_sum = sum(w * math.cos(b['facing']) for w, b in zip(weights, bs))
        facing = math.atan2(sin_sum, cos_sum)
        out[cls] = {'tag': tag, 'xy': xy, 'facing': round(facing, 3), 'seen': len(bs),
                    'approach': bin_approach(xy, facing)}
    return out


def infer_missing_bins(bins, expected, max_slot_err=0.25):
    """
    태그를 못 읽은 수거함을 남은 자리로 채운다 {class: bin} (bins 는 그대로, 새 dict 반환).

    수거함 자리(발제 배치 expected 의 위치들)는 고정이고 어느 종류가 어느 자리인지만 바뀐다 (12-05 실물: 종이팩
    수거함이 발제의 캔 자리). 찾은 수거함을 가장 가까운 자리에 맞춰 평균 어긋남을 구하고, 빈 자리가 하나·못 찾은
    종류가 하나면 그 자리 + 어긋남에 둔다. 12-05: 캔 수거함 태그가 앞 상자에 반쯤 가려 못 읽음 → 바퀴로 두 번째
    자리에 가다 막힘. 찾은 수거함이 자리에서 max_slot_err 넘게 떨어져 있으면 배치가 다른 것으로 보고 안 채운다.
    """
    out = dict(bins)
    missing = [c for c in CLASSES if c not in bins]
    slots = [tuple(xy) for xy in expected.values()]
    if len(missing) != 1 or len(bins) < 2 or len(slots) != len(bins) + 1:
        return out
    free = list(slots)
    dx = dy = 0.0
    for b in bins.values():
        s = min(free, key=lambda p: math.dist(p, b['xy']))
        if math.dist(s, b['xy']) > max_slot_err:
            return out
        free.remove(s)
        dx += b['xy'][0] - s[0]
        dy += b['xy'][1] - s[1]
    n = len(bins)
    xy = [round(free[0][0] + dx / n, 3), round(free[0][1] + dy / n, 3)]
    facing = math.atan2(sum(math.sin(b['facing']) for b in bins.values()),
                        sum(math.cos(b['facing']) for b in bins.values()))
    out[missing[0]] = {'tag': None, 'xy': xy, 'facing': round(facing, 3), 'seen': 0, 'inferred': True,
                       'approach': bin_approach(xy, facing)}
    return out


def item_approaches(item_xy, from_xy, standoff=ITEM_STANDOFF):
    """
    물품을 standoff 앞에서 바라보는 로봇 자세 후보 [(x, y, yaw)] 8 개.

    온 쪽(from_xy)에서 바로 보는 자세가 먼저, 그다음 45° 씩 좌우로 번갈아 (벽·장애물 안 자세는 Nav2 가 거부).
    """
    base = math.atan2(item_xy[1] - from_xy[1], item_xy[0] - from_xy[0])
    out = []
    for k in (0, 1, -1, 2, -2, 3, -3, 4):
        yaw = wrap(base + k * math.pi / 4)
        x = item_xy[0] - standoff * math.cos(yaw)
        y = item_xy[1] - standoff * math.sin(yaw)
        out.append((round(x, 3), round(y, 3), round(yaw, 3)))
    return out


# ---------------------------------------------------------------- 두 번째 관측 자리

def walls(polygon):
    """경기장 다각형의 벽 목록 [(시작점, 끝점, 안쪽을 보는 단위 법선)] (모두 numpy 2 벡터)."""
    pts = np.array(polygon, dtype=float).reshape(-1, 2)
    center = pts.mean(axis=0)
    out = []
    for i in range(len(pts)):
        a, b = pts[i], pts[(i + 1) % len(pts)]
        ab = b - a
        normal = np.array([-ab[1], ab[0]]) / np.linalg.norm(ab)
        if np.dot(center - a, normal) < 0:          # 안쪽을 보게
            normal = -normal
        out.append((a, b, normal))
    return out


def distance_to_segment(xy, a, b):
    """점 xy 와 선분 a-b 사이 거리 [m]."""
    p = np.asarray(xy, dtype=float)
    ab = b - a
    t = np.clip(np.dot(p - a, ab) / np.dot(ab, ab), 0.0, 1.0)
    return float(np.linalg.norm(p - (a + t * ab)))


def nearest_wall(xy, polygon):
    """xy 에서 가장 가까운 벽의 번호 (walls() 순서)."""
    dists = [distance_to_segment(xy, a, b) for a, b, _ in walls(polygon)]
    return dists.index(min(dists))


def bin_row(polygon, wall, points, margin=0.15):
    """
    벽 위에서 수거함이 놓일 수 있는 구간 (양 끝점 2 개).

    points (찾은 태그·발제 배치 수거함 자리) 를 벽 선에 내려 그 범위에 margin 을 더하고 벽 안으로 자른다.
    points 가 없으면 벽 전체.
    """
    a, b, _ = walls(polygon)[wall]
    if len(points) == 0:
        return a, b
    length = np.linalg.norm(b - a)
    along = (b - a) / length
    ts = [float(np.dot(np.asarray(p, dtype=float) - a, along)) for p in points]   # 벽 시작점 a 에서 잰 거리
    lo = max(min(ts) - margin, 0.0)
    hi = min(max(ts) + margin, length)
    return a + lo * along, a + hi * along


def vantage_candidates(polygon, wall, row=None, dists=(1.0, 0.8, 1.2, 0.7, 1.4),
                       shifts=(0.0, 0.3, -0.3, 0.6, -0.6)):
    """
    수거함 줄 (row = 벽 위 구간, 없으면 벽 전체) 가운데 정면에서 벽을 바라보는 로봇 자세 후보 [(x, y, yaw)].

    벽에서 dist 만큼 안쪽, 벽 방향으로 shift 만큼 옆. 줄 양 끝 중 먼 쪽까지 거리가 짧은 후보부터
    (가장 멀리 있는 태그도 크게 찍히게). 1 m 앞이면 48 mm 태그가 약 28 px (시작 자리 2 m 에서는 14 px 라 잘 안 읽혔다, 12-04).
    """
    a, b, normal = walls(polygon)[wall]
    if row is not None:
        a, b = row
    middle = (a + b) / 2
    along = (b - a) / np.linalg.norm(b - a)
    yaw = math.atan2(-normal[1], -normal[0])                 # 벽 쪽을 본다
    out = []
    for shift in shifts:
        for dist in dists:
            x, y = middle + dist * normal + shift * along
            out.append((round(float(x), 3), round(float(y), 3), round(yaw, 3)))

    def far_end(v):
        """후보 v 에서 줄 양 끝 중 먼 쪽까지 거리."""
        return max(math.dist(v[:2], a), math.dist(v[:2], b))

    return sorted(out, key=far_end)


def center_candidates(polygon, face_xy, offsets=(0.0, 0.25, 0.5)):
    """
    경기장 가운데 근처 로봇 자세 후보 [(x, y, yaw)] (가운데부터). yaw 는 face_xy (수거함 쪽) 를 본다.

    가운데에서 가장 멀리 있는 수거함까지도 1 m 남짓이라 48 mm 태그가 읽힌다 (시작 자리 2 m 에서는 잘 안 읽혔다, 12-04).
    가운데가 물품·벽에 막히면 offset 만큼 8 방향으로 옮긴 자리.
    """
    pts = np.asarray(polygon, dtype=float).reshape(-1, 2)
    cx, cy = pts.mean(axis=0)
    out = []
    for r in offsets:
        dirs = [0.0] if r == 0.0 else [k * math.pi / 4 for k in range(8)]
        for a in dirs:
            x, y = cx + r * math.cos(a), cy + r * math.sin(a)
            yaw = math.atan2(face_xy[1] - y, face_xy[0] - x)
            out.append((round(float(x), 3), round(float(y), 3), round(yaw, 3)))
    return out


def far_from(xy, points, radius):
    """xy 가 points 의 모든 점에서 radius 넘게 떨어져 있으면 True."""
    return all(math.dist(xy, p) > radius for p in points)


def path_clear(path, points, clearance):
    """경로 [[x, y], ...] 가 points 의 모든 점에서 clearance 넘게 떨어져 지나가면 True (Nav2 는 바닥 물품을 모른다)."""
    return all(far_from(q, points, clearance) for q in path)


def cover_angles(robot, a, b, hfov, margin=math.radians(10), overlap=0.15, limit=JOINT1_LIMIT):
    """
    로봇 자리에서 선분 a-b (수거함이 놓인 벽) 를 다 덮는 joint1 각도 목록 [rad] (작은 각부터).

    양 끝 방향에 margin 을 더한 폭을 시야 hfov 로, 장 사이 overlap 만큼 겹치게 고르게 나눈다.
    """
    x, y, yaw = robot
    ends = sorted(wrap(math.atan2(p[1] - y, p[0] - x) - yaw) for p in (a, b))   # 양 끝 방향 (로봇 앞 기준)
    lo, hi = ends[0] - margin, ends[1] + margin
    step = hfov * (1 - overlap)
    n = max(1, math.ceil((hi - lo - hfov) / step) + 1)                         # 찍을 장 수
    if n == 1:
        angles = [(lo + hi) / 2]
    else:
        # 첫 장 시야 가장자리가 lo, 끝 장 시야 가장자리가 hi 에 오게 사이를 고르게 나눈다
        first, last = lo + hfov / 2, hi - hfov / 2
        angles = [first + k * (last - first) / (n - 1) for k in range(n)]
    return [round(min(max(t, -limit), limit), 3) for t in angles]

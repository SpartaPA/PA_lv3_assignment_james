"""수거함 AprilTag → 수거함 위치 (ROS 없이 시험할 수 있는 부분).

수거함 상자 안쪽 뒷벽에 tag36h11 이 붙어 있다: 30 = can, 31 = pet, 32 = carton (발제 에셋).
미션이 쓸 수거함 위치를 미리 재 둔 yaml 대신 이번 회차 카메라 관측으로 정하려고 만들었다
(12-07: 13:27 스캔 값을 오후 내내 써서 옮겨진 수거함 대신 빈 벽으로 감).

계산은 tools/overview_scan (scan_geometry.bin_from_tag · overview_scan.detect_tags) 과 같다.
  태그 가운데 (PnP) → 태그 면 방향 (벽 가까우면 벽 안쪽 방향) → 그 방향으로 tag_to_center 만큼 = 수거함 가운데
작은 태그는 면 방향이 크게 틀릴 수 있어 벽(경기장 다각형) 가까이면 벽에서 안쪽을 보는 방향을 쓴다.
"""
import math

import numpy as np

TAG_CLASS = {30: 'can', 31: 'pet', 32: 'carton'}
TAG_SIZE = 0.048          # 검은 사각 한 변 [m] (실물 미측정, 사진으로는 40~42 mm 로 보임)
TAG_TO_BIN_CENTER = 0.0975  # 태그 면 앞쪽으로 수거함 가운데까지 [m] (안쪽 뒷벽 태그, 상자 깊이 0.196 의 절반)


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def detect_tags(gray, K, D, tag_size=TAG_SIZE, upsample=3.0):
    """AprilTag 36h11 → [(id, rvec, tvec, 모서리 4×2)] (카메라 광학 좌표). 작은 태그를 위해 키워서 찾는다."""
    import cv2
    aruco = cv2.aruco
    dictionary = aruco.getPredefinedDictionary(aruco.DICT_APRILTAG_36h11)
    big = cv2.resize(gray, None, fx=upsample, fy=upsample, interpolation=cv2.INTER_CUBIC)
    if hasattr(aruco, 'ArucoDetector'):          # OpenCV 4.7+
        params = aruco.DetectorParameters()
        params.cornerRefinementMethod = aruco.CORNER_REFINE_APRILTAG
        corners, ids, _ = aruco.ArucoDetector(dictionary, params).detectMarkers(big)
    else:                                        # OpenCV 4.6 (Ubuntu 기본)
        params = aruco.DetectorParameters_create()
        params.cornerRefinementMethod = aruco.CORNER_REFINE_APRILTAG
        corners, ids, _ = aruco.detectMarkers(big, dictionary, parameters=params)
    if ids is None:
        return []
    s = tag_size / 2
    obj = np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]], dtype=np.float64)
    out = []
    for c, i in zip(corners, ids.ravel()):
        img = c.reshape(4, 2).astype(np.float64) / upsample
        ok, rvec, tvec = cv2.solvePnP(obj, img, np.array(K, dtype=np.float64).reshape(3, 3),
                                      np.array(D, dtype=np.float64), flags=cv2.SOLVEPNP_IPPE_SQUARE)
        if ok:
            out.append((int(i), rvec.ravel(), tvec.ravel(), img))
    return out


def tag_side_px(corners):
    """태그 모서리 4×2 → 네 변 길이 평균 [px]."""
    return float(np.mean([np.linalg.norm(corners[i] - corners[(i + 1) % 4]) for i in range(4)]))


def wall_facing(xy, polygon, max_dist=0.3):
    """xy 가 경기장 벽(다각형 변)에서 max_dist 안이면 가장 가까운 벽에서 안쪽을 보는 방향 [rad], 아니면 None."""
    if not polygon or len(polygon) < 6:
        return None
    pts = np.array(polygon, dtype=float).reshape(-1, 2)
    center = pts.mean(axis=0)
    p = np.asarray(xy, dtype=float)
    best = None
    for i in range(len(pts)):
        a, b = pts[i], pts[(i + 1) % len(pts)]
        ab = b - a
        t = np.clip(np.dot(p - a, ab) / np.dot(ab, ab), 0.0, 1.0)
        d = np.linalg.norm(p - (a + t * ab))
        if d <= max_dist and (best is None or d < best[0]):
            normal = np.array([-ab[1], ab[0]]) / np.linalg.norm(ab)
            if np.dot(center - a, normal) < 0:
                normal = -normal
            best = (d, math.atan2(normal[1], normal[0]))
    return None if best is None else best[1]


def inside_polygon(xy, polygon, margin=0.0):
    """xy 가 다각형 안 (또는 변에서 margin 안) 이면 True. 다각형이 없으면 True."""
    if not polygon or len(polygon) < 6:
        return True
    pts = np.array(polygon, dtype=float).reshape(-1, 2)
    x, y = xy
    inside = False
    for i in range(len(pts)):
        (x1, y1), (x2, y2) = pts[i], pts[(i + 1) % len(pts)]
        if (y1 > y) != (y2 > y) and x < x1 + (y - y1) * (x2 - x1) / (y2 - y1):
            inside = not inside
    if inside or margin <= 0:
        return inside
    p = np.asarray(xy, dtype=float)
    for i in range(len(pts)):
        a, b = pts[i], pts[(i + 1) % len(pts)]
        ab = b - a
        t = np.clip(np.dot(p - a, ab) / np.dot(ab, ab), 0.0, 1.0)
        if np.linalg.norm(p - (a + t * ab)) <= margin:
            return True
    return False


def bin_from_tag(T_map_cam, rvec, tvec, polygon=None, wall_dist=0.3, tag_to_center=TAG_TO_BIN_CENTER):
    """태그 자세 (카메라 기준) → {'tag_xy', 'tag_z', 'xy' (수거함 가운데), 'facing' (앞 방향), 'facing_from'}."""
    import cv2
    R_cam_tag, _ = cv2.Rodrigues(np.asarray(rvec, dtype=float).reshape(3))
    p = T_map_cam[:3, :3] @ np.asarray(tvec, dtype=float).reshape(3) + T_map_cam[:3, 3]
    n = T_map_cam[:3, :3] @ R_cam_tag[:, 2]                 # 태그 면이 보는 방향 (카메라 쪽)
    facing, source = math.atan2(n[1], n[0]), 'tag'
    wall = wall_facing(p[:2], polygon, wall_dist) if polygon else None
    if wall is not None:
        facing, source = wall, 'wall'
    center = p[:2] + tag_to_center * np.array([math.cos(facing), math.sin(facing)])
    return {'tag_xy': (float(p[0]), float(p[1])), 'tag_z': float(p[2]),
            'xy': (float(center[0]), float(center[1])), 'facing': facing, 'facing_from': source}


class BinTracker:
    """
    종류별 최근 관측 → 가중 평균 수거함 위치.

    가까이서 본 것을 더 믿는다 (무게 1/거리²: 작은 태그일수록 PnP 거리 오차가 큼).
    window 개 최근 관측만 쓴다 → 수거함을 옮기면 새 관측이 쌓이며 따라간다.
    지금 추정에서 jump_m 넘게 떨어진 관측이 연속 jump_count 번이면 옮겨진 것으로 보고 옛 관측을 버린다.
    """

    def __init__(self, window=12, jump_m=0.3, jump_count=3):
        self.window = window
        self.jump_m = jump_m
        self.jump_count = jump_count
        self.obs = {}        # cls → [(t, x, y, facing, dist, z)]
        self.pending = {}    # cls → 옮겨진 것 같은 연속 관측

    def add(self, cls, t, xy, facing, dist, z=0.0):
        """관측 하나를 넣는다. 옮겨진 것으로 판단해 옛 관측을 버렸으면 True."""
        o = (t, float(xy[0]), float(xy[1]), float(facing), max(float(dist), 0.1), float(z))
        cur = self.estimate(cls)
        if cur is not None and math.hypot(o[1] - cur['x'], o[2] - cur['y']) > self.jump_m:
            pend = self.pending.setdefault(cls, [])
            pend.append(o)
            if len(pend) < self.jump_count:
                return False
            self.obs[cls] = list(pend)
            self.pending[cls] = []
            return True
        self.pending[cls] = []
        lst = self.obs.setdefault(cls, [])
        lst.append(o)
        del lst[:-self.window]
        return False

    def estimate(self, cls):
        """{'x', 'y', 'facing', 'z', 'n', 'last_t', 'near_m', 'std_m'} 또는 None."""
        lst = self.obs.get(cls)
        if not lst:
            return None
        w = np.array([1.0 / o[4] ** 2 for o in lst])
        xs = np.array([o[1] for o in lst])
        ys = np.array([o[2] for o in lst])
        x = float(np.sum(w * xs) / w.sum())
        y = float(np.sum(w * ys) / w.sum())
        facing = math.atan2(float(np.sum(w * np.sin([o[3] for o in lst]))),
                            float(np.sum(w * np.cos([o[3] for o in lst]))))
        std = float(np.sqrt(np.sum(w * ((xs - x) ** 2 + (ys - y) ** 2)) / w.sum()))
        return {'x': x, 'y': y, 'facing': facing, 'z': float(np.mean([o[5] for o in lst])), 'n': len(lst),
                'last_t': max(o[0] for o in lst), 'near_m': min(o[4] for o in lst), 'std_m': std}

    def classes(self):
        return [c for c, lst in self.obs.items() if lst]

    def to_dict(self):
        """파일 저장용: {종류: [[t, x, y, facing, dist, z], ...]}"""
        return {c: [list(o) for o in lst] for c, lst in self.obs.items() if lst}

    def load(self, data, now=None, max_age=None):
        """to_dict 결과를 되살린다. max_age 를 주면 now - max_age 보다 오래된 관측은 버린다. 되살린 종류 수."""
        n = 0
        for cls, lst in (data or {}).items():
            keep = [tuple(float(v) for v in o) for o in lst
                    if len(o) == 6 and (max_age is None or now is None or now - float(o[0]) <= max_age)]
            if keep:
                self.obs[cls] = keep[-self.window:]
                n += 1
        return n

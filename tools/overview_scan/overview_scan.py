#!/usr/bin/env python3
"""전체 스캔: 시작 위치에서 팔을 위로 뻗고 joint1 만 돌려 경기장을 여러 장 찍는다 (바퀴는 움직이지 않음).

찍은 사진에서 AprilTag → 수거함 위치·종류, VLM 상자 + 정렬 깊이 → 바닥 물품 위치·종류를 지도 위에 놓고,
Nav2 로 "물품 앞 → 그 종류 수거함 앞" 경로를 계산해 그림으로 남긴다. 줍고 내려놓기(2 단계)는 아직 없다.

하위 명령은 각자 다른 ROS 도메인에서 돈다 (실물은 Nav2 가 노트북 안 도메인 31, 로봇은 55).
sim/say.py 의 'scan' 이 아래 순서대로 부른다. 결과는 --dir 폴더 (기본 ~/lv3_runs/scans/<시각>/).

  pose      Nav2 도메인 · map→base_footprint 를 pose.json 에
  capture   로봇 도메인 · 팔 들기 → 각도마다 컬러·깊이·camera_info·TF 저장 → 팔 원래 자세로
  analyze   ROS 없음    · 태그·VLM·깊이 → summary.json, contact.jpg (사진 모음), map.png (지도).
                          --dir 과 그 아래 view2/ 처럼 capture.json 이 있는 모든 촬영 자리를 함께 분석
  vantage   Nav2 도메인 · 못 찾은 수거함이 있으면 경기장 가운데 두 번째 자리로 이동 (바퀴 움직임, 스캔에서 찾은
                          바닥 물품은 Nav2 costmap 에 장애물로 올라가 있음 — scan_items_layer)
                          → view2/pose.json·vantage.json (그 자리에서 경기장 전체를 덮는 joint1 각도). 다 찾았으면 종료 코드 10
  paths     Nav2 도메인 · ComputePathToPose 로 수거 순서 경로 → paths.json, map.png 다시 그림
  rest      로봇 도메인 · 팔을 접힌 시작 자세로 (capture 가 중간에 멈췄을 때)

팔 명령은 Safety Gate 입력 토픽(/arm_controller/joint_trajectory)으로만 보낸다 (관절 한계·속도·충돌 검사를 거침).
"""
import argparse
import json
import math
import os
import sys
import time
import urllib.request

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import scan_geometry as geo  # noqa: E402

REPO = os.path.abspath(os.path.join(HERE, '..', '..'))
MISSION_YAML = os.path.join(REPO, 'ros2', 'mission', 'recycle_mission', 'config', 'mission.yaml')
MAP_YAML = os.path.join(REPO, 'ros2', 'control', 'recycle_navigation', 'config', 'real', 'map', 'arena_slam.yaml')
JOINTS = ['joint1', 'joint2', 'joint3', 'joint4']
REST = [-0.02, -2.06, 1.48, 0.72]          # 접힌 시작 자세 (12-04 기동 로그, 학습 시연 시작 자세와 같음)
ARM_SPEED = 0.3                            # rad/s. Safety Gate 한계 0.6 의 절반
DISCOVERY_WAIT = 4.0                       # 카메라 토픽 발행자가 보일 때까지 기다리는 시간 [s]
COLOR_TOPIC = '/camera/color/image_raw/compressed'
DEPTH_TOPIC = '/camera/aligned_depth_to_color/image_raw/compressedDepth'
INFO_TOPIC = '/camera/color/camera_info'
CAMERA_FRAME = 'camera_color_optical_frame'
COLORS = {'can': (0, 0, 230), 'pet': (230, 120, 0), 'carton': (0, 170, 0)}   # BGR
KOREAN = {'can': '캔', 'pet': '페트', 'carton': '종이팩'}


def load_json(path):
    with open(path) as f:
        return json.load(f)


def save_json(path, data):
    with open(path, 'w') as f:
        json.dump(data, f, ensure_ascii=False, indent=1)


def arena_polygon(path=MISSION_YAML):
    """mission.yaml 의 경기장 경계 [x0, y0, ...] (실물 SLAM 지도 좌표)."""
    import yaml
    with open(path) as f:
        data = yaml.safe_load(f)

    def find(node):
        """중첩 dict 안에서 처음 나오는 arena.polygon (없으면 None)."""
        if isinstance(node, dict):
            if isinstance(node.get('arena'), dict) and 'polygon' in node['arena']:
                return node['arena']['polygon']
            for v in node.values():
                found = find(v)
                if found:
                    return found
        return None

    return find(data)


# ---------------------------------------------------------------- ROS 공통

def ros_node(name):
    import rclpy
    rclpy.init()
    return rclpy.create_node(name)


def spin_until(node, done, timeout):
    """done() 이 참이 되거나 timeout [s] 이 지날 때까지 콜백을 돌린다. done() 결과를 돌려준다."""
    import rclpy
    end = time.time() + timeout
    while time.time() < end:
        if done():
            return True
        rclpy.spin_once(node, timeout_sec=0.02)
    return bool(done())


def lookup(node, buf, target, source, timeout):
    """TF target←source 를 4×4 로 (못 찾으면 None)."""
    from rclpy.time import Time
    got = {}

    def ready():
        if buf.can_transform(target, source, Time()):
            t = buf.lookup_transform(target, source, Time()).transform
            got['T'] = geo.tf_to_T((t.translation.x, t.translation.y, t.translation.z),
                                   (t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w))
            return True
        return False
    spin_until(node, ready, timeout)
    return got.get('T')


def matching_qos(node, topic):
    """발행자와 맞는 QoS (발행자가 best effort 면 best effort, 아니면 reliable). 깊이 1."""
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    infos = node.get_publishers_info_by_topic(topic)
    best = any(i.qos_profile.reliability == ReliabilityPolicy.BEST_EFFORT for i in infos)
    return QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT if best else ReliabilityPolicy.RELIABLE)


# ---------------------------------------------------------------- pose (Nav2 도메인)

def cmd_pose(args):
    import tf2_ros
    node = ros_node('overview_scan_pose')
    buf = tf2_ros.Buffer()
    tf2_ros.TransformListener(buf, node)
    T = lookup(node, buf, 'map', 'base_footprint', args.timeout)
    if T is None:
        print('map→base_footprint 를 못 찾음: Nav2(navigation.launch.py)·위치 추정이 떠 있는지 확인', file=sys.stderr)
        return 2
    pose = {'x': round(float(T[0, 3]), 4), 'y': round(float(T[1, 3]), 4),
            'yaw': round(math.atan2(T[1, 0], T[0, 0]), 4), 'time': time.strftime('%Y-%m-%d %H:%M:%S')}
    save_json(os.path.join(args.dir, 'pose.json'), pose)
    print(f"로봇 위치 (map): x {pose['x']:.3f}  y {pose['y']:.3f}  방향 {math.degrees(pose['yaw']):.0f}°")
    return 0


# ---------------------------------------------------------------- capture·rest (로봇 도메인)

def joint_gap(a, b):
    """두 관절 목록에서 가장 많이 다른 관절의 차이 [rad]."""
    return max(abs(x - y) for x, y in zip(a, b))


NO_STATUS_WAIT = 0.5   # Safety Gate 상태(/safety/status) 가 안 올 때 궤적 시간 뒤 더 기다리는 시간 [s]


def move_finished(gap, tol, elapsed, dur, gate_busy):
    """
    팔 이동이 끝났는지 (다음 팔 명령을 보내도 되는지).

    gap: 목표까지 남은 관절 차이 [rad], elapsed: 명령을 보낸 뒤 지난 시간 [s], dur: 궤적 시간 [s],
    gate_busy: 궤적 시간이 지난 뒤 받은 Safety Gate arm_busy (None = 상태 토픽을 못 받음).
    가까운 목표는 궤적 시간보다 먼저 tol 안에 들어온다. 그때 바로 다음 명령을 보내면 Gate 가
    '이전 arm 궤적 실행 중' 으로 거부했다 (2026-12-05 실물, 두 번째 자리 팔 내리기).
    """
    if gap >= tol or elapsed < dur:
        return False
    if gate_busy is None:
        return elapsed >= dur + NO_STATUS_WAIT
    return not gate_busy


def missing_topics(node, topics):
    """발행자가 아직 안 보이는 토픽 목록."""
    return [t for t in topics if not node.get_publishers_info_by_topic(t)]


class Arm:
    """관절 상태 읽기와 Safety Gate 를 거친 팔 이동."""

    def __init__(self, node):
        from rclpy.qos import qos_profile_sensor_data
        from recycle_interfaces.msg import SafetyEvent, SafetyStatus
        from sensor_msgs.msg import JointState
        from trajectory_msgs.msg import JointTrajectory
        self.node, self.q, self.events = node, None, []
        self.status = None        # (받은 시각 time.monotonic(), arm_busy) — Safety Gate 가 0.5 s 마다 보냄
        node.create_subscription(JointState, '/joint_states', self._joints, qos_profile_sensor_data)
        node.create_subscription(SafetyEvent, '/safety/events', lambda m: self.events.append(m), 50)
        node.create_subscription(SafetyStatus, '/safety/status',
                                 lambda m: setattr(self, 'status', (time.monotonic(), m.arm_busy)), 10)
        self.pub = node.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)

    def _joints(self, msg):
        q = dict(zip(msg.name, msg.position))
        if all(j in q for j in JOINTS):
            self.q = [q[j] for j in JOINTS]

    def wait_joints(self, timeout=5.0):
        return spin_until(self.node, lambda: self.q is not None, timeout)

    def move(self, target, speed=ARM_SPEED, tol=0.04):
        """target 4 관절로 천천히 옮기고 도착을 기다린다. (성공, 설명)."""
        from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
        dur = max(1.5, joint_gap(target, self.q) / speed)
        msg = JointTrajectory()
        msg.joint_names = JOINTS
        p = JointTrajectoryPoint()
        p.positions = [float(v) for v in target]
        p.time_from_start.sec, p.time_from_start.nanosec = int(dur), int((dur % 1) * 1e9)
        msg.points = [p]
        seen = len(self.events)
        self.pub.publish(msg)
        t0 = time.monotonic()

        def gate_busy():
            """궤적 시간이 지난 뒤 받은 Gate arm_busy. 상태를 한 번도 못 받았으면 None, 아직 새 상태가 없으면 True."""
            if self.status is None:
                return None
            got_at, busy = self.status
            return busy if got_at >= t0 + dur else True

        def verdict():
            """이번 명령을 보낸 뒤 온 Safety Gate 거부·정지 설명 (없으면 None)."""
            for e in self.events[seen:]:
                if e.channel == 'arm' and e.verdict in ('reject', 'stop'):
                    return f'Safety Gate {e.verdict}: {e.reason}'
            return None

        def arrived():
            return verdict() is not None or move_finished(joint_gap(target, self.q), tol,
                                                          time.monotonic() - t0, dur, gate_busy())

        spin_until(self.node, arrived, dur + 5.0)
        refused = verdict()
        if refused:
            return False, refused
        err = joint_gap(target, self.q)
        if err >= tol:
            return False, f'{dur + 5:.0f} s 안에 도착 못 함 (남은 오차 {math.degrees(err):.1f}°)'
        return True, f'{dur:.1f} s'

    def hold(self):
        """지금 자세에 멈춰 세운다 (Ctrl-C 등)."""
        if self.q is not None:
            self.move(self.q, tol=1.0)


class Camera:
    """사진 한 벌(컬러·깊이)을 그때그때 구독해서 받는다 (Wi-Fi 로 깊이를 계속 받지 않으려고)."""

    def __init__(self, node, color_topic, depth_topic, info_topic):
        from sensor_msgs.msg import CameraInfo
        self.node, self.color_topic, self.depth_topic, self.info = node, color_topic, depth_topic, None
        node.create_subscription(CameraInfo, info_topic, self._info, 5)

    def _info(self, m):
        self.info = {'width': m.width, 'height': m.height, 'K': [list(m.k[0:3]), list(m.k[3:6]), list(m.k[6:9])],
                     'D': list(m.d), 'model': m.distortion_model, 'frame': m.header.frame_id}

    def wait_info(self, timeout=8.0):
        return spin_until(self.node, lambda: self.info is not None, timeout)

    def grab(self, with_depth=True, timeout=8.0):
        """구독을 새로 만들어 첫 컬러·깊이를 받는다 (이전 자세 사진이 섞이지 않음). {'color': bytes, 'depth': bytes}."""
        from sensor_msgs.msg import CompressedImage
        got, subs = {}, []
        topics = [('color', self.color_topic)]
        if with_depth:
            topics.append(('depth', self.depth_topic))
        for key, topic in topics:
            # k=key: 콜백마다 자기 key 를 붙잡아 둔다 (그냥 key 를 쓰면 모두 마지막 key 가 됨). 첫 메시지만 남김
            subs.append(self.node.create_subscription(
                CompressedImage, topic, lambda m, k=key: got.setdefault(k, (m.format, bytes(m.data))),
                matching_qos(self.node, topic)))
        spin_until(self.node, lambda: len(got) == len(topics), timeout)
        for s in subs:
            self.node.destroy_subscription(s)
        return got


def camera_hfov(info):
    """camera_info dict → 수평 시야 [rad] (없으면 D435 기본값). 640×480 은 약 55° (16:9 원본 69° 의 가운데를 자름)."""
    if not info:
        return geo.DEFAULT_HFOV
    return 2 * math.atan(info['width'] / 2 / info['K'][0][0])


def decode_depth(fmt, data):
    """compressedDepth (머리 12 바이트 + 16 비트 PNG, mm) → 깊이 [m] 배열. 못 풀면 None."""
    import cv2
    start = data.find(b'\x89PNG')
    if start < 0 or '16uc1' not in fmt.lower().replace('_', ''):
        return None
    img = cv2.imdecode(np.frombuffer(data[start:], np.uint8), cv2.IMREAD_UNCHANGED)
    return None if img is None else img.astype(np.float32) / 1000.0


def cmd_capture(args):
    import tf2_ros
    pose = load_json(os.path.join(args.dir, 'pose.json'))
    polygon = arena_polygon()
    node = ros_node('overview_scan_capture')
    arm = Arm(node)
    cam = Camera(node, args.color_topic, args.depth_topic, args.info_topic)
    buf = tf2_ros.Buffer()
    tf2_ros.TransformListener(buf, node)
    if not arm.wait_joints():
        print('/joint_states 가 안 옴: 로봇 bringup·ROS_DOMAIN_ID 확인', file=sys.stderr)
        return 2
    if not cam.wait_info():
        print(f'{args.info_topic} 가 안 옴: 카메라(camera:=true) 가 떠 있는지 확인', file=sys.stderr)
        return 2
    hfov = camera_hfov(cam.info)
    # 노드를 막 띄우면 토픽 발행자 목록이 다 안 보인다 (Wi-Fi 탐색). 한 번만 보고 '깊이 없음' 으로 정해
    # 두 번째 자리를 깊이 없이 찍은 일이 있었다 (2026-12-05) → 몇 초 기다린다. 컬러 QoS 맞추기에도 필요
    topics = [args.color_topic, args.depth_topic]
    spin_until(node, lambda: not missing_topics(node, topics), DISCOVERY_WAIT)
    with_depth = args.depth_topic not in missing_topics(node, topics)
    if not with_depth:
        print(f'{args.depth_topic} 발행자 없음 → 깊이 없이 (물품 위치는 바닥 교점으로만)')
    if args.angles:
        angles = [float(a) for a in args.angles.split(',')]
    else:
        known_bins = expected_bins()
        angles = geo.targeted_sweep_angles((pose['x'], pose['y'], pose['yaw']), polygon,
                                           list(known_bins.values()), hfov)
    start_q = list(arm.q)
    if not args.stop_after_tags:
        angles = geo.shortest_sweep_order(angles, start_q[0])
    where = ', '.join(f'{math.degrees(a):.0f}°' for a in angles)
    print(f'시작 관절 {[round(v, 2) for v in start_q]}, 시야 {math.degrees(hfov):.0f}°, '
          f'joint1 {where} 에서 {len(angles)} 장')

    scan_q = [start_q[0], *geo.SCAN_Q234]
    shots, rc, raised, seen_tags = [], 0, False, set()
    try:
        raised, why = arm.move(scan_q)
        print(f"팔 들기: {'완료 ' if raised else '실패 — '}{why}", flush=True)
        for i, a in enumerate(angles if raised else []):          # 팔을 못 들었으면 찍지 않는다
            ok, why = arm.move([a, *geo.SCAN_Q234])
            if not ok:
                print(f'{i}: joint1 {math.degrees(a):.0f}° 실패 — {why}')
                rc = 3
                break
            spin_until(node, lambda: False, args.settle)          # 흔들림 가라앉기
            T_base_cam = lookup(node, buf, 'base_footprint', CAMERA_FRAME, 3.0)
            got = cam.grab(with_depth)
            q = list(arm.q)
            if 'color' not in got or T_base_cam is None:
                photo_note = '' if 'color' in got else ' 없음'
                tf_note = '' if T_base_cam is not None else ' 없음'
                print(f'{i}: 사진{photo_note}, TF{tf_note} → 건너뜀')
                continue
            name = f'shot{i}'
            with open(os.path.join(args.dir, name + '.jpg'), 'wb') as f:   # 받은 JPEG 그대로
                f.write(got['color'][1])
            depth = decode_depth(*got['depth']) if 'depth' in got else None
            if depth is not None:
                np.save(os.path.join(args.dir, name + '_depth.npy'), depth.astype(np.float16))
            shots.append({'name': name, 'joint1': round(a, 4), 'q': [round(v, 4) for v in q],
                          'T_base_cam': T_base_cam.round(5).tolist(), 'depth': depth is not None})
            print(f"{i}: joint1 {math.degrees(q[0]):.0f}° 촬영 ({'깊이 포함' if depth is not None else '깊이 없음'})",
                  flush=True)
            if args.stop_after_tags:
                import cv2
                image = cv2.imdecode(np.frombuffer(got['color'][1], np.uint8), cv2.IMREAD_GRAYSCALE)
                if image is not None:
                    seen_tags.update(tag for tag, *_ in detect_tags(image, cam.info['K'], cam.info['D'])
                                     if tag in geo.TAG_CLASS)
                print(f"  태그 확인 {sorted(seen_tags)}", flush=True)
                if seen_tags == set(geo.TAG_CLASS):
                    print('  수거함 태그 3개 확인 → 남은 보완 촬영 생략', flush=True)
                    break
    except KeyboardInterrupt:
        print('중단: 팔을 지금 자세에 세움. 접으려면 overview_scan.py rest')
        arm.hold()
        rc = 130
    finally:
        save_json(os.path.join(args.dir, 'capture.json'), {
            'pose': pose, 'camera_info': cam.info, 'shots': shots, 'start_q': start_q, 'scan_q234': geo.SCAN_Q234})
    if not raised and rc == 0:
        rc = 3
    if rc != 130:                 # 중단(Ctrl-C) 이 아니면 팔을 시작 자세로 (들다 실패해도 일부 움직였을 수 있음)
        back_rc = return_arm(arm, start_q)
        if back_rc != 0:
            rc = back_rc
    print(f'사진 {len(shots)} 장 → {args.dir}')
    if not shots and rc == 0:
        rc = 4                    # 한 장도 못 찍음
    return rc


def return_arm(arm, start_q):
    """joint1 을 먼저 시작 각도로 돌린 뒤 (팔은 든 채) 나머지를 시작 자세로."""
    # 첫 목표는 joint2~4 를 지금(움직이기 전) 자세 그대로 두고 joint1 만 돌린다
    steps = [([start_q[0], *arm.q[1:]], 'joint1 되돌리기'), (start_q, '팔 내리기')]
    for target, what in steps:
        ok, why = arm.move(target)
        print(f'{what}: {"완료" if ok else "실패 — " + why}', flush=True)
        if not ok:
            return 3
    return 0


def cmd_rest(args):
    node = ros_node('overview_scan_rest')
    arm = Arm(node)
    if not arm.wait_joints():
        print('/joint_states 가 안 옴', file=sys.stderr)
        return 2
    return return_arm(arm, REST)


# ---------------------------------------------------------------- analyze (ROS 없음)

def detect_tags(gray, K, D, tag_size=geo.TAG_SIZE, upsample=3.0):
    """
    AprilTag 36h11 → [(id, rvec, tvec, 모서리 4×2)]. 작은 태그를 위해 키워서 찾는다 (OpenCV 4.6 aruco API).

    tag_size = 검은 사각 한 변 [m]. PnP 거리는 이 값에 비례하므로 틀리면 수거함 위치가 그만큼 앞뒤로 어긋난다.
    """
    import cv2
    aruco = cv2.aruco
    params = aruco.DetectorParameters_create()
    params.cornerRefinementMethod = aruco.CORNER_REFINE_APRILTAG
    big = cv2.resize(gray, None, fx=upsample, fy=upsample, interpolation=cv2.INTER_CUBIC)
    corners, ids, _ = aruco.detectMarkers(big, aruco.getPredefinedDictionary(aruco.DICT_APRILTAG_36h11),
                                          parameters=params)
    if ids is None:
        return []
    s = tag_size / 2
    obj = np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]], dtype=np.float64)
    out = []
    for c, i in zip(corners, ids.ravel()):
        img = c.reshape(4, 2).astype(np.float64) / upsample
        ok, rvec, tvec = cv2.solvePnP(obj, img, np.array(K, dtype=np.float64), np.array(D, dtype=np.float64),
                                      flags=cv2.SOLVEPNP_IPPE_SQUARE)
        if ok:
            out.append((int(i), rvec.ravel(), tvec.ravel(), img))
    return out


def tag_position(corners, tvec, depth, K, use_depth=False, max_gap=0.3):
    """
    태그 가운데의 카메라 좌표 [m], 구한 방법 ('depth' 또는 'pnp'), 태그 안 깊이 중앙값 [m] (없으면 None).

    흰 수거함 상자는 깊이가 실제보다 멀게 나온다 (12-04 실물: 바로 뒤 회색 벽 1.87 m 보다 상자 면이 1.92~1.97 m.
    적외선이 흰 재질 속으로 퍼지는 것으로 보임). 그래서 기본은 PnP 거리를 쓰고 깊이는 비교용으로 남긴다.
    use_depth=True 면 깊이가 PnP 와 max_gap 안일 때 깊이로 태그 가운데를 다시 놓는다.
    """
    d = None
    if depth is not None:
        x1, y1 = corners.min(axis=0)
        x2, y2 = corners.max(axis=0)
        d = geo.box_depth(depth, (x1, y1, x2, y2), shrink=0.15)
    if use_depth and d is not None and abs(d - tvec[2]) < max_gap:
        u, v = corners.mean(axis=0)
        fx, fy, cx, cy = K[0][0], K[1][1], K[0][2], K[1][2]
        return np.array([(u - cx) * d / fx, (v - cy) * d / fy, d]), 'depth', d
    return np.asarray(tvec, dtype=float), 'pnp', d


def tag_side_px(corners):
    """태그 모서리 4×2 → 네 변 길이의 평균 [px] (태그가 사진에 얼마나 크게 찍혔나)."""
    sides = [np.linalg.norm(corners[i] - corners[(i + 1) % 4]) for i in range(4)]
    return round(float(np.mean(sides)), 1)


VLM_PROMPT = """경기장 바닥 사진이다. 바닥에 놓인 손바닥만 한 재활용 쓰레기를 모두 찾아라.
종류: can(알루미늄 음료 캔), pet(투명 페트병·플라스틱 병), carton(작은 우유팩·주스팩 같은 음료 종이팩).
큰 골판지 상자(택배 상자)는 장애물이다. carton 이 아니니 넣지 마라.
흰 수거함 상자, 수거함 안에 든 것, 벽·기둥·로봇 부품·태그 종이도 빼라. 확실하지 않으면 넣지 마라.
box 는 [x1, y1, x2, y2], 사진 왼쪽 위 (0, 0) ~ 오른쪽 아래 (1000, 1000) 비율 좌표다."""


def ask_vlm(jpg_bytes, url, model, timeout=120):
    """Ollama 비전 모델에 물품 상자를 묻는다 → 답 문자열 (JSON)."""
    import base64
    # 답 꼴 (JSON 스키마): {"objects": [{"class": 종류, "box": [숫자 4 개]}, ...]}
    box = {'type': 'array', 'items': {'type': 'number'}, 'minItems': 4, 'maxItems': 4}
    item = {'type': 'object', 'required': ['class', 'box'],
            'properties': {'class': {'type': 'string', 'enum': list(geo.CLASSES)}, 'box': box}}
    schema = {'type': 'object', 'required': ['objects'],
              'properties': {'objects': {'type': 'array', 'items': item}}}
    message = {'role': 'user', 'content': VLM_PROMPT, 'images': [base64.b64encode(jpg_bytes).decode()]}
    body = {'model': model, 'stream': False, 'think': False, 'format': schema, 'options': {'temperature': 0},
            'keep_alive': '10m', 'messages': [message]}
    req = urllib.request.Request(url.rstrip('/') + '/api/chat', json.dumps(body).encode(),
                                 {'Content-Type': 'application/json'})
    return json.load(urllib.request.urlopen(req, timeout=timeout))['message']['content']


def locate_item(box, depth, K, T_map_cam):
    """물품 상자 → 지도 위 (x, y), 방법. 깊이가 있고 높이가 바닥 물품답게 나오면 깊이, 아니면 상자 아래 가운데의 바닥 교점."""
    x1, y1, x2, y2 = box
    u_mid = (x1 + x2) / 2
    if depth is not None:
        d = geo.box_depth(depth, box)
        if d is not None:
            p = geo.pixel_to_map(u_mid, (y1 + y2) / 2, d, K, T_map_cam)
            if -0.1 < p[2] < 0.3:
                return [float(p[0]), float(p[1])], 'depth'
    p = geo.floor_ray(u_mid, y2 - 0.1 * (y2 - y1), K, T_map_cam)
    if p is None:
        return None, 'none'
    return [float(p[0]), float(p[1])], 'floor'


def item_size(box, depth, K):
    """상자 (x1, y1, x2, y2) 의 실제 너비·높이 [m] (깊이 중앙값 기준). 깊이가 없으면 None."""
    if depth is None:
        return None
    d = geo.box_depth(depth, box)
    if d is None:
        return None
    x1, y1, x2, y2 = box
    return (x2 - x1) * d / K[0][0], (y2 - y1) * d / K[1][1]


def keep_item(xy, polygon, robot_xy, min_dist):
    """물품 위치 xy 가 경기장 안이고 로봇에서 min_dist 넘게 떨어져 있으면 True."""
    if xy is None:
        return False
    inside = bool(geo.points_in_polygon(np.array([xy]), polygon)[0])
    return inside and math.dist(xy, robot_xy) > min_dist


def scan_views(root):
    """분석할 촬영 자리 [(이름, 폴더)]: root (시작 자리, 이름 '') 와 그 아래 capture.json 이 있는 폴더 (view2 …) 순서."""
    def has_capture(folder):
        return os.path.exists(os.path.join(folder, 'capture.json'))

    views = []
    if has_capture(root):
        views.append(('', root))
    for name in sorted(os.listdir(root)):
        sub = os.path.join(root, name)
        if os.path.isdir(sub) and has_capture(sub):
            views.append((name, sub))
    return views


def cmd_analyze(args):
    """모든 촬영 자리의 사진을 함께 분석해 root 에 summary.json·contact.jpg·map.png 를 쓴다."""
    import cv2
    polygon = np.array(arena_polygon(), dtype=float).reshape(-1, 2)
    found_bins, dets, sheet, vlm_log, poses = [], [], [], [], []
    for view, folder in scan_views(args.dir):
        cap = load_json(os.path.join(folder, 'capture.json'))
        pose, info = cap['pose'], cap['camera_info']
        poses.append(dict(pose, view=view or 'start'))
        K, D = info['K'], info['D']
        T_map_base = geo.pose_to_T(pose['x'], pose['y'], pose['yaw'])
        for s in cap['shots']:
            shot = f"{view}/{s['name']}" if view else s['name']
            path = os.path.join(folder, s['name'] + '.jpg')
            img = cv2.imread(path)
            T_map_cam = T_map_base @ np.array(s['T_base_cam'])
            depth_path = os.path.join(folder, s['name'] + '_depth.npy')
            depth = None
            if os.path.exists(depth_path):
                depth = np.load(depth_path).astype(np.float32)
            view_img = img.copy()
            gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
            for tag, rvec, tvec, corners in detect_tags(gray, K, D, args.tag_size):
                t_cam, how, depth_d = tag_position(corners, tvec, depth, K, args.tag_depth)
                b = geo.bin_from_tag(T_map_cam, rvec, t_cam, polygon)
                b.update(tag=tag, shot=shot, dist=round(float(np.linalg.norm(t_cam)), 2), range_from=how,
                         pnp_dist=round(float(np.linalg.norm(tvec)), 2),
                         depth_dist=None if depth_d is None else round(depth_d, 2),
                         px=tag_side_px(corners))
                found_bins.append(b)
                cv2.polylines(view_img, [corners.astype(np.int32)], True, (0, 255, 255), 2)
                cv2.putText(view_img, f"tag{tag} {geo.TAG_CLASS.get(tag, '?')} {b['dist']}m",
                            tuple(int(v) for v in corners[0] - [0, 6]), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                            (0, 255, 255), 2)
            if not args.no_vlm:
                t = time.time()
                with open(path, 'rb') as f:
                    raw = ask_vlm(f.read(), args.ollama, args.model)
                objs = geo.parse_vlm_objects(raw, img.shape[1], img.shape[0])
                vlm_log.append({'shot': shot, 'raw': raw, 'seconds': round(time.time() - t, 1)})
                for cls, box in objs:
                    xy, how = locate_item(box, depth, K, T_map_cam)
                    size = item_size(box, depth, K)
                    # 경기장 밖과 로봇 몸 가까이(차체·팔 부품을 물품으로 잘못 봄, 12-04 실물 사진)는 버린다
                    keep = keep_item(xy, polygon, (pose['x'], pose['y']), args.min_dist)
                    label = f'{cls} {how}' if keep else f'{cls} out'
                    # 실제 크기가 물품보다 큰 것 (골판지 상자를 carton 으로 봄, 12-04 실물 사진) 도 버린다
                    if keep and size is not None and max(size) > args.max_size:
                        keep, label = False, f'{cls} big {max(size):.2f}m'
                    if keep:
                        dets.append({'class': cls, 'xy': xy, 'shot': shot, 'how': how,
                                     'size': None if size is None else [round(v, 3) for v in size]})
                    p1, p2 = (int(box[0]), int(box[1])), (int(box[2]), int(box[3]))
                    cv2.rectangle(view_img, p1, p2, COLORS[cls] if keep else (128, 128, 128), 2)
                    cv2.putText(view_img, label, (p1[0], max(12, p1[1] - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                                COLORS[cls], 2)
                print(f'{shot}: 물품 {len(objs)} 개 ({time.time() - t:.0f} s)', flush=True)
            cv2.putText(view_img, f"{shot} j1 {math.degrees(s['q'][0]):.0f}deg", (8, 22), cv2.FONT_HERSHEY_SIMPLEX,
                        0.7, (255, 255, 255), 2)
            sheet.append(view_img)
    bins = geo.merge_bins(found_bins)
    # 태그를 못 읽은 수거함 하나는 남은 자리로 (가려진 태그 때문에 바퀴로 두 번째 자리에 가지 않게)
    exp = expected_bins()
    bins = geo.infer_missing_bins(bins, exp)
    for cls, b in bins.items():
        if b.get('inferred'):
            print(f"{KOREAN[cls]} 수거함 태그 못 읽음 → 남은 자리 ({b['xy'][0]:.2f}, {b['xy'][1]:.2f}) 로 둠", flush=True)
    # 수거함 안·바로 앞에 보인 것은 물품이 아님 (수거함 안 쓰레기·앞 턱)
    bin_xys = [b['xy'] for b in bins.values()]
    items = [it for it in geo.merge_items(dets) if geo.far_from(it['xy'], bin_xys, 0.2)]
    # pose = 마지막 촬영 자리 = 지금 로봇 위치 (경로는 여기서 시작)
    summary = {'pose': poses[-1], 'views': poses, 'bins': bins, 'items': items, 'bin_sightings': found_bins,
               'detections': dets, 'expected_bins': exp, 'tag_size': args.tag_size,
               'missing_bins': [c for c in geo.CLASSES if c not in bins]}
    save_json(os.path.join(args.dir, 'summary.json'), summary)
    save_json(os.path.join(args.dir, 'vlm.json'), vlm_log)
    if sheet:
        cv2.imwrite(os.path.join(args.dir, 'contact.jpg'), contact_sheet(sheet))
    draw_map(args.dir, summary)
    print_summary(summary)
    return 0


def contact_sheet(images, cols=3, width=480):
    """사진들을 폭 width 로 줄여 한 줄에 cols 장씩 붙인 한 장 (빈 칸은 검정, 아래쪽을 검정으로 채워 높이를 맞춤)."""
    import cv2
    small = [cv2.resize(im, (width, int(im.shape[0] * width / im.shape[1]))) for im in images]
    h = max(im.shape[0] for im in small)
    blank = np.zeros_like(small[0])
    rows = []
    for r in range(0, len(small), cols):
        row = small[r:r + cols]
        row += [blank] * (cols - len(row))
        padded = [np.pad(im, ((0, h - im.shape[0]), (0, 0), (0, 0))) for im in row]
        rows.append(np.hstack(padded))
    return np.vstack(rows)


def expected_bins():
    """발제 에셋 배치를 실물 지도로 옮긴 수거함 가운데 (비교용, sim/say.py 와 같은 변환). 못 구하면 {}."""
    try:
        sys.path.insert(0, os.path.join(REPO, 'sim'))
        import p3_assets
        import say
        a = p3_assets.arena()
        to_map, _ = say.real_map_transform(a['size'], os.environ.get('REAL_FLIP') == '1')
        return {b['class']: [round(v, 3) for v in to_map(*b['xy'], 0.0)[:2]] for b in a['bins']}
    except Exception as e:      # noqa: BLE001  (비교 그림용, 없어도 됨)
        print(f'(발제 배치 비교 생략: {type(e).__name__}: {e})')
        return {}


def load_map(path=MAP_YAML):
    """SLAM 지도 → (회색 그림, 해상도, 원점 x, y)."""
    import cv2
    import yaml
    with open(path) as f:
        m = yaml.safe_load(f)
    img = cv2.imread(os.path.join(os.path.dirname(path), m['image']), cv2.IMREAD_GRAYSCALE)
    return img, m['resolution'], m['origin'][0], m['origin'][1]


def draw_map(out_dir, summary, paths=None, scale=5):
    """지도 그림 map.png: 로봇·수거함(태그)·물품·접근 자세·경로. 발제 배치 수거함은 빈 네모."""
    import cv2
    grid, res, ox, oy = load_map()
    h = grid.shape[0]
    img = cv2.cvtColor(cv2.resize(grid, None, fx=scale, fy=scale, interpolation=cv2.INTER_NEAREST),
                       cv2.COLOR_GRAY2BGR)

    def px(x, y):
        return int((x - ox) / res * scale), int((h - (y - oy) / res) * scale)

    def arrow(x, y, yaw, color, length=0.15):
        cv2.arrowedLine(img, px(x, y), px(x + length * math.cos(yaw), y + length * math.sin(yaw)), color, 2,
                        tipLength=0.35)

    def bin_box(x, y, color, thickness):
        """수거함 네모 (thickness -1 = 속 채움)."""
        cv2.rectangle(img, px(x - 0.1, y + 0.12), px(x + 0.1, y - 0.12), color, thickness)

    for leg in (paths or {}).get('legs', []):
        if leg.get('path'):
            pts = np.array([px(x, y) for x, y in leg['path']], np.int32)
            cv2.polylines(img, [pts], False, COLORS.get(leg.get('class'), (90, 90, 90)), 2)
    for cls, xy in summary.get('expected_bins', {}).items():
        bin_box(xy[0], xy[1], COLORS[cls], 1)
    for cls, b in summary['bins'].items():
        x, y = b['xy']
        bin_box(x, y, COLORS[cls], -1)
        cv2.putText(img, f"{b['tag']} {cls}", px(x - 0.12, y + 0.15), cv2.FONT_HERSHEY_SIMPLEX, 0.45, COLORS[cls], 1)
        arrow(*b['approach'], COLORS[cls])
    for it in summary['items']:
        cv2.circle(img, px(*it['xy']), 7, COLORS[it['class']], -1)
        cv2.putText(img, f"{it['class']} x{it['seen']}", px(it['xy'][0] + 0.04, it['xy'][1] + 0.04),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.4, COLORS[it['class']], 1)
    for p in summary.get('views') or [summary['pose']]:          # 촬영 자리 (마지막 = 지금 로봇)
        cv2.circle(img, px(p['x'], p['y']), 9, (40, 40, 40), 2)
        arrow(p['x'], p['y'], p['yaw'], (40, 40, 40), 0.2)
    legend = 'filled=tag  hollow=asset  dot=item  line=Nav2 path'
    cv2.putText(img, legend, (6, img.shape[0] - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (60, 60, 60), 1)
    cv2.imwrite(os.path.join(out_dir, 'map.png'), img)


def print_summary(summary):
    print('수거함 (태그):')
    for cls in geo.CLASSES:
        b = summary['bins'].get(cls)
        exp = summary['expected_bins'].get(cls)
        if b:
            where = f"tag {b['tag']} ({b['xy'][0]:.2f}, {b['xy'][1]:.2f}), {b['seen']} 장"
            if exp:
                where += f", 발제 배치와 {math.dist(b['xy'], exp) * 100:.0f} cm"
        else:
            where = '못 찾음'
        print(f'  {KOREAN[cls]:4} {where}')
    print(f"물품 {len(summary['items'])} 개:")
    for it in summary['items']:
        print(f"  {KOREAN[it['class']]:4} ({it['xy'][0]:.2f}, {it['xy'][1]:.2f}), {it['seen']} 장에서 봄")


# ---------------------------------------------------------------- paths (Nav2 도메인)

def plan_order(start_xy, items, bins):
    """가까운 물품부터: 현재 위치 → 물품 앞 → 그 종류 수거함 앞 → 다음. 수거함을 못 찾은 종류는 뺀다."""
    left = [it for it in items if it['class'] in bins]
    order, here = [], start_xy
    while left:
        it = min(left, key=lambda i: math.dist(here, i['xy']))
        left.remove(it)
        order.append(it)
        here = bins[it['class']]['approach'][:2]
    return order


def pose_stamped(x, y, yaw):
    """지도 위 (x, y, yaw) → geometry_msgs/PoseStamped (frame map)."""
    from geometry_msgs.msg import PoseStamped
    p = PoseStamped()
    p.header.frame_id = 'map'
    p.pose.position.x, p.pose.position.y = float(x), float(y)
    p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return p


class Planner:
    """Nav2 ComputePathToPose 로 경로만 구한다 (로봇은 움직이지 않음)."""

    def __init__(self, node):
        from nav2_msgs.action import ComputePathToPose
        from rclpy.action import ActionClient
        self.node, self.action = node, ComputePathToPose
        self.client = ActionClient(node, ComputePathToPose, '/compute_path_to_pose')

    def ready(self, timeout=10.0):
        return self.client.wait_for_server(timeout_sec=timeout)

    def plan(self, a, b):
        """a → b 경로 ([[x, y], ...] 또는 없으면 None, 실패 이유). a 가 None 이면 지금 로봇 위치에서."""
        goal = self.action.Goal()
        goal.goal = pose_stamped(*b)
        if a is not None:
            goal.start, goal.use_start = pose_stamped(*a), True
        fut = self.client.send_goal_async(goal)
        spin_until(self.node, fut.done, 10.0)
        if not fut.done() or not fut.result().accepted:
            return None, '요청 거부·응답 없음'
        res = fut.result().get_result_async()
        spin_until(self.node, res.done, 10.0)
        if not res.done():
            return None, '10 s 안에 답 없음'
        r = res.result().result
        path = [[round(q.pose.position.x, 3), round(q.pose.position.y, 3)] for q in r.path.poses]
        return path or None, f'{r.error_code} {r.error_msg}'.strip()


def path_length(path):
    """경로 [[x, y], ...] 의 길이 [m]."""
    return sum(math.dist(a, b) for a, b in zip(path, path[1:]))


def cmd_paths(args):
    summary = load_json(os.path.join(args.dir, 'summary.json'))
    node = ros_node('overview_scan_paths')
    planner = Planner(node)
    if not planner.ready():
        print('/compute_path_to_pose 없음: Nav2 가 떠 있는지 확인', file=sys.stderr)
        return 2

    def make_leg(start, goal, cls, what, path, error):
        """구간 하나의 기록 (경로가 없으면 length = None, error = 이유)."""
        return {'from': start, 'to': goal, 'class': cls, 'what': what, 'path': path,
                'length': round(path_length(path), 2) if path else None, 'error': '' if path else error}

    p = summary['pose']
    here = [p['x'], p['y'], p['yaw']]
    legs = []
    for it in plan_order(here[:2], summary['items'], summary['bins']):
        # 물품 앞: 지금 온 쪽에서 먼저, 길이 없으면 45° 씩 다른 쪽에서 (벽·장애물 안 자세 피하기).
        # 모두 실패하면 마지막 후보 stand 를 실패 구간으로 남긴다
        for stand in geo.item_approaches(it['xy'], here[:2]):
            path, error = planner.plan(here, stand)
            if path:
                break
        legs.append(make_leg(here, stand, None, f"{it['class']} 물품 앞", path, error))
        if path:
            here = stand
        b = summary['bins'][it['class']]
        path, error = planner.plan(here, b['approach'])
        legs.append(make_leg(here, b['approach'], it['class'], f"tag {b['tag']} 수거함 앞", path, error))
        if path:
            here = b['approach']
    paths = {'legs': legs, 'total_length': round(sum(leg['length'] or 0 for leg in legs), 2),
             'failed': sum(1 for leg in legs if not leg['path'])}
    save_json(os.path.join(args.dir, 'paths.json'), paths)
    draw_map(args.dir, summary, paths)
    print(f"경로 {len(legs)} 구간, 합 {paths['total_length']:.1f} m, 실패 {paths['failed']}")
    for leg in legs:
        if leg['path']:
            result = f"{leg['length']:.2f} m"
        else:
            result = f"경로 없음 ({leg['error']})"
        print(f"  → {leg['what']:12} {result}")
    return 5 if paths['failed'] else 0


# ---------------------------------------------------------------- vantage (Nav2 도메인, 바퀴 움직임)

VIEW2 = 'view2'          # 두 번째 관측 자리 결과 하위 폴더
ITEM_CLEARANCE = 0.35    # 로봇 가운데 ↔ 바닥 물품 [m]. 차체 외곽 반지름 0.26 (Nav2 footprint) + 여유
PATH_CLEARANCE = 0.35    # 경로 ↔ 바닥 물품 가운데 [m]. 차체 반폭 0.16 + 물품 반 크기 약 0.12 + 여유
                         # (12-07: 0.25 는 종이팩 가장자리에 닿음. 물품은 Nav2 costmap 에도 올라가 있음)
WALL_CLEARANCE = 0.32    # 로봇 가운데 ↔ 지도 벽 [m]. 차체 외곽 반지름 0.26 + 여유. 12-05: 벽 기둥 끝에서 0.23 m 인
                         # 후보로 가다 차체가 기둥에 걸려 Nav2 가 경로 무효·충돌 감시 감속·진행 없음으로 실패
SKIP = 10                # vantage 종료 코드: 수거함을 다 찾아 두 번째 자리가 필요 없음


def pick_vantages(summary, polygon):
    """
    두 번째 관측 자리 후보 [(x, y, yaw)] 와 수거함 줄 (벽 위 구간 양 끝).

    찾은 태그(없으면 발제 배치 수거함) 에 가장 가까운 벽을 수거함 벽으로 보고, 후보는 경기장 가운데 근처에서
    수거함 줄 가운데를 바라보는 자세. 바닥 물품에서 ITEM_CLEARANCE 넘게, 벽에서 WALL_CLEARANCE 넘게 떨어진 것만.
    (12-07: 수거함 줄 앞 후보로 가다 길목의 종이팩을 밀었다 → 가운데로, 물품은 Nav2 costmap 에도 올림)
    """
    tags = [b['tag_xy'] for b in summary['bin_sightings']]
    expected = list(summary.get('expected_bins', {}).values())
    anchors = tags or expected
    if not anchors:
        return [], None
    center = np.mean(np.array(anchors, dtype=float), axis=0)
    wall = geo.nearest_wall(center, polygon)
    row = geo.bin_row(polygon, wall, tags + expected)
    items = [it['xy'] for it in summary['items']]
    clear = wall_distance()
    a, b = row if row is not None else geo.walls(polygon)[wall][:2]
    face = (np.asarray(a) + np.asarray(b)) / 2
    cands = [v for v in geo.center_candidates(polygon, face)
             if geo.far_from(v[:2], items, ITEM_CLEARANCE) and clear(v[:2]) > WALL_CLEARANCE]
    return cands, row


def wall_distance(path=MAP_YAML):
    """지도 점 (x, y) → 가장 가까운 벽(점유 칸)까지 거리 [m] 를 돌려주는 함수. 지도 밖은 0."""
    import cv2
    grid, res, ox, oy = load_map(path)
    h, w = grid.shape
    dist = cv2.distanceTransform((grid > 100).astype(np.uint8), cv2.DIST_L2, 5) * res   # 빈 칸 → 벽까지

    def at(xy):
        c, r = int((xy[0] - ox) / res), int(h - 1 - (xy[1] - oy) / res)
        return float(dist[r, c]) if 0 <= r < h and 0 <= c < w else 0.0
    return at


def navigate(node, goal, timeout=120.0):
    """Nav2 NavigateToPose 로 goal (x, y, yaw) 까지 간다 (바퀴가 움직임). (성공, 설명)."""
    from action_msgs.msg import GoalStatus
    from nav2_msgs.action import NavigateToPose
    from rclpy.action import ActionClient
    client = ActionClient(node, NavigateToPose, '/navigate_to_pose')
    if not client.wait_for_server(timeout_sec=10.0):
        return False, '/navigate_to_pose 없음'
    msg = NavigateToPose.Goal()
    msg.pose = pose_stamped(*goal)
    fut = client.send_goal_async(msg)
    spin_until(node, fut.done, 10.0)
    if not fut.done() or not fut.result().accepted:
        return False, '이동 요청 거부'
    handle = fut.result()
    res = handle.get_result_async()

    def cancel():
        """이동 취소 (바퀴 멈춤). 취소 요청이 나가도록 1 s 콜백을 돌린다."""
        handle.cancel_goal_async()
        spin_until(node, lambda: False, 1.0)

    try:
        spin_until(node, res.done, timeout)
    except KeyboardInterrupt:              # Ctrl-C: 이동 취소 (바퀴 멈춤) 뒤 그대로 다시 던진다
        cancel()
        raise
    if not res.done():
        cancel()
        return False, f'{timeout:.0f} s 안에 도착 못 함 (취소함)'
    r = res.result()
    if r.status != GoalStatus.STATUS_SUCCEEDED:
        return False, f'Nav2 상태 {r.status} {r.result.error_code} {r.result.error_msg}'.strip()
    return True, 'Nav2 성공'


def cmd_vantage(args):
    """시작 자리에서 못 찾은 수거함이 있으면 경기장 가운데 두 번째 자리로 가서 그 자리의 pose.json·찍을 각도를 남긴다."""
    import tf2_ros
    summary = load_json(os.path.join(args.dir, 'summary.json'))
    if not summary['missing_bins']:
        print('수거함 3 개를 다 찾음 → 두 번째 자리 생략')
        return SKIP
    capture = load_json(os.path.join(args.dir, 'capture.json'))
    hfov = camera_hfov(capture.get('camera_info'))
    polygon = np.array(arena_polygon(), dtype=float).reshape(-1, 2)
    cands, row = pick_vantages(summary, polygon)
    if not cands:
        print('두 번째 자리 후보 없음 (수거함 벽을 정하지 못함)', file=sys.stderr)
        return 6
    node = ros_node('overview_scan_vantage')
    planner = Planner(node)
    if not planner.ready():
        print('/compute_path_to_pose 없음: Nav2 가 떠 있는지 확인', file=sys.stderr)
        return 2
    items = [it['xy'] for it in summary['items']]
    goal = path = None
    for v in cands:
        path, _ = planner.plan(None, v)
        if path and geo.path_clear(path, items, PATH_CLEARANCE):
            goal = v
            break
    if goal is None:
        print(f'두 번째 자리 후보 {len(cands)} 곳 모두 경로 없음·물품 근처', file=sys.stderr)
        return 6
    missing = ', '.join(KOREAN[c] for c in summary['missing_bins'])
    print(f'못 찾은 수거함: {missing} → 두 번째 자리 ({goal[0]:.2f}, {goal[1]:.2f}, {math.degrees(goal[2]):.0f}°) '
          f'로 이동 ({path_length(path):.1f} m)', flush=True)
    ok, why = navigate(node, goal)
    print(f'이동: {why}', flush=True)
    if not ok:
        return 7
    buf = tf2_ros.Buffer()
    tf2_ros.TransformListener(buf, node)
    spin_until(node, lambda: False, 1.0)            # 멈춘 뒤 위치 추정이 따라오게
    T = lookup(node, buf, 'map', 'base_footprint', 10.0)
    if T is None:
        print('map→base_footprint 를 못 찾음', file=sys.stderr)
        return 2
    pose = {'x': round(float(T[0, 3]), 4), 'y': round(float(T[1, 3]), 4),
            'yaw': round(math.atan2(T[1, 0], T[0, 0]), 4), 'time': time.strftime('%Y-%m-%d %H:%M:%S')}
    gap = math.dist((pose['x'], pose['y']), goal[:2])
    # 가운데에서 경기장 전체를 다시 찍는다 (수거함 + 시작 자리에서 가려졌던 물품)
    angles = geo.sweep_angles((pose['x'], pose['y'], pose['yaw']), polygon.reshape(-1).tolist(), hfov)
    out = os.path.join(args.dir, VIEW2)
    os.makedirs(out, exist_ok=True)
    save_json(os.path.join(out, 'pose.json'), pose)
    save_json(os.path.join(out, 'vantage.json'), {'goal': goal, 'pose': pose, 'gap': round(gap, 3), 'path': path,
                                                  'row': [np.round(r, 3).tolist() for r in row] if row is not None else None, 'angles': angles})
    where = ', '.join(f'{math.degrees(a):.0f}°' for a in angles)
    print(f"도착 위치 ({pose['x']:.2f}, {pose['y']:.2f}, {math.degrees(pose['yaw']):.0f}°), 목표와 {gap * 100:.0f} cm. "
          f'joint1 {where} 에서 찍음')
    return 0


# ---------------------------------------------------------------- 진입점

def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    sub = ap.add_subparsers(dest='cmd', required=True)
    for name in ('pose', 'capture', 'analyze', 'vantage', 'paths', 'rest'):
        p = sub.add_parser(name)
        if name != 'rest':
            p.add_argument('--dir', required=True, help='결과 폴더')
    sub.choices['pose'].add_argument('--timeout', type=float, default=10.0)
    c = sub.choices['capture']
    c.add_argument('--angles', default='', help='joint1 각도 [rad] 쉼표 목록 (비우면 시야로 자동)')
    c.add_argument('--settle', type=float, default=0.8, help='각도 도착 뒤 기다림 [s]')
    c.add_argument('--color-topic', default=COLOR_TOPIC)
    c.add_argument('--depth-topic', default=DEPTH_TOPIC)
    c.add_argument('--info-topic', default=INFO_TOPIC)
    c.add_argument('--stop-after-tags', action='store_true',
                   help='태그 30·31·32를 모두 읽으면 남은 각도 생략 (태그 전용 스캔)')
    a = sub.choices['analyze']
    a.add_argument('--ollama', default=os.environ.get('OLLAMA_URL', 'http://localhost:11434'))
    a.add_argument('--model', default=os.environ.get('VLM_MODEL', 'qwen3.5:4b'))
    a.add_argument('--no-vlm', action='store_true', help='태그만 (VLM 물품 찾기 생략)')
    a.add_argument('--min-dist', type=float, default=0.4, help='로봇에서 이보다 가까운 물품은 버림 [m]')
    a.add_argument('--max-size', type=float, default=0.28, help='실제 너비·높이가 이보다 큰 것은 버림 [m] (깊이 있을 때)')
    a.add_argument('--tag-size', type=float, default=geo.TAG_SIZE, help='태그 검은 사각 한 변 [m]')
    a.add_argument('--tag-depth', action='store_true', help='태그 거리를 깊이로 (흰 수거함은 깊이가 멀게 틀려 기본은 PnP)')
    args = ap.parse_args(argv)
    if getattr(args, 'dir', None):
        os.makedirs(args.dir, exist_ok=True)
    commands = {'pose': cmd_pose, 'capture': cmd_capture, 'analyze': cmd_analyze, 'vantage': cmd_vantage,
                'paths': cmd_paths, 'rest': cmd_rest}
    return commands[args.cmd](args)


if __name__ == '__main__':
    sys.exit(main())

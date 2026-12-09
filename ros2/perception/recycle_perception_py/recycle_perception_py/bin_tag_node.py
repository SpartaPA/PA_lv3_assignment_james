"""수거함 AprilTag 관측 노드: 카메라에 수거함 태그가 보일 때마다 수거함 위치(map)를 갱신해 낸다.

미션이 수거함 위치를 미리 재 둔 yaml 값 대신 이번 회차 관측으로 쓰게 한다 (mission_master bin_source: live).
수거함은 사람이 옮기지 않는 한 그대로다. 그래서 한 번 잡히면 고정해 두고, 지금 추정에서 jump_m 넘게 떨어진 곳에서
연속 jump_count 번 보일 때만 옮겨진 것으로 본다 (한두 번 튀는 관측은 무시).

  입력: /camera/color/image_raw/compressed, /camera/color/camera_info, TF (map ← 카메라 광학 좌표)
  출력: /recycle/bins (DetectedObjectArray, map, 종류마다 한 메시지, header.stamp = 마지막 관측 시각 (이 노드 시계))
          objects[0]: class_name, source_label 'tag<id>', position = 수거함 가운데 (z = 태그 높이),
                      axis_yaw_rad = 수거함 앞(입구) 방향, score = 쓴 관측 수, length_m = 가장 가까이서 본 거리,
                      width_m = 관측 퍼짐 [m]
        /recycle/bins/markers (MarkerArray, RViz: 수거함 상자 + "carton 수거함 tag32 · 5 회 · 3 s 전")
  서비스: /recycle/bins/reset (std_srvs/Trigger) — 기억 지우기

  ros2 run recycle_perception_py bin_tags --ros-args -r /tf:=/tf_mission -p arena_polygon:="[...]"
"""
import json
import math
import os
import threading
import time

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from recycle_interfaces.msg import DetectedObject, DetectedObjectArray

from recycle_perception_py import bin_tags_core as core

COLORS = {'can': (0.9, 0.1, 0.1), 'pet': (0.1, 0.4, 0.95), 'carton': (0.1, 0.75, 0.1)}


def quat_to_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])



def to_gray(m):
    """CompressedImage 또는 원본 Image (rgb8·bgr8·mono8) → 회색 영상. 못 읽으면 None"""
    if isinstance(m, CompressedImage):
        return cv2.imdecode(np.frombuffer(bytes(m.data), np.uint8), cv2.IMREAD_GRAYSCALE)
    ch = {'rgb8': 3, 'bgr8': 3, 'mono8': 1}.get(m.encoding)
    if ch is None:
        return None
    a = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.step)[:, :m.width * ch]
    if ch == 1:
        return a.copy()
    a = a.reshape(m.height, m.width, 3)
    return cv2.cvtColor(a, cv2.COLOR_RGB2GRAY if m.encoding == 'rgb8' else cv2.COLOR_BGR2GRAY)

class BinTagNode(Node):

    def __init__(self):
        super().__init__('bin_tags')
        d = self.declare_parameter
        self.map_frame = d('map_frame', 'map').value
        self.period = 1.0 / max(float(d('rate_hz', 2.0).value), 0.1)
        self.tag_size = float(d('tag_size_m', core.TAG_SIZE).value)
        self.tag_to_center = float(d('tag_to_center_m', core.TAG_TO_BIN_CENTER).value)
        self.upsample = float(d('upsample', 3.0).value)
        # only_when_still: 차체가 움직이는 동안(·멈춘 뒤 still_hold_s 까지)은 태그를 찾지 않는다. Pi 에서 한 번 찾는 데 약 1 s 라
        # 주행 중에도 계속 돌면 CPU 를 70~85 % 썼다 (12-09 pa3). 주행 중 사진은 흔들려 어차피 잘 안 읽힘. 기본은 끔 (기존 동작)
        self.only_still = bool(d('only_when_still', False).value)
        self.still_lin = float(d('still_linear_mps', 0.02).value)
        self.still_ang = float(d('still_angular_rps', 0.05).value)
        self.still_hold = float(d('still_hold_s', 0.5).value)
        self.last_moving = 0.0
        self.max_dist = float(d('max_dist_m', 3.0).value)        # 이보다 먼 태그는 버림 (작아서 위치 오차 큼)
        self.min_px = float(d('min_side_px', 8.0).value)         # 태그 한 변이 이보다 작으면 버림
        self.z_range = list(d('tag_z_range_m', [0.0, 0.45]).value)  # 태그 높이 (수거함 벽 160 mm 안쪽)
        self.tf_timeout = float(d('tf_timeout_s', 0.3).value)
        self.polygon = [float(v) for v in d('arena_polygon', [0.0]).value]
        if len(self.polygon) < 6:
            self.polygon = []
        self.wall_dist = float(d('wall_dist_m', 0.3).value)
        self.arena_margin = float(d('arena_margin_m', 0.35).value)
        self.tracker = core.BinTracker(window=int(d('window', 12).value), jump_m=float(d('jump_m', 0.3).value),
                                       jump_count=int(d('jump_count', 3).value))

        # 수거함은 사람이 옮기지 않는 한 그대로 → 관측을 파일에 남겨 노드를 다시 띄워도 이어 쓴다 (관측 시각 그대로,
        # 미션이 bin_live_max_age_s 로 오래된 값을 거른다). '' 이면 저장 안 함
        self.state_file = os.path.expanduser(d('state_file', '~/lv3_runs/bin_tags_state.json').value)
        self.state_max_age = float(d('state_max_age_s', 3600.0).value)
        self.load_state()
        self.lock = threading.Lock()
        self.img = None
        self.info = None
        self.last_proc = 0.0
        self.tf = Buffer(cache_time=Duration(seconds=30.0))
        self.tf_listener = TransformListener(self.tf, self)
        # image_compressed: false 면 원본 영상 (/camera/color/image_raw) — Isaac 시뮬레이션은 압축 영상을 내지 않는다.
        # 기본 true (실물 Pi 카메라 압축 영상, 기존 동작)
        if bool(d('image_compressed', True).value):
            self.create_subscription(CompressedImage, '/camera/color/image_raw/compressed', self.on_img,
                                     qos_profile_sensor_data)
        else:
            self.create_subscription(Image, '/camera/color/image_raw', self.on_img, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, '/camera/color/camera_info', self.on_info, qos_profile_sensor_data)
        if self.only_still:
            self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        latched = QoSProfile(depth=3, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(DetectedObjectArray, '/recycle/bins', latched)
        self.marker_pub = self.create_publisher(MarkerArray, '/recycle/bins/markers',
                                                QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                                           durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_service(Trigger, '/recycle/bins/reset', self.on_reset)
        self.create_timer(self.period, self.process)
        self.create_timer(1.0, self.publish_all)
        self.stats = {'frames': 0, 'tags': 0, 'rejected': 0, 'no_tf': 0, 'moving_skip': 0}
        self.create_timer(30.0, self.report)
        self.get_logger().info(
            f'수거함 태그 관측 시작: tag {self.tag_size * 1000:.0f} mm, {1 / self.period:.1f} Hz, 최대 {self.max_dist} m, '
            f'경기장 다각형 {"있음" if self.polygon else "없음 (면 방향을 태그로만 정함)"}')

    def report(self):
        """30 s 마다 한 줄: 사진·태그 수, 수거함별 추정 (안 보이면 원인을 찾게)"""
        st = self.stats
        with self.lock:
            ests = {c: self.tracker.estimate(c) for c in core.TAG_CLASS.values()}
        now = self.get_clock().now().nanoseconds * 1e-9
        bins = ', '.join(f'{c} ({e["x"]:.2f}, {e["y"]:.2f}) {e["n"]}회 {now - e["last_t"]:.0f}s 전' if e else f'{c} 없음'
                         for c, e in sorted(ests.items()))
        self.get_logger().info(f'사진 {st["frames"]} · 태그 {st["tags"]} (버림 {st["rejected"]}, TF 없음 {st["no_tf"]}'
                               f'{", 주행 중 건너뜀 " + str(st["moving_skip"]) if self.only_still else ""}) | {bins}'
                               + ('' if self.info else ' | camera_info 못 받음'))

    def load_state(self):
        if not self.state_file or not os.path.isfile(self.state_file):
            return
        try:
            with open(self.state_file) as f:
                data = json.load(f)
            now = self.get_clock().now().nanoseconds * 1e-9
            n = self.tracker.load(data.get('obs'), now, self.state_max_age)
            for c in self.tracker.classes():
                e = self.tracker.estimate(c)
                self.get_logger().info(f'수거함 기억 불러옴: {c} ({e["x"]:.3f}, {e["y"]:.3f}) {e["n"]}회, '
                                       f'{now - e["last_t"]:.0f}s 전 관측 ({self.state_file})')
            if n == 0:
                self.get_logger().info(f'{self.state_file}: {self.state_max_age:.0f}s 안 관측 없음 — 새로 찾음')
        except (OSError, ValueError, TypeError) as e:
            self.get_logger().warning(f'수거함 기억 못 읽음 ({self.state_file}): {e}')

    def save_state(self):
        if not self.state_file:
            return
        try:
            os.makedirs(os.path.dirname(self.state_file), exist_ok=True)
            tmp = self.state_file + '.tmp'
            with open(tmp, 'w') as f:
                json.dump({'map_frame': self.map_frame, 'obs': self.tracker.to_dict()}, f)
            os.replace(tmp, self.state_file)
        except OSError as e:
            self.get_logger().warning(f'수거함 기억 저장 실패: {e}', throttle_duration_sec=30.0)

    def on_img(self, m):
        with self.lock:
            self.img = m

    def on_info(self, m):
        self.info = m

    def on_odom(self, m):
        t = m.twist.twist
        if abs(t.linear.x) > self.still_lin or abs(t.angular.z) > self.still_ang:
            self.last_moving = time.monotonic()

    def on_reset(self, req, res):
        with self.lock:
            self.tracker = core.BinTracker(self.tracker.window, self.tracker.jump_m, self.tracker.jump_count)
            self.save_state()
        res.success, res.message = True, '수거함 기억 지움'
        self.get_logger().info(res.message)
        self.publish_all()
        return res

    def camera_in_map(self, frame, stamp):
        """map ← 카메라 광학 좌표 4×4 (사진 시각). 못 구하면 None."""
        try:
            t = self.tf.lookup_transform(self.map_frame, frame, Time.from_msg(stamp),
                                         timeout=Duration(seconds=self.tf_timeout))
        except TransformException as e:
            self.get_logger().debug(f'TF {self.map_frame}←{frame} 없음: {e}', throttle_duration_sec=5.0)
            return None
        T = np.eye(4)
        T[:3, :3] = quat_to_matrix(t.transform.rotation)
        tr = t.transform.translation
        T[:3, 3] = [tr.x, tr.y, tr.z]
        return T

    def process(self):
        with self.lock:
            m, self.img = self.img, None
        info = self.info
        if m is None or info is None:
            return
        if self.only_still and time.monotonic() - self.last_moving < self.still_hold:
            self.stats['moving_skip'] += 1
            return
        gray = to_gray(m)
        if gray is None:
            return
        self.stats['frames'] += 1
        tags = core.detect_tags(gray, np.array(info.k).reshape(3, 3), np.array(info.d), self.tag_size,
                                self.upsample)
        tags = [t for t in tags if t[0] in core.TAG_CLASS]
        if not tags:
            return
        T = self.camera_in_map(info.header.frame_id or m.header.frame_id, m.header.stamp)
        if T is None:
            self.stats['no_tf'] += 1
            return
        # 관측 시각은 이 노드 시계로 (사진 stamp 는 Pi 시계라 노트북 미션과 어긋날 수 있다. 처리 지연은 0.5 s 안)
        t_obs = self.get_clock().now().nanoseconds * 1e-9
        for tag, rvec, tvec, corners in tags:
            cls = core.TAG_CLASS[tag]
            dist = float(np.linalg.norm(tvec))
            px = core.tag_side_px(corners)
            b = core.bin_from_tag(T, rvec, tvec, self.polygon, self.wall_dist, self.tag_to_center)
            why = None
            if dist > self.max_dist:
                why = f'멀다 {dist:.2f} m'
            elif px < self.min_px:
                why = f'작다 {px:.0f} px'
            elif not self.z_range[0] <= b['tag_z'] <= self.z_range[1]:
                why = f'높이 {b["tag_z"]:.2f} m'
            elif not core.inside_polygon(b['xy'], self.polygon, self.arena_margin):
                why = '경기장 밖'
            if why:
                self.stats['rejected'] += 1
                self.get_logger().info(f'tag{tag} ({cls}) 버림: {why}', throttle_duration_sec=10.0)
                continue
            self.stats['tags'] += 1
            with self.lock:
                before = self.tracker.estimate(cls)
                moved = self.tracker.add(cls, t_obs, b['xy'], b['facing'], dist, b['tag_z'])
                est = self.tracker.estimate(cls)
            if before is None or moved:
                self.get_logger().info(
                    f'수거함 {"옮겨짐" if moved else "찾음"}: {cls} tag{tag} 가운데 ({est["x"]:.3f}, {est["y"]:.3f}) '
                    f'입구 {math.degrees(est["facing"]):.0f}° ({b["facing_from"]}), 거리 {dist:.2f} m, {px:.0f} px')
        with self.lock:
            self.save_state()
        self.publish_all()

    def publish_all(self):
        with self.lock:
            ests = {c: self.tracker.estimate(c) for c in core.TAG_CLASS.values()}
        now = self.get_clock().now()
        markers = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        markers.markers.append(clear)
        for i, (cls, e) in enumerate(sorted(ests.items())):
            if e is None:
                continue
            msg = DetectedObjectArray()
            msg.header.frame_id = self.map_frame
            msg.header.stamp = Time(nanoseconds=int(e['last_t'] * 1e9)).to_msg()
            o = DetectedObject()
            o.class_name = cls
            o.source_label = 'tag%d' % next(t for t, c in core.TAG_CLASS.items() if c == cls)
            o.score = float(e['n'])
            o.position = Point(x=e['x'], y=e['y'], z=e['z'])
            o.axis_yaw_rad = float(e['facing'])
            o.length_m = float(e['near_m'])
            o.width_m = float(e['std_m'])
            msg.objects.append(o)
            self.pub.publish(msg)
            age = (now.nanoseconds * 1e-9) - e['last_t']
            markers.markers += self.bin_markers(i, cls, o.source_label, e, age)
        self.marker_pub.publish(markers)

    def bin_markers(self, i, cls, label, e, age):
        r, g, b = COLORS.get(cls, (0.6, 0.6, 0.6))
        box = Marker()
        box.header.frame_id = self.map_frame
        box.ns, box.id, box.type = 'bins', i, Marker.CUBE
        box.pose.position.x, box.pose.position.y, box.pose.position.z = e['x'], e['y'], 0.08
        box.pose.orientation.z = math.sin(e['facing'] / 2)
        box.pose.orientation.w = math.cos(e['facing'] / 2)
        box.scale.x, box.scale.y, box.scale.z = 0.196, 0.246, 0.16
        box.color.r, box.color.g, box.color.b, box.color.a = r, g, b, 0.6
        arrow = Marker()
        arrow.header.frame_id = self.map_frame
        arrow.ns, arrow.id, arrow.type = 'bins_front', i, Marker.ARROW
        arrow.pose = box.pose
        arrow.scale.x, arrow.scale.y, arrow.scale.z = 0.3, 0.03, 0.03
        arrow.color.r, arrow.color.g, arrow.color.b, arrow.color.a = r, g, b, 1.0
        text = Marker()
        text.header.frame_id = self.map_frame
        text.ns, text.id, text.type = 'bins_text', i, Marker.TEXT_VIEW_FACING
        text.pose.position.x, text.pose.position.y, text.pose.position.z = e['x'], e['y'], 0.35
        text.scale.z = 0.08
        text.color.r = text.color.g = text.color.b = text.color.a = 1.0
        text.text = f'{cls} 수거함 {label} · {e["n"]}회 · {age:.0f}s 전'
        return [box, arrow, text]


def main():
    rclpy.init()
    node = BinTagNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception:
        if rclpy.ok():      # Ctrl+C 로 rclpy 가 먼저 꺼지면 spin 이 여러 예외로 끝난다 — 그때만 조용히
            raise
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

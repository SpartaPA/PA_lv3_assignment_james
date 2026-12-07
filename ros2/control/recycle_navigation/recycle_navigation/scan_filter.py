"""
라이다 바로 옆에 찍히는 로봇 자기 부품을 지운 스캔을 낸다: /scan → /scan_nav.

실물 Waffle은 라이다 왼쪽 60~103°, 4~7 cm 거리에 자기 부품이 늘 찍힌다 (2026-12-01).
Nav2 collision_monitor는 이것을 로봇 몸 안의 장애물로 보고 속도를 0으로 묶어 버렸고,
Lyrical collision_monitor의 scan 소스에는 최소 거리 설정이 없다. 그래서 min_range보다 가까운
점을 inf(측정 없음)로 바꾼 스캔을 따로 내고 Nav2는 그것을 쓴다. Cartographer는 원래 /scan을 쓴다.

footprint를 주면 로봇 차체(footprint + margin) 안에 떨어지는 점도 지운다. pa05 는 라이다 뒤쪽
0.15~0.22 m (차체 뒤 끝) 에 자기 부품이 찍혀 min_range 로는 못 지웠고, collision_monitor 가
그 7점을 '이미 부딪힌 장애물'로 보고 속도를 0으로 묶어 목표를 줘도 움직이지 않았다 (2026-12-04).
차체 안에는 실제 장애물이 있을 수 없으므로 지워도 안전하다. 라이다 위치는 TF(base_frame ← 스캔
frame)로 한 번 읽는다 (scan_yaw 반영). TF 가 아직 없으면 min_range 만 적용한다.

fixed_bins > 0이면 같은 스캔을 한 바퀴 fixed_bins칸으로 옮겨 /scan_slam으로도 낸다 (slam_toolbox용).
LDS-03은 한 바퀴 점 수가 매번 달라(398, 402 …) slam_toolbox가 첫 스캔과 점 수가 다른 스캔을
버린다 (2026-12-02 확인).
"""
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from recycle_navigation.footprint_marker import pad_footprint, parse_footprint
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener


def drop_near(ranges, min_range):
    """min_range(m)보다 가까운 거리값을 inf로 바꾼 새 목록."""
    return [math.inf if r < min_range else r for r in ranges]


def inside_polygon(x, y, polygon):
    """점 (x, y) 가 다각형 안이면 True (반직선 교차 횟수가 홀수)."""
    inside = False
    for (x1, y1), (x2, y2) in zip(polygon, polygon[1:] + polygon[:1]):
        if (y1 > y) != (y2 > y) and x < x1 + (y - y1) * (x2 - x1) / (y2 - y1):
            inside = not inside
    return inside


def drop_inside(ranges, angle_min, angle_increment, scan_pose, footprint, margin):
    """
    로봇 차체(footprint를 margin만큼 키운 것) 안에 떨어지는 거리값을 inf로 바꾼 새 목록.

    scan_pose = 라이다의 (x, y, yaw), footprint 와 같은 base 좌표계 기준.
    footprint 가 비어 있으면 그대로 돌려준다.
    """
    if not footprint:
        return list(ranges)
    body = pad_footprint(footprint, margin)
    sx, sy, syaw = scan_pose
    out = []
    for i, r in enumerate(ranges):
        if math.isfinite(r):
            a = syaw + angle_min + i * angle_increment
            if inside_polygon(sx + r * math.cos(a), sy + r * math.sin(a), body):
                r = math.inf
        out.append(r)
    return out


def to_fixed_bins(ranges, angle_increment, bins):
    """
    한 바퀴(360°) 스캔을 bins칸 고정 간격으로 옮긴 거리 목록 (가장 가까운 각도의 값을 쓴다).

    시작 각도는 원래 스캔과 같고, 칸 간격은 2π / bins.
    """
    out = []
    for k in range(bins):
        i = round(k * (2 * math.pi / bins) / angle_increment)
        out.append(ranges[i] if i < len(ranges) else math.inf)
    return out


class ScanFilter(Node):

    def __init__(self):
        super().__init__('scan_filter')
        self.min_range = self.declare_parameter('min_range', 0.12).value
        self.fixed_bins = self.declare_parameter('fixed_bins', 0).value
        # 차체 모양 (base_frame 기준). 비우면 차체 안 점 지우기를 하지 않는다
        text = self.declare_parameter('footprint', '').value
        self.footprint = parse_footprint(text) if text else []
        self.margin = self.declare_parameter('footprint_margin', 0.02).value
        self.base_frame = self.declare_parameter('base_frame', 'base_footprint').value
        self.scan_pose = None   # TF 에서 한 번 읽은 라이다 (x, y, yaw)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.pub = self.create_publisher(LaserScan, 'scan_nav', qos_profile_sensor_data)
        self.pub_fixed = None
        if self.fixed_bins > 0:
            self.pub_fixed = self.create_publisher(LaserScan, 'scan_slam', qos_profile_sensor_data)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        self.get_logger().info(f'/scan → /scan_nav: {self.min_range} m보다 가까운 점 제거')
        if self.footprint:
            self.get_logger().info(f'차체 안(footprint + {self.margin} m) 점도 제거')
        if self.pub_fixed:
            self.get_logger().info(f'/scan_slam: 한 바퀴 {self.fixed_bins}칸으로 고정')

    def on_scan(self, msg):
        msg.ranges = drop_near(msg.ranges, self.min_range)
        if self.footprint:
            if self.scan_pose is None:
                self.scan_pose = self.lookup_scan_pose(msg.header.frame_id)
            if self.scan_pose is not None:
                msg.ranges = drop_inside(msg.ranges, msg.angle_min, msg.angle_increment,
                                         self.scan_pose, self.footprint, self.margin)
        msg.range_min = max(msg.range_min, self.min_range)
        self.pub.publish(msg)
        if self.pub_fixed:
            fixed = LaserScan()
            fixed.header = msg.header
            fixed.angle_min = msg.angle_min
            fixed.angle_increment = 2 * math.pi / self.fixed_bins
            fixed.angle_max = msg.angle_min + fixed.angle_increment * (self.fixed_bins - 1)
            fixed.time_increment = msg.time_increment
            fixed.scan_time = msg.scan_time
            fixed.range_min = msg.range_min
            fixed.range_max = msg.range_max
            fixed.ranges = to_fixed_bins(msg.ranges, msg.angle_increment, self.fixed_bins)
            self.pub_fixed.publish(fixed)

    def lookup_scan_pose(self, scan_frame):
        """base_frame 에서 본 라이다 위치 (x, y, yaw). 라이다는 차체에 고정이라 한 번만 읽는다."""
        try:
            t = self.tf_buffer.lookup_transform(self.base_frame, scan_frame, Time()).transform
        except TransformException:
            return None
        x = t.translation.x
        y = t.translation.y
        q = t.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.get_logger().info(f'라이다 위치 {self.base_frame} 기준 x {x:.3f} y {y:.3f} '
                               f'yaw {math.degrees(yaw):.0f}°')
        return (x, y, yaw)


def main():
    try:
        with rclpy.init():
            rclpy.spin(ScanFilter())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass

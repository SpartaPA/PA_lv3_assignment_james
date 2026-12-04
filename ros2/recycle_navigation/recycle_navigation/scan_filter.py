"""
라이다 바로 옆에 찍히는 로봇 자기 부품을 지운 스캔을 낸다: /scan → /scan_nav.

실물 Waffle은 라이다 왼쪽 60~103°, 4~7 cm 거리에 자기 부품이 늘 찍힌다 (2026-12-01).
Nav2 collision_monitor는 이것을 로봇 몸 안의 장애물로 보고 속도를 0으로 묶어 버렸고,
Lyrical collision_monitor의 scan 소스에는 최소 거리 설정이 없다. 그래서 min_range보다 가까운
점을 inf(측정 없음)로 바꾼 스캔을 따로 내고 Nav2는 그것을 쓴다. Cartographer는 원래 /scan을 쓴다.

fixed_bins > 0이면 같은 스캔을 한 바퀴 fixed_bins칸으로 옮겨 /scan_slam으로도 낸다 (slam_toolbox용).
LDS-03은 한 바퀴 점 수가 매번 달라(398, 402 …) slam_toolbox가 첫 스캔과 점 수가 다른 스캔을
버린다 (2026-12-02 확인).
"""
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


def drop_near(ranges, min_range):
    """min_range(m)보다 가까운 거리값을 inf로 바꾼 새 목록."""
    return [math.inf if r < min_range else r for r in ranges]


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
        self.pub = self.create_publisher(LaserScan, 'scan_nav', qos_profile_sensor_data)
        self.pub_fixed = None
        if self.fixed_bins > 0:
            self.pub_fixed = self.create_publisher(LaserScan, 'scan_slam', qos_profile_sensor_data)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        self.get_logger().info(f'/scan → /scan_nav: {self.min_range} m보다 가까운 점 제거')
        if self.pub_fixed:
            self.get_logger().info(f'/scan_slam: 한 바퀴 {self.fixed_bins}칸으로 고정')

    def on_scan(self, msg):
        msg.ranges = drop_near(msg.ranges, self.min_range)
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


def main():
    try:
        with rclpy.init():
            rclpy.spin(ScanFilter())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass

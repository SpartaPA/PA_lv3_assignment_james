#!/usr/bin/env python3
"""압축 영상 솎기: in 토픽 (sensor_msgs/CompressedImage) 을 최대 rate Hz 로 out 토픽에 다시 낸다 (record.launch 용).

  image_throttle.py /camera/color/image_raw/compressed /camera/color/image_throttled/compressed 5.0

메시지는 그대로 (header.stamp 유지) 넘기고 사이 프레임만 버린다. 시각은 받은 메시지의 header.stamp 기준이라
bag 재생·시뮬레이션 시간에서도 같게 동작한다 (stamp 가 0 이면 노드 시계).

out 을 구독하는 곳이 있을 때만 in 을 구독한다 (1 초마다 확인). 아무도 안 보면 in 구독이 없어
카메라 드라이버가 JPEG 압축을 하지 않는다 (image_transport 는 구독자가 있을 때만 압축).
"""
import sys

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage


class Throttle(Node):
    def __init__(self, src, dst, rate_hz):
        super().__init__('image_throttle')
        self.period = 1.0 / rate_hz if rate_hz > 0 else 0.0
        self.last = None
        self.src = src
        self.sub = None
        self.pub = self.create_publisher(CompressedImage, dst, qos_profile_sensor_data)
        self.create_timer(1.0, self.update_sub)
        self.get_logger().info(f'{src} → {dst} (≤ {rate_hz:g} Hz, {dst} 구독자가 있을 때만)')

    def update_sub(self):
        want = self.pub.get_subscription_count() > 0
        if want and self.sub is None:
            self.sub = self.create_subscription(CompressedImage, self.src, self.on_image, qos_profile_sensor_data)
            self.get_logger().info('구독 시작')
        elif not want and self.sub is not None:
            self.destroy_subscription(self.sub)
            self.sub = None
            self.get_logger().info('구독자 없음 → 구독 중지')

    def on_image(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if t == 0.0:
            t = self.get_clock().now().nanoseconds * 1e-9
        # 시각이 뒤로 가면 (bag 반복 재생 등) 다시 시작
        if self.last is not None and self.last <= t < self.last + self.period - 1e-4:
            return
        self.last = t
        self.pub.publish(msg)


def main():
    args = rclpy.utilities.remove_ros_args(sys.argv)[1:]
    if len(args) != 3:
        print('사용: image_throttle.py <in 토픽> <out 토픽> <Hz>', file=sys.stderr)
        return 2
    rclpy.init()
    node = Throttle(args[0], args[1], float(args[2]))
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())

"""PC 에서 로봇 토픽이 실제로 오는지 (12-11 21:18: /odom·/safety/status 만 안 보임). 안 온 토픽을 출력하고 하나라도 없으면 exit 1."""
import sys
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from rosidl_runtime_py.utilities import get_message

TOPICS = {'/odom': 'nav_msgs/msg/Odometry', '/joint_states': 'sensor_msgs/msg/JointState',
          '/scan': 'sensor_msgs/msg/LaserScan', '/safety/status': 'recycle_interfaces/msg/SafetyStatus'}


def main():
    wait = float(sys.argv[1]) if len(sys.argv) > 1 else 15.0
    rclpy.init()
    node = rclpy.create_node('topic_seen')
    seen = set()
    for name, typ in TOPICS.items():
        node.create_subscription(get_message(typ), name, lambda _m, n=name: seen.add(n), qos_profile_sensor_data)
    end = time.monotonic() + wait
    while time.monotonic() < end and len(seen) < len(TOPICS):
        rclpy.spin_once(node, timeout_sec=0.2)
    miss = [t for t in TOPICS if t not in seen]
    print(' '.join(miss) if miss else 'ok')
    return 1 if miss else 0


if __name__ == '__main__':
    sys.exit(main())

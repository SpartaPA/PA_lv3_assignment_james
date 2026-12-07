"""
Wi-Fi 중계: 로봇(Pi) 도메인과 노트북 안 Nav2 도메인 사이에서 토픽을 하나씩만 옮긴다.

Nav2·RViz 노드가 Pi 토픽을 각자 Wi-Fi 너머로 받으면 (구독자 14개 × /tf …) 와 재전송으로
Pi 송신이 8.7 MB/s 까지 늘어 Wi-Fi 가 막혔다 (2026-12-03: ping 600 ms, 손실 70 %).
이 중계만 Pi 와 통신하고, Nav2 는 노트북 안 다른 도메인에서 돈다.
센서 토픽은 best effort 로 받아 재전송이 없다.

navigation.launch.py robot_ip:=<Pi IP> 로 띄운다 (로봇 쪽 ROS_STATIC_PEERS 로 Pi 를 찾는다).
직접: ROS_STATIC_PEERS=<Pi IP> ros2 run recycle_navigation wifi_relay <로봇 도메인> <노트북 도메인>
"""
import sys
import threading

from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.context import Context
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import Imu, JointState, LaserScan
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import MarkerArray

from recycle_interfaces.msg import DetectedObjectArray


def qos(depth, reliable, latched=False):
    return QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=depth,
                      reliability=ReliabilityPolicy.RELIABLE if reliable
                      else ReliabilityPolicy.BEST_EFFORT,
                      durability=DurabilityPolicy.TRANSIENT_LOCAL if latched
                      else DurabilityPolicy.VOLATILE)


# (토픽, 형식, Wi-Fi 쪽 받기 QoS, 노트북 쪽 내기 QoS)
ROBOT_TO_LOCAL = [
    ('/tf', TFMessage, qos(50, False), qos(100, True)),
    ('/tf_static', TFMessage, qos(20, True, True), qos(20, True, True)),
    ('/scan', LaserScan, qos(5, False), qos(5, False)),
    ('/odom', Odometry, qos(20, False), qos(20, True)),
    ('/imu', Imu, qos(20, False), qos(20, True)),
    ('/joint_states', JointState, qos(20, False), qos(20, True)),
    ('/robot_description', String, qos(1, True, True), qos(1, True, True)),
    ('/safety/cmd_vel_out', TwistStamped, qos(20, False), qos(20, True)),
    # perception_master 물체 지도 (확정 항목 → scan_items Nav2 장애물, 마커 → RViz). 바뀔 때만 와서 가볍다
    ('/perception/object_map', DetectedObjectArray, qos(1, True, True), qos(1, True, True)),
    ('/perception/object_map/markers', MarkerArray, qos(1, True, True), qos(1, True, True)),
]
LOCAL_TO_ROBOT = [
    ('/cmd_vel', TwistStamped, qos(10, True), qos(10, True)),
]


def main():
    args = remove_ros_args(sys.argv)
    robot_domain = int(args[1]) if len(args) > 1 else 30
    local_domain = int(args[2]) if len(args) > 2 else 31
    ctx_r, ctx_l = Context(), Context()
    rclpy.init(context=ctx_r, domain_id=robot_domain)
    rclpy.init(context=ctx_l, domain_id=local_domain)
    nr = Node('wifi_relay_robot', context=ctx_r)
    nl = Node('wifi_relay_local', context=ctx_l)
    count = {}
    keep = []

    def bridge(src, dst, topic, typ, q_in, q_out):
        pub = dst.create_publisher(typ, topic, q_out)
        count[topic] = 0

        def cb(raw, pub=pub, topic=topic):
            pub.publish(raw)
            count[topic] += 1
        keep.append(src.create_subscription(typ, topic, cb, q_in, raw=True))

    for t in ROBOT_TO_LOCAL:
        bridge(nr, nl, *t)
    for t in LOCAL_TO_ROBOT:
        bridge(nl, nr, *t)

    def report():
        nl.get_logger().info('5 s: ' + ', '.join(f'{k} {v}' for k, v in count.items()))
        for k in count:
            count[k] = 0
    nl.create_timer(5.0, report)

    ex_r, ex_l = SingleThreadedExecutor(context=ctx_r), SingleThreadedExecutor(context=ctx_l)
    ex_r.add_node(nr)
    ex_l.add_node(nl)
    th = threading.Thread(target=ex_r.spin, daemon=True)
    th.start()
    nl.get_logger().info(f'중계 시작: 로봇 도메인 {robot_domain} ↔ 노트북 도메인 {local_domain}')
    try:
        ex_l.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        ex_r.shutdown()
        ex_l.shutdown()
        rclpy.try_shutdown(context=ctx_r)
        rclpy.try_shutdown(context=ctx_l)

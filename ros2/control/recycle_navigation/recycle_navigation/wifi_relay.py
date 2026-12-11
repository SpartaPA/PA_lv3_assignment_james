"""
Wi-Fi 중계: 로봇(Pi) 도메인과 노트북 안 Nav2 도메인 사이에서 토픽을 하나씩만 옮긴다.

Nav2·RViz 노드가 Pi 토픽을 각자 Wi-Fi 너머로 받으면 (구독자 14개 × /tf …) 와 재전송으로
Pi 송신이 8.7 MB/s 까지 늘어 Wi-Fi 가 막혔다 (2026-12-03: ping 600 ms, 손실 70 %).
이 중계만 Pi 와 통신하고, Nav2 는 노트북 안 다른 도메인에서 돈다.
센서 토픽은 best effort 로 받아 재전송이 없다.

navigation.launch.py robot_ip:=<Pi IP> 로 띄운다 (로봇 쪽 ROS_STATIC_PEERS 로 Pi 를 찾는다).
직접: ROS_STATIC_PEERS=<Pi IP> ros2 run recycle_navigation wifi_relay <로봇 도메인> <노트북 도메인>
"""
import os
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
from sensor_msgs.msg import CompressedImage, Imu, JointState, LaserScan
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
    # ros2_control publishes these as reliable transient-local streams on Pi.
    # Matching that profile avoids the relay silently having zero subscribers
    # while /scan (best effort) continues to appear in RViz.
    ('/odom', Odometry, qos(20, True, True), qos(20, True)),
    ('/imu', Imu, qos(20, True), qos(20, True)),
    ('/joint_states', JointState, qos(20, True, True), qos(20, True)),
    ('/robot_description', String, qos(1, True, True), qos(1, True, True)),
    ('/safety/cmd_vel_out', TwistStamped, qos(20, False), qos(20, True)),
    # perception_master 물체 지도 (확정 항목 → scan_items Nav2 장애물, 마커 → RViz). 바뀔 때만 와서 가볍다
    ('/perception/object_map', DetectedObjectArray, qos(1, True, True), qos(1, True, True)),
    ('/perception/object_map/markers', MarkerArray, qos(1, True, True), qos(1, True, True)),
    # act_pick_server Lens-0 탐지 하나하나 (받음 초록·버림 빨강+이유) 와 상자를 그린 사진. 둘 다 노트북 안에서만 오간다
    ('/recycle/detect_markers', MarkerArray, qos(5, True), qos(5, True)),
    # bin_tags 수거함 (AprilTag 관측) 상자·입구·관측 횟수 글자
    ('/recycle/bins/markers', MarkerArray, qos(1, True, True), qos(1, True, True)),
    ('/recycle/detect_image/compressed', CompressedImage, qos(2, True), qos(2, True)),
]
LOCAL_TO_ROBOT = [
    ('/cmd_vel', TwistStamped, qos(10, True), qos(10, True)),
]


def main():
    args = remove_ros_args(sys.argv)
    robot_domain = int(args[1]) if len(args) > 1 else 30
    local_domain = int(args[2]) if len(args) > 2 else 31
    ctx_r, ctx_l = Context(), Context()
    # 로봇 도메인 쪽은 노트북의 다른 로봇 도메인 노드(미션·탐지)와 같은 SUBNET 탐색으로 연다. navigation.launch 가 건
    # LOCALHOST 그대로면 SUBNET 으로 뜬 perception_master·act_pick_server 의 토픽(물체 지도·탐지 마커)을 못 받는다
    # (12-07 papimon: RViz 에 물체 지도가 한 번도 안 보임. nav_bridge 와 같은 문제). 탐색 범위는 init 때 읽힌다
    local_range = os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE')
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'SUBNET'
    rclpy.init(context=ctx_r, domain_id=robot_domain)
    if local_range is None:
        os.environ.pop('ROS_AUTOMATIC_DISCOVERY_RANGE')
    else:
        os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = local_range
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

#!/usr/bin/env python3
"""Calibrate the gripper and move to the configured startup pose once."""

import json
import math
import statistics
import time
from pathlib import Path

import rclpy
from controller_manager_msgs.srv import ListControllers
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

ARM_JOINTS = ('joint1', 'joint2', 'joint3', 'joint4')
GRIPPER_JOINT = 'gripper_left_joint'
REQUIRED_JOINTS = (*ARM_JOINTS, GRIPPER_JOINT)
CONTROLLERS = {'arm_controller', 'gripper_controller'}


def opening_sign(closed_raw, probed, min_move):
    return 1 if probed >= closed_raw + min_move else -1


class StartupHome(Node):
    def __init__(self):
        super().__init__('startup_home')
        from recycle_interfaces.msg import SafetyEvent

        self.declare_parameters('', [
            ('home_pose', [0.78, -2.85, 0.73, 0.65]),
            ('arm_vmax', 0.3),
            ('arm_min_duration', 3.0),
            ('gripper_probe', 0.004),
            ('gripper_probe_min_move', 0.002),
            ('wait_timeout', 90.0),
        ])
        self.positions = {}
        self.samples = None
        self.command_stamp = None
        self.accepted = False
        self.failure = None
        self.create_subscription(JointState, '/joint_states', self.on_joints, qos_profile_sensor_data)
        self.create_subscription(SafetyEvent, '/safety/events', self.on_gate_event, 50)
        self.list_controllers = self.create_client(ListControllers, '/controller_manager/list_controllers')
        self.arm_pub = self.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)
        self.gripper_pub = self.create_publisher(JointTrajectory, '/gripper_controller/joint_trajectory', 10)
        self.calib_pub = self.create_publisher(
            Float64MultiArray, '/gripper_calib',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )

    def on_joints(self, msg):
        now = time.monotonic()
        for joint, value in zip(msg.name, msg.position):
            if joint in REQUIRED_JOINTS:
                self.positions[joint] = (value, now)
                if joint == GRIPPER_JOINT and self.samples is not None and math.isfinite(value):
                    self.samples.append(value)

    def on_gate_event(self, event):
        if event.source != 'topic' or event.source_stamp != self.command_stamp:
            return
        if event.verdict == 'accept':
            self.accepted = True
        elif event.verdict in ('reject', 'stop'):
            self.failure = f'{event.channel}: {event.reason}'

    def have_positions(self, joints):
        now = time.monotonic()
        return all(j in self.positions and math.isfinite(self.positions[j][0])
                   and now - self.positions[j][1] < 1.0 for j in joints)

    def wait_for_controllers(self, timeout):
        deadline = time.monotonic() + timeout
        request = None
        active = set()
        next_request = 0.0
        while rclpy.ok() and time.monotonic() < deadline:
            now = time.monotonic()
            if request is not None and request.done():
                active = {ctrl.name for ctrl in request.result().controller if ctrl.state == 'active'}
                request = None
            if (self.have_positions(REQUIRED_JOINTS) and CONTROLLERS <= active
                    and self.arm_pub.get_subscription_count() and self.gripper_pub.get_subscription_count()):
                return
            if request is None and now >= next_request and self.list_controllers.service_is_ready():
                request = self.list_controllers.call_async(ListControllers.Request())
                next_request = now + 0.5
            rclpy.spin_once(self, timeout_sec=0.05)
        raise RuntimeError('관절 상태, 두 active 컨트롤러 또는 궤적 구독 대기 시간 초과')

    def spin_for(self, seconds):
        deadline = time.monotonic() + seconds
        while rclpy.ok() and (remaining := deadline - time.monotonic()) > 0:
            rclpy.spin_once(self, timeout_sec=min(0.05, remaining))
            if self.failure:
                raise RuntimeError(self.failure)
        if not rclpy.ok():
            raise RuntimeError('ROS 종료')

    def average_gripper(self):
        self.samples = []
        try:
            self.spin_for(0.5)
            if not self.samples:
                raise RuntimeError('0.5초 동안 그리퍼 관절 상태 미수신')
            return statistics.mean(self.samples)
        finally:
            self.samples = None

    def move(self, publisher, joints, positions, duration, settle):
        msg = JointTrajectory()
        msg.header.stamp = self.get_clock().now().to_msg()
        self.command_stamp = msg.header.stamp
        self.accepted = False
        msg.joint_names = list(joints)
        point = JointTrajectoryPoint(positions=list(positions))
        point.time_from_start.sec, point.time_from_start.nanosec = divmod(round(duration * 1e9), 10**9)
        msg.points = [point]
        publisher.publish(msg)
        self.spin_for(settle)
        if not self.accepted:
            raise RuntimeError(f'Safety Gate 응답 미수신: {", ".join(joints)}')

    def run(self):
        home = self.get_parameter('home_pose').value
        vmax = self.get_parameter('arm_vmax').value
        min_duration = self.get_parameter('arm_min_duration').value
        probe = self.get_parameter('gripper_probe').value
        min_move = self.get_parameter('gripper_probe_min_move').value
        timeout = self.get_parameter('wait_timeout').value
        if len(home) != 4 or not all(map(math.isfinite, home)):
            raise ValueError('home_pose에 유한한 관절값 4개가 필요함')
        if not all(math.isfinite(v) and v > 0 for v in (vmax, min_duration, probe, min_move, timeout)):
            raise ValueError('속도, 시간 및 그리퍼 탐색 파라미터는 유한한 양수여야 함')

        logger = self.get_logger()
        logger.info('관절 상태 및 arm/gripper 컨트롤러 활성화 대기')
        self.wait_for_controllers(timeout)

        logger.info('그리퍼 닫힘 위치 측정 및 양의 방향 탐색')
        closed_raw = self.average_gripper()
        self.move(self.gripper_pub, (GRIPPER_JOINT,), (closed_raw + probe,), 1.0, 1.5)
        probed = self.average_gripper()
        sign = opening_sign(closed_raw, probed, min_move)
        logger.info(f'그리퍼 기준 closed_raw={closed_raw:.6f}, probed={probed:.6f}, open_sign={sign:+d}. 닫힘 위치 복귀')
        self.move(self.gripper_pub, (GRIPPER_JOINT,), (closed_raw,), 1.0, 1.5)
        if abs(self.average_gripper() - closed_raw) >= min_move:
            raise RuntimeError('그리퍼가 닫힘 기준 위치로 복귀하지 못함')

        path = Path.home() / '.ros' / 'gripper_calib.json'
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps({
            'closed_raw': closed_raw, 'open_sign': sign, 'probed': probed, 'stamp': time.time(),
        }) + '\n', encoding='utf-8')
        self.calib_pub.publish(Float64MultiArray(data=[closed_raw, float(sign)]))
        logger.info(f'그리퍼 기준 발행 및 저장 {path}')

        if not self.have_positions(ARM_JOINTS):
            raise RuntimeError('최신 팔 관절 상태 미수신')
        delta = max(abs(self.positions[j][0] - target) for j, target in zip(ARM_JOINTS, home))
        duration = max(min_duration, delta / vmax)
        logger.info(f'팔 home 이동, {duration:.2f}초')
        self.move(self.arm_pub, ARM_JOINTS, home, duration, duration + 1.0)
        if not self.have_positions(ARM_JOINTS):
            raise RuntimeError('home 이동 후 최신 팔 관절 상태 미수신')
        error = max(abs(self.positions[j][0] - target) for j, target in zip(ARM_JOINTS, home))
        if error < 0.05:
            logger.info(f'home 완료, 최대 오차 {error:.3f} rad')
        else:
            logger.warning(f'home 최대 오차 {error:.3f} rad')


def main():
    rclpy.init()
    node = StartupHome()
    try:
        try:
            node.run()
        except Exception as exc:
            node.get_logger().error(f'시동 중단: {exc}')
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

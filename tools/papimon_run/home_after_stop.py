"""Fold the stopped, empty Papimon arm into its startup REST pose."""
import math
from pathlib import Path
import subprocess
import sys
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from recycle_interfaces.msg import ControlStatus, MissionStatus, SafetyStatus


def main():
    release_gripper()  # 12-11: 쥔 채 멈췄어도 팔 자세를 바꾸기 전에 그리퍼부터 푼다 (안전 검사 앞)
    rclpy.init()
    node = rclpy.create_node('papimon_home_after_stop')
    received = {}

    def remember(key, msg):
        received[key] = (time.monotonic(), msg)

    for topic, kind in (
        ('/mission/status', MissionStatus), ('/control/status', ControlStatus),
        ('/safety/status', SafetyStatus), ('/odom', Odometry),
    ):
        node.create_subscription(kind, topic, lambda msg, key=topic: remember(key, msg),
                                 qos_profile_sensor_data)

    def fresh(key):
        stamp, msg = received.get(key, (0.0, None))
        return msg if time.monotonic() - stamp < 1.5 else None

    try:
        deadline = time.monotonic() + 8.0
        still_since = None
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            mission, control, safety, odom = (
                fresh(key) for key in ('/mission/status', '/control/status', '/safety/status', '/odom'))
            safe = (
                mission is not None and not mission.run_active
                and control is not None and not control.active_goal and control.odom_ok
                and control.arm_ready and control.holding_known
                and not control.vla_window_open and not control.vla_settle_pending
                and safety is not None and not safety.estop_latched and safety.heartbeat_ok
                and safety.joint_state_ok and not safety.arm_busy and odom is not None
            )
            if safe:
                twist = odom.twist.twist
                safe = math.hypot(twist.linear.x, twist.linear.y) <= 0.01 and abs(twist.angular.z) <= 0.02
            if not safe:
                still_since = None
                continue
            now = time.monotonic()
            still_since = now if still_since is None else still_since
            if now - still_since >= 0.5:
                break
        else:
            print('REST 생략: 차체 정지·빈손·팔 대기·안전 상태를 확인하지 못했습니다.')
            return 1

    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    script = Path.home() / 'PA_lv3_assignment_james/tools/act_pick_pa22/rest.py'
    print('종료: Papimon 시작 자세 REST로 접기', flush=True)
    # 12-11: rest.py 는 pa22 관절 기준 → papimon 영점 (robots/papimon.env PICK_JOINT_ZERO) 없이 돌리면
    # joint1 이 -135° 틀어진 자세가 된다 (다음 up 이 그 자세로 시작해 틀어진 채 주행)
    import os
    env = dict(os.environ)
    for line in (script.parent / 'robots/papimon.env').read_text().splitlines():
        if line.startswith('PICK_JOINT_ZERO='):
            env['PICK_JOINT_ZERO'] = line.split('=', 1)[1].strip()
    result = subprocess.run([sys.executable, '-B', str(script), '--no-gripper'], check=False, env=env)
    print('REST 완료' if result.returncode == 0 else 'REST 실패: 위 팔 상태를 확인하세요.')
    return result.returncode


def release_gripper():
    """그리퍼를 먼저 연다 (열림 = 보정 파일의 closed_raw + open_sign*0.034, 없으면 0.019). 실패해도 자세 변경은 계속한다."""
    import json
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
    from builtin_interfaces.msg import Duration
    target = 0.019
    try:
        c = json.loads((Path.home() / '.ros/gripper_calib_rest.json').read_text())
        target = c['closed_raw'] + c['open_sign'] * 0.034
    except Exception:
        pass
    rclpy.init()
    node = rclpy.create_node('papimon_release_gripper')
    try:
        pub = node.create_publisher(JointTrajectory, '/gripper_controller/joint_trajectory', 10)
        t = JointTrajectory(joint_names=['gripper_left_joint'])
        t.points = [JointTrajectoryPoint(positions=[target], time_from_start=Duration(sec=1))]
        end = time.monotonic() + 0.5
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
        pub.publish(t)
        end = time.monotonic() + 2.0
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
        print(f'그리퍼 먼저 열기 → {target:.4f}', flush=True)
    except Exception as e:
        print(f'그리퍼 열기 생략: {e}', flush=True)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())

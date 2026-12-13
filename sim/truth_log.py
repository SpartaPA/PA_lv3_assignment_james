#!/usr/bin/env python3
"""실행 중 실제 위치 기록 (원인 분석용). sim/run.sh 가 ROS 컨테이너에서 띄운다.

--hz 주기(기본 1 Hz, 시뮬레이션 시간)로 한 줄씩 JSON: 시뮬레이션 시각(t), 벽시계(wall, mission.log 시각과 맞춤),
차체 실제 위치(/sim/ground_truth/base), AMCL 추정(/amcl_pose), 물품 실제 위치(/sim/ground_truth/objects),
차체 z·roll·pitch(tilt, tilt_peak = 직전 줄 이후 |roll|·|pitch| 최대), 그리퍼 관절(grip).
summarize.py 가 AMCL 오차와 물품이 움직인 시각을 뽑는다 (줄 간격이 아니라 t 로 시간을 센다).

  python3 truth_log.py /root/lv3sim/truth.jsonl            # 1 Hz
  python3 truth_log.py /root/lv3sim/truth.jsonl --hz 10    # 운반 중 낙하 분석용
"""
import argparse
import json
import math
import time

import rclpy
import rclpy.executors
from rclpy.parameter import Parameter
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import String


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def roll(q):
    return math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))


def pitch(q):
    return math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('output')
    ap.add_argument('--hz', type=float, default=1.0, help='기록 주기 [Hz, 시뮬레이션 시간] (기본 1)')
    args = ap.parse_args()
    if not args.hz > 0:
        ap.error('--hz 는 0 보다 커야 합니다')
    rclpy.init()
    node = rclpy.create_node('truth_log', parameter_overrides=[
        Parameter('use_sim_time', Parameter.Type.BOOL, True)])
    last = {}
    peak = [0.0, 0.0, 0]  # 직전 기록 이후 (1/hz 동안) |roll|, |pitch| 최대 (순간 흔들림), 받은 메시지 수

    def on_base(m):
        last['base'] = m.pose
        q = m.pose.orientation
        peak[0] = max(peak[0], abs(roll(q)))
        peak[1] = max(peak[1], abs(pitch(q)))
        peak[2] += 1

    node.create_subscription(PoseStamped, '/sim/ground_truth/base', on_base, 50)
    node.create_subscription(JointState, '/joint_states', lambda m: last.__setitem__(
        'grip', dict(zip(m.name, m.position)).get('gripper_left_joint', last.get('grip'))), 10)
    node.create_subscription(String, '/sim/ground_truth/objects', lambda m: last.__setitem__('objects', m.data), 10)
    node.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', lambda m: last.__setitem__('amcl', m.pose.pose),
                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    out = open(args.output, 'a', buffering=1)

    def tick():
        row = {'t': round(node.get_clock().now().nanoseconds * 1e-9, 3), 'wall': round(time.time(), 3)}
        for key in ('base', 'amcl'):
            if key in last:
                p = last[key]
                row[key] = [round(p.position.x, 4), round(p.position.y, 4), round(yaw(p.orientation), 4)]
        if 'base' in last:  # 차체 높이·roll·pitch (운반 중 흔들림)
            p, q = last['base'].position, last['base'].orientation
            row['tilt'] = [round(p.z, 4), round(roll(q), 4), round(pitch(q), 4)]
            if peak[2]:  # 높은 주기에서 그 사이 메시지가 없으면 0 이 아니라 생략 (가짜 '흔들림 없음' 방지)
                row['tilt_peak'] = [round(peak[0], 4), round(peak[1], 4)]
            peak[0] = peak[1] = 0.0
            peak[2] = 0
        if last.get('grip') is not None:
            row['grip'] = round(last['grip'], 5)
        if 'objects' in last:
            try:
                row['objects'] = json.loads(last['objects'])
            except ValueError:
                pass
        out.write(json.dumps(row) + '\n')

    node.create_timer(1.0 / args.hz, tick)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()

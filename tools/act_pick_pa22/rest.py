#!/usr/bin/env python3
"""Move the lens arm to the folded rest pose, then calibrate and close the gripper.

Path: if the arm is out (joint2 > CARRY joint2), go through the carry pose first (verified half-folded pose,
act_runner CARRY_POSE), then the rest pose (startup_home_lens.yaml home_pose). Commands go through the Safety
Gate topic /arm_controller/joint_trajectory like act_runner. Segment time = max(1.5 s, step / vmax).
"""
import argparse
import json
import math
from pathlib import Path
import sys
import time

import joint_zero

JOINTS = ["joint1", "joint2", "joint3", "joint4"]
GRIPPER_JOINT = "gripper_left_joint"
# 12-11: 쉬는 자세 = 기본 주행 때 정면을 보는 자세 (mission_papimon.yaml drive_look_q). 옛 접힌 자세는 FOLDED
# 이 코드의 관절 기준 (pa22) 값 = 로봇 값 + PICK_JOINT_ZERO (papimon -2.356,-0.788,-0.764,-0.072). 로봇 값 [0, -0.35, -0.85, 1.4]
# ponytail: papimon 영점으로 한 번 계산해 둔 값. 다른 로봇 (pa05 등) 은 영점이 달라 정면이 몇 도 어긋남
REST = [-2.356, -1.138, -1.614, 1.328]
FOLDED = [-2.36, -2.85, 0.73, 0.65]        # startup_home_lens.yaml home_pose (집기 판단의 기준 자세는 그대로)
CARRY = [-2.3676, -1.96, -0.25, 0.918]     # act_runner CARRY_POSE (reached holding a can, 2026-12-03)
VMAX = 1.1  # rad/s, 12-11: 고정 자세 2 배 (0.55 → 1.1)
MAX_RETRIES = 4


def rest_error(q):
    if len(q) != len(REST) or not all(math.isfinite(v) for v in q):
        return math.inf
    return max(abs(a - b) for a, b in zip(q, REST))


def rest_reached(error):
    return error < 0.1


def plan(q_now):
    poses = [REST]  # 12-11: 정면 자세로 바로 (옛 접힌 자세는 옆 CARRY 를 거쳤다)
    dts, prev = [], q_now
    for q in poses:
        step = max(abs(a - b) for a, b in zip(q, prev))
        dts.append(max(0.75, step / VMAX))  # 2026-12-06: min segment 1.5 -> 0.75 s (Gate first-point floor 0.5 s)
        prev = q
    return poses, dts


def classify_probe(start, reached_plus, reached_minus, d):
    mp = reached_plus - start
    mm = start - reached_minus
    if mp >= 0.7 * d and mm < 0.5 * d:
        return reached_minus, 1
    if mm >= 0.7 * d and mp < 0.5 * d:
        return reached_plus, -1
    return None


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--no-gripper", action="store_true", help="move only the arm")
    args = parser.parse_args()

    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Empty, Float64MultiArray
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
    try:
        from recycle_interfaces.msg import SafetyEvent
    except ImportError:
        SafetyEvent = None

    rclpy.init()
    node = rclpy.create_node("rest_pose")
    try:
        return run_rest(rclpy, node, qos_profile_sensor_data, JointState,
                        JointTrajectory, JointTrajectoryPoint, args.no_gripper, Empty,
                        safety_event_type=SafetyEvent, calib_msg_type=Float64MultiArray)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def run_rest(rclpy, node, qos_profile_sensor_data, JointState,
             JointTrajectory, JointTrajectoryPoint, no_gripper, Empty,
             safety_event_type=None, calib_msg_type=None, calib_path=None):
    js = {}
    gripper_samples = []

    def on_joint_state(msg):
        positions = joint_zero.from_robot(msg.name, msg.position)
        js.update(positions)
        raw = positions.get(GRIPPER_JOINT)
        if not no_gripper and raw is not None and math.isfinite(raw):
            gripper_samples.append(raw)

    def spin_for(seconds):
        end = time.monotonic() + seconds
        while (remaining := end - time.monotonic()) > 0:
            rclpy.spin_once(node, timeout_sec=min(0.05, remaining))

    stop_pub = node.create_publisher(Empty, "/pick/stop", 10)
    for _ in range(5):
        stop_pub.publish(Empty())
        spin_for(0.1)

    node.create_subscription(JointState, "/joint_states", on_joint_state, qos_profile_sensor_data)
    pub = node.create_publisher(JointTrajectory, "/arm_controller/joint_trajectory", 10)
    end = time.monotonic() + 5.0

    def arm_state():
        return [js.get(j, math.nan) for j in JOINTS]

    while not math.isfinite(rest_error(arm_state())) and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)
    if not math.isfinite(rest_error(arm_state())):
        print("NO /joint_states (bringup? rosbot?)")
        return 1
    spin_for(0.5)  # let the arm publisher connect and refresh joint state
    for retry in range(MAX_RETRIES + 1):
        if retry:
            print(f"REST retry {retry}", flush=True)
            js.clear()
            spin_for(1.0)
        q = arm_state()
        if not math.isfinite(rest_error(q)):
            print("NO valid arm joint state for REST")
            continue
        poses, dts = plan(q)
        msg = JointTrajectory()
        msg.joint_names = JOINTS
        t = 0.0
        for p, dt in zip(poses, dts):
            t += dt
            pt = JointTrajectoryPoint()
            pt.positions = joint_zero.to_robot(JOINTS, p)
            pt.time_from_start.sec, pt.time_from_start.nanosec = int(t), int(round((t - int(t)) * 1e9))
            msg.points.append(pt)
        js.clear()
        pub.publish(msg)
        print(f"REST: from {[round(v, 2) for v in q]} via {len(poses)} pose(s), {t:.1f} s")
        spin_for(t + 1.0)
        q2 = arm_state()
        err = rest_error(q2)
        print(f"REST: now {[round(v, 2) for v in q2]}  (max error {err:.3f} rad)")
        if rest_reached(err):
            break
    else:
        print("REST: not reached (Gate reject? check bringup log / safety events)")
        return 1
    if no_gripper:
        return 0

    safety_events = []
    bringup_calib = None

    def on_event(msg):
        safety_events.append((msg.channel, msg.verdict, getattr(msg, "reason", ""), getattr(msg, "source", "")))

    def on_calib(msg):
        nonlocal bringup_calib
        data = getattr(msg, "data", None)
        if data is not None and len(data) >= 2:
            closed, sign = float(data[0]), float(data[1])
            if math.isfinite(closed) and sign in (-1.0, 1.0):
                bringup_calib = (closed, int(sign))

    if safety_event_type is not None:
        node.create_subscription(safety_event_type, "/safety/events", on_event, 50)
    if calib_msg_type is not None:
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

        calib_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                               durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(calib_msg_type, "/gripper_calib", on_calib, calib_qos)
        end = time.monotonic() + 2.0
        while bringup_calib is None and (remaining := end - time.monotonic()) > 0:
            rclpy.spin_once(node, timeout_sec=min(0.05, remaining))
    if bringup_calib is None:
        print("bringup calib: not received")
    else:
        b_closed, b_sign = bringup_calib
        print(f"bringup calib: closed_raw={b_closed:.6f} open_sign={b_sign:+d}")

    gripper_pub = node.create_publisher(
        JointTrajectory, "/gripper_controller/joint_trajectory", 10)

    def average_gripper():
        gripper_samples.clear()
        spin_for(0.5)
        end = time.monotonic() + 2.5  # 2026-12-06: Wi-Fi drops -> wait up to 3 s total for >= 5 samples
        while len(gripper_samples) < 5 and time.monotonic() < end:
            spin_for(0.1)
        if not gripper_samples:
            raise ValueError("no valid gripper_left_joint samples")
        return sum(gripper_samples) / len(gripper_samples)

    gate_rejected = False

    def move_gripper(raw, settle=0.0, check_gate=True):
        nonlocal gate_rejected
        n0 = len(safety_events)
        trajectory = JointTrajectory()
        trajectory.joint_names = [GRIPPER_JOINT]
        point = JointTrajectoryPoint()
        point.positions = [raw]
        point.time_from_start.sec = 1
        point.time_from_start.nanosec = 500_000_000
        trajectory.points = [point]
        gripper_pub.publish(trajectory)
        spin_for(1.5 + settle)
        if check_gate and any(
            ch == "gripper" and source in ("", "topic") and verdict in ("reject", "stop")
            for ch, verdict, _, source in safety_events[n0:]
        ):
            gate_rejected = True
            raise ValueError("SafetyGate rejected gripper move")

    d = 0.02
    original_start = None
    preclosed = False
    try:
        original_start = start = average_gripper()
        if bringup_calib is not None:
            b_closed, b_sign = bringup_calib
            if b_sign * (start - b_closed) > 0.006:
                print(f"GRIPPER started open ({start:.4f} vs bringup {b_closed:.4f}) -> pre-closing",
                      flush=True)
                preclose_target = b_closed - b_sign * 0.002
                move_gripper(preclose_target, settle=0.8)
                preclosed = True
                start = average_gripper()
                if abs(start - preclose_target) > 0.004:
                    move_gripper(original_start, check_gate=False)
                    print(f"GRIPPER pre-close did not reach target "
                          f"(target={preclose_target:.6f}, reached={start:.6f}) -> restored to start")
                    return 1
        move_gripper(start + d, settle=1.0)
        reached_plus = average_gripper()
        move_gripper(start)
        move_gripper(start - d, settle=1.0)
        reached_minus = average_gripper()
        calibration = classify_probe(start, reached_plus, reached_minus, d)
        if preclosed and (calibration is None or calibration[1] != b_sign):
            probe_sign = "none" if calibration is None else f"{calibration[1]:+d}"
            move_gripper(original_start, check_gate=False)
            print(f"GRIPPER calib disagrees with bringup (bringup {b_sign:+d}, probe {probe_sign}) "
                  "-> restored to start; close the gripper by hand or power-cycle, then rest")
            return 1
        if calibration is None:
            raise ValueError(f"start={start:.6f}, plus={reached_plus:.6f}, minus={reached_minus:.6f}")
    except ValueError as exc:
        if not gate_rejected and not preclosed and bringup_calib is not None:
            b_closed, b_sign = bringup_calib
            move_gripper(b_closed - b_sign * 0.002, check_gate=False)
            print(f"GRIPPER calib failed ({exc}) -> closed with bringup calib; pick probe will re-measure")
            return 3
        if original_start is not None and not gate_rejected:
            move_gripper(original_start, check_gate=False)
        print(f"GRIPPER calib failed ({exc})")
        return 1

    closed_raw, open_sign = calibration
    try:
        move_gripper(closed_raw - open_sign * 0.002)
    except ValueError as exc:
        print(f"GRIPPER calib failed ({exc})")
        return 1
    path = Path(calib_path) if calib_path is not None else (Path.home() / ".ros" / "gripper_calib_rest.json")
    data = dict(closed_raw=closed_raw, open_sign=open_sign, start=start,
                reached_plus=reached_plus, reached_minus=reached_minus, stamp=time.time())
    try:
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(data) + "\n", encoding="utf-8")
    except OSError as exc:
        print(f"GRIPPER calib failed ({exc})")
        return 1
    print(f"GRIPPER calib: closed_raw={closed_raw:.6f} open_sign={open_sign:+d}")
    return 0


if __name__ == "__main__":
    sys.exit(main())

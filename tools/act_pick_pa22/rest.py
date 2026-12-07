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

JOINTS = ["joint1", "joint2", "joint3", "joint4"]
GRIPPER_JOINT = "gripper_left_joint"
REST = [-2.36, -2.85, 0.73, 0.65]          # startup_home_lens.yaml home_pose
CARRY = [-2.3676, -1.96, -0.25, 0.918]     # act_runner CARRY_POSE (reached holding a can, 2026-12-03)
VMAX = 0.55                                 # rad/s, 2026-12-06 user: 2x faster (Gate rejects >= 0.6, so 0.55 not 0.6)
MAX_RETRIES = 4


def rest_error(q):
    if len(q) != len(REST) or not all(math.isfinite(v) for v in q):
        return math.inf
    return max(abs(a - b) for a, b in zip(q, REST))


def rest_reached(error):
    return error < 0.1


def plan(q_now):
    poses = ([CARRY] if q_now[1] > CARRY[1] + 0.05 else []) + [REST]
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
    from std_msgs.msg import Empty
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

    rclpy.init()
    node = rclpy.create_node("rest_pose")
    try:
        return run_rest(rclpy, node, qos_profile_sensor_data, JointState,
                        JointTrajectory, JointTrajectoryPoint, args.no_gripper, Empty)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def run_rest(rclpy, node, qos_profile_sensor_data, JointState,
             JointTrajectory, JointTrajectoryPoint, no_gripper, Empty):
    js = {}
    gripper_samples = []

    def on_joint_state(msg):
        positions = dict(zip(msg.name, msg.position))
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
            pt.positions = [float(v) for v in p]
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

    def move_gripper(raw, settle=0.0):
        trajectory = JointTrajectory()
        trajectory.joint_names = [GRIPPER_JOINT]
        point = JointTrajectoryPoint()
        point.positions = [raw]
        point.time_from_start.sec = 1
        point.time_from_start.nanosec = 500_000_000
        trajectory.points = [point]
        gripper_pub.publish(trajectory)
        spin_for(1.5 + settle)

    d = 0.012
    start = None
    try:
        start = average_gripper()
        move_gripper(start + d, settle=1.0)
        reached_plus = average_gripper()
        move_gripper(start)
        move_gripper(start - d, settle=1.0)
        reached_minus = average_gripper()
        calibration = classify_probe(start, reached_plus, reached_minus, d)
        if calibration is None:
            raise ValueError(f"start={start:.6f}, plus={reached_plus:.6f}, minus={reached_minus:.6f}")
    except ValueError as exc:
        if start is not None:
            move_gripper(start)
        print(f"GRIPPER calib failed ({exc})")
        return 1

    closed_raw, open_sign = calibration
    move_gripper(closed_raw - open_sign * 0.002)
    path = Path.home() / ".ros" / "gripper_calib_rest.json"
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

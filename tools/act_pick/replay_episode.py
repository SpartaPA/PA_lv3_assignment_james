#!/usr/bin/env python3
"""Replay a recorded episode's arm path (joint1~4) through the Safety Gate. Default is a dry run.

  source /opt/ros/lyrical/setup.bash && source <team ws>/install/setup.bash
  export ROS_DOMAIN_ID=22 ROS_STATIC_PEERS=10.2.150.204
  python3 replay_episode.py ~/waffle_ex/recycle_vla/data/real_eps/ep003_can_upright            # dry run
  python3 replay_episode.py ~/waffle_ex/recycle_vla/data/real_eps/ep003_can_upright --execute  # moves the arm

Plan: current pose -> first recorded pose (approach), then recorded 10 Hz points, slowed by --speed and
further slowed automatically so every segment stays under --vmax (Gate rejects > 0.6 rad/s).
No clipping: any point outside the joint limits aborts. Gripper motion is optional.
Requires the hardware ACTIVE (torque on): bringup running, not set to inactive.
"""
import argparse
import json
import math
import sys
import time
from pathlib import Path

import numpy as np

JOINTS = ["joint1", "joint2", "joint3", "joint4"]
# Same as the robot URDF on 2026-12-03 (joint1 +-90 deg wiring, joint2 lower -2.95). joint3/joint4 = team URDF.
LIMITS = {"joint1": (-4.7124, -1.5708), "joint2": (-2.95, 1.5708),
          "joint3": (-1.75, 1.3823), "joint4": (-1.30, 2.0420)}
MARGIN = 0.05  # Gate limit_margin
# Observation ("basic") pose, joint1~4 as read on this robot: half-folded, wrist camera looking ahead.
# Taken from ep004 where joint2 first passes -2.0 (2026-12-03). Outside the Gate's folded collision region.
OBSERVE_POSE = [-2.3676, -1.96, -0.25, 0.918]


def load(ep, start_s, end_s, smooth):
    data = np.load(Path(ep) / "data.npz")
    t = np.asarray(data["t"], float)
    q = np.asarray(data["state"], float)[:, :4]
    keep = (t >= t[0] + start_s) & ((t <= t[0] + end_s) if end_s > 0 else True)
    t, q = t[keep], q[keep]
    if len(t) < 2:
        raise ValueError("fewer than 2 points after trimming")
    if smooth > 1:  # moving average to remove hand tremor, ends kept
        k = np.ones(smooth) / smooth
        pad = smooth // 2
        qp = np.pad(q, ((pad, pad), (0, 0)), mode="edge")
        q = np.stack([np.convolve(qp[:, j], k, mode="valid") for j in range(4)], axis=1)
    return t - t[0], q


def limit_violations(q):
    out = []
    for j, name in enumerate(JOINTS):
        lo, hi = LIMITS[name]
        lo, hi = lo + MARGIN, hi - MARGIN
        bad = np.where((q[:, j] < lo) | (q[:, j] > hi))[0]
        if len(bad):
            out.append(f"{name}: {len(bad)} points outside [{lo:.3f}, {hi:.3f}] "
                       f"(recorded min {q[:, j].min():.3f}, max {q[:, j].max():.3f})")
    return out


def plan(q_now, t, q, speed, vmax, approach_min):
    """Return times (from now) for the approach point and every recorded point."""
    approach = max(approach_min, float(np.max(np.abs(q[0] - q_now))) / vmax)
    rel = t / speed
    seg = np.diff(rel)
    step = np.max(np.abs(np.diff(q, axis=0)), axis=1)
    # stretch only the segments that would exceed vmax
    seg = np.maximum(seg, step / vmax)
    times = approach + np.concatenate([[0.0], np.cumsum(seg)])
    return times


def resolve_gripper_calibration(node, closed, open_sign):
    if closed is not None and not math.isfinite(closed):
        raise ValueError("--gripper-closed must be finite")
    if closed is not None and open_sign is not None:
        return closed, open_sign

    import rclpy
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from std_msgs.msg import Float64MultiArray

    received = None

    def on_calibration(msg):
        nonlocal received
        if len(msg.data) == 2 and math.isfinite(msg.data[0]) and msg.data[1] in (-1, 1):
            received = msg.data[0], int(msg.data[1])

    subscription = node.create_subscription(
        Float64MultiArray, "/gripper_calib", on_calibration,
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
    )
    try:
        deadline = time.monotonic() + 5.0
        while received is None and rclpy.ok() and (remaining := deadline - time.monotonic()) > 0:
            rclpy.spin_once(node, timeout_sec=min(remaining, 0.05))
    finally:
        node.destroy_subscription(subscription)
    if received is None:
        raise ValueError("gripper calibration requires /gripper_calib or both "
                         "--gripper-closed and --gripper-open-sign (no valid /gripper_calib within 5 s)")
    closed_raw, calibrated_sign = received
    print(f"/gripper_calib received: closed_raw={closed_raw:.6f}, open_sign={calibrated_sign:+d}")
    return (closed_raw if closed is None else closed,
            calibrated_sign if open_sign is None else open_sign)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("episode")
    p.add_argument("--execute", action="store_true", help="send to /arm_controller/joint_trajectory (Gate)")
    p.add_argument("--speed", type=float, default=0.5, help="playback speed factor (0.5 = half speed)")
    p.add_argument("--vmax", type=float, default=0.5, help="max per-segment joint speed rad/s (Gate 0.6)")
    p.add_argument("--approach", type=float, default=3.0, help="min seconds to reach the first point")
    p.add_argument("--start-s", type=float, default=0.0)
    p.add_argument("--end-s", type=float, default=0.0, help="0 = to the end")
    p.add_argument("--smooth", type=int, default=3, help="moving-average window in 10 Hz samples (1 = off)")
    p.add_argument("--topic", default="/arm_controller/joint_trajectory")
    p.add_argument("--reverse", action="store_true",
                   help="play the path backwards from the current (end) pose, stopping before the folded pose")
    p.add_argument("--return-to", choices=["observe", "rest"], default=None,
                   help="after the pick, come back automatically (observe pose, or folded rest = no-collision Gate)")
    p.add_argument("--to-rest", action="store_true",
                   help="play the whole path backwards to the folded start pose (needs no-collision Gate)")
    p.add_argument("--stop-j2", type=float, default=-2.0,
                   help="with --reverse: stop at the earliest recorded point with joint2 >= this (rad)")
    p.add_argument("--gripper-closed", type=float,
                   help="closed raw value for this session (default: /gripper_calib)")
    p.add_argument("--gripper-open-sign", type=int, choices=[1, -1], metavar="{+1,-1}",
                   help="opening direction override (default: /gripper_calib)")
    p.add_argument("--open-before", action="store_true", help="open the gripper first")
    p.add_argument("--close-after", action="store_true", help="close the gripper at the end")
    p.add_argument("--open-span", type=float, default=0.026, help="opening distance from closed (full ~0.036)")
    a = p.parse_args()
    if not (0 < a.speed <= 1.0) or not (0 < a.vmax <= 0.55):
        p.error("--speed in (0,1], --vmax in (0,0.55]")

    t, q = load(a.episode, a.start_s, a.end_s, a.smooth)
    if a.to_rest:
        # Back along the whole recorded path to its first frame (the folded rest pose the demo started from).
        # The Gate rejects re-entering its collision region, so bringup must use the no-collision Gate config.
        q = q[::-1].copy()
        t = (t[-1] - t)[::-1].copy()
        print(f"TO-REST: whole path backwards to the start pose {np.round(q[-1], 3)} "
              "(needs bringup safety_params:=~/recycle_cfg/safety_gate_nocollision.yaml)")
    elif a.reverse:
        # Go back along the recorded path, stopping before the folded rest region (Gate rejects re-entering it).
        keep = np.where(q[:, 1] >= a.stop_j2)[0]
        if len(keep) == 0:
            raise SystemExit(f"no recorded point with joint2 >= {a.stop_j2}")
        first = keep[0]
        q = q[first:][::-1].copy()
        t = (t[-1] - t[first:])[::-1].copy()
        # End at the fixed observation ("basic") pose so every return ends at the same place (user, 2026-12-03).
        obs = np.array(OBSERVE_POSE)
        q = np.vstack([q, obs])
        t = np.append(t, t[-1] + max(1.0, float(np.max(np.abs(obs - q[-2]))) / 0.3))
        print(f"REVERSE: back along the path to joint2 >= {a.stop_j2}, then observation pose {OBSERVE_POSE}")
    bad = limit_violations(q)

    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import JointState
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
    from recycle_interfaces.msg import SafetyEvent

    rclpy.init()
    node = rclpy.create_node("replay_episode")
    state = {}
    events = []
    node.create_subscription(JointState, "/joint_states",
                             lambda m: state.update(dict(zip(m.name, m.position))), qos_profile_sensor_data)
    node.create_subscription(SafetyEvent, "/safety/events",
                             lambda m: events.append(m) if m.channel == "arm" else None, 50)

    def spin(sec):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)

    if a.execute and (a.close_after or (a.open_before and not (a.reverse or a.to_rest))):
        try:
            a.gripper_closed, a.gripper_open_sign = resolve_gripper_calibration(
                node, a.gripper_closed, a.gripper_open_sign)
        except ValueError as exc:
            print(str(exc), file=sys.stderr)
            node.destroy_node()
            rclpy.try_shutdown()
            return 2

    deadline = time.monotonic() + 5
    while not all(j in state for j in JOINTS) and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
    if not all(j in state for j in JOINTS):
        print("NO /joint_states within 5 s (bringup down or OpenCR lost)")
        return 1
    q_now = np.array([state[j] for j in JOINTS])
    if a.reverse or a.to_rest:
        # Join the backwards path at the point nearest to where the arm is now (e.g. already at the
        # observation pose) instead of first travelling to the recorded end pose.
        k = int(np.argmin(np.max(np.abs(q - q_now), axis=1)))
        if k > 0:
            print(f"joining the backwards path at point {k}/{len(q) - 1} (nearest to the current pose)")
            q, t = q[k:], t[k:] - t[k]
    times = plan(q_now, t, q, a.speed, a.vmax, a.approach)

    print(f"episode {a.episode}: {len(q)} points, recorded {t[-1]:.1f} s -> planned {times[-1]:.1f} s "
          f"(approach {times[0]:.1f} s)")
    print(f"now   {np.round(q_now, 3)}")
    print(f"first {np.round(q[0], 3)}  max|diff| {np.max(np.abs(q[0] - q_now)):.3f} rad")
    print(f"last  {np.round(q[-1], 3)}")
    if bad:
        print("LIMIT VIOLATIONS (not sent):")
        for line in bad:
            print("  " + line)
        return 2
    if times[-1] > 58:
        print(f"planned duration {times[-1]:.1f} s > Gate max 60 s; use --start-s/--end-s or a faster --speed")
        return 2
    if not a.execute:
        print("DRY RUN (add --execute to move the arm)")
        return 0

    pub = node.create_publisher(JointTrajectory, a.topic, 10)
    gpub = node.create_publisher(JointTrajectory, "/gripper_controller/joint_trajectory", 10)
    spin(1.0)  # let the Gate subscription match

    def gripper(target, label):
        now = state.get("gripper_left_joint")
        if now is None:
            print("no gripper state; skip", label)
            return
        dur = max(1.5, abs(target - now) / 0.025)  # Gate gripper limit 0.03 m/s
        g = JointTrajectory()
        g.joint_names = ["gripper_left_joint"]
        pt = JointTrajectoryPoint()
        pt.positions = [float(target)]
        pt.time_from_start.sec, pt.time_from_start.nanosec = int(dur), int(round((dur - int(dur)) * 1e9))
        g.points = [pt]
        gpub.publish(g)
        print(f"GRIPPER {label}: {now:.4f} -> {target:.4f} in {dur:.1f} s")
        spin(dur + 1.0)
        print(f"  gripper now {state.get('gripper_left_joint', float('nan')):.4f}")

    if a.open_before and (a.reverse or a.to_rest):
        # 2026-12-03: reverse = coming back, possibly holding the object -> never open here.
        print("REVERSE: --open-before ignored (gripper stays as it is)")
    elif a.open_before:
        gripper(a.gripper_closed + a.gripper_open_sign * a.open_span, "open")
    msg = JointTrajectory()
    msg.joint_names = JOINTS
    for ti, qi in zip(times, q):
        pt = JointTrajectoryPoint()
        pt.positions = [float(v) for v in qi]
        sec = int(ti)
        pt.time_from_start.sec, pt.time_from_start.nanosec = sec, int(round((ti - sec) * 1e9))
        msg.points.append(pt)
    log = []
    pub.publish(msg)
    print(f"SENT {len(msg.points)} points")
    t0 = time.monotonic()
    while time.monotonic() - t0 < times[-1] + 3.0:
        rclpy.spin_once(node, timeout_sec=0.05)
        k = min(int(np.searchsorted(times, time.monotonic() - t0)), len(q) - 1)
        actual = np.array([state[j] for j in JOINTS])
        log.append({"t": time.monotonic() - t0, "target": q[k].tolist(), "actual": actual.tolist()})
    for ev in events:
        print(f"Gate {ev.verdict}: {ev.reason}")
    if not events:
        print("no Gate event received (check /safety/events)")
    final = np.array([state[j] for j in JOINTS])
    print(f"final {np.round(final, 3)}  error vs last {np.round(final - q[-1], 3)}")
    if a.close_after:
        gripper(a.gripper_closed - a.gripper_open_sign * 0.004, "close")
        got = state.get("gripper_left_joint", float("nan"))
        holding = a.gripper_open_sign * (got - a.gripper_closed) > 0.004
        print(f"  holding? closed-ref {a.gripper_closed:.4f}, now {got:.4f} "
              f"({'stopped before closed: object between fingers' if holding else 'reached closed: EMPTY'})")
    out = Path(a.episode) / f"replay_{time.strftime('%H%M%S')}.json"
    out.write_text(json.dumps({"args": vars(a), "times": times.tolist(),
                               "gate": [{"verdict": e.verdict, "reason": e.reason} for e in events],
                               "log": log}, ensure_ascii=False))
    print(f"log {out}")
    node.destroy_node()
    rclpy.shutdown()
    if a.return_to and not (a.reverse or a.to_rest):
        # Come back right after the pick (gripper untouched): observe = --reverse, rest = --to-rest.
        import subprocess
        flag = "--reverse" if a.return_to == "observe" else "--to-rest"
        cmd = [sys.executable, __file__, a.episode, flag, "--execute",
               "--speed", str(a.speed), "--vmax", str(a.vmax), "--smooth", str(a.smooth)]
        print(f"RETURN ({a.return_to}): {' '.join(cmd[2:])}")
        return subprocess.call(cmd)
    return 0


if __name__ == "__main__":
    sys.exit(main())

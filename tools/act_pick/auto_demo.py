#!/usr/bin/env python3
"""Scripted demonstrator on the real robot: Lens-0 box + wrist depth + URDF IK -> smooth pick, recorded on the PC.
(2026-12-04) Makes ACT training episodes without hand teaching. Default is a dry run (plan only, nothing moves).

  source /opt/ros/lyrical/setup.bash && source <ws>/install/setup.bash && source ~/act_pick_env/env.bash
  export ROS_DOMAIN_ID=27 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET ROS_STATIC_PEERS=<Pi IP> RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
  python3 auto_demo.py --command "캔을 집어"                       # dry run: locate + plan, print
  python3 auto_demo.py --command "캔을 집어" --check --execute      # go to the pre-grasp pose, hold, come back
  python3 auto_demo.py --command "캔을 집어" --episodes 20 --record --execute   # pick, record, put down elsewhere

One episode = start pose -> pre-grasp (joint-space minimum jerk) -> straight in to the grasp -> close -> lift.
--record saves that span as a training episode on the PC (episode_writer.py, the bag_to_episode.py output
format: rgb/*.png + data.npz + meta.json with success), straight from this process (2026-12-05: no rosbag). Then the object is put down at a random spot in --place-region
and the arm goes back to a (slightly randomised) start pose, so the next episode sees a new object position.
--recover-prob adds a detour: the arm first goes to a wrong pre-grasp, pauses, then corrects (recovery data).
Joint values are recorded in THIS robot's frame; add the model-robot offset when converting
(episodes_to_lerobot.py --joint-offset) if the data is mixed with the team data / fine-tuned from its checkpoint.
"""
import argparse
import json
import math
import os
import random
import signal
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / "analysis"))
from act_runner import JOINTS, LENS_PY, Server, clamp_check, infer_class  # noqa: E402
from arm_ik import ArmModel  # noqa: E402
from urdf_kin import Robot  # noqa: E402

DATA_DIR = Path(os.environ.get("AUTO_DEMO_DIR", os.path.expanduser("~/act_pick_data/auto")))
BAG_TOPICS = ["/joint_states", "/safety/status", "/safety/events", "/camera/color/image_raw/compressed",
              "/camera/color/camera_info", "/gripper_controller/joint_trajectory"]
START_POSE = [-0.048, -1.172, 0.514, 0.99]  # papimon carry pose (act_runner CARRY_POSE - model offset)


def floats(s):
    return [float(v) for v in s.split(",")]


def min_jerk(s):
    return 10 * s ** 3 - 15 * s ** 4 + 6 * s ** 5


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--command", required=True)
    ap.add_argument("--execute", action="store_true", help="move the robot (default: plan and print only)")
    ap.add_argument("--check", action="store_true", help="only go to the pre-grasp pose, hold, and come back")
    ap.add_argument("--check-hold", type=float, default=12.0, help="s to hold the pre-grasp pose in --check")
    ap.add_argument("--episodes", type=int, default=1)
    ap.add_argument("--record", action="store_true", help="record each episode as a bag on this PC")
    ap.add_argument("--start-pose", default=",".join(map(str, START_POSE)))
    ap.add_argument("--start-noise", type=float, default=0.06, help="rad: random offset of the next start pose")
    ap.add_argument("--radius", type=float, default=0.033, help="m: object radius (surface -> axis)")
    ap.add_argument("--grasp-height", type=float, default=0.07, help="m: tip height above the floor")
    ap.add_argument("--top-margin", type=float, default=0.03, help="m: grasp at least this far below the top")
    ap.add_argument("--tip-advance", type=float, default=0.0,
                    help="m: put end_effector_link this far past the object axis (tune with --check)")
    ap.add_argument("--pitch-pref", type=float, default=30.0, help="deg: preferred approach pitch (0 = level)")
    ap.add_argument("--pregrasp", type=float, default=0.07, help="m: pre-grasp distance back along the approach")
    ap.add_argument("--vmax", type=float, default=0.9, help="rad/s: peak joint speed of the free move")
    ap.add_argument("--approach-speed", type=float, default=0.10, help="m/s: average speed of the final straight in")
    ap.add_argument("--lift", type=float, default=0.05)
    ap.add_argument("--place-drop", type=float, default=0.012,
                    help="m: release this far above the pick height (light tall PET: 0.005)")
    ap.add_argument("--place-min-x", type=float, default=0.20,
                    help="m: put-down spots at least this far in front of base_footprint")
    ap.add_argument("--place-region", default="0.29,0.33,-0.35,0.35",
                    help="r_min,r_max [m from joint1], yaw_min,yaw_max [rad] for the random put-down")
    ap.add_argument("--recover-prob", type=float, default=0.25)
    ap.add_argument("--gripper-closed", type=float, default=-0.0053)
    ap.add_argument("--gripper-dir", type=int, choices=[1, -1], default=None,
                    help="+1: closing increases the gripper value, -1: closing decreases it (papimon, default)")
    ap.add_argument("--gripper-open-sign", type=int, choices=[-1, 1], default=None, help="old name, = -gripper-dir")
    ap.add_argument("--open-span", type=float, default=0.024)
    ap.add_argument("--grip-speed", type=float, default=0.065)
    ap.add_argument("--wait-data", type=float, default=30.0)
    ap.add_argument("--seed", type=int, default=None)
    # 2026-12-05 additions
    ap.add_argument("--no-aim", action="store_true",
                    help="skip panning joint1 to centre the Lens-0 box first (act_runner does that before ACT runs)")
    ap.add_argument("--aim-noise", type=float, default=0.03, help="rad: random error added to the aim")
    ap.add_argument("--direct", action="store_true",
                    help="approach on one curve that heads straight for the object and bends into the approach "
                         "line (ik_finish.direct) instead of the joint-space blend that swings off to the side")
    ap.add_argument("--no-blend", action="store_true",
                    help="old motion: stop at the pre-grasp, then the straight in. Default: one smooth move that "
                         "flows through the pre-grasp into the straight in and only stops at the grasp")
    ap.add_argument("--lying", action="store_true",
                    help="object lies on its side, long axis pointing at the robot (radial): grasp its middle "
                         "from above at --lying-pitch")
    ap.add_argument("--lying-pitch", type=float, default=60.0)
    ap.add_argument("--lateral", type=float, default=0.015,
                    help="m: shift the measured object to the robot's left. 2026-12-05: put-down spot (arm) vs the "
                         "next measurement (camera) differed by 1.4/1.7 cm to the right; a carton needed 2 cm")
    ap.add_argument("--along", type=float, default=0.0,
                    help="m: shift the grasp target away from the robot along the joint1 ray. 2026-12-05 lying PET "
                         "(cap toward the robot): the fingers closed on the neck (-0.006, nearly shut); +0.03 moves "
                         "them onto the body")
    ap.add_argument("--place-near", type=float, default=0.0,
                    help="m: >0 = put the object down within this distance of where it was picked (distractors "
                         "around, 2026-12-05) instead of in --place-region")
    ap.add_argument("--diag-place", action="store_true",
                    help="save the camera frames of the put-down and the way home to epNNN_place_diag/ (checking)")
    ap.add_argument("--clear-up", type=float, default=0.08,
                    help="m: straight up from the retreat point before the joint move home")
    ap.add_argument("--carry-height", type=float, default=0.15, help="m: tip height while moving the object across")
    ap.add_argument("--start-follow", action="store_true",
                    help="start the next episode looking toward the put-down spot instead of the standard pose")
    ap.add_argument("--start-yaw-spread", type=float, default=0.30,
                    help="rad: next start pose looks this far (random) beside the put-down spot, so the aim is "
                         "learned from both sides; the object stays in view")
    a = ap.parse_args()
    if a.gripper_dir is None:
        a.gripper_dir = -a.gripper_open_sign if a.gripper_open_sign is not None else -1
    rng = random.Random(a.seed)
    cls = infer_class(a.command)
    if cls is None:
        sys.exit(f"no object class in {a.command!r}")
    g_open = a.gripper_closed - a.gripper_dir * a.open_span
    g_close = a.gripper_closed + a.gripper_dir * 0.004
    start_pose = np.array(floats(a.start_pose))
    r_min, r_max, yaw_min, yaw_max = floats(a.place_region)

    import rclpy
    import tf2_ros
    from rcl_interfaces.srv import GetParameters
    from rclpy.qos import qos_profile_sensor_data
    from scipy.spatial.transform import Rotation
    from sensor_msgs.msg import CameraInfo, CompressedImage, Image, JointState
    from control_msgs.action import FollowJointTrajectory
    from rclpy.action import ActionClient
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
    try:
        from recycle_interfaces.msg import SafetyEvent
    except ImportError:
        SafetyEvent = None

    rclpy.init()
    node = rclpy.create_node("auto_demo")
    st = {"js": None, "img": None, "img_t": 0.0, "depth": None, "info": None, "events": [],
          "js_stamp": 0.0, "dsub": None, "img_stamp": 0.0, "depth_stamp": 0.0}

    def hstamp(m):  # robot-side capture time (Pi clock); compare only with other robot stamps
        return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9

    def on_js(m):
        st["js"] = dict(zip(m.name, m.position))
        st["js_stamp"] = hstamp(m)
        rec = st.get("rec")
        names = list(JOINTS) + ["gripper_left_joint"]
        if rec is not None and all(j in st["js"] for j in names):
            rec["js"][m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec] = [st["js"][j] for j in names]

    def on_img(m):
        st["img"], st["img_t"], st["img_stamp"] = bytes(m.data), time.monotonic(), hstamp(m)
        if st.get("rec") is not None:
            st["rec"]["img"][m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec] = st["img"]
        if st.get("diag") is not None:
            st["diag"].append(st["img"])
    node.create_subscription(JointState, "/joint_states", on_js, qos_profile_sensor_data)
    node.create_subscription(CompressedImage, "/camera/color/image_raw/compressed", on_img, qos_profile_sensor_data)
    # compressedDepth (PNG): the raw 600 kB depth frames choked the Wi-Fi link and starved the colour stream
    # and even compressed depth at 14 Hz starves it, so depth is subscribed only while measuring (depth_sub).
    def on_depth(m):
        st["depth"], st["depth_stamp"] = (bytes(m.data), time.monotonic()), hstamp(m)

    def depth_sub(on):
        if on and st.get("dsub") is None:
            st["dsub"] = node.create_subscription(
                CompressedImage, "/camera/aligned_depth_to_color/image_raw/compressedDepth", on_depth,
                qos_profile_sensor_data)
        elif not on and st.get("dsub") is not None:
            node.destroy_subscription(st["dsub"])
            st["dsub"] = None
    node.create_subscription(CameraInfo, "/camera/color/camera_info",
                             lambda m: st.__setitem__("info", m), qos_profile_sensor_data)
    if SafetyEvent is not None:
        node.create_subscription(SafetyEvent, "/safety/events",
                                 lambda m: st["events"].append((m.channel, m.verdict, m.reason)), 50)
    arm_ac = ActionClient(node, FollowJointTrajectory, "/safety/arm/follow_joint_trajectory")
    grip_pub = node.create_publisher(JointTrajectory, "/gripper_controller/joint_trajectory", 10)
    tf_buf = tf2_ros.Buffer()
    tf2_ros.TransformListener(tf_buf, node)

    def spin(sec):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.02)

    def q_now():
        return np.array([st["js"][j] for j in JOINTS])

    # --- robot model: the URDF the robot is actually running (wrist D435 included) ---
    cli = node.create_client(GetParameters, "/robot_state_publisher/get_parameters")
    if not cli.wait_for_service(timeout_sec=a.wait_data):
        sys.exit("robot_state_publisher not reachable (bringup? ROS_STATIC_PEERS?)")
    fut = cli.call_async(GetParameters.Request(names=["robot_description"]))
    rclpy.spin_until_future_complete(node, fut, timeout_sec=10)
    urdf_path = Path(os.environ.get("XDG_RUNTIME_DIR", "/tmp")) / "auto_demo_robot.urdf"
    urdf_path.write_text(fut.result().values[0].string_value)
    robot = Robot.from_file(str(urdf_path))
    arm = ArmModel(robot)
    end = time.monotonic() + a.wait_data
    T_link_opt = None
    while time.monotonic() < end and (st["js"] is None or st["img"] is None
                                      or st["info"] is None or T_link_opt is None):
        rclpy.spin_once(node, timeout_sec=0.05)
        try:
            tr = tf_buf.lookup_transform("camera_link", "camera_color_optical_frame", rclpy.time.Time())
            r, t = tr.transform.rotation, tr.transform.translation
            T_link_opt = np.eye(4)
            T_link_opt[:3, :3] = Rotation.from_quat([r.x, r.y, r.z, r.w]).as_matrix()
            T_link_opt[:3, 3] = [t.x, t.y, t.z]
        except Exception:
            pass
    if T_link_opt is None or st["js"] is None or st["img"] is None:
        sys.exit("no joint_states / camera / camera TF")

    # --- run directory + log ---
    run = DATA_DIR / time.strftime("%Y%m%d_%H%M%S")
    run.mkdir(parents=True, exist_ok=True)
    logf = (run / "log.jsonl").open("w")

    def log(**kw):
        kw["t"] = time.time()
        logf.write(json.dumps(kw, ensure_ascii=False, default=float) + "\n")
        logf.flush()

    # --- commands (all through the Safety Gate topics) ---
    def gate_reject(n0, wait=0.8):
        end = time.monotonic() + wait
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.02)
            for ch, verdict, reason in st["events"][n0:]:
                if ch == "arm":
                    return reason if verdict == "reject" else None
        return None

    def send_traj(points, times, label):
        """points: joint lists, times: time_from_start of each. Blocks until done. False if refused/failed.
        Uses the Gate ACTION path: never classified as a stream step (a short topic trajectory would be,
        and the Gate stops a stream that is not refreshed within 0.5 s)."""
        if not a.execute:
            return True
        t0 = times[0]
        if t0 < 0.25:  # Gate: first point >= 0.2 s
            times = [t + 0.25 - t0 for t in times]
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = JOINTS
        for q, t in zip(points, times):
            pt = JointTrajectoryPoint()
            pt.positions = [float(v) for v in q]
            pt.time_from_start.sec, pt.time_from_start.nanosec = int(t), int(round((t - int(t)) * 1e9))
            goal.trajectory.points.append(pt)
        n0 = len(st["events"])
        fut = arm_ac.send_goal_async(goal)
        rclpy.spin_until_future_complete(node, fut, timeout_sec=5)
        gh = fut.result()
        if gh is None or not gh.accepted:
            why = gate_reject(n0) or "goal not accepted"
            print(f"  Gate rejected {label}: {why}")
            log(event="reject", label=label, why=why)
            return False
        rf = gh.get_result_async()
        rclpy.spin_until_future_complete(node, rf, timeout_sec=times[-1] + 5)
        res = rf.result()
        code = res.result.error_code if res is not None else None
        err = float(np.max(np.abs(q_now() - np.array(points[-1]))))
        if code != 0 or err > 0.08:
            print(f"  {label}: result {code} {res.result.error_string if res else 'timeout'}, {err:.3f} rad off")
            log(event="move_fail", label=label, code=code, err=err)
            return False
        return True

    def move_joint(q_to, label, vmax=None):
        """minimum-jerk joint-space move, 10 Hz points."""
        q0 = q_now() if a.execute else np.array(plan_from[0])
        q_to = np.array(q_to)
        T = max(0.8, 1.875 * float(np.max(np.abs(q_to - q0))) / (vmax or a.vmax))
        n = max(2, int(math.ceil(T / 0.1)))
        times = [T * k / n for k in range(1, n + 1)]
        pts = [q0 + (q_to - q0) * min_jerk(t / T) for t in times]
        plan_from[0] = q_to
        return send_traj(pts, times, label)

    def move_line(p_from, p_to, pitch, label, speed):
        """straight tip line with a fixed approach pitch (IK at 10 Hz points, minimum-jerk timing)."""
        dist = float(np.linalg.norm(np.array(p_to) - np.array(p_from)))
        T = max(0.6, dist / speed)
        n = max(2, int(math.ceil(T / 0.1)))
        prev, pts = plan_from[0], []
        for k in range(1, n + 1):  # the path does not depend on T: solve the IK once
            p = np.array(p_from) + (np.array(p_to) - np.array(p_from)) * min_jerk(k / n)
            q = ik(p, pitch, prev)
            if q is None:
                print(f"  {label}: no IK on the line at {np.round(p, 3)}")
                return False
            pts.append(q)
            prev = q
        # a short line near a stretched-out pose can still need fast joints (2026-12-05: retreat refused at
        # joint2 2.03 rad/s > 1.8): stretch the time until every segment is <= vmax (Gate 1.8)
        cap = min(a.vmax, 1.4)
        steps = np.abs(np.diff(np.vstack([plan_from[0], pts]), axis=0)).max(axis=1)
        T = max(T, float(np.max(steps)) * n / cap)
        times = [T * k / n for k in range(1, n + 1)]
        plan_from[0] = pts[-1]
        return send_traj(pts, times, label)

    def blend_traj(pl, q0):
        """one smooth move: start -> (through the pre-grasp, no stop) -> straight in -> rest at the grasp
        (ik_finish.blend, shared with act_runner --ik-finish)."""
        import ik_finish

        class _P:
            pass
        _P.ik = staticmethod(ik)
        _P.robot = robot

        def _tip(q):
            T = robot.fk("base_footprint", arm.tip, dict(zip(JOINTS, map(float, q))))
            tool = T[:3, 0]
            return T[:3, 3].copy(), math.atan2(-tool[2], math.hypot(tool[0], tool[1]))
        _P.tip = staticmethod(_tip)
        if a.direct:
            out = ik_finish.direct(_P, pl, q0, vmax=a.vmax, approach_speed=a.approach_speed, clamp=clamp_check)
            if out is not None:
                return out
            print("  direct approach not possible here -> joint-space blend")
        return ik_finish.blend(_P, pl, q0, vmax=a.vmax, approach_speed=a.approach_speed, clamp=clamp_check)

    def after_now(keys, margin=1.0, timeout=6.0):
        """wait for new messages captured >= `margin` s after the newest one seen now, per sensor, each against
        its OWN clock (robot camera / joint clocks differ from the PC and from each other). Covers the Wi-Fi
        delay that made a moved arm read an old image or an old gripper value (2026-12-05 19:48)."""
        t0 = time.monotonic()
        spin(0.05)
        need = {k: st[k] + margin for k in keys}
        end = t0 + timeout
        while time.monotonic() < end and any(st[k] < v for k, v in need.items()):
            rclpy.spin_once(node, timeout_sec=0.02)
        ok = all(st[k] >= v for k, v in need.items())
        return ok, time.monotonic() - t0

    def fresh_view(timeout=8.0, tries=3):
        """retry: the Wi-Fi link stalls the colour stream for several seconds now and then (2026-12-05 22:2x:
        two runs stopped on one 8 s timeout while the stream was back a moment later)"""
        for k in range(tries):
            if fresh_view_once(timeout):
                return True
            if k + 1 < tries:
                print("  camera stalled: waiting and retrying")
                spin(2.0)
        return False

    def fresh_view_once(timeout=8.0):
        """colour frame captured >= 1 s after the newest one seen now, then a depth frame captured after
        that colour frame (same camera clock); depth is unsubscribed again so the colour stream recovers."""
        ok, dt = after_now(["img_stamp"], 1.0, timeout)
        if ok:
            need = st["img_stamp"] - 0.1
            depth_sub(True)
            end = time.monotonic() + timeout
            while time.monotonic() < end and (st["depth"] is None or st["depth_stamp"] < need):
                rclpy.spin_once(node, timeout_sec=0.02)
            depth_sub(False)
            ok = st["depth"] is not None and st["depth_stamp"] >= need
            dt = time.monotonic() - end + timeout + dt
        print(f"  fresh view: {'ok' if ok else 'TIMEOUT'} after {dt:.2f} s")
        return ok

    def gripper(target, label):
        now = st["js"].get("gripper_left_joint", 0.0)
        dur = max(0.4, abs(target - now) / a.grip_speed)
        if a.execute:
            g = JointTrajectory()
            g.joint_names = ["gripper_left_joint"]
            pt = JointTrajectoryPoint()
            pt.positions = [float(target)]
            pt.time_from_start.sec, pt.time_from_start.nanosec = int(dur), int(round((dur - int(dur)) * 1e9))
            g.points = [pt]
            grip_pub.publish(g)
            spin(dur)
            after_now(["js_stamp"], 0.8, 4.0)  # the gripper reading arrives late too
        got = st["js"].get("gripper_left_joint", 0.0)
        print(f"  GRIPPER {label}: {now:.4f} -> {got:.4f}")
        return got

    # --- perception + planning ---
    def ik(p, pitch, near):
        sols = arm.solve(p, pitch)
        best = None
        for s in sols:
            q = np.array([s.q[j] for j in JOINTS])
            _, excess = clamp_check(q.tolist())
            if excess > 0 or not ik_finish.gate_ok(_GP, q):  # this robot's URDF limits (what the Gate checks)
                continue
            if best is None or np.sum(np.abs(q - near)) < np.sum(np.abs(best - near)):
                best = q
        return best

    import ik_finish

    class _GP:
        pass
    _GP.robot = robot

    def localize(box):
        """box (pixels) -> object axis point (x, y on the floor plane), top z, #points. base_footprint frame."""
        raw, _ = st["depth"]
        import cv2
        k = raw.find(b"\x89PNG")
        dimg = cv2.imdecode(np.frombuffer(raw[max(k, 0):], np.uint8), cv2.IMREAD_UNCHANGED)
        if dimg is None:
            return None
        q = st["js"]
        K = st["info"].k
        d = dimg.astype(float) / 1000.0
        dh, dw = dimg.shape[:2]
        T = robot.fk("base_footprint", "camera_link", q) @ T_link_opt
        x1, y1, x2, y2 = box
        w, h = x2 - x1, y2 - y1
        us = np.arange(int(x1 + 0.3 * w), int(x2 - 0.3 * w) + 1, 2)
        vs = np.arange(int(y1 + 0.05 * h), int(y2 - 0.05 * h) + 1, 2)
        U, V = np.meshgrid(us, vs)
        U, V = U.clip(0, dw - 1), V.clip(0, dh - 1)
        Z = d[V, U]
        ok = (Z > 0.17) & (Z < 1.5)  # < 0.17 m: the gripper fingers in view (2026-12-05)
        if ok.sum() >= 20:  # flying pixels between a finger edge and the object sit well in front of it
            ok &= Z > np.median(Z[ok]) - 0.09
        if ok.sum() < 20:
            return None
        P = np.stack([(U[ok] - K[2]) * Z[ok] / K[0], (V[ok] - K[5]) * Z[ok] / K[4], Z[ok], np.ones(ok.sum())])
        W = (T @ P)[:3].T
        keep = W[:, 2] > 0.015  # drop the floor
        W, Zc = W[keep], Z[ok][keep]
        if len(W) < 20:
            return None
        front = W[Zc <= np.percentile(Zc, 30) + 0.02]  # the face toward the camera
        surf = np.median(front, axis=0)
        cam = T[:3, 3]
        ray = surf[:2] - cam[:2]
        ray /= np.linalg.norm(ray)
        axis_xy = surf[:2] + ray * a.radius
        if a.lying:  # middle of the visible length along the view ray, median across it
            rel = W[:, :2] - cam[:2]
            along = rel @ ray
            perp = rel @ np.array([-ray[1], ray[0]])
            mid = ik_finish.lying_mid(along, ik_finish.LENGTH.get(cls))
            axis_xy = cam[:2] + ray * mid + np.array([-ray[1], ray[0]]) * float(np.median(perp))
        return axis_xy, float(np.percentile(W[:, 2], 95)), len(W)

    def plan(axis_xy, top, near):
        """grasp/pre-grasp tip points and joints, preferred pitch first."""
        z = min(a.grasp_height, top - a.top_margin)
        pref = a.pitch_pref
        if a.lying:  # fingers at about the middle of the lying body, kept off the floor
            z, pref = max(0.03, 0.5 * top + 0.005), a.lying_pitch
        j1 = arm.T_base_j1[:3, 3]
        yaw = math.atan2(axis_xy[1] - j1[1], axis_xy[0] - j1[0])
        # lying: only steep approaches (a shallow one runs the fingers into the near half of the body)
        pitches = sorted(range(45 if a.lying else 0, 81, 5), key=lambda p: abs(p - pref))
        for pd in pitches:
            p = math.radians(pd)
            d = np.array([math.cos(p) * math.cos(yaw), math.cos(p) * math.sin(yaw), -math.sin(p)])
            grasp = np.array([axis_xy[0], axis_xy[1], z]) + d * a.tip_advance
            pre = grasp - d * a.pregrasp
            qg = ik(grasp, p, near)
            qp = ik(pre, p, near) if qg is not None else None
            if qg is not None and qp is not None:
                return dict(pitch=p, dir=d, grasp=grasp, pre=pre, q_grasp=qg, q_pre=qp, yaw=yaw)
        return None

    # --- recording: in-process (episode_writer, bag_to_episode format). A second subscriber (ros2 bag) would
    # pull the camera stream over the Wi-Fi twice; the link has no room for that (2026-12-05).
    def rec_start(name):
        if not (a.record and a.execute):
            return None
        st["rec"] = {"img": {}, "js": {}, "name": name}
        spin(0.3)  # a few still frames before the move
        return st["rec"]

    def rec_stop(rec, extra):
        if rec is None:
            return
        spin(0.3)
        st["rec"] = None
        import episode_writer
        try:
            n, drops = episode_writer.write(rec["img"], rec["js"], run / rec["name"], cls, a.command,
                                            extra=dict(extra, recorder="auto_demo"))
            print(f"  episode saved: {run / rec['name']} ({n} frames, {drops} dropped)")
        except Exception as exc:
            print(f"  episode NOT saved ({type(exc).__name__}: {exc})")

    def put_back_here(pitch, z_grasp, why):
        """the held object could not be carried: put it straight down where it is, let go, back off, home.
        (user, 2026-12-05: handle it yourself instead of asking someone to hold the object.) True if done."""
        print(f"{why} -> putting the object down right here")
        plan_from[0] = q_now()
        T = robot.fk("base_footprint", arm.tip, dict(zip(JOINTS, plan_from[0])))
        here = T[:3, 3]
        down = np.array([here[0], here[1], z_grasp + a.place_drop])
        if np.linalg.norm(here - down) > 0.003 and not move_line(here, down, pitch, "put back", 0.04):
            print("  cannot put it back down: object still held -> stop")
            return False
        gripper(g_open, "release")
        j1 = arm.T_base_j1[:3, 3]
        yaw = math.atan2(down[1] - j1[1], down[0] - j1[0])
        d = np.array([math.cos(pitch) * math.cos(yaw), math.cos(pitch) * math.sin(yaw), -math.sin(pitch)])
        pre = down - d * a.pregrasp
        plan_from[0] = q_now()
        if not move_line(down, pre, pitch, "retreat", 0.05):
            print("  retreat failed: fingers still around the object, gripper open -> stop")
            return False
        plan_from[0] = q_now()
        for rise in (0.08, 0.05, 0.035):
            if move_line(pre, pre + np.array([0, 0, rise]), pitch, "clear up", 0.06):
                break
            plan_from[0] = q_now()
        gripper(a.gripper_closed - a.gripper_dir * 0.005, "relax")
        return move_joint(start_pose, "start", vmax=0.6)

    plan_from = [q_now()]
    lens = Server([LENS_PY, "-B", str(HERE / "lens_server.py")], 300)
    print(f"class={cls}  run dir {run}")
    results = []
    try:
        if a.execute:  # a previous run may have stopped looking sideways (start pose near the last put-down)
            if float(np.max(np.abs(q_now() - start_pose))) > 0.05:
                print("to the standard start pose first")
                if not move_joint(start_pose, "start", vmax=0.6):
                    sys.exit("could not reach the start pose")
                spin(0.3)
        for ep in range(a.episodes):
            plan_from[0] = q_now()
            print(f"\n=== episode {ep + 1}/{a.episodes}  start q {np.round(q_now(), 3).tolist()}")
            spin(0.5)
            if not fresh_view():
                print("no fresh camera frame -> stop")
                break
            view = run / f"ep{ep:03d}_view.jpg"
            view.write_bytes(st["img"])
            r = lens.ask({"image": str(view), "command": a.command, "think": False})
            if r.get("decision") != "found":
                print(f"Lens-0: {r.get('decision')} -> stop")
                log(event="lens_fail", ep=ep, r=r)
                break
            if not a.no_aim:  # same rule as act_runner: centre the box horizontally with joint1
                K = st["info"].k
                u = 0.5 * (r["boxes"][0][0] + r["boxes"][0][2])
                dj1 = -math.atan((u - K[2]) / K[0]) + rng.uniform(-a.aim_noise, a.aim_noise)
                q0 = q_now() if a.execute else np.array(plan_from[0])
                tgt = clamp_check([q0[0] + dj1, q0[1], q0[2], q0[3]])[0]
                print(f"AIM: joint1 {q0[0]:.3f} -> {tgt[0]:.3f} ({math.degrees(dj1):+.1f} deg)")
                log(event="aim", ep=ep, dj1=dj1, target=tgt)
                if a.execute and abs(dj1) > 0.005:
                    if not move_joint(tgt, "aim", vmax=0.6):
                        break
                    spin(0.6)
                    if not fresh_view():
                        print("no fresh camera frame after the aim -> stop")
                        break
                    view.write_bytes(st["img"])
                    r = lens.ask({"image": str(view), "command": a.command, "think": False})
                    if r.get("decision") != "found":
                        print(f"Lens-0 after aim: {r.get('decision')} -> stop")
                        log(event="lens_fail", ep=ep, r=r, after_aim=True)
                        break
                plan_from[0] = q_now() if a.execute else np.array(tgt)
            loc = localize(r["boxes"][0])
            if loc is None:
                print("no depth on the object -> stop")
                break
            axis_xy, top, npts = loc
            bad = ik_finish.sane(axis_xy, top, npts, a.lying)
            if bad:
                print(f"measurement rejected: {bad} (object axis {np.round(axis_xy, 3).tolist()}, top {top:.3f}) -> stop")
                log(event="bad_measure", ep=ep, why=bad, axis_xy=axis_xy.tolist(), top=top, npts=npts)
                break
            if a.lateral:
                j1p = arm.T_base_j1[:3, 3]
                yw = math.atan2(axis_xy[1] - j1p[1], axis_xy[0] - j1p[0])
                axis_xy = axis_xy + a.lateral * np.array([-math.sin(yw), math.cos(yw)])
            if a.along:
                j1p = arm.T_base_j1[:3, 3]
                yw = math.atan2(axis_xy[1] - j1p[1], axis_xy[0] - j1p[0])
                axis_xy = axis_xy + a.along * np.array([math.cos(yw), math.sin(yw)])
            pl = plan(axis_xy, top, q_now())
            info = dict(ep=ep, box=r["boxes"][0], axis_xy=axis_xy.tolist(), top=top, npts=npts)
            if st.get("placed_at") is not None:  # calibration check: where the arm put it vs what we measure
                err = axis_xy - st["placed_at"]
                info["measured_minus_placed"] = err.tolist()
                print(f"  measured - put-down spot: {np.round(err * 100, 1).tolist()} cm (after --lateral)")
            print(f"object axis {np.round(axis_xy, 3).tolist()}  top {top:.3f} m  ({npts} pts)")
            if pl is None:
                print("no reachable grasp -> stop")
                log(event="no_plan", **info)
                break
            info.update(pitch_deg=math.degrees(pl["pitch"]), grasp=pl["grasp"].tolist(), pre=pl["pre"].tolist(),
                        q_grasp=pl["q_grasp"].tolist(), q_pre=pl["q_pre"].tolist())
            print(f"pitch {info['pitch_deg']:.0f} deg  grasp tip {np.round(pl['grasp'], 3).tolist()}  "
                  f"q_pre {np.round(pl['q_pre'], 3).tolist()}  q_grasp {np.round(pl['q_grasp'], 3).tolist()}")
            log(event="plan", **info)
            if not a.execute:
                bt = None if a.no_blend else blend_traj(pl, np.array(plan_from[0]))
                print("blend:", "none (fallback stop-and-go)" if bt is None else
                      f"T1 {bt[2]['T1']:.2f} s  T2 {bt[2]['T2']:.2f} s  peak {bt[2]['peak']:.2f} rad/s  "
                      f"{len(bt[0])} points")
                break

            if a.check:
                gripper(g_open, "open")
                if not move_joint(pl["q_pre"], "pre-grasp"):
                    break
                print(f"CHECK: at the pre-grasp pose ({a.pregrasp * 100:.0f} cm before the grasp). The fingers "
                      f"should point at the object's middle. Holding {a.check_hold:.0f} s ...")
                spin(1.0)
                (run / "check_view.jpg").write_bytes(st["img"])  # wrist view at the pre-grasp pose
                print(f"  wrist view saved: {run / 'check_view.jpg'}")
                spin(max(0.0, a.check_hold - 1.0))
                move_joint(start_pose, "back", vmax=0.6)
                break

            recover = rng.random() < a.recover_prob
            bag = rec_start(f"ep{ep:03d}_{cls}_auto")
            t0 = time.monotonic()
            gripper(g_open, "open")
            ok = True
            if recover:  # wrong pre-grasp first, then correct
                off = np.array([rng.uniform(-0.04, 0.04), rng.uniform(-0.04, 0.04), rng.uniform(0.0, 0.04)])
                q_bad = ik(pl["pre"] + off, pl["pitch"], pl["q_pre"])
                if q_bad is not None:
                    ok = move_joint(q_bad, "detour")
                    spin(0.3)
                info["recover_offset"] = off.tolist()
            bt = None if a.no_blend else blend_traj(pl, q_now())
            if bt is not None:
                info["blend"] = bt[2]
                ok = ok and send_traj(bt[0], bt[1], "reach")
                plan_from[0] = bt[0][-1]
            else:
                ok = ok and move_joint(pl["q_pre"], "pre-grasp")
                ok = ok and move_line(pl["pre"], pl["grasp"], pl["pitch"], "approach", a.approach_speed)
            got = gripper(g_close, "close") if ok else None
            holding = got is not None and a.gripper_dir * (got - a.gripper_closed) < -0.004
            lift_to = pl["grasp"] + np.array([0, 0, a.lift])
            if ok:
                move_line(pl["grasp"], lift_to, pl["pitch"], "lift", 0.08)
            info.update(recover=recover, holding=holding, ok=ok, dur=time.monotonic() - t0)
            st["diag"] = [] if a.diag_place else None
            rec_stop(bag, dict(info, command=a.command, cls=cls, success=holding, lying=a.lying,
                               gripper_after_close=got))
            log(event="episode", **info)
            results.append(holding)
            print(f"episode {ep + 1}: {'HOLDING' if holding else 'MISS'}  ({info['dur']:.1f} s)")
            if not holding:
                gripper(a.gripper_closed - a.gripper_dir * 0.005, "relax")
                move_joint(start_pose, "back", vmax=0.6)
                print("missed -> stop (check the object, then run again)")
                break

            # put it down somewhere new (2026-12-05 rework after the user saw the arm drag the can in toward the
            # body): straight up to --carry-height, across at that height, straight down. Same pitch as the
            # grasp (a different pitch would tilt the held object), spots only at real pick distances.
            j1 = arm.T_base_j1[:3, 3]
            pitch = pl["pitch"]
            # highest carry height the arm reaches here at this pitch (steep lying grasps reach less high)
            up = None
            for h in np.arange(a.carry_height, 0.099, -0.01):
                cand = pl["grasp"] + np.array([0, 0, max(a.lift, h - pl["grasp"][2])])
                prev, ok_line = plan_from[0], True
                for u in np.linspace(0, 1, 8)[1:]:
                    prev = ik(lift_to + (cand - lift_to) * u, pitch, prev)
                    if prev is None:
                        ok_line = False
                        break
                if ok_line:
                    up = cand
                    break
            if up is None or not move_line(lift_to, up, pitch, "carry up", 0.08):
                if put_back_here(pitch, pl["grasp"][2], "cannot lift to the carry height"):
                    continue
                break
            pp = None
            for _ in range(80):
                rr = rng.uniform(r_min, r_max)
                side = 1 if ep % 2 == 0 else -1  # alternate left / right so the data stays balanced
                yy = side * rng.uniform(0.05, yaw_max) if yaw_min < 0 < yaw_max else rng.uniform(yaw_min, yaw_max)
                g = np.array([*(j1[:2] + rr * np.array([math.cos(yy), math.sin(yy)])), pl["grasp"][2]])
                if a.place_near > 0:  # other objects around: put it down where it stood (known free floor)
                    ang = rng.uniform(0, 2 * math.pi)
                    g = pl["grasp"] + rng.uniform(0, a.place_near) * np.array([math.cos(ang), math.sin(ang), 0])
                if g[0] < a.place_min_x:  # keep clear of the robot body (user, 2026-12-05: left spots too close)
                    continue
                hi = g + (up - pl["grasp"])
                qh = ik(hi, pitch, plan_from[0])
                qg = ik(g + np.array([0, 0, a.place_drop]), pitch, qh) if qh is not None else None
                if qh is None or qg is None:
                    continue
                yaw = math.atan2(g[1] - j1[1], g[0] - j1[0])
                d = np.array([math.cos(pitch) * math.cos(yaw), math.cos(pitch) * math.sin(yaw), -math.sin(pitch)])
                pp = dict(grasp=g, pre=g - d * a.pregrasp, pitch=pitch, yaw=yaw, high=hi)
                break
            if pp is None:
                if put_back_here(pitch, pl["grasp"][2], "no reachable put-down spot"):
                    continue
                break
            # across in two predictable steps (user, 2026-12-05: moves after the pick looked risky):
            # (1) turn joint1 only - same height and reach, the object swings on a circle around the base;
            # (2) a level straight line at the carry height to above the spot
            q_up = q_now()
            dth = float(qh[0] - q_up[0])
            v = up[:2] - j1[:2]
            turned = np.array([*(j1[:2] + np.array([[math.cos(dth), -math.sin(dth)],
                                                     [math.sin(dth), math.cos(dth)]]) @ v), up[2]])
            q_turn = q_up.copy()
            q_turn[0] = qh[0]
            if not move_joint(q_turn, "turn", vmax=0.5):
                if put_back_here(pitch, pl["grasp"][2], "turn failed"):
                    continue
                break
            if not move_line(turned, pp["high"], pitch, "across", 0.06):
                if put_back_here(pitch, pl["grasp"][2], "level move failed"):
                    continue
                break
            place_above = pp["high"]
            if not move_line(place_above, pp["grasp"] + np.array([0, 0, a.place_drop]), pp["pitch"], "put down", 0.05):
                print("put down failed (object still held) -> stop here")
                break
            gripper(g_open, "release")
            # fingers are around the object: never close or swing away before the retreat has worked
            if not move_line(pp["grasp"], pp["pre"], pp["pitch"], "retreat", 0.10):
                plan_from[0] = q_now()
                if not move_line(pp["grasp"], pp["pre"], pp["pitch"], "retreat (slow)", 0.04):
                    print("retreat failed: fingers still around the object, gripper left open -> stop here")
                    break
            # straight up clear of the object before the joint move home (that move swings the wrist through
            # ~1.6 rad and knocked a just-placed can over, 2026-12-05)
            plan_from[0] = q_now()
            move_line(pp["pre"], pp["pre"] + np.array([0, 0, a.clear_up]), pp["pitch"], "clear up", 0.08)
            gripper(a.gripper_closed - a.gripper_dir * 0.005, "relax")
            nxt = start_pose + np.array([rng.uniform(-a.start_noise, a.start_noise) for _ in JOINTS])
            if a.start_follow:  # look near the put-down spot (default off: every episode starts like act_runner)
                nxt[0] = pp["yaw"] + rng.uniform(-a.start_yaw_spread, a.start_yaw_spread)
            nxt = clamp_check(nxt.tolist())[0]
            move_joint(nxt, "start")
            log(event="placed", ep=ep, at=pp["grasp"].tolist())
            if st.get("diag"):  # put-down and the way home, for checking only (not training data)
                dd = run / f"ep{ep:03d}_place_diag"
                dd.mkdir(exist_ok=True)
                for k, jpg in enumerate(st["diag"][::3]):
                    (dd / f"{k:04d}.jpg").write_bytes(jpg)
            st["diag"] = None
            st["placed_at"] = pp["grasp"][:2].copy()
    except KeyboardInterrupt:
        print("\ninterrupted")
    finally:
        lens.close()
        n_ok = sum(results)
        print(f"\nSUMMARY: {n_ok}/{len(results)} holding   run dir {run}")
        log(event="summary", ok=n_ok, n=len(results))
        rclpy.shutdown()


if __name__ == "__main__":
    main()

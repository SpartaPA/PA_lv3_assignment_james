#!/usr/bin/env python3
"""Scripted demonstrator on the real robot: Lens-0 box + wrist depth + URDF IK -> smooth pick, recorded on the PC.
(2026-12-04) Makes ACT training episodes without hand teaching. Default is a dry run (plan only, nothing moves).

  source /opt/ros/lyrical/setup.bash && source <ws>/install/setup.bash && source ~/act_pick_env/env.bash
  export ROS_DOMAIN_ID=27 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET ROS_STATIC_PEERS=<Pi IP> RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
  python3 auto_demo.py --command "캔을 집어"                       # dry run: locate + plan, print
  python3 auto_demo.py --command "캔을 집어" --check --execute      # go to the pre-grasp pose, hold, come back
  python3 auto_demo.py --command "캔을 집어" --episodes 20 --record --execute   # pick, record, put down elsewhere

One episode = start pose -> pre-grasp (joint-space minimum jerk) -> straight in to the grasp -> close -> lift.
The bag (PC side, same topics as pi_rec.py + the arm command topic) covers exactly that; convert it with
data_tools/bag_to_episode.py like the hand demos. Then the object is put down at a random spot in --place-region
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
    ap.add_argument("--place-region", default="0.20,0.30,-0.35,0.35",
                    help="r_min,r_max [m from joint1], yaw_min,yaw_max [rad] for the random put-down")
    ap.add_argument("--recover-prob", type=float, default=0.25)
    ap.add_argument("--gripper-closed", type=float, default=-0.0053)
    ap.add_argument("--gripper-open-sign", type=float, default=1.0)
    ap.add_argument("--open-span", type=float, default=0.024)
    ap.add_argument("--grip-speed", type=float, default=0.065)
    ap.add_argument("--wait-data", type=float, default=30.0)
    ap.add_argument("--seed", type=int, default=None)
    a = ap.parse_args()
    rng = random.Random(a.seed)
    cls = infer_class(a.command)
    if cls is None:
        sys.exit(f"no object class in {a.command!r}")
    g_open = a.gripper_closed + a.gripper_open_sign * a.open_span
    g_close = a.gripper_closed - a.gripper_open_sign * 0.004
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
    st = {"js": None, "img": None, "img_t": 0.0, "depth": None, "info": None, "events": []}

    def on_js(m):
        st["js"] = dict(zip(m.name, m.position))

    def on_img(m):
        st["img"], st["img_t"] = bytes(m.data), time.monotonic()
    node.create_subscription(JointState, "/joint_states", on_js, qos_profile_sensor_data)
    node.create_subscription(CompressedImage, "/camera/color/image_raw/compressed", on_img, qos_profile_sensor_data)
    node.create_subscription(Image, "/camera/aligned_depth_to_color/image_raw",
                             lambda m: st.__setitem__("depth", (m, time.monotonic())), qos_profile_sensor_data)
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
    while time.monotonic() < end and (st["js"] is None or st["img"] is None or st["depth"] is None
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
    if T_link_opt is None or st["js"] is None or st["img"] is None or st["depth"] is None:
        sys.exit("no joint_states / camera / aligned depth / camera TF")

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
        prev, pts, times = plan_from[0], [], []
        for k in range(1, n + 1):
            p = np.array(p_from) + (np.array(p_to) - np.array(p_from)) * min_jerk(k / n)
            q = ik(p, pitch, prev)
            if q is None:
                print(f"  {label}: no IK on the line at {np.round(p, 3)}")
                return False
            pts.append(q)
            times.append(T * k / n)
            prev = q
        plan_from[0] = pts[-1]
        return send_traj(pts, times, label)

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
            spin(dur + 0.3)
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
            if excess > 0:
                continue
            if best is None or np.sum(np.abs(q - near)) < np.sum(np.abs(best - near)):
                best = q
        return best

    def localize(box):
        """box (pixels) -> object axis point (x, y on the floor plane), top z, #points. base_footprint frame."""
        dm, _ = st["depth"]
        q = st["js"]
        K = st["info"].k
        d = np.frombuffer(dm.data, dtype=np.uint16).reshape(dm.height, dm.width).astype(float) / 1000.0
        T = robot.fk("base_footprint", "camera_link", q) @ T_link_opt
        x1, y1, x2, y2 = box
        w, h = x2 - x1, y2 - y1
        us = np.arange(int(x1 + 0.3 * w), int(x2 - 0.3 * w) + 1, 2)
        vs = np.arange(int(y1 + 0.05 * h), int(y2 - 0.05 * h) + 1, 2)
        U, V = np.meshgrid(us, vs)
        U, V = U.clip(0, dm.width - 1), V.clip(0, dm.height - 1)
        Z = d[V, U]
        ok = (Z > 0.1) & (Z < 1.5)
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
        return axis_xy, float(np.percentile(W[:, 2], 95)), len(W)

    def plan(axis_xy, top, near):
        """grasp/pre-grasp tip points and joints, preferred pitch first."""
        z = min(a.grasp_height, top - a.top_margin)
        j1 = arm.T_base_j1[:3, 3]
        yaw = math.atan2(axis_xy[1] - j1[1], axis_xy[0] - j1[0])
        pitches = sorted(range(0, 71, 5), key=lambda p: abs(p - a.pitch_pref))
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

    # --- recording ---
    def rec_start(name):
        if not (a.record and a.execute):
            return None
        out = run / name
        cmd = ["ros2", "bag", "record", "-o", str(out),
               "--qos-profile-overrides-path", str(HERE / "cfg" / "qos_best_effort.yaml"), "--topics", *BAG_TOPICS]
        p = subprocess.Popen(cmd, stdout=(run / f"{name}.log").open("w"), stderr=subprocess.STDOUT,
                             start_new_session=True)
        spin(1.5)  # discovery + pre-roll of the still start pose
        return p

    def rec_stop(p):
        if p is None:
            return
        spin(0.5)
        os.killpg(p.pid, signal.SIGINT)
        try:
            p.wait(timeout=15)
        except subprocess.TimeoutExpired:
            os.killpg(p.pid, signal.SIGKILL)

    plan_from = [q_now()]
    lens = Server([LENS_PY, "-B", str(HERE / "lens_server.py")], 300)
    print(f"class={cls}  run dir {run}")
    results = []
    try:
        for ep in range(a.episodes):
            plan_from[0] = q_now()
            print(f"\n=== episode {ep + 1}/{a.episodes}  start q {np.round(q_now(), 3).tolist()}")
            spin(0.5)
            t_img = time.monotonic()
            while (st["img_t"] < t_img or st["depth"][1] < t_img) and time.monotonic() - t_img < 3:
                rclpy.spin_once(node, timeout_sec=0.02)
            view = run / f"ep{ep:03d}_view.jpg"
            view.write_bytes(st["img"])
            r = lens.ask({"image": str(view), "command": a.command, "think": False})
            if r.get("decision") != "found":
                print(f"Lens-0: {r.get('decision')} -> stop")
                log(event="lens_fail", ep=ep, r=r)
                break
            loc = localize(r["boxes"][0])
            if loc is None:
                print("no depth on the object -> stop")
                break
            axis_xy, top, npts = loc
            pl = plan(axis_xy, top, q_now())
            info = dict(ep=ep, box=r["boxes"][0], axis_xy=axis_xy.tolist(), top=top, npts=npts)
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
            ok = ok and move_joint(pl["q_pre"], "pre-grasp")
            ok = ok and move_line(pl["pre"], pl["grasp"], pl["pitch"], "approach", a.approach_speed)
            got = gripper(g_close, "close") if ok else None
            holding = got is not None and a.gripper_open_sign * (got - a.gripper_closed) > 0.004
            lift_to = pl["grasp"] + np.array([0, 0, a.lift])
            if ok:
                move_line(pl["grasp"], lift_to, pl["pitch"], "lift", 0.08)
            rec_stop(bag)
            info.update(recover=recover, holding=holding, ok=ok, dur=time.monotonic() - t0)
            log(event="episode", **info)
            results.append(holding)
            print(f"episode {ep + 1}: {'HOLDING' if holding else 'MISS'}  ({info['dur']:.1f} s)")
            if bag is not None:
                (run / f"ep{ep:03d}_{cls}_auto" / "demo_meta.json").write_text(json.dumps(
                    dict(info, command=a.command, cls=cls, success=holding), ensure_ascii=False, default=float))
            if not holding:
                gripper(a.gripper_closed + a.gripper_open_sign * 0.005, "relax")
                move_joint(start_pose, "back", vmax=0.6)
                print("missed -> stop (check the object, then run again)")
                break

            # put it down somewhere new, then back to a randomised start pose
            j1 = arm.T_base_j1[:3, 3]
            for _ in range(50):
                rr, yy = rng.uniform(r_min, r_max), rng.uniform(yaw_min, yaw_max)
                xy = j1[:2] + rr * np.array([math.cos(yy), math.sin(yy)])
                pp = plan(xy, top, plan_from[0])
                if pp is not None:
                    break
            else:
                pp = pl
            place_above = pp["grasp"] + np.array([0, 0, a.lift])
            qa = ik(place_above, pp["pitch"], pp["q_grasp"])
            if qa is None or not move_joint(qa, "to place"):
                print("cannot reach a place pose -> stop")
                break
            move_line(place_above, pp["grasp"] + np.array([0, 0, 0.005]), pp["pitch"], "put down", 0.08)
            gripper(g_open, "release")
            move_line(pp["grasp"], pp["pre"], pp["pitch"], "retreat", 0.12)
            gripper(a.gripper_closed + a.gripper_open_sign * 0.005, "relax")
            nxt = clamp_check((start_pose + np.array([rng.uniform(-a.start_noise, a.start_noise)
                                                      for _ in JOINTS])).tolist())[0]
            move_joint(nxt, "start")
            log(event="placed", ep=ep, at=pp["grasp"].tolist())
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

#!/usr/bin/env python3
"""ACT training episodes from the Isaac sim: randomised scene -> scripted smooth pick -> episode folder.
(2026-12-04) Needs the sim running with the ACT data scene:
    sim/run.sh --no-mission --no-build --no-vlm --scenario act_data
then (ROS env, sim domain):
    export ROS_DOMAIN_ID=99 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
    python3 sim/act_data/collect.py --episodes 20 --classes can --postures standing        # pilot
    python3 sim/act_data/collect.py --episodes 300 --classes can,pet,carton --postures standing,lying

Each episode: scene reset (object / pose / floor / light, /sim/act_data/reset) -> arm to a jittered start pose,
gripper open (not recorded) -> RECORD: start pose still -> (optional detour) -> pre-grasp (joint min-jerk) ->
straight in -> hold -> stop -> close + lift -> success = the object really rose (ground truth).
Only successful episodes are kept, in the data_tools/bag_to_episode.py format (rgb/NNNNNN.png 320x240, data.npz
t/state/action/env_state, meta.json; action = next_state), so data_tools/episodes_to_lerobot.py converts them.
Joints are in the URDF frame (= papimon). Add the model-robot offset at conversion when mixing with the team data.
Output: ~/act_pick_data/sim/<run>/epNNNN_<class>_<posture>/ and <run>/log.jsonl
"""
import argparse
import json
import math
import os
import random
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools" / "act_pick"))
from demo_core import JOINTS, Planner, clamp_check  # noqa: E402
import act_runner  # noqa: E402  (demo_core.clamp_check 가 읽는 act_runner.LIMITS 를 URDF 로 바꾼다, main)

CLASSES = ["can", "pet", "carton"]
START_POSE = [-0.048, -1.172, 0.514, 0.99]
TASK = {"can": "캔을 집어", "pet": "페트병을 집어", "carton": "종이팩을 집어"}
# pool object -> (class, height along its own z [m], radius or (x, y) footprint) ; origin = bottom centre
ASSETS = {
    "cola_can": ("can", 0.134, 0.0265), "coke_0": ("can", 0.133, 0.0265), "coke_1": ("can", 0.133, 0.0265),
    "coke_2": ("can", 0.122, 0.0265), "coke_3": ("can", 0.111, 0.027), "coke_4": ("can", 0.105, 0.03),
    "coke_5": ("can", 0.070, 0.0265), "pokemon_bottle": ("pet", 0.170, 0.0265),
    "chocoemon": ("carton", 0.115, (0.048, 0.035)), "matchaemon": ("carton", 0.115, (0.048, 0.035)),
}
LYING_OK = {"cola_can", "coke_0", "coke_1", "coke_2", "pokemon_bottle", "chocoemon", "matchaemon"}


def urdf_joint_limits(xml):
    """URDF 문자열 → joint1~4 {이름: (lower, upper)}."""
    import xml.etree.ElementTree as ET
    lim = {}
    for j in ET.fromstring(xml).iter("joint"):
        el = j.find("limit")
        if j.get("name") in JOINTS and el is not None:
            lim[j.get("name")] = (float(el.get("lower")), float(el.get("upper")))
    missing = [n for n in JOINTS if n not in lim]
    if missing:
        sys.exit(f"robot_description has no limits for {missing}")
    return lim


def quat_wxyz(R):
    from scipy.spatial.transform import Rotation
    x, y, z, w = Rotation.from_matrix(R).as_quat()
    return [float(w), float(x), float(y), float(z)]


def rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


ROT_Y90 = np.array([[0, 0, 1.0], [0, 1, 0], [-1, 0, 0]])   # local z -> world x
ROT_X90 = np.array([[1.0, 0, 0], [0, 0, -1], [0, 1, 0]])   # local z -> world -y, local y -> world z


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--episodes", type=int, default=20, help="successful episodes to collect")
    ap.add_argument("--classes", default="can")
    ap.add_argument("--postures", default="standing", help="standing,lying")
    ap.add_argument("--out", default=os.path.expanduser("~/act_pick_data/sim"))
    ap.add_argument("--seed", type=int, default=None)
    # 12-07 Isaac 거리 시험 (sim/act_data/sweep_report.py, 앞면 = joint1 앞 0.169 m): 앞면 → 물체 중심 8 cm 미만은 시작 자세
    # 카메라에 안 보여 배치 안 됨, 8~11 cm 시연 성공 60~75 %, 누운 물체는 10~11 cm 만 배치됨 → 기본 0.265~0.285
    # (앞면 → 중심 약 9.6~11.6 cm). sim/run.sh --act 의 정렬 자리 (make_mission_params.py ACT_R 0.275 ± 0.01) 와 같은 폭
    ap.add_argument("--r-range", default="0.265,0.285", help="m from joint1 to the object centre (papimon real can: about 0.29)")
    ap.add_argument("--bearing", type=float, default=0.35, help="rad, +- around straight ahead")
    ap.add_argument("--lying-yaw", type=float, default=35.0, help="deg, lying axis spread around radial")
    ap.add_argument("--distractors", type=float, default=0.3, help="chance of 1 extra object in view")
    ap.add_argument("--start-noise", type=float, default=0.06)
    ap.add_argument("--vmax", type=float, default=0.55, help="rad/s peak (sim Gate arm.max_velocity 0.6)")
    ap.add_argument("--approach-speed", type=float, default=0.08)
    ap.add_argument("--recover-prob", type=float, default=0.25)
    ap.add_argument("--first-point", type=float, default=0.55, help="s (sim Gate arm.min_first_point_time 0.5)")
    ap.add_argument("--tip-advance", type=float, default=0.02,
                    help="m: standing grasp puts the tip this far past the object axis (finger pads on the axis)")
    ap.add_argument("--lying-down", type=float, default=0.0,
                    help="m: lying grasp puts the tip this far below the object centre (finger pads at or below its widest part)")
    ap.add_argument("--grip-open", type=float, default=0.019)
    ap.add_argument("--grip-close", type=float, default=-0.009)
    ap.add_argument("--eval-cmd", default="",
                    help="evaluate a policy instead of demonstrating: shell command run after each scene reset, "
                         "{cls} and {task} are filled in (e.g. act_runner.py --execute ...); success = object lifted 3 cm")
    ap.add_argument("--eval-timeout", type=float, default=200.0)
    ap.add_argument("--eval-scripted", action="store_true",
                    help="positive control: scripted approach to the grasp pose first, then --eval-cmd (e.g. runner --max-cycles 0)")
    ap.add_argument("--eval-aim", action="store_true",
                    help="stand-in for the Lens-0 aim of the real pipeline: turn joint1 to the target's bearing "
                         "(ground truth) before --eval-cmd (runner --no-aim)")
    ap.add_argument("--max-tries", type=int, default=0, help="stop after this many attempts (0 = 3x episodes)")
    a = ap.parse_args()
    rng = random.Random(a.seed)
    classes = a.classes.split(",")
    postures = a.postures.split(",")
    r_min, r_max = map(float, a.r_range.split(","))

    import cv2
    import rclpy
    import tf2_ros
    from control_msgs.action import FollowJointTrajectory
    from rcl_interfaces.srv import GetParameters
    from rclpy.action import ActionClient
    from rclpy.qos import qos_profile_sensor_data
    from scipy.spatial.transform import Rotation
    from sensor_msgs.msg import CameraInfo, Image, JointState
    from std_msgs.msg import Int32, String
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

    rclpy.init()
    node = rclpy.create_node("act_data_collect")
    st = {"js": None, "gt": None, "ready": -1, "info": None, "rec": False, "imgs": [], "joints": []}

    def stamp(m):
        return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9

    def on_js(m):
        d = dict(zip(m.name, m.position))
        if all(j in d for j in JOINTS):
            st["js"] = d
            if st["rec"]:
                st["joints"].append((stamp(m), [d[j] for j in JOINTS] + [d.get("gripper_left_joint", 0.0)]))

    def on_img(m):
        if st["rec"]:
            img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, -1)[..., :3]
            if m.encoding.lower().startswith("bgr"):
                img = img[..., ::-1]
            st["imgs"].append((stamp(m), cv2.resize(img, (320, 240), interpolation=cv2.INTER_LINEAR)))
        st["last_img"] = m

    node.create_subscription(JointState, "/joint_states", on_js, qos_profile_sensor_data)
    node.create_subscription(Image, "/camera/color/image_raw", on_img, qos_profile_sensor_data)
    node.create_subscription(CameraInfo, "/camera/color/camera_info", lambda m: st.__setitem__("info", m),
                             qos_profile_sensor_data)
    node.create_subscription(String, "/sim/ground_truth/object_poses", lambda m: st.__setitem__("gt", m.data), 10)
    from geometry_msgs.msg import PoseStamped
    node.create_subscription(PoseStamped, "/sim/ground_truth/base", lambda m: st.__setitem__("base", m.pose), 10)
    node.create_subscription(Int32, "/sim/act_data/ready", lambda m: st.__setitem__("ready", m.data), 10)
    reset_pub = node.create_publisher(String, "/sim/act_data/reset", 10)
    grip_pub = node.create_publisher(JointTrajectory, "/gripper_controller/joint_trajectory", 10)
    arm_ac = ActionClient(node, FollowJointTrajectory, "/safety/arm/follow_joint_trajectory")
    tf_buf = tf2_ros.Buffer()
    tf2_ros.TransformListener(tf_buf, node)

    def spin(sec):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.01)

    def q_now():
        return np.array([st["js"][j] for j in JOINTS])

    # robot model + camera optical frame (for the visibility test at the start pose)
    cli = node.create_client(GetParameters, "/robot_state_publisher/get_parameters")
    if not cli.wait_for_service(timeout_sec=30):
        sys.exit("robot_state_publisher not found (is the sim stack up? ROS_DOMAIN_ID=99?)")
    fut = cli.call_async(GetParameters.Request(names=["robot_description"]))
    rclpy.spin_until_future_complete(node, fut, timeout_sec=10)
    urdf = Path(os.environ.get("XDG_RUNTIME_DIR", "/tmp")) / "act_data_robot.urdf"
    urdf.write_text(fut.result().values[0].string_value)
    # 관절 한계: act_runner.LIMITS 는 실물 pa22 값 (joint2 하한 -2.95, joint3 -1.75) 이라 계획기 IK·clamp_check 가
    # 시뮬레이션 URDF (joint2 -2.15, joint3 -0.9425) 밖 자세를 고를 수 있다 (Gate 가 거부) → robot_description 의 URDF 한계로
    act_runner.LIMITS = urdf_joint_limits(fut.result().values[0].string_value)
    print(f"joint limits (URDF): {act_runner.LIMITS}")
    P = Planner(urdf)
    T_opt, end = None, time.monotonic() + 30
    while time.monotonic() < end and (T_opt is None or st["js"] is None or st["info"] is None
                                      or st.get("base") is None or st["gt"] is None):
        rclpy.spin_once(node, timeout_sec=0.05)
        try:
            tr = tf_buf.lookup_transform("camera_link", "camera_color_optical_frame", rclpy.time.Time())
            r, t = tr.transform.rotation, tr.transform.translation
            T_opt = np.eye(4)
            T_opt[:3, :3] = Rotation.from_quat([r.x, r.y, r.z, r.w]).as_matrix()
            T_opt[:3, 3] = [t.x, t.y, t.z]
        except Exception:
            pass
    if T_opt is None or st["js"] is None or st["info"] is None:
        sys.exit("no joint_states / camera_info / camera TF")
    if not arm_ac.wait_for_server(timeout_sec=10):
        sys.exit("Gate arm action not available")

    def visible(points, q, box=(30, 610, 30, 450)):
        """all world points project inside the image box (u0, u1, v0, v1) from joint pose q."""
        T = P.robot.fk("base_footprint", "camera_link", dict(zip(JOINTS, q))) @ T_opt
        K = st["info"].k
        Ti = np.linalg.inv(T)
        for p in points:
            c = Ti @ np.append(p, 1)
            if c[2] < 0.05:
                return False
            u, v = K[0] * c[0] / c[2] + K[2], K[4] * c[1] / c[2] + K[5]
            if not (box[0] < u < box[1] and box[2] < v < box[3]):
                return False
        return True

    # ---------------------------------------------------------------- commands
    def send(points, times, label):
        if times[0] < a.first_point:
            times = [t + a.first_point - times[0] for t in times]
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = JOINTS
        for q, t in zip(points, times):
            pt = JointTrajectoryPoint()
            pt.positions = [float(v) for v in q]
            pt.time_from_start.sec, pt.time_from_start.nanosec = int(t), int(round((t - int(t)) * 1e9))
            goal.trajectory.points.append(pt)
        f = arm_ac.send_goal_async(goal)
        rclpy.spin_until_future_complete(node, f, timeout_sec=5)
        gh = f.result()
        if gh is None or not gh.accepted:
            print(f"  {label}: Gate rejected")
            return False
        rf = gh.get_result_async()
        rclpy.spin_until_future_complete(node, rf, timeout_sec=times[-1] * 4 + 10)  # sim may be slower than real time
        res = rf.result()
        err = float(np.max(np.abs(q_now() - np.asarray(points[-1]))))
        if res is None or res.result.error_code != 0 or err > 0.06:
            print(f"  {label}: failed ({None if res is None else res.result.error_string}, {err:.3f} rad off)")
            return False
        return True

    def gripper(target, wait=1.2):
        now = st["js"].get("gripper_left_joint", 0.0)
        dur = max(0.4, abs(target - now) / 0.028)
        g = JointTrajectory()
        g.joint_names = ["gripper_left_joint"]
        pt = JointTrajectoryPoint()
        pt.positions = [float(target)]
        pt.time_from_start.sec, pt.time_from_start.nanosec = int(dur), int(round((dur - int(dur)) * 1e9))
        g.points = [pt]
        grip_pub.publish(g)
        spin(dur * 2 + wait)  # sim time can run slower than wall time

    def base_tf():
        """world <- base_footprint (rotation, translation) from the sim ground truth."""
        b = st["base"]
        Rb = Rotation.from_quat([b.orientation.x, b.orientation.y, b.orientation.z, b.orientation.w]).as_matrix()
        return Rb, np.array([b.position.x, b.position.y, b.position.z])

    def gt_pose(name):
        """object pose in the BASE frame: (origin position, rotation matrix)."""
        spin(0.3)
        p = json.loads(st["gt"])[name]
        Rb, tb = base_tf()
        Ro = Rotation.from_quat([p[4], p[5], p[6], p[3]]).as_matrix()
        return Rb.T @ (np.array(p[:3]) - tb), Rb.T @ Ro

    def to_world(pos, R):
        Rb, tb = base_tf()
        return list(Rb @ np.asarray(pos) + tb), quat_wxyz(Rb @ R)

    # ---------------------------------------------------------------- scene sampling
    def sample_scene():
        cls = rng.choice(classes)
        posture = rng.choice(postures)
        names = [n for n, v in ASSETS.items() if v[0] == cls and (posture == "standing" or n in LYING_OK)]
        name = rng.choice(names)
        _, h, size = ASSETS[name]
        for _ in range(200):
            r, b = rng.uniform(r_min, r_max), rng.uniform(-a.bearing, a.bearing)
            c_xy = P.j1[:2] + r * np.array([math.cos(b), math.sin(b)])
            if posture == "standing":
                R = rot_z(rng.uniform(-math.pi, math.pi))
                thick = h
                center = np.array([c_xy[0], c_xy[1], h / 2])
            elif cls == "carton":
                yaw = b + math.radians(rng.uniform(-a.lying_yaw, a.lying_yaw)) + math.pi / 2
                R = rot_z(yaw) @ ROT_X90
                thick = size[1]
                center = np.array([c_xy[0], c_xy[1], thick / 2])
            else:
                yaw = b + math.radians(rng.uniform(-a.lying_yaw, a.lying_yaw)) + rng.choice([0, math.pi])
                R = rot_z(yaw) @ ROT_Y90
                thick = 2 * size
                center = np.array([c_xy[0], c_xy[1], size])
            origin = center - R @ np.array([0, 0, h / 2])
            ends = [center + R @ np.array([0, 0, s * h / 2]) for s in (-1, 1)] + [center + np.array([0, 0, thick / 2])]
            if not visible(ends, np.array(START_POSE)) or not visible([center], np.array(START_POSE), (120, 520, 80, 360)):
                continue
            plan = plan_for(posture, center, h, np.array(START_POSE))
            if plan is None:
                continue
            wp, wq = to_world(origin + np.array([0, 0, 0.003]), R)
            poses = {name: wp + wq}
            if rng.random() < a.distractors:  # one other object, clear of the target and the arm line
                other = rng.choice([n for n in ASSETS if ASSETS[n][0] != cls])
                for _ in range(50):
                    rr, bb = rng.uniform(r_min - 0.02, r_max + 0.05), rng.uniform(-0.6, 0.6)
                    o_xy = P.j1[:2] + rr * np.array([math.cos(bb), math.sin(bb)])
                    if np.linalg.norm(o_xy - c_xy) > 0.12 and abs(bb - b) > 0.3:
                        wp, wq = to_world([o_xy[0], o_xy[1], 0.003], rot_z(rng.uniform(-3.1, 3.1)))
                        poses[other] = wp + wq
                        break
            return dict(cls=cls, posture=posture, name=name, h=h, poses=poses)
        return None

    def plan_for(posture, center, h, near):
        if posture == "standing":
            return P.side_grasp(center[:2], min(0.07, h - 0.03), near, tip_advance=a.tip_advance)
        return P.lying_grasp(np.asarray(center, float) - np.array([0, 0, a.lying_down]), near)

    # ---------------------------------------------------------------- episode writer (bag_to_episode format)
    def write_episode(folder, info):
        imgs, joints = st["imgs"], st["joints"]
        jt = np.array([t for t, _ in joints])
        jv = np.array([v for _, v in joints])
        sel, last = [], -1e9
        for t, img in imgs:  # 10 Hz by sim stamps
            if t - last >= 0.1 - 1e-3:
                sel.append((t, img))
                last = t
        frames = []
        for t, img in sel:
            if t + 0.1 > jt[-1] or t < jt[0]:
                continue
            s = np.array([np.interp(t, jt, jv[:, k]) for k in range(5)])
            nxt = np.array([np.interp(t + 0.1, jt, jv[:, k]) for k in range(5)])
            frames.append((t, img, s, nxt))
        if len(frames) < 10:
            return 0
        folder.mkdir(parents=True)
        (folder / "rgb").mkdir()
        for i, (_, img, _, _) in enumerate(frames):
            cv2.imwrite(str(folder / "rgb" / f"{i:06d}.png"), img[..., ::-1])
        t = np.array([f[0] - frames[0][0] for f in frames])
        state = np.array([f[2] for f in frames], dtype=np.float32)
        action = np.array([f[3] for f in frames], dtype=np.float32)
        env = np.zeros((len(frames), 7), dtype=np.float32)
        env[:, CLASSES.index(info["cls"])] = 1
        np.savez(folder / "data.npz", t=t, state=state, action=action, env_state=env)
        meta = {"source": "sim", "fps": 10, "target_class": info["cls"], "target_xyz_source": "none",
                "action": "next_state", "action_definition": "Joint state interpolated at image time + 1/fps",
                "num_frames": len(frames), "dropped_frames": 0, "drop_reasons": {}, "frame_gaps": [],
                "task": TASK[info["cls"]], "joint_frame": "urdf (papimon)", "sim": info}
        (folder / "meta.json").write_text(json.dumps(meta, ensure_ascii=False, indent=2, default=float) + "\n")
        return len(frames)

    # ---------------------------------------------------------------- main loop
    run = Path(a.out) / time.strftime("%Y%m%d_%H%M%S")
    run.mkdir(parents=True, exist_ok=True)
    logf = (run / "log.jsonl").open("w")
    print(f"run dir {run}")
    ok_n, tries, seq = 0, 0, 0
    stats = {}
    max_tries = a.max_tries or 3 * a.episodes
    try:
        while ok_n < a.episodes and tries < max_tries:
            tries += 1
            scene = sample_scene()
            if scene is None:
                print("no valid scene sample")
                continue
            key = f"{scene['cls']}_{scene['posture']}"
            # arm out of the way first (the reset may drop objects where the arm is)
            gripper(a.grip_open, wait=0.3)
            start = clamp_check((np.array(START_POSE) + np.array([rng.uniform(-a.start_noise, a.start_noise)
                                                                 for _ in JOINTS])).tolist())[0]
            if not send(*P.joint_move(q_now(), start, a.vmax), "to start"):
                continue
            seq += 1
            req = {"seq": seq, "poses": scene["poses"], "floor": rng.randrange(11), "dome": rng.uniform(200, 650),
                   "tint": [rng.uniform(0.85, 1.0), rng.uniform(0.85, 1.0), rng.uniform(0.8, 1.0)],
                   "sun": [rng.choice([0, rng.uniform(300, 1500)]), rng.uniform(25, 80), rng.uniform(-180, 180)]}
            reset_pub.publish(String(data=json.dumps(req)))
            end = time.monotonic() + 20
            while st["ready"] != seq and time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.05)
            if st["ready"] != seq:
                print("scene reset timeout")
                continue
            spin(0.5)
            pos0, R = gt_pose(scene["name"])
            center = pos0 + R @ np.array([0, 0, scene["h"] / 2])
            if scene["posture"] == "standing" and R[2, 2] < 0.9 or scene["posture"] == "lying" and abs(R[2, 2]) > 0.3:
                print("object fell over / stood up after reset -> skip")
                continue
            plan = plan_for(scene["posture"], center, scene["h"], q_now())
            if plan is None:
                print("no plan for the settled pose -> skip")
                continue
            if a.eval_cmd:  # policy evaluation: the policy drives the arm, we only judge the lift
                import shlex
                import subprocess
                cmd = a.eval_cmd.format(cls=scene["cls"], task=shlex.quote(TASK[scene["cls"]]))
                t0 = time.monotonic()
                if a.eval_aim and not a.eval_scripted:
                    q_a = q_now().copy()
                    q_a[0] = plan["q_pre"][0]  # demo grasp joint1 == target bearing (fit 1.00, 2026-12-05)
                    if not send(*P.joint_move(q_now(), q_a, a.vmax), "aim"):
                        continue
                if a.eval_scripted:
                    line = P.line_move(plan["pre"], plan["grasp"], plan["pitch"], a.approach_speed, plan["q_pre"], vmax=a.vmax)
                    if line is None:
                        print("no IK along the approach line -> skip")
                        continue
                    pts, times = P.chain(P.joint_move(q_now(), q_now(), a.vmax, tmin=0.6),
                                         P.joint_move(q_now(), plan["q_pre"], a.vmax), line,
                                         P.joint_move(line[0][-1], line[0][-1], a.vmax, tmin=0.6))
                    if not send(pts, times, "approach"):
                        continue
                try:
                    rc = subprocess.run(cmd, shell=True, timeout=a.eval_timeout,
                                        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL).returncode
                except subprocess.TimeoutExpired:
                    rc = "timeout"
                spin(3.0)  # let the lift finish before judging
                pos1, R1 = gt_pose(scene["name"])
                c1 = pos1 + R1 @ np.array([0, 0, scene["h"] / 2])  # centre: a knocked-over object goes down, not up
                success = c1[2] - center[2] > 0.03
                info = dict(scene, center=center.tolist(), r=P.radius(center[:2]), bearing=P.bearing(center[:2]),
                            lift_dz=float(c1[2] - center[2]), base_dz=float(pos1[2] - pos0[2]),
                            upright=float(R1[2, 2]), success=success, rc=rc, secs=time.monotonic() - t0)
                stats.setdefault(key, [0, 0])
                stats[key][1] += 1
                stats[key][0] += bool(success)
                ok_n += 1
                logf.write(json.dumps(dict(info, t=time.time()), default=float) + "\n")
                logf.flush()
                print(f"[eval {tries}] {key:16s} {scene['name']:14s} r {info['r']:.2f} "
                      f"{'OK' if success else 'MISS'} dz {info['lift_dz']:+.3f} rc {rc} {info['secs']:.0f}s")
                gripper(a.grip_open, wait=0.5)
                continue
            moves = [P.joint_move(q_now(), q_now(), a.vmax, tmin=0.6)]  # still start: the policy sees the scene first
            recover = rng.random() < a.recover_prob
            if recover:
                off = np.array([rng.uniform(-0.04, 0.04), rng.uniform(-0.04, 0.04), rng.uniform(0.0, 0.04)])
                qb = P.ik(plan["pre"] + off, plan["pitch"], plan["q_pre"])
                if qb is not None:
                    moves += [P.joint_move(q_now(), qb, a.vmax), P.joint_move(qb, plan["q_pre"], a.vmax)]
                else:
                    recover = False
            if not recover:
                moves.append(P.joint_move(q_now(), plan["q_pre"], a.vmax))
            line = P.line_move(plan["pre"], plan["grasp"], plan["pitch"], a.approach_speed, plan["q_pre"], vmax=a.vmax)
            if line is None:
                print("no IK along the approach line -> skip")
                continue
            moves += [line, P.joint_move(line[0][-1], line[0][-1], a.vmax, tmin=0.6)]  # hold at the grasp
            pts, times = P.chain(*moves, pause=0.25 if recover else 0.0)
            st["imgs"], st["joints"], st["rec"] = [], [], True
            moved = send(pts, times, "approach")
            st["rec"] = False
            if not moved:
                continue
            pos_g, _ = gt_pose(scene["name"])
            tip = P.robot.fk("base_footprint", "end_effector_link", dict(zip(JOINTS, q_now())))[:3, 3]
            print(f"  tip error {np.round(tip - plan['grasp'], 3).tolist()}  joint error "
                  f"{np.round(q_now() - plan['q_grasp'], 3).tolist()}  obj centre {np.round(center, 3).tolist()}")
            push = float(np.linalg.norm(pos_g[:2] - pos0[:2]))
            gripper(a.grip_close, wait=0.8)
            grip = st["js"].get("gripper_left_joint", 0.0)
            lift = P.line_move(plan["grasp"], plan["grasp"] + np.array([0, 0, 0.06]), plan["pitch"], 0.06, q_now(), vmax=a.vmax)
            if lift is not None:
                send(*lift, "lift")
            pos1, _ = gt_pose(scene["name"])
            success = pos1[2] - pos0[2] > 0.03
            info = dict(scene, center=center.tolist(), pitch_deg=math.degrees(plan["pitch"]), recover=recover,
                        r=P.radius(center[:2]), bearing=P.bearing(center[:2]), lift_dz=float(pos1[2] - pos0[2]),
                        success=success, floor=req["floor"], push=push, grip=grip)
            stats.setdefault(key, [0, 0])
            stats[key][1] += 1
            n = 0
            if success:
                stats[key][0] += 1
                n = write_episode(run / f"ep{ok_n:04d}_{key}", info)
                ok_n += 1 if n else 0
            logf.write(json.dumps(dict(info, frames=n, t=time.time()), default=float) + "\n")
            logf.flush()
            print(f"[{tries}] {key:16s} {scene['name']:14s} r {info['r']:.2f} pitch {info['pitch_deg']:.0f} "
                  f"{'OK' if success else 'MISS'} dz {info['lift_dz']:+.3f} push {push:.3f} grip {grip:+.4f}  frames {n}  ({ok_n}/{a.episodes})")
            gripper(a.grip_open, wait=0.5)  # drop it
    except KeyboardInterrupt:
        print("interrupted")
    finally:
        print("\nper condition (success / tries):", {k: f"{v[0]}/{v[1]}" for k, v in stats.items()})
        print(f"saved {ok_n} episodes in {run}")
        rclpy.shutdown()


if __name__ == "__main__":
    main()

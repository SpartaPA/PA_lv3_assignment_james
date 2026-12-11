#!/usr/bin/env python3
"""Natural-language pick: Lens-0 finds the named object -> (pan toward it) -> ACT approaches -> gripper closes.
(2026-12-03) Default is a dry run (nothing is sent to the robot).

  source /opt/ros/lyrical/setup.bash && source <team ws>/install/setup.bash
  export ROS_DOMAIN_ID=22 ROS_STATIC_PEERS=<Pi IP>
  python3 act_runner.py --command "캔을 집어" --ckpt <pretrained_model> --gripper-closed 0.105            # dry run
  python3 act_runner.py --command "캔을 집어" --ckpt <pretrained_model> --gripper-closed 0.105 --execute  # moves

Processes: this ROS node (system python) + lens_server.py (Lens-0 venv) + act_server.py (act_test venv).
Arm commands go through the Safety Gate topic /arm_controller/joint_trajectory (bringup with the
no-collision Gate config, because the demos start from the folded rest pose).
Loop: newest wrist jpeg + joint_states -> ACT chunk (20 x joint1..4) -> first --exec-steps points sent as one
trajectory (slowed by --speed, every segment <= --vmax) -> wait -> repeat, until the chunk barely moves
(--converge-tol, twice) or --max-cycles. Then gripper close (closed + 0.004) and optional lift.
"""
import argparse
import os
import base64
import json
import math
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ACT_PY = os.environ.get("ACT_PY", os.path.expanduser("~/waffle_ex/act_test/.venv/bin/python"))
LENS_ROOT = Path(os.environ.get("LENS_ROOT", os.path.expanduser("~/waffle_ex/lens0_test")))
LENS_PY = os.environ.get("LENS_PY", str(LENS_ROOT / ".venv" / "bin" / "python"))
RUNS_DIR = Path(os.environ.get("ACT_RUNS", str(HERE / "act_runs")))
JOINTS = ["joint1", "joint2", "joint3", "joint4"]
# Robot URDF limits used on this robot (2026-12-03): joint1 +-90 deg, joint2 lower -2.95; Gate margin 0.05
LIMITS = {"joint1": (-1.5708, 1.5708), "joint2": (-2.95, 1.5708),
          "joint3": (-1.75, 1.3823), "joint4": (-1.30, 2.0420)}
MARGIN = 0.05
CLASSES = ["can", "pet", "carton"]
# Carry pose (joint1~4 as read on this robot): half-folded, camera ahead. Same as replay_episode OBSERVE_POSE;
# reached with a can held on 2026-12-03 (replay --reverse). Verified on the robot, not computed from the URDF.
CARRY_POSE = [0.774, -1.96, -0.25, 0.918]
KEYWORDS = {"can": ["캔", "can", "콜라", "음료캔"], "pet": ["페트", "병", "bottle", "pet"],
            "carton": ["종이팩", "우유팩", "팩", "carton", "milk"]}


def infer_class(command):
    c = command.lower()
    for cls in ["carton", "pet", "can"]:  # check longer/specific words first
        if any(k in c for k in KEYWORDS[cls]):
            return cls
    return None


def env_vector(cls):
    v = [0.0] * 7
    v[CLASSES.index(cls)] = 1.0  # one-hot + xyz 0 + valid 0 (same as the training episodes)
    return v


def train_frame_point(T_base_parent, t_joint, xyz, dpitch):
    """카메라 pitch 를 dpitch (rad) 바꾼 URDF 로 계산했을 위치 (env_3d 학습 조건 맞춤).

    camera_joint rpy = Rz·Ry(pitch)·Rx 라 pitch 만 바꾸면 부모 (wrist_bracket) 좌표에서 joint 원점 둘레 Ry(dpitch).
    깊이로 잰 점 = 같은 카메라 좌표 점 → 부모 좌표에서 joint 원점을 중심으로 돌린 점.
    """
    if dpitch == 0.0:
        return [float(v) for v in xyz]
    p = (np.linalg.inv(T_base_parent) @ np.r_[np.asarray(xyz, float), 1.0])[:3]
    c, s = math.cos(dpitch), math.sin(dpitch)
    Ry = np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])
    t = np.asarray(t_joint, float)
    return (T_base_parent @ np.r_[Ry @ (p - t) + t, 1.0])[:3].tolist()


class Server:
    """JSON-lines subprocess client (same idea as aim_node.LensClient)."""

    def __init__(self, cmd, ready_timeout):
        self.p = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, bufsize=1)
        line = self.p.stdout.readline()
        while line and not line.lstrip().startswith("{"):
            line = self.p.stdout.readline()
        if not line:
            raise RuntimeError(f"server died: {' '.join(cmd[:3])}")
        self.ready = json.loads(line)

    def ask(self, req):
        self.p.stdin.write(json.dumps(req) + "\n")
        self.p.stdin.flush()
        line = self.p.stdout.readline()
        while line and not line.lstrip().startswith("{"):
            line = self.p.stdout.readline()
        if not line:
            raise RuntimeError("server closed")
        return json.loads(line)

    def close(self):
        if self.p.poll() is None:
            self.p.terminate()
            try:
                self.p.wait(timeout=5)
            except subprocess.TimeoutExpired:
                self.p.kill()


def clamp_check(q):
    """Clip into limits-margin; return (clipped, worst excess rad)."""
    out, worst = [], 0.0
    for name, v in zip(JOINTS, q):
        lo, hi = LIMITS[name][0] + MARGIN, LIMITS[name][1] - MARGIN
        worst = max(worst, lo - v, v - hi, 0.0)
        out.append(min(max(v, lo), hi))
    return out, worst


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--command", required=True, help='e.g. "캔을 집어"')
    ap.add_argument("--class", dest="cls", choices=CLASSES, help="override the class guessed from --command")
    ap.add_argument("--ckpt", default=os.environ.get("ACT_CKPT"), required=not os.environ.get("ACT_CKPT"),
                    help=".../pretrained_model (default: $ACT_CKPT)")
    ap.add_argument("--execute", action="store_true")
    ap.add_argument("--gripper-closed", type=float, help="gripper value closed by hand this session")
    ap.add_argument("--open-span", type=float, default=0.026)
    ap.add_argument("--no-aim", action="store_true", help="skip turning joint1 toward the Lens-0 target first")
    ap.add_argument("--no-lens", action="store_true", help="skip Lens-0 (ACT only)")
    ap.add_argument("--exec-steps", type=int, default=10, help="chunk points executed per cycle (10 Hz)")
    ap.add_argument("--speed", type=float, default=0.5)
    ap.add_argument("--vmax", type=float, default=0.4)
    ap.add_argument("--near-reach", type=float, default=0.0,
                    help="rad: chunk mode, once the chunk end is this close (max joint), play the chunk slower "
                         "(--near-speed, --near-vmax, --near-exec-steps): the policy swings in fast and knocks the "
                         "object over in the last approach (2026-12-05 sim truth log); 0 = off")
    ap.add_argument("--near-speed", type=float, default=0.25)
    ap.add_argument("--near-vmax", type=float, default=0.12)
    ap.add_argument("--near-exec-steps", type=int, default=5)
    ap.add_argument("--final-approach", type=float, default=0.0,
                    help="m: chunk mode, once the chunk end is within --fa-reach, take the chunk end as the grasp "
                         "pose and finish like the demos: joint move to this far back along the tool, straight line "
                         "in at --approach-speed, close. 0 = off (policy all the way)")
    ap.add_argument("--fa-reach", type=float, default=0.9)
    ap.add_argument("--approach-speed", type=float, default=0.04, help="m/s for --final-approach")
    ap.add_argument("--ik-finish", action="store_true",
                    help="measure the object (Lens-0 box + wrist depth) after the aim; ACT drives until the tip is "
                         "within --ik-switch of the measured pre-grasp (or ACT arrives/stalls), then one smooth "
                         "computed move through the pre-grasp to the measured grasp (ik_finish.py)")
    ap.add_argument("--ik-switch", type=float, default=0.08, help="m: tip-to-pre-grasp distance that hands over")
    ap.add_argument("--finish-speed", type=float, default=0.08, help="m/s entering the straight in")
    ap.add_argument("--finish-vmax", type=float, default=0.9, help="rad/s: peak joint speed of the IK finish")
    ap.add_argument("--finish-pregrasp", type=float, default=0.07)
    ap.add_argument("--finish-lateral", type=float, default=0.015,
                    help="m: shift the measured grasp sideways, + = to the robot's left (seen from the robot)")
    ap.add_argument("--finish-radius", type=float, default=0.033,
                    help="m: front surface -> object centre (can/PET 0.033, 190 ml carton about 0.022)")
    ap.add_argument("--finish-pitch", type=float, default=30.0)
    ap.add_argument("--finish-height", type=float, default=0.07, help="m: grasp height (standing)")
    ap.add_argument("--record-episode", nargs="?", const=os.path.expanduser("~/act_pick_data/real_hybrid"),
                    default=None, metavar="DIR",
                    help="save each executed pick (after the measurement: open, ACT, IK finish, close, lift) as a "
                         "training episode in bag_to_episode format under DIR (episode_writer.py)")
    ap.add_argument("--lying", action="store_true", help="object on its side, long axis toward the robot")
    ap.add_argument("--depth-stop", type=float, default=0.0,
                    help="mm: stream mode, stop and close once the wrist depth in the window between the fingers "
                         "(--depth-win) says the object is this close (10th percentile), or once that window, valid "
                         "before, goes mostly invalid (closer than the D435 minimum range); 0 = off")
    ap.add_argument("--depth-observe", action="store_true", help="only log the depth window (calibration run)")
    ap.add_argument("--depth-win", default="0.35,0.65,0.30,0.75", help="x0,x1,y0,y1 fractions of the image")
    ap.add_argument("--depth-invalid", type=float, default=0.25,
                    help="valid fraction in the window below which an object seen before counts as 'too close'")
    ap.add_argument("--max-cycles", type=int, default=25)
    ap.add_argument("--converge-tol", type=float, default=0.08,
                    help="rad: chunk end vs now, twice in a row (2026-12-04 real run plateaued at 0.04-0.07)")
    ap.add_argument("--stall-tol", type=float, default=0.02,
                    help="rad: arm moved less than this between cycles, twice in a row -> arrived")
    ap.add_argument("--max-excess", type=float, default=0.15, help="stop if ACT asks this far past a limit")
    ap.add_argument("--lift", type=float, default=0.0, help="after closing, joint2 -= this (rad) to lift; 0 = off")
    ap.add_argument("--lift-z", type=float, default=0.0,
                    help="m: after closing, lift the tip straight up this far, pitch kept (IK on the URDF from "
                         "robot_state_publisher, like the sim demo collector); 0 = off. Falls back to --lift if no IK")
    ap.add_argument("--lift-speed", type=float, default=0.06, help="m/s for --lift-z")
    ap.add_argument("--return-to", choices=["carry", "start", "none"], default="carry",
                    help="after closing: back along the path the arm took. carry = stop before the folded region "
                         "and finish at the carry/observation pose (holding the object); start = all the way back")
    ap.add_argument("--joint-offset", default=os.environ.get("ACT_JOINT_OFFSET", "0,0,0,0"),
                    help="joint1~4 (rad) added to this robot's reading to get the model robot's reading "
                         "(model robot's ㄱ-pose reading minus this robot's). Robot whose zero matches the URDF "
                         "(e.g. papimon, checked 2026-12-04): 0.822,-0.788,-0.764,-0.072. "
                         "ACT state/chunk, CARRY_POSE and the folded-region test are in the model robot's frame")
    # 그리퍼 방향·한계: 팀 PR #62(pa05) 와 같은 이름·뜻 (2026-12-07 통합)
    ap.add_argument("--gripper-dir", type=int, choices=[1, -1], default=None,
                    help="+1: closing increases the gripper value (model robot, pa05), "
                         "-1: closing decreases it (standard OMX; papimon checked 2026-12-04)")
    ap.add_argument("--gripper-open-sign", type=int, choices=[-1, 1], default=None,
                    help="old name, = -gripper-dir (kept so 12-04~05 commands still work)")
    ap.add_argument("--gripper-limits", default="",
                    help="lo,hi: clamp gripper targets into these (URDF limits, e.g. -0.015,0.020); empty = no clamp")
    ap.add_argument("--wait-data", type=float, default=8.0,
                    help="seconds to wait for the first camera frame + joint_states (Wi-Fi discovery can take longer)")
    ap.add_argument("--calm-cycles", type=int, default=2,
                    help="cycles in a row under --converge-tol / --stall-tol before closing (1 = faster)")
    ap.add_argument("--grip-min-time", type=float, default=1.5, help="s: shortest gripper move")
    ap.add_argument("--grip-speed", type=float, default=0.025, help="m/s gripper move speed (Gate limit 0.03)")
    ap.add_argument("--grip-settle", type=float, default=0.8, help="s: wait after a gripper move before reading it")
    ap.add_argument("--no-beep", action="store_true",
                    help="no OpenCR buzzer at the end of each pick (/recycle/buzzer: 1 holding, 3 otherwise)")
    ap.add_argument("--trials", type=int, default=1,
                    help="attempts in a row with the same ACT/Lens servers (no restart between attempts)")
    ap.add_argument("--place-back", action="store_true",
                    help="after HOLDING: lower to the grasp pose, open, go back to the carry pose (for --trials)")
    ap.add_argument("--stream", action="store_true",
                    help="approach without stopping: ACT every --stream-period, one small step at a time through the "
                         "Gate stream mode (Gate needs stream.enabled + allow_hardware, cfg/safety_gate_stream.yaml)")
    ap.add_argument("--stream-period", type=float, default=0.15, help="s between stream steps (Gate min_period 0.1)")
    ap.add_argument("--stream-step", type=float, default=0.08, help="rad: largest step per stream command (Gate 0.1)")
    ap.add_argument("--stream-min-dur", type=float, default=0.2,
                    help="s: shortest stream step (Gate stream.min_first_point_time, 0.1 in cfg/safety_gate_stream.yaml)")
    ap.add_argument("--return-direct", action="store_true",
                    help="after grasping go straight (one joint-space segment) to the carry/start pose instead of "
                         "retracing the visited poses")
    ap.add_argument("--stream-traj", type=float, default=0.0,
                    help="s: >0 sends this much of the (ensembled) chunk as one multi-point trajectory each stream "
                         "step, so the arm never stops between points (Gate stream.max_points >= this*10+1)")
    ap.add_argument("--traj-lead", type=float, default=0.1,
                    help="s: --stream-traj point k aims at the chunk this far past its own time (actuation lag)")
    ap.add_argument("--lookahead", type=float, default=0.3, help="s: aim the step at the chunk point this far ahead")
    ap.add_argument("--ensemble", type=int, default=4, help="average the target over the last N chunks (1 = off)")
    ap.add_argument("--stream-calm", type=float, default=0.45,
                    help="s: chunk end within --converge-tol of now for this long -> arrived")
    ap.add_argument("--stream-max-time", type=float, default=40.0, help="s: give up the approach after this")
    ap.add_argument("--return-min-dt", type=float, default=0.3, help="s: shortest gap between poses on the way back")
    ap.add_argument("--chunk-ensemble", type=int, default=1,
                    help="chunk mode: average each sent point over the last N chunks that cover it (ACT temporal "
                         "ensemble, newer chunks weigh exp(-0.01*age) less like the ACT paper); 1 = off")
    ap.add_argument("--wait-scale", type=float, default=1.0,
                    help="multiply the wait after each trajectory (Isaac runs slower than real time: about 2.5)")
    ap.add_argument("--think", action=argparse.BooleanOptionalAction, default=True)
    ap.add_argument("--zero-gripper-state", action=argparse.BooleanOptionalAction, default=True,
                    help="send 0 as the gripper input (must match training; recycle_v2 = on)")
    a = ap.parse_args()
    if a.gripper_dir is not None and a.gripper_open_sign is not None and a.gripper_dir != -a.gripper_open_sign:
        ap.error("--gripper-dir and --gripper-open-sign disagree (open-sign = -dir)")
    if a.gripper_dir is None:
        a.gripper_dir = -a.gripper_open_sign if a.gripper_open_sign is not None else 1
    grip_lo, grip_hi = -math.inf, math.inf
    if a.gripper_limits:
        try:
            grip_lo, grip_hi = (float(v) for v in a.gripper_limits.split(","))
        except ValueError:
            ap.error("--gripper-limits needs lo,hi, e.g. -0.015,0.020")

    cls = a.cls or infer_class(a.command)
    if cls is None:
        ap.error("could not tell can/pet/carton from --command; add --class")
    if a.execute and a.gripper_closed is None:
        ap.error("--execute needs --gripper-closed (read it with the gripper closed by hand)")
    off = np.array([float(v) for v in a.joint_offset.split(",")])
    if off.shape != (4,):
        ap.error("--joint-offset needs 4 values: joint1,joint2,joint3,joint4")
    carry_pose = (np.array(CARRY_POSE) - off).tolist()  # CARRY_POSE is in the model robot's frame
    if np.any(off):
        print(f"joint offset (model robot - this robot): {off.tolist()}  carry pose here: "
              f"{np.round(carry_pose, 3).tolist()}")

    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CompressedImage, JointState, CameraInfo
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
    try:
        from recycle_interfaces.msg import SafetyEvent
    except ImportError:
        SafetyEvent = None

    cur = {"run": None, "logf": None}

    def new_run():
        if cur["logf"] is not None:
            cur["logf"].close()
        run = RUNS_DIR / time.strftime("%Y%m%d_%H%M%S")
        while run.exists():  # two trials within one second
            time.sleep(0.2)
            run = RUNS_DIR / time.strftime("%Y%m%d_%H%M%S")
        run.mkdir(parents=True)
        cur["run"], cur["logf"] = run, (run / "log.jsonl").open("w")
        return run

    def log(**kw):
        kw["t"] = time.time()
        if st.get("gt"):  # sim only: true object poses, to see when an object tips over
            kw["gt"] = st["gt"]
        cur["logf"].write(json.dumps(kw, ensure_ascii=False) + "\n")
        cur["logf"].flush()

    rclpy.init()
    node = rclpy.create_node("act_runner")
    st = {"js": None, "img": None, "img_t": 0.0, "img_stamp": 0.0, "depth_stamp": 0.0, "info": None,
          "events": [], "dsub": None}
    from std_msgs.msg import String
    node.create_subscription(String, "/sim/ground_truth/object_poses", lambda m: st.__setitem__("gt", m.data), 10)
    if a.depth_stop > 0:
        node.create_subscription(CompressedImage, "/camera/aligned_depth_to_color/image_raw/compressedDepth",
                                 lambda m: st.__setitem__("depth", (bytes(m.data), time.monotonic())),
                                 qos_profile_sensor_data)

    def depth_window():
        """(valid fraction, 10th percentile mm) in --depth-win of the newest depth frame, or None."""
        if st.get("depth") is None:
            return None
        import cv2
        raw = st["depth"][0]
        i = raw.find(b"\x89PNG")
        d = cv2.imdecode(np.frombuffer(raw[i:], np.uint8), cv2.IMREAD_UNCHANGED)
        if d is None:
            return None
        h, w = d.shape[:2]
        x0, x1, y0, y1 = (float(v) for v in a.depth_win.split(","))
        win = d[int(y0 * h):int(y1 * h), int(x0 * w):int(x1 * w)]
        v = win[win > 0]
        return float(v.size) / win.size, (float(np.percentile(v, 10)) if v.size > 50 else None)
    def on_js(m):
        st["js"] = dict(zip(m.name, m.position))
        rec = st.get("rec")
        if rec is not None and all(j in st["js"] for j in JOINTS + ["gripper_left_joint"]):
            rec["js"][m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec] = [
                st["js"][j] for j in JOINTS + ["gripper_left_joint"]]
    node.create_subscription(JointState, "/joint_states", on_js, qos_profile_sensor_data)

    def on_img(m):
        st["img"], st["img_t"] = bytes(m.data), time.monotonic()
        st["img_stamp"] = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if st.get("rec") is not None:
            st["rec"]["img"][m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec] = st["img"]
    node.create_subscription(CompressedImage, "/camera/color/image_raw/compressed", on_img, qos_profile_sensor_data)
    node.create_subscription(CameraInfo, "/camera/color/camera_info",
                             lambda m: st.__setitem__("info", m), qos_profile_sensor_data)
    if SafetyEvent is not None:
        node.create_subscription(SafetyEvent, "/safety/events",
                                 lambda m: st["events"].append((m.channel, m.verdict, m.reason)), 50)
    arm_pub = node.create_publisher(JointTrajectory, "/arm_controller/joint_trajectory", 10) if a.execute else None
    grip_pub = node.create_publisher(JointTrajectory, "/gripper_controller/joint_trajectory", 10) if a.execute else None
    # 집기 결과 부저 (2026-12-07): 실물 하드웨어 플러그인이 OpenCR 소리로 울림. 1 = 올라감(잡음), 3 = ERROR(그 밖)
    from std_msgs.msg import UInt8
    buzz_pub = node.create_publisher(UInt8, "/recycle/buzzer", 10) if a.execute and not a.no_beep else None

    def beep(ok):
        if buzz_pub is not None:
            buzz_pub.publish(UInt8(data=1 if ok else 3))

    def spin(sec):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.02)

    def fresh_frame(after, timeout=6.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.02)
            if st["img"] is not None and st["img_t"] > after and st["js"] is not None:
                return st["img"], dict(st["js"])
        return None, None

    def q_now():
        return [st["js"][j] for j in JOINTS]

    def send_arm(points, dts, label):
        """points: list of 4-joint targets; dts: seconds between consecutive points (first from now)."""
        msg = JointTrajectory()
        msg.joint_names = JOINTS
        t = 0.0
        for q, dt in zip(points, dts):
            t += dt
            pt = JointTrajectoryPoint()
            pt.positions = [float(v) for v in q]
            pt.time_from_start.sec, pt.time_from_start.nanosec = int(t), int(round((t - int(t)) * 1e9))
            msg.points.append(pt)
        n0 = len(st["events"])
        if arm_pub is not None:
            arm_pub.publish(msg)
        return t, n0

    def gate_verdict(n0, wait=1.5):
        end = time.monotonic() + wait
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.02)
            for ch, verdict, reason in st["events"][n0:]:
                if ch == "arm":
                    return verdict, reason
        return None, None

    def gripper(target, label):
        now = st["js"].get("gripper_left_joint")
        target = min(max(target, grip_lo), grip_hi)  # 한계 밖 목표는 Gate 가 거부하므로 안쪽으로
        dur = max(a.grip_min_time, abs(target - now) / a.grip_speed)
        g = JointTrajectory()
        g.joint_names = ["gripper_left_joint"]
        pt = JointTrajectoryPoint()
        pt.positions = [float(target)]
        pt.time_from_start.sec, pt.time_from_start.nanosec = int(dur), int(round((dur - int(dur)) * 1e9))
        g.points = [pt]
        if grip_pub is not None:
            grip_pub.publish(g)
        print(f"GRIPPER {label}: {now:.4f} -> {target:.4f}")
        spin(dur * a.wait_scale + a.grip_settle)  # sim slower than real time (--wait-scale)
        got = st["js"].get("gripper_left_joint")
        log(event="gripper", label=label, target=target, after=got)
        return got

    srv = {"act": None, "lens": None}
    kin = {}

    def send_timed(points, times, label):
        """(points, times from start) like the demo collector; the first point >= 0.5 s (Gate topic rule)."""
        if times[0] < 0.5:
            times = [t + 0.5 - times[0] for t in times]
        dts = [times[0]] + [times[i] - times[i - 1] for i in range(1, len(times))]
        return send_arm([clamp_check(list(map(float, q)))[0] for q in points], dts, label)

    def planner():
        if "P" not in kin:
            from rcl_interfaces.srv import GetParameters
            cli = node.create_client(GetParameters, "/robot_state_publisher/get_parameters")
            if not cli.wait_for_service(timeout_sec=5):
                raise RuntimeError("robot_state_publisher not found")
            fut = cli.call_async(GetParameters.Request(names=["robot_description"]))
            rclpy.spin_until_future_complete(node, fut, timeout_sec=5)
            urdf = RUNS_DIR / "robot_kin.urdf"
            urdf.write_text(fut.result().values[0].string_value)
            from demo_core import Planner
            kin["P"] = Planner(urdf)
        return kin["P"]

    def tip_pose(P, q):
        """tip position, pitch (down from horizontal), yaw of the tool x axis."""
        T = P.arm.robot.fk(P.arm.base, P.arm.tip, dict(zip(JOINTS, q)))
        tool = T[:3, 0]
        return T[:3, 3], math.atan2(-tool[2], math.hypot(tool[0], tool[1])), math.atan2(tool[1], tool[0])

    def measure_view(timeout=8.0):
        """a colour frame captured >= 1 s after the newest one now (camera clock: the Wi-Fi link delays
        frames), then one depth frame captured after it. Depth is subscribed only here: a continuous depth
        stream starves the colour stream on this link (2026-12-05). -> (jpeg, depth m) or (None, None)."""
        spin(0.05)
        need = st["img_stamp"] + 1.0
        end = time.monotonic() + timeout
        while time.monotonic() < end and st["img_stamp"] < need:
            rclpy.spin_once(node, timeout_sec=0.02)
        if st["img_stamp"] < need:
            return None, None
        img, need = st["img"], st["img_stamp"] - 0.1

        def on_d(m):
            st["draw"], st["depth_stamp"] = bytes(m.data), m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        sub = node.create_subscription(CompressedImage, "/camera/aligned_depth_to_color/image_raw/compressedDepth",
                                       on_d, qos_profile_sensor_data)
        end = time.monotonic() + timeout
        while time.monotonic() < end and st["depth_stamp"] < need:
            rclpy.spin_once(node, timeout_sec=0.02)
        node.destroy_subscription(sub)
        if st["depth_stamp"] < need:
            return None, None
        import ik_finish
        return img, ik_finish.decode_depth(st["draw"])

    def cam_opt_tf():
        if "T_link_opt" not in kin:
            import tf2_ros
            from scipy.spatial.transform import Rotation
            buf = tf2_ros.Buffer()
            kin["tfl"] = tf2_ros.TransformListener(buf, node)
            end = time.monotonic() + 5.0
            while time.monotonic() < end and "T_link_opt" not in kin:
                rclpy.spin_once(node, timeout_sec=0.05)
                try:
                    tr = buf.lookup_transform("camera_link", "camera_color_optical_frame", rclpy.time.Time())
                except Exception:
                    continue
                r, t = tr.transform.rotation, tr.transform.translation
                T = np.eye(4)
                T[:3, :3] = Rotation.from_quat([r.x, r.y, r.z, r.w]).as_matrix()
                T[:3, 3] = [t.x, t.y, t.z]
                kin["T_link_opt"] = T
        return kin.get("T_link_opt")

    def measure_object(run):
        """after the aim: fresh view -> Lens-0 box -> depth -> grasp plan (dict) or None."""
        import ik_finish
        img, d = measure_view()
        if img is None:
            print("MEASURE: no fresh colour/depth frame")
            return None
        jpg = run / "measure_view.jpg"
        jpg.write_bytes(img)
        r = srv["lens"].ask({"image": str(jpg), "command": a.command, "think": False})
        if r.get("decision") != "found":
            print(f"MEASURE: Lens-0 {r.get('decision')}")
            return None
        T_lo = cam_opt_tf()
        if T_lo is None:
            print("MEASURE: no camera_link -> camera_color_optical_frame TF")
            return None
        P = planner()
        q = np.array(q_now(), float)
        T = P.robot.fk("base_footprint", "camera_link", dict(zip(JOINTS, q))) @ T_lo
        loc = ik_finish.localize(d, st["info"].k, T, r["boxes"][0], radius=a.finish_radius, lying=a.lying,
                                      length=ik_finish.LENGTH.get(cls))
        if loc is None:
            print("MEASURE: no depth on the object")
            return None
        axis_xy, top, npts = loc
        bad = ik_finish.sane(axis_xy, top, npts, a.lying)
        if bad:
            print(f"MEASURE rejected: {bad}")
            log(event="bad_measure", why=bad, axis_xy=axis_xy.tolist(), top=top, npts=npts)
            return None
        if a.finish_lateral:
            yaw = math.atan2(axis_xy[1] - P.j1[1], axis_xy[0] - P.j1[0])
            axis_xy = axis_xy + a.finish_lateral * np.array([-math.sin(yaw), math.cos(yaw)])
        pl = ik_finish.plan_grasp(P, axis_xy, top, q, grasp_height=a.finish_height, pitch_pref=a.finish_pitch,
                                  pregrasp=a.finish_pregrasp, lying=a.lying)
        print(f"MEASURE: object {np.round(axis_xy, 3).tolist()} top {top:.3f} m ({npts} pts)  "
              + (f"NO reachable grasp ({math.hypot(axis_xy[0] - P.j1[0], axis_xy[1] - P.j1[1]):.3f} m from "
                 "joint1: put it closer)" if pl is None else
                 f"grasp {np.round(pl['grasp'], 3).tolist()} pitch {math.degrees(pl['pitch']):.0f} deg"))
        log(event="measure", box=r["boxes"][0], axis_xy=axis_xy.tolist(), top=top, npts=npts,
            plan=None if pl is None else {k: (v.tolist() if hasattr(v, "tolist") else v) for k, v in pl.items()})
        return pl

    def near_pregrasp(q, pl):
        P = planner()
        tip = tip_pose(P, np.asarray(q, float))[0]
        return float(np.linalg.norm(tip - pl["pre"]))

    def run_finish(pl, why):
        import ik_finish
        P = planner()
        q0 = np.array(q_now(), float)
        bt = ik_finish.blend(P, pl, q0, vmax=a.finish_vmax, approach_speed=a.finish_speed, clamp=clamp_check)
        if bt is None:
            print("IK FINISH: no trajectory (IK/limits)")
            return False
        pts, times, info = bt
        tt, n0 = send_timed(pts, times, "ik_finish")
        v, why_g = gate_verdict(n0)
        print(f"IK FINISH ({why}): {len(pts)} points {tt:.1f} s, peak {info['peak']:.2f} rad/s, Gate {v} {why_g}")
        log(event="ik_finish", why=why, verdict=v, reason=why_g, **info)
        if v == "reject":
            return False
        spin(tt * a.wait_scale + 0.4)
        err = float(np.max(np.abs(np.array(q_now()) - pts[-1])))
        print(f"IK FINISH: at the grasp ({err:.3f} rad off)")
        return True

    def final_approach(q_target):
        """the policy's own end pose = grasp estimate -> the demo motion: joint move to 'pre' (--final-approach m
        back along the tool), then a straight line in at --approach-speed. Returns (points, times) or None."""
        try:
            P = planner()
            g, pitch, yaw = tip_pose(P, np.asarray(q_target, float))
            d = P.tool_dir(yaw, pitch)
            pre = g - d * a.final_approach
            q_pre = P.ik(pre, pitch, np.asarray(q_target, float))
            if q_pre is None:
                return None
            line = P.line_move(pre, g, pitch, a.approach_speed, q_pre, vmax=a.vmax)
            if line is None:
                return None
            return P.chain(P.joint_move(q_now(), q_pre, a.vmax), line)
        except Exception as exc:
            print(f"final approach unavailable ({type(exc).__name__}: {exc})")
            return None

    def vertical_lift():
        """tip straight up by --lift-z with the current pitch -> (points, times) or None (no URDF / no IK)."""
        try:
            P = planner()
            q = np.array(q_now(), float)
            p0, pitch, _ = tip_pose(P, q)
            return P.line_move(p0, p0 + np.array([0, 0, a.lift_z]), pitch, a.lift_speed, q, vmax=a.vmax)
        except Exception as exc:  # fall back to the joint2 lift
            print(f"vertical lift unavailable ({type(exc).__name__}: {exc}) -> joint2 lift")
            return None

    def stream_approach(act, env, path):
        """ACT every stream_period -> one small step (Gate stream). Returns None when arrived, else a status."""
        hist, recent = [], []  # (time, chunk) for the ensemble; (time, q) for the stall test
        dstate = {}
        calm_since, rejects, cyc = None, 0, 0
        # sim time: the sim runs --wait-scale times slower than the wall clock; the policy and the trajectories
        # live in sim (robot) time, so every stream clock below is wall / wait_scale (1.0 on the real robot)
        T = lambda: time.monotonic() / a.wait_scale
        t_start = T()
        while T() - t_start < a.stream_max_time:
            tick = T()
            img, js = fresh_frame(time.monotonic() - 0.25 * a.wait_scale, timeout=1.0 * a.wait_scale)
            if img is None:
                return "HOLD(stale_frame)"
            q = np.array([js[j] for j in JOINTS])
            state = [float(v) for v in q + off] + [0.0 if a.zero_gripper_state else js.get("gripper_left_joint", 0.0)]
            r = act.ask({"jpeg_b64": base64.b64encode(img).decode(), "state": state, "env": env})
            if "error" in r:
                print("ACT error:", r["error"])
                return "ERROR(act)"
            chunk = np.array(r["chunk"]) - off
            hist = (hist + [(tick, chunk)])[-a.ensemble:]

            def ens(when):
                """temporal ensemble of the recent chunks at an absolute time (None past the newest chunk)."""
                pts = [ch[i] for tp, ch in hist
                       for i in [int(round((when - tp) * 10 * a.speed))] if 0 <= i < len(ch)]
                return np.mean(pts, axis=0) if pts else None

            if a.stream_traj > 0:
                # several points 0.1 s apart: JTC interpolates through them without stopping, and the next
                # step replaces this trajectory long before its end
                t_send, prev, goals, dts = T(), q, [], []
                for k in range(1, int(round(a.stream_traj * 10)) + 1):
                    want = ens(t_send + 0.1 * k + a.traj_lead)
                    if want is None:
                        break
                    tgt, excess = clamp_check(want.tolist())
                    if excess > a.max_excess:
                        print(f"stream: ACT asks {excess:.2f} rad past a limit -> stop")
                        return "HOLD(limit)"
                    stp = np.array(tgt) - prev
                    big = float(np.max(np.abs(stp)))
                    if big > a.stream_step:
                        stp *= a.stream_step / big
                    prev = prev + stp
                    goals.append(prev.tolist())
                    dts.append(max(0.1 if k > 1 else a.stream_min_dur, float(np.max(np.abs(stp))) / a.vmax))
                if not goals:
                    goals, dts = [q.tolist()], [a.stream_min_dur]
                goal, dur = goals[0], sum(dts)
                n0 = len(st["events"])
                send_arm(goals, dts, "stream")
            else:
                want = ens(tick + a.lookahead)
                target, excess = clamp_check((chunk[-1] if want is None else want).tolist())
                if excess > a.max_excess:
                    print(f"stream: ACT asks {excess:.2f} rad past a limit -> stop")
                    return "HOLD(limit)"
                step = np.array(target) - q
                big = float(np.max(np.abs(step)))
                if big > a.stream_step:
                    step *= a.stream_step / big
                goal = (q + step).tolist()
                dur = max(a.stream_min_dur, float(np.max(np.abs(step))) / a.vmax)
                n0 = len(st["events"])
                send_arm([goal], [dur], "stream")
            path.append(q.tolist())
            reach = float(np.max(np.abs(chunk[-1] - q)))
            log(event="cycle", cyc=cyc, state=state, chunk=chunk.tolist(), ms=r.get("ms"), reach=reach,
                sent=True, stream_goal=goal, dur=dur)
            if cyc % 5 == 0:
                print(f"stream {cyc:3d}: chunk-end vs now {reach:.3f} rad  q {np.round(q, 2).tolist()}  "
                      f"({r.get('ms', 0):.0f} ms)")
            cyc += 1
            if st.get("plan") is not None:
                dpre = near_pregrasp(q, st["plan"])
                if dpre < a.ik_switch:
                    print(f"stream {cyc}: tip {dpre * 100:.1f} cm from the measured pre-grasp -> IK finish")
                    spin(dur * a.wait_scale + 0.15)  # Gate refuses a new trajectory while the stream one runs
                    return None
            # arrival: the policy's own end point stays near here, or the arm stopped moving
            calm_since = (calm_since or tick) if reach < a.converge_tol else None
            recent = [(t, v) for t, v in recent if tick - t < 1.2] + [(tick, q)]
            stalled = (tick - t_start > 3.0 and tick - recent[0][0] > 1.0
                       and float(np.max(np.abs(q - recent[0][1]))) < a.stall_tol)
            if a.depth_stop > 0:
                dw = depth_window()
                if dw is not None:
                    frac, p10 = dw
                    log(event="depth", cyc=cyc, valid=frac, p10=p10)
                    if frac > 0.5 and p10 is not None and p10 < 600:
                        dstate["seen"] = True
                    why = None
                    if p10 is not None and p10 < a.depth_stop:
                        why = f"object {p10:.0f} mm"
                    elif dstate.get("seen") and frac < a.depth_invalid:
                        why = f"window went invalid ({frac:.2f}): closer than the camera range"
                    if why and not a.depth_observe:
                        print(f"DEPTH stop at stream {cyc}: {why} -> close gripper")
                        spin(0.1)
                        return None
                if not a.depth_observe:
                    calm_since = None  # with --depth-stop only the depth decides arrival (stall still stops)
            if (calm_since is not None and tick - calm_since >= a.stream_calm) or stalled:
                print(f"ACT arrived (stream, {tick - t_start:.1f} s, chunk-end {reach:.3f} rad, "
                      f"{'stalled' if stalled else 'calm'}) -> close gripper")
                spin((min(dur, 0.5) + 0.1) * a.wait_scale)  # let the last step finish (Gate stops the stream itself after its timeout)
                return None
            # pace + read the Gate verdicts of this step
            while T() - tick < a.stream_period:
                rclpy.spin_once(node, timeout_sec=0.01)
            bad = [why for ch, v, why in st["events"][n0:] if ch == "arm" and v == "reject"]
            rejects = rejects + 1 if bad else 0
            if rejects >= 5:
                print(f"stream: Gate rejected 5 steps in a row: {bad[-1]}")
                return "HOLD(gate_reject)"
        return "HOLD(stream_timeout)"

    def attempt():
        """One pick. Returns (status, grasp pose or None)."""
        run = cur["run"]
        act, lens = srv["act"], srv["lens"]
        img, js = fresh_frame(time.monotonic() - 0.05, timeout=a.wait_data)
        if img is None:
            print("NO camera/joint_states (bringup? ROS_STATIC_PEERS?)")
            return "HOLD(no_data)", None
        print(f"class={cls}  start q={np.round(q_now(), 3).tolist()}")
        path = [q_now()]  # actually visited joint poses (for the way back)

        # 1) Lens-0: is the named object here, and where?
        if lens is not None:
            view_jpg = run / "lens_view.jpg"
            view_jpg.write_bytes(img)
            r = lens.ask({"image": str(view_jpg), "command": a.command, "think": a.think})
            log(event="lens", **{k: r.get(k) for k in ("decision", "boxes", "center", "gen_s", "answer")})
            print(f"Lens-0: {r.get('decision')} center={r.get('center')} ({r.get('gen_s', 0):.1f} s)")
            if r.get("decision") != "found":
                return f"HOLD(lens_{r.get('decision')})", None
            # 2) pan joint1 toward the target (demos start looking at the object)
            if not a.no_aim and st["info"] is None:
                end = time.monotonic() + 3.0
                while st["info"] is None and time.monotonic() < end:
                    rclpy.spin_once(node, timeout_sec=0.05)
                if st["info"] is None:
                    print("AIM skipped: no /camera/color/camera_info received")
            if not a.no_aim and st["info"] is not None:
                K = st["info"].k
                u = r["center"][0]
                dj1 = -math.atan((u - K[2]) / K[0])
                q0 = q_now()
                tgt, excess = clamp_check([q0[0] + dj1, q0[1], q0[2], q0[3]])
                dur = max(1.0, abs(tgt[0] - q0[0]) / a.vmax)
                print(f"AIM: joint1 {q0[0]:.3f} -> {tgt[0]:.3f}  ({math.degrees(dj1):+.1f} deg)")
                log(event="aim", dj1=dj1, target=tgt)
                if a.execute:
                    tt, n0 = send_arm([tgt], [dur], "aim")
                    v, why = gate_verdict(n0)
                    print(f"  Gate {v}: {why}")
                    if v == "reject":
                        return "HOLD(gate_reject_aim)", None
                    spin(tt + 0.5)
                    path.append(q_now())

        st["plan"], st["rec"] = None, None
        if a.ik_finish:
            st["plan"] = measure_object(run)
            if st["plan"] is None:
                return "HOLD(measure)", None
            if not a.execute:
                import ik_finish
                bt = ik_finish.blend(planner(), st["plan"], np.array(q_now(), float), vmax=a.finish_vmax,
                                     approach_speed=a.finish_speed, clamp=clamp_check)
                print("IK FINISH dry run:", "no trajectory" if bt is None else
                      f"{len(bt[0])} points T1 {bt[2]['T1']:.2f} s T2 {bt[2]['T2']:.2f} s peak {bt[2]['peak']:.2f}")

        if a.record_episode and a.execute:
            st["rec"] = {"img": {}, "js": {}, "t0": time.time()}

        # 3) open the gripper
        if a.execute:
            gripper(a.gripper_closed - a.gripper_dir * a.open_span, "open")

        # 4) ACT loop
        env = env_vector(cls)
        if a.stream and a.execute:
            res = stream_approach(act, env, path)
            if res is not None:
                return res, None
        dt = 0.1 / a.speed
        calm = stall = 0
        chist, step_now = [], 0  # (start step, chunk) for --chunk-ensemble; step = 10 Hz chunk index
        for cyc in range(0 if (a.stream and a.execute) else a.max_cycles):
            img, js = fresh_frame(time.monotonic() - 0.05)
            if img is None:
                return "HOLD(stale_frame)", None
            # gripper input is 0 in training (recycle_v2: per-boot gripper offset, not a usable input)
            state = ([float(js[j]) + float(o) for j, o in zip(JOINTS, off)]
                     + [0.0 if a.zero_gripper_state else js.get("gripper_left_joint", 0.0)])
            r = act.ask({"jpeg_b64": base64.b64encode(img).decode(), "state": state, "env": env})
            if "error" in r:
                print("ACT error:", r["error"])
                return "ERROR(act)", None
            chunk = np.array(r["chunk"]) - off  # model robot's frame -> this robot's
            q0 = np.array(state[:4]) - off
            if a.execute:
                path.append(q0.tolist())
            if a.chunk_ensemble > 1:
                chist = (chist + [(step_now, chunk)])[-a.chunk_ensemble:]
                ens = []
                for i in range(min(a.exec_steps, len(chunk))):
                    cov = [ch[step_now + i - s0] for s0, ch in chist if 0 <= step_now + i - s0 < len(ch)]
                    w = np.exp(-0.01 * np.arange(len(cov)))  # oldest first, as in ACT
                    ens.append((np.array(cov) * w[:, None]).sum(0) / w.sum())
                use = np.array(ens)
                step_now += len(use)
            else:
                use = chunk[: a.exec_steps]
            reach0 = float(np.max(np.abs(chunk[-1] - (np.array(state[:4]) - off))))
            if a.execute and a.final_approach > 0 and reach0 < a.fa_reach:
                fa = final_approach(clamp_check(chunk[-1].tolist())[0])
                if fa is not None:
                    tt, n0 = send_timed(*fa, "final_approach")
                    v, why = gate_verdict(n0)
                    log(event="final_approach", cyc=cyc, target=[float(x) for x in chunk[-1]], verdict=v, reason=why)
                    print(f"final approach from cycle {cyc} (chunk-end reach {reach0:.2f} rad): Gate {v} {why}")
                    if v == "reject":
                        return "HOLD(gate_reject)", None
                    spin(tt * a.wait_scale + 0.3)
                    break
            near = a.near_reach > 0 and reach0 < a.near_reach
            if near:
                use = use[: a.near_exec_steps]
            pts, excess = [], 0.0
            for q in use:
                c, e = clamp_check(q.tolist())
                pts.append(c)
                excess = max(excess, e)
            if excess > a.max_excess:
                print(f"cycle {cyc}: ACT asks {excess:.2f} rad past a limit -> stop")
                return "HOLD(limit)", None
            # timing: dt per point, stretched so every segment <= vmax; first point >= 0.5 s (Gate)
            dts, prev = [], q0
            for i, q in enumerate(pts):
                step = float(np.max(np.abs(np.array(q) - prev)))
                dts.append(max(0.1 / a.near_speed if near else dt, step / (a.near_vmax if near else a.vmax),
                               0.5 if i == 0 else 0.0))
                prev = np.array(q)
            reach = float(np.max(np.abs(chunk[-1] - q0)))
            log(event="cycle", cyc=cyc, state=state, chunk=chunk.tolist(), ms=r.get("ms"), reach=reach,
                sent=a.execute, near=near)
            print(f"cycle {cyc:2d}: chunk-end vs now {reach:.3f} rad  next {np.round(pts[-1], 2).tolist()}  "
                  f"({r.get('ms', 0):.0f} ms)")
            if not a.execute:
                if cyc >= 2:
                    return "DRY_RUN", None
                continue
            tt, n0 = send_arm(pts, dts, f"act{cyc}")
            v, why = gate_verdict(n0)
            if v == "reject":
                print(f"  Gate reject: {why}")
                return "HOLD(gate_reject)", None
            # Gate (topic path) rejects a new trajectory while one is running -> wait until this one ends
            spin(tt * a.wait_scale + 0.3)
            calm = calm + 1 if reach < a.converge_tol else 0
            moved = float(np.max(np.abs(np.array(q_now()) - q0)))
            stall = stall + 1 if moved < a.stall_tol else 0
            if calm >= a.calm_cycles or stall >= a.calm_cycles:
                print(f"ACT arrived (chunk-end {reach:.3f} rad, moved {moved:.3f} rad) -> close gripper")
                break

        if a.execute and st.get("plan") is not None:
            if not run_finish(st["plan"], "ACT handed over"):
                return "HOLD(ik_finish)", None

        # 5) close the gripper (current-limited; stops on the object)
        status, grasp = "DONE(no_execute)", None
        if a.execute:
            grasp = q_now()
            got = gripper(a.gripper_closed + a.gripper_dir * 0.004, "close")
            holding = got is not None and a.gripper_dir * (got - a.gripper_closed) < -0.004
            print("HOLDING object" if holding else "EMPTY (gripper reached closed)")
            if not holding:
                # the close target is past the hand-closed value: with nothing inside, the fingers press on each
                # other and the motor buzzes (papimon 2026-12-04) -> back off to just open
                gripper(a.gripper_closed - a.gripper_dir * 0.005, "relax")
            status = "DONE(holding)" if holding else "DONE(empty)"
            vert = vertical_lift() if a.lift_z > 0 else None
            if vert is not None:
                pts, times = vert
                tl, n0 = send_timed(pts, times, "lift")
                v, why = gate_verdict(n0)
                log(event="lift", style="vertical", target=[float(x) for x in pts[-1]], verdict=v, reason=why)
                spin(tl * a.wait_scale + 0.5)
            elif a.lift > 0:
                q0 = q_now()
                tgt, _ = clamp_check([q0[0], q0[1] - a.lift, q0[2], q0[3]])
                tl, n0 = send_arm([tgt], [max(1.5, a.lift / 0.3)], "lift")
                v, why = gate_verdict(n0)
                log(event="lift", target=[float(x) for x in tgt], verdict=v, reason=why)
                spin(tl * a.wait_scale + 0.5)  # sim is slower than real time: same scaling as the chunk waits
            rec, st["rec"] = st.get("rec"), None
            if rec is not None:
                import episode_writer
                ep = Path(a.record_episode) / (time.strftime("%Y%m%d_%H%M%S") + f"_{cls}" + ("_lying" if a.lying else ""))
                try:
                    n, drops = episode_writer.write(
                        rec["img"], rec["js"], ep, cls, a.command,
                        extra=dict(success=holding, lying=a.lying, run_log=str(run / "log.jsonl"),
                                   gripper_after_close=got, plan=None if st.get("plan") is None else
                                   {k: (v.tolist() if hasattr(v, "tolist") else v) for k, v in st["plan"].items()}))
                    print(f"EPISODE saved: {ep} ({n} frames, {drops} dropped, success={holding})")
                    log(event="episode", path=str(ep), frames=n, dropped=drops, success=holding)
                except Exception as exc:
                    print(f"EPISODE not saved ({type(exc).__name__}: {exc})")
            # 6) come back along the visited poses (gripper stays closed), ending at the pose before aiming
            if a.return_to in ("carry", "start"):
                back = []
                for q in reversed(path):  # thin out (the stream path has a pose every ~0.15 s)
                    if not back or max(abs(x - y) for x, y in zip(q, back[-1])) >= 0.05:
                        back.append(q)
                if a.return_direct:
                    back = [carry_pose if a.return_to == "carry" else path[0]]
                elif a.return_to == "carry":
                    # stop before the folded rest region (object would hit the body), then the carry pose.
                    # CARRY_POSE = observation pose reached yesterday holding a can (replay --reverse, 2026-12-03)
                    cut = next((i for i, q in enumerate(back) if q[1] + off[1] < -2.0), len(back))
                    back = back[:cut] + [carry_pose]
                dts, prev = [], np.array(q_now())
                for i, q in enumerate(back):
                    step = float(np.max(np.abs(np.array(q) - prev)))
                    dts.append(max(a.return_min_dt, step / a.vmax, 0.5 if i == 0 else 0.0))
                    prev = np.array(q)
                tt, n0 = send_arm(back, dts, "return")
                v, why = gate_verdict(n0)
                print(f"RETURN: {len(back)} poses, {tt:.1f} s, Gate {v}: {why}")
                log(event="return", poses=back, verdict=v, reason=why)
                if v != "reject":
                    spin(tt + 0.5)
        return status, (grasp if status == "DONE(holding)" else None)

    def place_back(grasp):
        """Put the held object down where it was picked: grasp pose -> open -> carry pose."""
        q0 = np.array(q_now())
        dur = max(1.0, float(np.max(np.abs(np.array(grasp) - q0))) / a.vmax)
        tt, n0 = send_arm([grasp], [dur], "place")
        v, why = gate_verdict(n0)
        print(f"PLACE: down to the grasp pose ({tt:.1f} s), Gate {v}")
        if v == "reject":
            return False
        spin(tt + 0.5)
        gripper(a.gripper_closed - a.gripper_dir * a.open_span, "release")
        q0 = np.array(q_now())
        dur = max(1.0, float(np.max(np.abs(np.array(carry_pose) - q0))) / a.vmax)
        tt, n0 = send_arm([carry_pose], [dur], "carry")
        v, why = gate_verdict(n0)
        print(f"PLACE: back to the carry pose ({tt:.1f} s), Gate {v}")
        if v != "reject":
            spin(tt + 0.5)
        return v != "reject"

    results = []
    status = "ERROR"
    try:
        new_run()
        spin(1.0)
        print("starting ACT server ...")
        srv["act"] = Server([ACT_PY, str(HERE / "act_server.py"), "--ckpt", a.ckpt], 120)
        if not a.no_lens:
            print("starting Lens-0 server ...")
            srv["lens"] = Server([LENS_PY, "-B", str(HERE / "lens_server.py")], 300)
        for trial in range(a.trials):
            if trial:
                new_run()
            t0 = time.monotonic()
            if a.trials > 1:
                print(f"\n=== trial {trial + 1}/{a.trials}")
            log(event="start", command=a.command, cls=cls, execute=a.execute, trial=trial)
            status, grasp = "ERROR", None
            try:
                status, grasp = attempt()
            finally:
                log(event="end", status=status)
                print(f"END {status}  ({time.monotonic() - t0:.1f} s, log {cur['run']}/log.jsonl)")
                beep(status == "DONE(holding)")
            results.append((status, time.monotonic() - t0))
            if status.startswith(("ERROR", "HOLD(no_data)", "HOLD(gate")):
                break  # do not keep going on a broken setup
            if grasp is not None and a.place_back and a.execute:
                if not place_back(grasp):
                    break
            elif a.execute and trial + 1 < a.trials:
                # empty / Lens miss: the object may have been pushed or knocked over -> a person resets it
                print("STOP trials: not placed back (object may have moved) -> reset the object and run again")
                break
        if a.trials > 1:
            held = sum(s == "DONE(holding)" for s, _ in results)
            print(f"\nSUMMARY: holding {held}/{len(results)}  "
                  f"times {[round(t, 1) for _, t in results]} s")
        return 0 if status.startswith("DONE") or status == "DRY_RUN" else 1
    finally:
        for s in srv.values():
            if s is not None:
                s.close()
        if cur["logf"] is not None:
            cur["logf"].close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    sys.exit(main())

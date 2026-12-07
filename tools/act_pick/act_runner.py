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
    ap.add_argument("--max-cycles", type=int, default=25)
    ap.add_argument("--converge-tol", type=float, default=0.08,
                    help="rad: chunk end vs now, twice in a row (2026-12-04 real run plateaued at 0.04-0.07)")
    ap.add_argument("--stall-tol", type=float, default=0.02,
                    help="rad: arm moved less than this between cycles, twice in a row -> arrived")
    ap.add_argument("--max-excess", type=float, default=0.15, help="stop if ACT asks this far past a limit")
    ap.add_argument("--lift", type=float, default=0.0, help="after closing, joint2 -= this (rad) to lift; 0 = off")
    ap.add_argument("--return-to", choices=["carry", "start", "none"], default="carry",
                    help="after closing: back along the path the arm took. carry = stop before the folded region "
                         "and finish at the carry/observation pose (holding the object); start = all the way back")
    ap.add_argument("--joint-offset", default=os.environ.get("ACT_JOINT_OFFSET", "0,0,0,0"),
                    help="joint1~4 (rad) added to this robot's reading to get the model robot's reading "
                         "(model robot's ㄱ-pose reading minus this robot's). Robot whose zero matches the URDF "
                         "(e.g. papimon, checked 2026-12-04): 0.822,-0.788,-0.764,-0.072. "
                         "ACT state/chunk, CARRY_POSE and the folded-region test are in the model robot's frame")
    ap.add_argument("--gripper-open-sign", type=int, choices=[-1, 1], default=-1,
                    help="-1: opening lowers the value (model robot, 2026-12-03). "
                         "+1: opening raises it (standard OMX; papimon checked 2026-12-04, Gate limit [-0.015, 0.020])")
    ap.add_argument("--wait-data", type=float, default=8.0,
                    help="seconds to wait for the first camera frame + joint_states (Wi-Fi discovery can take longer)")
    ap.add_argument("--calm-cycles", type=int, default=2,
                    help="cycles in a row under --converge-tol / --stall-tol before closing (1 = faster)")
    ap.add_argument("--grip-min-time", type=float, default=1.5, help="s: shortest gripper move")
    ap.add_argument("--grip-speed", type=float, default=0.025, help="m/s gripper move speed (Gate limit 0.03)")
    ap.add_argument("--grip-settle", type=float, default=0.8, help="s: wait after a gripper move before reading it")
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
    ap.add_argument("--think", action=argparse.BooleanOptionalAction, default=True)
    ap.add_argument("--zero-gripper-state", action=argparse.BooleanOptionalAction, default=True,
                    help="send 0 as the gripper input (must match training; recycle_v2 = on)")
    a = ap.parse_args()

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
        cur["logf"].write(json.dumps(kw, ensure_ascii=False) + "\n")
        cur["logf"].flush()

    log(event="start", command=a.command, cls=cls, execute=a.execute, ckpt=str(a.ckpt))
    rclpy.init()
    node = rclpy.create_node("act_runner")
    st = {"js": None, "img": None, "img_t": 0.0, "info": None, "events": []}
    node.create_subscription(JointState, "/joint_states",
                             lambda m: st.__setitem__("js", dict(zip(m.name, m.position))), qos_profile_sensor_data)

    def on_img(m):
        st["img"], st["img_t"] = bytes(m.data), time.monotonic()
    node.create_subscription(CompressedImage, "/camera/color/image_raw/compressed", on_img, qos_profile_sensor_data)
    node.create_subscription(CameraInfo, "/camera/color/camera_info",
                             lambda m: st.__setitem__("info", m), qos_profile_sensor_data)
    if SafetyEvent is not None:
        node.create_subscription(SafetyEvent, "/safety/events",
                                 lambda m: st["events"].append((m.channel, m.verdict, m.reason)), 50)
    arm_pub = node.create_publisher(JointTrajectory, "/arm_controller/joint_trajectory", 10) if a.execute else None
    grip_pub = node.create_publisher(JointTrajectory, "/gripper_controller/joint_trajectory", 10) if a.execute else None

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
        spin(dur + a.grip_settle)
        got = st["js"].get("gripper_left_joint")
        log(event="gripper", label=label, target=target, after=got)
        return got

    srv = {"act": None, "lens": None}

    def stream_approach(act, env, path):
        """ACT every stream_period -> one small step (Gate stream). Returns None when arrived, else a status."""
        hist, recent = [], []  # (time, chunk) for the ensemble; (time, q) for the stall test
        calm_since, rejects, cyc = None, 0, 0
        t_start = time.monotonic()
        while time.monotonic() - t_start < a.stream_max_time:
            tick = time.monotonic()
            img, js = fresh_frame(tick - 0.25, timeout=1.0)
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
                t_send, prev, goals, dts = time.monotonic(), q, [], []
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
            # arrival: the policy's own end point stays near here, or the arm stopped moving
            calm_since = (calm_since or tick) if reach < a.converge_tol else None
            recent = [(t, v) for t, v in recent if tick - t < 1.2] + [(tick, q)]
            stalled = (tick - t_start > 3.0 and tick - recent[0][0] > 1.0
                       and float(np.max(np.abs(q - recent[0][1]))) < a.stall_tol)
            if (calm_since is not None and tick - calm_since >= a.stream_calm) or stalled:
                print(f"ACT arrived (stream, {tick - t_start:.1f} s, chunk-end {reach:.3f} rad, "
                      f"{'stalled' if stalled else 'calm'}) -> close gripper")
                spin(min(dur, 0.5) + 0.1)  # let the last step finish (Gate stops the stream itself after its timeout)
                return None
            # pace + read the Gate verdicts of this step
            while time.monotonic() - tick < a.stream_period:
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

        # 3) open the gripper
        if a.execute:
            gripper(a.gripper_closed + a.gripper_open_sign * a.open_span, "open")

        # 4) ACT loop
        env = env_vector(cls)
        if a.stream and a.execute:
            res = stream_approach(act, env, path)
            if res is not None:
                return res, None
        dt = 0.1 / a.speed
        calm = stall = 0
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
            pts, excess = [], 0.0
            for q in chunk[: a.exec_steps]:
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
                dts.append(max(dt, step / a.vmax, 0.5 if i == 0 else 0.0))
                prev = np.array(q)
            reach = float(np.max(np.abs(chunk[-1] - q0)))
            log(event="cycle", cyc=cyc, state=state, chunk=chunk.tolist(), ms=r.get("ms"), reach=reach,
                sent=a.execute)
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
            spin(tt + 0.3)
            calm = calm + 1 if reach < a.converge_tol else 0
            moved = float(np.max(np.abs(np.array(q_now()) - q0)))
            stall = stall + 1 if moved < a.stall_tol else 0
            if calm >= a.calm_cycles or stall >= a.calm_cycles:
                print(f"ACT arrived (chunk-end {reach:.3f} rad, moved {moved:.3f} rad) -> close gripper")
                break

        # 5) close the gripper (current-limited; stops on the object)
        status, grasp = "DONE(no_execute)", None
        if a.execute:
            grasp = q_now()
            got = gripper(a.gripper_closed - a.gripper_open_sign * 0.004, "close")
            holding = got is not None and a.gripper_open_sign * (got - a.gripper_closed) > 0.004
            print("HOLDING object" if holding else "EMPTY (gripper reached closed)")
            if not holding:
                # the close target is past the hand-closed value: with nothing inside, the fingers press on each
                # other and the motor buzzes (papimon 2026-12-04) -> back off to just open
                gripper(a.gripper_closed + a.gripper_open_sign * 0.005, "relax")
            status = "DONE(holding)" if holding else "DONE(empty)"
            if a.lift > 0:
                q0 = q_now()
                tgt, _ = clamp_check([q0[0], q0[1] - a.lift, q0[2], q0[3]])
                send_arm([tgt], [max(1.5, a.lift / 0.3)], "lift")
                spin(max(1.5, a.lift / 0.3) + 0.5)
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
        gripper(a.gripper_closed + a.gripper_open_sign * a.open_span, "release")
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

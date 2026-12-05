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
    ap.add_argument("--think", action=argparse.BooleanOptionalAction, default=True)
    ap.add_argument("--zero-gripper-state", action=argparse.BooleanOptionalAction, default=True,
                    help="send 0 as the gripper input (must match training; recycle_v2 = on)")
    # 로봇마다 관절 영점이 다르다 (혼 조립 각도). 이 값을 /joint_states 에 더해 학습 로봇 기준 값으로 바꾸고,
    # 보낼 궤적에서는 빼서 이 로봇 값으로 되돌린다. 값 = 학습 로봇 ㄱ자 값 - 이 로봇 ㄱ자 값.
    # 예) pa05 (2026-12-04): 0.824,-0.838,-0.731,-0.006 / 학습 로봇(papimon) 자신: 0,0,0,0
    # 그리퍼 방향: 학습 로봇은 닫을수록 값이 커진다(+1). pa05 도 같다 (2026-12-05 실측: -0.014 명령 → 끝까지 열림).
    # 처음에 pa05 를 -1 로 적었던 것은 틀림. 닫을수록 값이 작아지는 로봇에만 -1 을 준다
    ap.add_argument("--gripper-dir", type=int, choices=[1, -1], default=1,
                    help="+1: closing increases the gripper value (training robot), -1: closing decreases it")
    ap.add_argument("--gripper-limits", default="",
                    help="lo,hi: clamp gripper targets into these (URDF limits, e.g. -0.015,0.020); empty = no clamp")
    ap.add_argument("--joint-offset", default="0,0,0,0",
                    help="rad, joint1..4: added to this robot's joint_states to get training-robot values")
    a = ap.parse_args()
    try:
        offset = [float(v) for v in a.joint_offset.split(",")]
    except ValueError:
        offset = []
    if len(offset) != len(JOINTS):
        ap.error("--joint-offset needs 4 numbers, e.g. 0.824,-0.838,-0.731,-0.006")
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

    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CompressedImage, JointState, CameraInfo
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
    try:
        from recycle_interfaces.msg import SafetyEvent
    except ImportError:
        SafetyEvent = None

    run = RUNS_DIR / time.strftime("%Y%m%d_%H%M%S")
    run.mkdir(parents=True, exist_ok=True)
    logf = (run / "log.jsonl").open("w")

    def log(**kw):
        kw["t"] = time.time()
        logf.write(json.dumps(kw, ensure_ascii=False) + "\n")
        logf.flush()

    rclpy.init()
    node = rclpy.create_node("act_runner")
    st = {"js": None, "img": None, "img_t": 0.0, "info": None, "events": []}

    def on_js(m):
        js = dict(zip(m.name, m.position))
        for name, off in zip(JOINTS, offset):  # 이 로봇 값 → 학습 로봇 기준 값 (이후 계산은 모두 이 기준)
            if name in js:
                js[name] += off
        st["js"] = js
    node.create_subscription(JointState, "/joint_states", on_js, qos_profile_sensor_data)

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
            pt.positions = [float(v) - off for v, off in zip(q, offset)]  # 학습 로봇 기준 → 이 로봇 값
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
        target = min(max(target, grip_lo), grip_hi)  # 한계 밖 목표는 Gate 가 거부하므로 안쪽으로
        now = st["js"].get("gripper_left_joint")
        dur = max(1.5, abs(target - now) / 0.025)
        g = JointTrajectory()
        g.joint_names = ["gripper_left_joint"]
        pt = JointTrajectoryPoint()
        pt.positions = [float(target)]
        pt.time_from_start.sec, pt.time_from_start.nanosec = int(dur), int(round((dur - int(dur)) * 1e9))
        g.points = [pt]
        if grip_pub is not None:
            grip_pub.publish(g)
        print(f"GRIPPER {label}: {now:.4f} -> {target:.4f}")
        spin(dur + 0.8)
        got = st["js"].get("gripper_left_joint")
        log(event="gripper", label=label, target=target, after=got)
        return got

    lens = act = None
    status = "ERROR"
    try:
        spin(1.0)
        img, js = fresh_frame(0.0, timeout=8.0)
        if img is None:
            print("NO camera/joint_states (bringup? ROS_STATIC_PEERS?)")
            status = "HOLD(no_data)"
            return 1
        print(f"class={cls}  start q={np.round(q_now(), 3).tolist()} (학습 로봇 기준, joint-offset {offset})")
        log(event="start", joint_offset=offset, q_model=q_now())
        path = [q_now()]  # actually visited joint poses (for the way back)
        print("starting ACT server ...")
        act = Server([ACT_PY, str(HERE / "act_server.py"), "--ckpt", a.ckpt], 120)

        # 1) Lens-0: is the named object here, and where?
        if not a.no_lens:
            print("starting Lens-0 server ...")
            lens = Server([LENS_PY, "-B",
                           str(HERE / "lens_server.py")], 300)
            view_jpg = run / "lens_view.jpg"
            view_jpg.write_bytes(img)
            r = lens.ask({"image": str(view_jpg), "command": a.command, "think": a.think})
            log(event="lens", **{k: r.get(k) for k in ("decision", "boxes", "center", "gen_s", "answer")})
            print(f"Lens-0: {r.get('decision')} center={r.get('center')} ({r.get('gen_s', 0):.1f} s)")
            if r.get("decision") != "found":
                status = f"HOLD(lens_{r.get('decision')})"
                return 0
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
                        status = "HOLD(gate_reject_aim)"
                        return 1
                    spin(tt + 0.5)
                    path.append(q_now())

        # 3) open the gripper
        if a.execute:
            gripper(a.gripper_closed - a.gripper_dir * a.open_span, "open")

        # 4) ACT loop
        env = env_vector(cls)
        dt = 0.1 / a.speed
        calm = stall = 0
        for cyc in range(a.max_cycles):
            img, js = fresh_frame(time.monotonic() - 0.05)
            if img is None:
                status = "HOLD(stale_frame)"
                return 1
            # gripper input is 0 in training (recycle_v2: per-boot gripper offset, not a usable input)
            state = [js[j] for j in JOINTS] + [0.0 if a.zero_gripper_state else js.get("gripper_left_joint", 0.0)]
            r = act.ask({"jpeg_b64": base64.b64encode(img).decode(), "state": state, "env": env})
            if "error" in r:
                print("ACT error:", r["error"])
                status = "ERROR(act)"
                return 1
            chunk = np.array(r["chunk"])
            q0 = np.array(state[:4])
            if a.execute:
                path.append(q0.tolist())
            pts, excess = [], 0.0
            for q in chunk[: a.exec_steps]:
                c, e = clamp_check(q.tolist())
                pts.append(c)
                excess = max(excess, e)
            if excess > a.max_excess:
                print(f"cycle {cyc}: ACT asks {excess:.2f} rad past a limit -> stop")
                status = "HOLD(limit)"
                return 1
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
                    status = "DRY_RUN"
                    return 0
                continue
            tt, n0 = send_arm(pts, dts, f"act{cyc}")
            v, why = gate_verdict(n0)
            if v == "reject":
                print(f"  Gate reject: {why}")
                status = "HOLD(gate_reject)"
                return 1
            # Gate (topic path) rejects a new trajectory while one is running -> wait until this one ends
            spin(tt + 0.3)
            calm = calm + 1 if reach < a.converge_tol else 0
            moved = float(np.max(np.abs(np.array(q_now()) - q0)))
            stall = stall + 1 if moved < a.stall_tol else 0
            if calm >= 2 or stall >= 2:
                print(f"ACT arrived (chunk-end {reach:.3f} rad, moved {moved:.3f} rad) -> close gripper")
                break

        # 5) close the gripper (current-limited; stops on the object)
        if a.execute:
            got = gripper(a.gripper_closed + a.gripper_dir * 0.004, "close")
            # 물체에 걸려 닫힘 값보다 0.004 이상 덜 닫혔으면 잡은 것
            holding = got is not None and a.gripper_dir * (got - a.gripper_closed) < -0.004
            print("HOLDING object" if holding else "EMPTY (gripper reached closed)")
            status = "DONE(holding)" if holding else "DONE(empty)"
            if a.lift > 0:
                q0 = q_now()
                tgt, _ = clamp_check([q0[0], q0[1] - a.lift, q0[2], q0[3]])
                send_arm([tgt], [max(1.5, a.lift / 0.3)], "lift")
                spin(max(1.5, a.lift / 0.3) + 0.5)
            # 6) come back along the visited poses (gripper stays closed), ending at the pose before aiming
            if a.return_to in ("carry", "start"):
                back = [q for q in reversed(path)]
                if a.return_to == "carry":
                    # stop before the folded rest region (object would hit the body), then the carry pose.
                    # CARRY_POSE = observation pose reached yesterday holding a can (replay --reverse, 2026-12-03)
                    cut = next((i for i, q in enumerate(back) if q[1] < -2.0), len(back))
                    back = back[:cut] + [CARRY_POSE]
                dts, prev = [], np.array(q_now())
                for i, q in enumerate(back):
                    step = float(np.max(np.abs(np.array(q) - prev)))
                    dts.append(max(0.3, step / a.vmax, 0.5 if i == 0 else 0.0))
                    prev = np.array(q)
                tt, n0 = send_arm(back, dts, "return")
                v, why = gate_verdict(n0)
                print(f"RETURN: {len(back)} poses, {tt:.1f} s, Gate {v}: {why}")
                log(event="return", poses=back, verdict=v, reason=why)
                if v != "reject":
                    spin(tt + 0.5)
        return 0
    finally:
        log(event="end", status=status)
        print(f"END {status}  (log {run}/log.jsonl)")
        for s in (lens, act):
            if s is not None:
                s.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    sys.exit(main())

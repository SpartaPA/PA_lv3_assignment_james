#!/usr/bin/env python3
"""Natural-language pick: Lens-0 finds the named object -> (pan toward it) -> ACT approaches -> gripper closes.
(2026-12-05) --gripper-mode model uses calibrated relative gripper state and actions for recycle_v3_grip_1204 / real_v3.
Model mode lets ACT open the gripper and sends gripper targets alongside the arm trajectory. Default rule mode supports recycle_v2.
(2026-12-05) Model arrival detects closing after the gripper has opened sufficiently.
(2026-12-05) At the floor limit, model trajectories hold end-effector height while joint1 keeps turning.
(2026-12-05) Model arm chunks use a centered moving average before clamping and floor checks.
(2026-12-03) Default is a dry run (nothing is sent to the robot).

  source /opt/ros/lyrical/setup.bash && source <team ws>/install/setup.bash
  export ROS_DOMAIN_ID=22 ROS_STATIC_PEERS=<Pi IP>
  python3 act_runner.py --command "캔을 집어" --ckpt <pretrained_model> --gripper-closed 0.105            # dry run
  python3 act_runner.py --command "캔을 집어" --ckpt <pretrained_model> --execute  # moves

Processes: this ROS node (system python) + lens_server.py (Lens-0 venv) + act_server.py (act_test venv).
Arm commands go through the Safety Gate topic /arm_controller/joint_trajectory (bringup with the
no-collision Gate config, because the demos start from the folded rest pose).
Loop: newest wrist jpeg + joint_states -> ACT chunk (20 x joint1..4) -> first --exec-steps points sent as one
trajectory (slowed by --speed, every segment <= --vmax) -> wait -> repeat, until the chunk barely moves
(--converge-tol, twice) or --max-cycles. Then gripper close and optional lift.
"""
import argparse
import os
import shutil
import base64
import json
import math
import re
import subprocess
import sys
import time
from concurrent.futures import Future
from pathlib import Path
from threading import Thread

import numpy as np

from floor_guard import ZERO as FG_ZERO, _axang, ee_z, floor_hold, load_urdf
from lens_server import H, INVALID_AXIS, MIN_PX
from replay_episode import resolve_gripper_calibration
from rest import REST, plan as plan_rest, rest_error, rest_reached
from run_recorder import DEFAULT_ROOT, RunRecorder

HERE = Path(__file__).resolve().parent
def _default_urdf():
    """2026-12-07: $RECYCLE_URDF, else team repo layout (tools/act_pick -> repo root), else pa22 laptop checkout."""
    env = os.environ.get("RECYCLE_URDF")
    if env:
        return env
    here = Path(__file__).resolve().parent
    candidates = [here.parents[1] / "models/robot/recycle_bot.urdf",
                  Path.home() / "waffle_ex/PA_james_test/PA_lv3_assignment_james/models/robot/recycle_bot.urdf"]
    return str(next((c for c in candidates if c.is_file()), candidates[0]))


DEFAULT_URDF = _default_urdf()
ACT_SERVER = HERE.parent / "act_pick" / "act_server.py"
ACT_PY = os.environ.get("ACT_PY", os.path.expanduser("~/waffle_ex/act_test/.venv/bin/python"))
LENS_ROOT = Path(os.environ.get("LENS_ROOT", os.path.expanduser("~/waffle_ex/lens0_test")))
LENS_PY = os.environ.get("LENS_PY", str(LENS_ROOT / ".venv" / "bin" / "python"))
RUNS_DIR = Path(os.environ.get("ACT_RUNS", str(HERE / "act_runs")))
JOINTS = ["joint1", "joint2", "joint3", "joint4"]
# Robot URDF limits used on this robot (2026-12-03): joint1 +-90 deg, joint2 lower -2.95; Gate margin 0.05
LIMITS = {"joint1": (-4.7124, -1.5708), "joint2": (-2.95, 1.5708),
          "joint3": (-1.75, 1.3823), "joint4": (-1.30, 2.0420)}
MARGIN = 0.05
CLASSES = ["can", "pet", "carton"]
# Carry pose (joint1~4 as read on this robot): half-folded, camera ahead. Same as replay_episode OBSERVE_POSE;
# reached with a can held on 2026-12-03 (replay --reverse). Verified on the robot, not computed from the URDF.
CARRY_POSE = [-2.3676, -1.96, -0.25, 0.918]
KEYWORDS = {"can": ["캔", "can", "콜라", "음료캔"],
            "carton": ["종이", "우유팩", "팩", "carton", "milk", "paper"]}
BOTTLE_COMMAND = re.compile(
    r"(?<!\w)(?:(?:페트|유리|플라스틱|음료수|물|빈|맥주|소주)\s*병|페트|병|bottles?|pet)"
    r"(?:에서|에게|으로|부터|까지|처럼|을|를|은|는|이|가|도|만|에|의|과|와|로)?"
    r"(?!\w|(?:\s+병)?\s*뚜껑)"
)
MAX_OPEN_SPAN = 0.036  # Full calibrated travel documented in replay_episode.py.


def infer_class(command):
    c = command.lower()
    if any(k in c for k in KEYWORDS["carton"]):
        return "carton"
    if BOTTLE_COMMAND.search(c):
        return "pet"
    if any(k in c for k in KEYWORDS["can"]):
        return "can"
    return None


def verify_decision(cls, result):
    picked = result.get("verify_class")
    if result.get("decision") == "found" and picked is not None and picked != cls:
        return False, "wrong_class"
    return True, None


def box_to_axis(box, w, h):
    x1, y1, x2, y2 = box
    return [(x1 + x2) / (2 * w), y1 / h, y2 / h]


def valid_lens_box(result, h):
    boxes = result.get("boxes") or []
    if result.get("decision") == "found" and len(boxes) == 1:
        _, y1, _, y2 = boxes[0]
        if y2 / h >= 0.45 and (y2 - y1) / h >= 0.12:
            return boxes[0]
    return None


def axis_from_lens(result, w, h):
    box = valid_lens_box(result, h)
    if box is not None:
        return box_to_axis(box, w, h)
    return [-1.0, -1.0, -1.0]


def mask_axis_from_lens(result, h):
    if valid_lens_box(result, h) is not None and result.get("mask_px", 0) >= MIN_PX:
        return result.get("mask_axis", INVALID_AXIS)
    return INVALID_AXIS


def classify_lens_try(cls, result, w, h, *, verify=True, use_mask=False, min_mask_cy=None):
    """Return the outcome and the normalized horizontal center of an ok detection."""
    decision = result.get("decision")
    if decision == "none":
        return "absent", None
    if decision == "ambiguous" or (decision == "found" and len(result.get("boxes") or []) > 1):
        return "ambiguous", None
    if decision != "found":
        return "error", None
    if verify and result.get("verify_class") != cls:
        return "wrong_class", None
    box = valid_lens_box(result, h)
    if box is None:
        return "far", None
    if use_mask or min_mask_cy is not None:
        axis = mask_axis_from_lens(result, h)
        if not axis or axis == INVALID_AXIS or len(axis) != len(INVALID_AXIS) or not all(map(math.isfinite, axis)):
            return "far", None
        if min_mask_cy is not None and axis[1] < min_mask_cy:
            return "far", None
        if use_mask:
            return "ok", axis[0]
    return "ok", box_to_axis(box, w, h)[0]


def decide_target(results, agree, tries):
    """Return None while more tries are needed, or the final outcome."""
    centers = [u for reason, u in results if reason == "ok"]
    if len(centers) >= agree:
        spread = max(centers) - min(centers)
        return "ambiguous" if spread > 0.1 and not math.isclose(spread, 0.1) else "ok"
    if len(results) < tries:
        return None
    reasons = [reason for reason, _ in results]
    return max(("absent", "wrong_class", "ambiguous", "far"), key=reasons.count)


def check_sweep(initial_pose, angle, move, confirm):
    """Keep a confirmed viewpoint and restore joint1 after an unsuccessful sweep."""
    if any(abs(q - rest) >= 0.15 for q, rest in zip(initial_pose[1:], REST[1:])):
        return "absent", None
    joint1 = initial_pose[0]
    lo, hi = LIMITS["joint1"]
    outcome, detection = "absent", None
    moved = False
    restore_failure = None
    try:
        for phase, position in (("plus", joint1 + angle), ("minus", joint1 - angle)):
            if not lo + MARGIN <= position <= hi - MARGIN:
                continue
            moved = True
            failure = move(phase, position)
            if failure:
                outcome, detection = failure, None
                break
            outcome, detection = confirm(phase)
            if outcome == "ok" or detection is None:
                break
    finally:
        if moved and outcome != "ok":
            restore_failure = move("rest", joint1)
    if restore_failure:
        return "HOLD(sweep_restore_failed)", None
    return outcome, detection


def exit_code(status):
    if status in ("DONE(holding)", "DRY_RUN", "LENS_CHECK"):
        return 0
    if status == "DONE(empty)":
        return 2
    if status == "HOLD(target_far)":
        return 4
    return 3 if status.startswith("HOLD(target_") else 1


def retry_empty(status, retries, budget):
    return status == "DONE(empty)" and retries < budget


def retry_lift_target(table, q, floor_z, rise=0.05):
    """Find the nearest joint2-only lift along an ascending, floor-safe arc."""
    start_z = ee_z(table, q)
    # 2026-12-06 real run 195647: closing at the floor hold left z 0.024 < floor 0.03 -> retry refused.
    # Below the floor height is exactly when a lift is needed; only require a finite height and an ascending arc.
    if not math.isfinite(start_z):
        return None
    rest_target, _ = clamp_check([q[0], REST[1], *q[2:]])
    limit = rest_target[1]
    previous_z = start_z
    count = max(1, math.ceil(abs(limit - q[1]) / 0.01))
    for angle in np.linspace(q[1], limit, count + 1)[1:]:
        target, excess = clamp_check([q[0], float(angle), *q[2:]])
        if excess > 0:
            return None
        height = ee_z(table, target)
        if not math.isfinite(height) or height < previous_z:
            break
        if height >= start_z + rise:
            return target
        previous_z = height
    return None


def mask_axis_angle(c, s):
    if math.hypot(c, s) <= 0.05:
        return None
    return 0.5 * math.atan2(s, c)


def draw_lens_overlay(jpg_path, result, mask_axis, valid, out_path):
    try:
        from PIL import Image, ImageDraw, ImageFont
    except ImportError:
        print("WARNING: Pillow unavailable, skipping Lens overlay", file=sys.stderr)
        return False

    with Image.open(jpg_path) as source:
        image = source.convert("RGB")
    w, h = image.size
    if result.get("mask_path"):
        with Image.open(result["mask_path"]) as mask:
            alpha = mask.convert("L").resize(image.size, Image.Resampling.NEAREST)
        alpha = alpha.point(lambda value: value * 96 // 255)
        image = Image.composite(Image.new("RGB", image.size, "lime"), image, alpha)

    draw = ImageDraw.Draw(image)
    selected_box = valid_lens_box(result, h)
    for box in result.get("boxes") or []:
        draw.rectangle(box, outline="lime", width=4 if box == selected_box else 1)

    u, v, c, s, length = mask_axis
    theta = mask_axis_angle(c, s) if valid else None
    if valid:
        cx, cy = u * w, v * h
        if theta is not None:
            half_length = length * H / 2
            dx, dy = half_length * math.cos(theta), half_length * math.sin(theta)
            draw.line((cx - dx, cy - dy, cx + dx, cy + dy), fill="red", width=3)
        draw.ellipse((cx - 3, cy - 3, cx + 3, cy + 3), fill="red", outline="white")

    status = "valid" if valid else "invalid"
    angle = "-" if theta is None else f"{math.degrees(theta):.1f} deg"
    label = (f"{result.get('decision')} / MASK AXIS {status} / "
             f"u={u:.3f} v={v:.3f} θ={angle} e={math.hypot(c, s):.3f} L={length:.3f}")
    caption = f"{label}\n{result.get('command', '')}"
    if "verify_class" in result:
        caption += f"\nVERIFY: {result['verify_class'] or 'unavailable'}"
    try:
        font = ImageFont.truetype("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc", 16)
    except OSError:
        font = ImageFont.load_default()
        caption = caption.encode("ascii", "backslashreplace").decode("ascii")
    draw.multiline_text((8, 8), caption, font=font, fill="white", stroke_width=2, stroke_fill="black")
    image.save(out_path, quality=95)
    return True


def jpeg_size(path):
    try:
        from PIL import Image
    except ImportError:
        try:
            import cv2
        except ImportError as exc:
            raise ValueError("axis features require Pillow or NumPy and OpenCV") from exc
        image = cv2.imdecode(np.frombuffer(path.read_bytes(), dtype=np.uint8), cv2.IMREAD_UNCHANGED)
        if image is None:
            raise ValueError(f"cannot decode {path}")
        h, w = image.shape[:2]
        return w, h
    with Image.open(path) as image:
        image.load()
        return image.size


def env_vector(cls, axis=None, *, mask_axis=None):
    v = [0.0] * 7
    v[CLASSES.index(cls)] = 1.0
    if mask_axis is not None:
        return v[:3] + list(mask_axis) + [0.0]
    if axis is not None:
        v[3:6] = axis
    return v


class Server:
    """JSON-lines subprocess client (same idea as aim_node.LensClient)."""

    def __init__(self, cmd, ready_timeout):
        self.failed = False
        self.p = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, bufsize=1)
        try:
            self.ready = self._read_reply()
        except BaseException:
            self.close()
            raise

    def _read_reply(self):
        line = self.p.stdout.readline()
        while line and not line.lstrip().startswith("{"):
            line = self.p.stdout.readline()
        if not line:
            self.failed = True
            raise RuntimeError("server closed")
        return json.loads(line)

    def ask(self, req):
        try:
            self.p.stdin.write(json.dumps(req) + "\n")
            self.p.stdin.flush()
        except BrokenPipeError as exc:
            self.failed = True
            raise RuntimeError("server closed") from exc
        return self._read_reply()

    @property
    def alive(self):
        return not self.failed and self.p.poll() is None

    def close(self):
        if self.p.poll() is None:
            self.p.terminate()
            try:
                self.p.wait(timeout=5)
            except subprocess.TimeoutExpired:
                self.p.kill()
                self.p.wait()
        self.p.stdout.close()
        try:
            self.p.stdin.close()
        except BrokenPipeError:
            pass


def start_act_server(ckpt, factory=Server):
    # ACT 서버는 팀 tools/act_pick/act_server.py 를 같이 쓴다 (pa22 복사본과 내용이 같아 12-07 정리에서 합침)
    return factory([ACT_PY, str(ACT_SERVER), "--ckpt", ckpt], 120)


def start_lens_server(factory=Server):
    return factory([LENS_PY, "-B", str(HERE / "lens_server.py")], 300)


def clamp_check(q):
    """Clip into limits-margin; return (clipped, worst excess rad)."""
    out, worst = [], 0.0
    for name, v in zip(JOINTS, q):
        lo, hi = LIMITS[name][0] + MARGIN, LIMITS[name][1] - MARGIN
        worst = max(worst, lo - v, v - hi, 0.0)
        out.append(min(max(v, lo), hi))
    return out, worst


def relative_gripper(raw, closed_raw, open_sign):
    return open_sign * (raw - closed_raw)


def gripper_target(predicted, closed_raw, open_sign, open_span):
    g = float(np.clip(predicted, 0.0, open_span))
    return g, closed_raw + open_sign * g


def gripper_follow_check(cmd_hist, state_hist, min_cmd=0.008, ratio=0.5, n=2):
    """Detect consecutive shortfalls using the next cycle's observed state."""
    if ratio == 0:
        return False
    misses = 0
    for cmd, actual in zip(cmd_hist, state_hist[1:]):
        if cmd >= min_cmd and actual < ratio * cmd:
            misses += 1
            if misses >= n:
                return True
        else:
            misses = 0
    return False


AIM_J1_ZERO = -2.356  # pa22 robot only: its joint1 at URDF joint1 = 0 (front); 12-07 pa22 floor-tape FK test ~1 cm. Other robots differ.


def frame_pose(table, q4, frame, j1_zero=AIM_J1_ZERO):
    """base_footprint -> frame transform for lens joints q4 (all four joints, URDF = lens - zero)."""
    zero = np.array([j1_zero, *FG_ZERO[1:]], dtype=float)
    angles = dict(zip(("joint1", "joint2", "joint3", "joint4"), np.asarray(q4, float)[:4] - zero))
    chain, link = [], frame
    while link != "base_footprint":
        link, name, kind, origin, axis = table[link]
        chain.append((name, kind, origin, axis))
    transform = np.eye(4)
    for name, kind, origin, axis in reversed(chain):
        transform = transform @ origin
        if kind in ("revolute", "continuous") and name in angles:
            transform[:3, :3] = transform[:3, :3] @ _axang(axis, angles[name])
    return transform


def geom_aim_j1(table, q4, u, v, K, z_obj, camera="camera_color_optical_frame", j1_zero=AIM_J1_ZERO):
    """2026-12-07: joint1 that puts the arm plane through the target, not the camera axis.

    The wrist camera sits ~3 cm beside the arm plane, so centring the pixel left the gripper
    ~2.8 cm beside the carton (run 20261207_110958). Ray through pixel (u, v) -> plane z = z_obj
    in base_footprint -> bearing from the joint1 axis. Returns (lens_j1, target_xyz) or (None, None).
    """
    fx, cx, fy, cy = float(K[0]), float(K[2]), float(K[4]), float(K[5])
    cam = frame_pose(table, q4, camera, j1_zero)
    ray = cam[:3, :3] @ np.array([(u - cx) / fx, (v - cy) / fy, 1.0])
    if ray[2] > -1e-6:
        return None, None
    scale = (z_obj - cam[2, 3]) / ray[2]
    if not scale > 0:
        return None, None
    target = cam[:3, 3] + scale * ray
    child = next(link for link, entry in table.items() if entry[1] == "joint1")
    axis_xy = frame_pose(table, q4, child, j1_zero)[:2, 3]
    bearing = math.atan2(target[1] - axis_xy[1], target[0] - axis_xy[0])
    return bearing + j1_zero, target


def act_input_state(state, lock, virtual_j1):
    """2026-12-07: with --lock-j1 --virtual-j1 REF the ACT sees joint1 = REF (front) instead of the
    turned real joint1 (rotational symmetry: joint2-4 do not depend on joint1). Real state is unchanged."""
    if lock is None or virtual_j1 is None:
        return state
    out = list(state)
    out[0] = float(virtual_j1)
    return out


def lock_joint1(chunk, j1):
    """2026-12-07 --lock-j1: copy of chunk with column 0 (joint1) set to j1; joint2-4/gripper unchanged."""
    j1 = float(j1)
    if not math.isfinite(j1):
        raise ValueError("lock_joint1 needs a finite joint1")
    out = np.array(chunk, dtype=float, copy=True)
    out[:, 0] = j1
    return out


def lock_j1_value(q, lo=LIMITS["joint1"][0], hi=LIMITS["joint1"][1]):
    """Joint1 lock from a measured arm state -> (value, None) or (None, HOLD status)."""
    try:
        j1 = float(q[0])
    except (TypeError, ValueError, IndexError):
        return None, "HOLD(lock_j1_invalid)"
    if not math.isfinite(j1):
        return None, "HOLD(lock_j1_invalid)"
    if not lo <= j1 <= hi:
        return None, "HOLD(lock_j1_limit)"
    return j1, None


def arm_chunk(chunk, steps):
    return chunk[:steps, :4]


def smooth_arm(q0, arm, window):
    if window <= 1:
        return arm
    seq = np.vstack((q0, arm))
    left = window // 2
    padded = np.pad(seq, ((left, window - 1 - left), (0, 0)), mode="edge")
    windows = np.lib.stride_tricks.sliding_window_view(padded, window, axis=0)
    return windows.mean(axis=-1)[1:]


def model_arrival(g_hist, open_min, close_drop):
    gmax = max(g_hist)
    return gmax >= open_min and g_hist[-1] <= gmax - close_drop, gmax


def split_trajectory_step(current, target, duration, min_first, vmax):
    midpoint = [(start + end) / 2 for start, end in zip(current, target)]
    half_step = max(abs(end - start) for start, end in zip(current, target)) / 2
    first = max(min_first, duration / 2, half_step / vmax)
    second = max(duration - first, half_step / vmax, 0.001)
    return [midpoint, target], [first, second]


def return_path(path, current, vmax):
    poses = list(reversed(path))
    dts, prev = [], np.array(current)
    for i, pose in enumerate(poses):
        point = np.array(pose)
        step = float(np.max(np.abs(point - prev)))
        dts.append(max(0.3, step / vmax, 0.5 if i == 0 else 0.0))
        prev = point
    return poses, dts


ACTION_PERIOD = 0.1
STREAM_PERIOD = 0.2
STREAM_MOVE_TIME = 0.25
STREAM_TIMEOUT = 0.5
STREAM_STALE = 0.5
# 2026-12-06 real run 203731: Wi-Fi camera jitter gave img_age 0.505 s (topic avg 10 Hz) -> stream loop HOLD.
# Joint states keep the 0.5 s safety limit; the image only feeds the next ACT query, so allow a longer image limit (1.0 s).
STREAM_IMG_STALE = 1.0  # user 2026-12-06: 1.5 s too long -> 1.0 s
STREAM_QUERY_PERIOD = 0.25
STREAM_REPLY_TIMEOUT = 6.0


class StreamTargets:
    """Select predictions for the same 10 Hz action tick at 5 Hz."""

    def __init__(self, epoch, k):
        self.epoch = epoch
        self.k = k
        self.chunks = []
        self.next_send = epoch

    def tick(self, now):
        return math.floor((now - self.epoch) / ACTION_PERIOD + 1e-9)

    def add(self, start, chunk):
        self.chunks.append((start, chunk))

    def take(self, now):
        tick = self.tick(now)
        self.chunks = [(start, chunk) for start, chunk in self.chunks if start + len(chunk) > tick]
        if now < self.next_send:
            return None
        candidates = [chunk[tick - start] for start, chunk in self.chunks if start <= tick]
        if not candidates:
            return None
        # ACT Algorithm 2 gives the oldest prediction index zero.
        weights = np.exp(-self.k * np.arange(len(candidates)))
        self.next_send = now + STREAM_PERIOD
        return np.average(candidates, axis=0, weights=weights)


def stream_step(current, target, max_step):
    current = np.asarray(current)
    delta = np.asarray(target) - current
    distance = np.max(np.abs(delta))
    return target if distance <= max_step else current + delta * (max_step / distance)


def ask_act_async(act, image, state, env):
    reply = Future()

    def ask():
        try:
            reply.set_result(act.ask({"jpeg_b64": base64.b64encode(image).decode(),
                                      "state": state, "env": env}))
        except Exception as exc:
            reply.set_exception(exc)

    Thread(target=ask, daemon=True).start()
    return reply


def main(argv=None, servers=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--command", required=True, help='e.g. "캔을 집어"')
    ap.add_argument("--class", dest="cls", choices=CLASSES, help="override the class guessed from --command")
    ap.add_argument("--ckpt", default=os.environ.get("ACT_CKPT"),
                    help=".../pretrained_model (default: $ACT_CKPT)")
    ap.add_argument("--execute", action="store_true")
    ap.add_argument("--stream", action="store_true", help="send ACT approach as 5 Hz Safety Gate steps")
    ap.add_argument("--sweep", action=argparse.BooleanOptionalAction, default=True,
                    help="check either side when the target is absent")
    ap.add_argument("--sweep-angle", type=float, default=0.5, help="joint1 sweep offset in radians")
    ap.add_argument("--retry-empty", type=int, default=2,
                    help="Lens-confirmed retries after an empty grasp (0 disables retry and empty return)")
    ap.add_argument("--min-mask-cy", type=float, default=0.45,
                    help="minimum normalized vertical mask center for target confirmation")
    ap.add_argument("--settle-tol", type=float, default=0.08,
                    help="maximum per-joint arrival error in radians")
    ap.add_argument("--record", action=argparse.BooleanOptionalAction, default=True,
                    help="record executed picks for review")
    ap.add_argument("--record-dir", type=Path, default=DEFAULT_ROOT,
                    help="directory for autonomous episodes")
    ap.add_argument("--ens-k", type=float, default=0.01, help="ACT temporal ensemble decay")
    ap.add_argument("--stream-resume", type=int, default=3, help="maximum stream timeout recoveries")
    ap.add_argument("--gripper-mode", choices=["rule", "model"], default="rule",
                    help="rule for recycle_v2 (default), model for real_v3 relative gripper actions")
    ap.add_argument("--gripper-closed", type=float,
                    help="closed raw value for this session (default: /gripper_calib)")
    ap.add_argument("--gripper-open-sign", type=int, choices=[1, -1], metavar="{+1,-1}",
                    help="opening direction override (default: /gripper_calib)")
    ap.add_argument("--open-span", type=float, default=0.026)
    ap.add_argument("--grip-follow-ratio", type=float, default=0.5,
                    help="minimum actual-to-command opening ratio (0 = off)")
    ap.add_argument("--grip-follow-min", type=float, default=0.008,
                    help="minimum opening command to check")
    ap.add_argument("--grip-follow-n", type=int, default=2,
                    help="consecutive gripper shortfalls before stopping")
    ap.add_argument("--open-min", type=float, default=0.015, help="model arrival minimum gripper opening")
    ap.add_argument("--close-drop", type=float, default=0.005, help="model arrival drop from peak opening")
    ap.add_argument("--floor-z", type=float, default=0.03, help="end-effector floor height in m (0 = off)")
    ap.add_argument("--urdf", default=DEFAULT_URDF, help="robot URDF for the floor guard")
    ap.add_argument("--grasp-zmax", type=float, default=0.15,
                    help="model grasp only when end-effector z <= this (m; 0 = off). Demos: rule first fires at z <= 0.136")
    ap.add_argument("--no-aim", action="store_true", help="skip turning joint1 toward the Lens-0 target first")
    ap.add_argument("--aim-geom", action="store_true",
                    help="aim the arm plane (not the camera axis) at the target via camera FK + ground plane")
    ap.add_argument("--aim-z", type=float, default=0.04, help="target point height above floor for --aim-geom [m]")
    ap.add_argument("--virtual-j1", type=float, default=None,
                    help="with --lock-j1: joint1 value shown to ACT (e.g. -2.36 = front); default real joint1")
    ap.add_argument("--lock-j1", action="store_true",
                    help="keep joint1 at its measured value when ACT starts (aim sets it); ACT drives joint2-4 and gripper")
    ap.add_argument("--no-lens", action="store_true", help="skip Lens-0 (ACT only)")
    ap.add_argument("--verify-class", action=argparse.BooleanOptionalAction, default=True,
                    help="verify the Lens-0 selection using a crop")
    ap.add_argument("--lens-tries", type=int, default=3, help="maximum number of fresh Lens frames")
    ap.add_argument("--lens-agree", type=int, default=2, help="number of valid Lens detections required")
    ap.add_argument("--lens-check", action="store_true", help="capture one camera frame and save a Lens overlay")
    ap.add_argument("--lens-check-loop", type=int, metavar="N",
                    help="run a Lens check on N fresh camera frames with numbered overlays")
    axis_modes = ap.add_mutually_exclusive_group()
    axis_modes.add_argument("--env-axis", action="store_true", help="include the Lens-0 axis in the ACT env vector")
    axis_modes.add_argument("--env-mask-axis", action="store_true",
                            help="include the Lens-0 mask axis in the 9-value ACT env vector")
    ap.add_argument("--exec-steps", type=int, default=10, help="chunk points executed per cycle (10 Hz)")
    ap.add_argument("--smooth", type=int, default=None,
                    help="arm moving-average window in model mode (default 5; <=1 off; rule mode off)")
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
    ap.add_argument("--hold-return", choices=["rest", "none"], default="none",
                    help="after an ACT hold or error, retrace the arm path to rest (default: none; manual: rest command)")
    ap.add_argument("--think", action=argparse.BooleanOptionalAction, default=True)
    ap.add_argument("--zero-gripper-state", action=argparse.BooleanOptionalAction, default=True,
                    help="send 0 as the gripper input (must match training; recycle_v2 = on)")
    a = ap.parse_args(argv)
    if a.sweep and (not math.isfinite(a.sweep_angle) or a.sweep_angle <= 0):
        ap.error("--sweep-angle must be finite and positive")
    if not 0 <= a.min_mask_cy <= 1:
        ap.error("--min-mask-cy must be between 0 and 1")
    if not math.isfinite(a.settle_tol) or a.settle_tol <= 0:
        ap.error("--settle-tol must be finite and positive")
    if a.retry_empty < 0:
        ap.error("--retry-empty must be nonnegative")
    if a.lens_check_loop is not None:
        if a.lens_check_loop < 1:
            ap.error("--lens-check-loop must be positive")
        a.lens_check = True
    if a.lens_check:
        if a.no_lens:
            ap.error("--lens-check cannot be used with --no-lens")
    elif not a.ckpt:
        ap.error("--ckpt is required (or set ACT_CKPT)")
    if not a.lens_check and not a.no_lens and not 1 <= a.lens_agree <= a.lens_tries:
        ap.error("--lens-tries must be positive and --lens-agree must be between 1 and --lens-tries")
    if not a.lens_check and (a.env_axis or a.env_mask_axis):
        if a.no_lens:
            flag = "--env-mask-axis" if a.env_mask_axis else "--env-axis"
            ap.error(f"{flag} cannot be used with --no-lens")
        if not a.no_aim:
            print("WARNING: aim changes the start pose; v4 demos start without aim", file=sys.stderr)

    cls = a.cls or infer_class(a.command)
    if cls is None and not a.lens_check:
        ap.error("could not tell can/pet/carton from --command; add --class")
    if a.stream:
        if not math.isfinite(a.ens_k) or a.ens_k < 0 or a.stream_resume < 0:
            ap.error("--ens-k and --stream-resume must be finite and nonnegative")
        if not math.isfinite(a.vmax) or a.vmax <= 0 or a.max_cycles <= 0:
            ap.error("--stream requires positive --vmax and --max-cycles")
    if not math.isfinite(a.open_span) or not 0 < a.open_span <= MAX_OPEN_SPAN:
        ap.error(f"--open-span must be finite and in (0, {MAX_OPEN_SPAN}] m")
    model_gripper = not a.lens_check and a.gripper_mode == "model"
    check_grip_follow = model_gripper and a.execute and a.grip_follow_ratio != 0
    if check_grip_follow:
        if not math.isfinite(a.grip_follow_ratio) or a.grip_follow_ratio < 0:
            ap.error("--grip-follow-ratio must be finite and nonnegative")
        if not math.isfinite(a.grip_follow_min) or a.grip_follow_min < 0:
            ap.error("--grip-follow-min must be finite and nonnegative")
        if a.grip_follow_n < 1:
            ap.error("--grip-follow-n must be positive")
    window = (5 if a.smooth is None else a.smooth) if model_gripper else 1
    floor_table = None
    floor_enabled = a.floor_z > 0
    if model_gripper:
        if a.exec_steps <= 0:
            ap.error("--exec-steps must be positive in model gripper mode")
        print("WARNING: --zero-gripper-state is ignored in model gripper mode", file=sys.stderr)
    retry_supported = not a.lens_check and not a.no_lens and a.execute and a.retry_empty > 0
    if floor_enabled or retry_supported or (model_gripper and a.grasp_zmax > 0):
        try:
            floor_table = load_urdf(a.urdf)
        except OSError as exc:
            ap.error(f"cannot load --urdf: {exc}")

    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CompressedImage
    if a.execute:
        from std_msgs.msg import Empty
    if not a.lens_check:
        from sensor_msgs.msg import JointState, CameraInfo
        from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
        try:
            from recycle_interfaces.msg import SafetyEvent
        except ImportError:
            SafetyEvent = None
        try:
            from recycle_interfaces.msg import SafetyStatus
        except ImportError:
            SafetyStatus = None
        if a.stream and a.execute:
            if SafetyStatus is None:
                ap.error("--stream --execute requires recycle_interfaces SafetyStatus")
            if not hasattr(SafetyEvent, "source_stamp") or not hasattr(SafetyEvent, "source"):
                ap.error("--stream --execute requires tagged SafetyEvent messages")

    run_stamp = time.strftime("%Y%m%d_%H%M%S")
    run = RUNS_DIR / run_stamp
    if servers is not None:
        suffix = 0
        while run.exists():
            suffix += 1
            run = RUNS_DIR / f"{run_stamp}_{suffix}"
    run.mkdir(parents=True, exist_ok=True)
    logf = (run / "log.jsonl").open("w")

    def log(**kw):
        kw["t"] = time.time()
        logf.write(json.dumps(kw, ensure_ascii=False) + "\n")
        logf.flush()

    recorder = None
    record_ticks = False
    record_failed = False
    first_recorded_at = None
    record_source_clock = None

    def source_stamp(msg):
        stamp = getattr(getattr(msg, "header", None), "stamp", None)
        return (stamp.sec + stamp.nanosec * 1e-9
                if stamp is not None and (stamp.sec or stamp.nanosec) else None)

    st = {"js": None, "img": None, "img_t": 0.0, "info": None, "events": []}
    def on_img(m):
        st["img"], st["img_t"] = bytes(m.data), time.monotonic()
        st["n_img"] = st.get("n_img", 0) + 1
        st["img_stamp"] = source_stamp(m)
    def on_js(m):
        st["js"], st["js_t"] = dict(zip(m.name, m.position)), time.monotonic()
        st["n_js"] = st.get("n_js", 0) + 1
        st["js_stamp"] = source_stamp(m)

    def recording_error(exc):
        nonlocal record_ticks, record_failed
        record_ticks = False
        record_failed = True
        log(event="record_error", error=str(exc))
        print(f"Recorder error: {exc}", file=sys.stderr, flush=True)

    def record_sample():
        nonlocal first_recorded_at, record_source_clock
        if recorder is None or record_failed or st["img"] is None or st["js"] is None:
            return
        img_t, js_t = st["img_t"], st["js_t"]
        if time.monotonic() - min(img_t, js_t) >= STREAM_STALE:
            return
        stamp, feedback_stamp = st["img_stamp"], st["js_stamp"]
        paired = stamp is not None and feedback_stamp is not None
        if abs(stamp - feedback_stamp if paired else img_t - js_t) > 0.1:
            return
        state = [st["js"].get(j, math.nan) for j in (*JOINTS, "gripper_left_joint")]
        if not all(map(math.isfinite, state)):
            return
        if record_source_clock is None:
            record_source_clock = stamp is not None
        if record_source_clock and stamp is None:
            return
        clock = stamp if record_source_clock else img_t
        try:
            if recorder.sample(clock, st["img"], state[:4], state[4]) and first_recorded_at is None:
                first_recorded_at = img_t
        except Exception as exc:
            recording_error(exc)

    def stop_recording():
        nonlocal record_ticks
        if recorder is not None:
            record_sample()
            try:
                recorder.stop()
            except Exception as exc:
                recording_error(exc)
            record_ticks = False

    def on_event(m):
        st["events"].append((m.channel, m.verdict, m.reason, getattr(m, "source", "")))
        if a.stream and a.execute:
            stamp = m.source_stamp
            st["stream_events"].append((m.channel, m.verdict, m.reason, m.source,
                                        stamp.sec * 10**9 + stamp.nanosec))

    def on_gate_status(m):
        st["gate_status"] = m, time.monotonic()

    st.update(js_t=0.0, stream_events=[], gate_status=(None, -math.inf))
    node = stop_node = arm_pub = grip_pub = None
    stop_requested = False

    class StopRequested(Exception):
        pass

    def on_stop(_msg):
        nonlocal stop_requested
        stop_requested = True

    def check_stop():
        # Poll the stop subscription independently of camera and joint-state traffic.
        if stop_node is not None and not stop_requested:
            rclpy.spin_once(stop_node, timeout_sec=0)
        if stop_requested:
            raise StopRequested

    def spin_once(timeout):
        check_stop()
        rclpy.spin_once(node, timeout_sec=timeout)
        # 2026-12-06 real runs 202720/202904/203208: stream loop went stale while topics were 10/27 Hz.
        # rclpy.spin_once handles one callback per call -> drain whatever else is already queued.
        for _ in range(50):
            before = st.get("n_cb", 0)
            rclpy.spin_once(node, timeout_sec=0.0)
            if st.get("n_cb", 0) == before:
                break
        if record_ticks:
            record_sample()
        check_stop()

    def spin(sec):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            spin_once(0.02)

    def fresh_frame(after, timeout=6.0):
        nonlocal record_ticks
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            spin_once(0.02)
            if st["img"] is not None and st["img_t"] > after and (a.lens_check or st["js"] is not None):
                if recorder is not None and not record_ticks and not record_failed:
                    record_sample()
                    record_ticks = not record_failed
                return st["img"], None if a.lens_check else dict(st["js"])
        return None, None

    def q_now():
        return [st["js"][j] for j in JOINTS]

    def send_arm(points, dts, label, stamp=None):
        """points: list of 4-joint targets; dts: seconds between consecutive points (first from now)."""
        if stamp is None and len(points) == 1:
            points, dts = split_trajectory_step(q_now(), points[0], dts[0], 0.5, min(a.vmax, 0.6))
        msg = JointTrajectory()
        if stamp is not None:
            msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 10**9)
        msg.joint_names = JOINTS
        t = 0.0
        for q, dt in zip(points, dts):
            t += dt
            pt = JointTrajectoryPoint()
            pt.positions = [float(v) for v in q]
            pt.time_from_start.sec, pt.time_from_start.nanosec = divmod(round(t * 1e9), 10**9)
            msg.points.append(pt)
        n0 = len(st["events"])
        if arm_pub is not None:
            check_stop()
            arm_pub.publish(msg)
        return t, n0

    def gate_verdict(n0, wait=1.5):
        end = time.monotonic() + wait
        while time.monotonic() < end:
            spin_once(0.02)
            for ch, verdict, reason, source in st["events"][n0:]:
                if ch == "arm" and source in ("", "topic"):
                    return verdict, reason
        return None, None

    def wait_arm_motion(tt, n0):
        verdict, reason = gate_verdict(n0)
        if verdict in ("reject", "stop"):
            return verdict, reason
        spin(tt + 0.5)
        for ch, verdict_after, reason_after, source in st["events"][n0:]:
            if ch == "arm" and source in ("", "topic") and verdict_after in ("reject", "stop"):
                return verdict_after, reason_after
        return verdict, reason

    def move_and_settle(target, duration, label, *, busy_retries=0):
        for attempt in range(busy_retries + 1):
            sent_at = time.monotonic()
            tt, n0 = send_arm([target], [duration], label)
            verdict, why = gate_verdict(n0)
            log(event=label, target=target, duration_s=tt, verdict=verdict, reason=why)
            if (attempt == busy_retries or verdict != "reject"
                    or not (why or "").startswith("이전 arm 궤적 실행 중")):
                break
            rejected_at = time.monotonic()
            while time.monotonic() - rejected_at < 3.0:
                spin_once(0.02)
                gate, gate_time = st["gate_status"]
                if gate is not None and gate_time > rejected_at and not gate.arm_busy:
                    break
            else:
                return "HOLD(gate_busy)"
        if verdict in ("reject", "stop"):
            return "HOLD(gate_reject)"
        spin(max(0.0, sent_at + tt + 0.5 - time.monotonic()))
        deadline = time.monotonic() + 1.5
        while True:
            actual = [st["js"].get(j, math.nan) for j in JOINTS]
            errors = [abs(q - goal) for q, goal in zip(actual, target)]
            valid = (st["js_t"] > sent_at and time.monotonic() - st["js_t"] < STREAM_STALE
                     and all(map(math.isfinite, actual)))
            rejected = any(ch == "arm" and source in ("", "topic") and v in ("reject", "stop")
                           for ch, v, _, source in st["events"][n0:])
            if rejected:
                return "HOLD(gate_reject)"
            if valid and max(errors) <= a.settle_tol:
                return None
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                reason = "motion_not_reached" if valid else "stale_frame"
                log(event=reason, label=label, actual=actual, target=target,
                    error=errors, tolerance=a.settle_tol)
                return f"HOLD({reason})"
            spin_once(min(0.02, remaining))

    def return_along_path(poses, label, event):
        check_stop()
        back, dts = return_path(poses, q_now(), a.vmax)
        tt, n0 = send_arm(back, dts, event)
        v, why = wait_arm_motion(tt, n0)
        print(f"{label}: {len(back)} poses, {tt:.1f} s, Gate {v}: {why}")
        log(event=event, poses=back, verdict=v, reason=why)
        return v

    def return_empty_to_rest(path):
        verdict = return_along_path(path, "EMPTY RETURN to rest", "empty_return")
        if verdict in ("reject", "stop"):
            return "HOLD(gate_reject)"
        if time.monotonic() - st["js_t"] >= STREAM_STALE:
            return "HOLD(stale_frame)"
        if not rest_reached(rest_error(q_now())):
            poses, _ = plan_rest(q_now())
            for target in poses:
                delta = max(abs(x - y) for x, y in zip(target, q_now()))
                failure = move_and_settle(target, max(1.5, delta / a.vmax), "empty_rest")
                if failure:
                    return failure
            if not rest_reached(rest_error(q_now())):
                return "HOLD(rest_not_reached)"
        return None

    def stop_act(path):
        stop_recording()
        check_stop()
        if a.execute and a.hold_return == "rest" and len(path) > 1:
            return_along_path(path, "HOLD RETURN to rest", "hold_return")
        return 1

    def send_gripper(target, dur, stamp=None):
        g = JointTrajectory()
        if stamp is not None:
            g.header.stamp.sec, g.header.stamp.nanosec = divmod(stamp, 10**9)
        g.joint_names = ["gripper_left_joint"]
        points, dts = [[target]], [dur]
        if stamp is None:
            current = st["js"]["gripper_left_joint"]
            points, dts = split_trajectory_step([current], [target], dur, 0.3, 0.025)
        total = 0.0
        for point, dt in zip(points, dts):
            total += dt
            pt = JointTrajectoryPoint()
            pt.positions = [float(point[0])]
            pt.time_from_start.sec, pt.time_from_start.nanosec = divmod(round(total * 1e9), 10**9)
            g.points.append(pt)
        if grip_pub is not None:
            check_stop()
            grip_pub.publish(g)
        return total

    def gripper(target, label):
        now = st["js"].get("gripper_left_joint")
        dur = max(1.5, abs(target - now) / 0.025)
        n0 = len(st["events"])
        dur = send_gripper(target, dur)
        print(f"GRIPPER {label}: {now:.4f} -> {target:.4f}")
        spin(dur + 0.8)
        got = st["js"].get("gripper_left_joint")
        log(event="gripper", label=label, target=target, after=got)
        if label == "close":
            rejected = any(ch == "gripper" and source in ("", "topic")
                           and verdict in ("reject", "stop")
                           for ch, verdict, _, source in st["events"][n0:])
            if rejected or got is None or not math.isfinite(got) or not (
                a.gripper_open_sign * (now - got) >= 0.003
            ):
                return None
        return got

    def gate_stream_enabled():
        from rclpy.parameter_client import AsyncParameterClient

        client = AsyncParameterClient(node, "/safety_gate")
        if not client.wait_for_services(timeout_sec=2.0):
            return False
        reply = client.get_parameters(["stream.enabled", "stream.allow_hardware", "use_sim_time"])
        deadline = time.monotonic() + 2.0
        while not reply.done() and time.monotonic() < deadline:
            spin_once(0.02)
        if not reply.done() or reply.exception() is not None:
            return False
        requested, hardware, sim = reply.result().values
        return requested.bool_value and (hardware.bool_value or sim.bool_value)

    def run_stream(act, env, path):
        after = time.monotonic()
        n_img0, n_js0, spins = st.get("n_img", 0), st.get("n_js", 0), 0
        while time.monotonic() < after + 6.0:
            spin_once(0.02)
            spins += 1
            if (st["js_t"] > max(after, time.monotonic() - STREAM_STALE)
                    and st["img_t"] > max(after, time.monotonic() - STREAM_IMG_STALE)):
                break
        else:
            # 2026-12-06 diag: real runs 202720/202904 timed out here while topics were 10/27 Hz
            now = time.monotonic()
            diag = dict(img_age=now - st["img_t"], js_age=now - st.get("js_t", 0.0), waited=now - after,
                        new_img=st.get("n_img", 0) - n_img0, new_js=st.get("n_js", 0) - n_js0, spins=spins,
                        stale_limit=STREAM_STALE)
            print(f"STREAM entry stale: {diag}")
            log(event="stream_entry_stale", **diag)
            return "HOLD(stale_frame)"
        started = time.monotonic()
        targets = StreamTargets(started, a.ens_k)
        next_query = started
        latest_query = -math.inf
        prediction_after = started
        future = None
        queries = resumes = 0
        budget = a.max_cycles if a.execute else min(a.max_cycles, 3)
        expected_cols = 5 if model_gripper else 4
        need_gripper = model_gripper or a.execute or not a.zero_gripper_state
        joint_names = JOINTS + (["gripper_left_joint"] if need_gripper else [])
        last_send = last_accept = -math.inf
        last_stamp = 0
        waiting_idle = started if a.execute else None
        draining = False
        sent = False
        pending = {}
        issued = set()
        timeout_goals = set()
        latest_goals = {}
        last_arm_target = None
        reach = math.inf
        g_hist, grip_state_hist = [], []
        calm = stall = floor_hits = 0
        last_motion_check = started
        last_motion_q = None
        st["stream_events"].clear()
        loop_n, loop_prev, loop_max = 0, time.monotonic(), 0.0
        try:
            while True:
                spin_once(0.01)
                now = time.monotonic()
                loop_n += 1
                loop_max = max(loop_max, now - loop_prev)
                loop_prev = now
                js = st["js"]
                if (js is None or now - st["js_t"] >= STREAM_STALE or now - st["img_t"] >= STREAM_IMG_STALE
                        or not all(math.isfinite(js.get(j, math.nan)) for j in joint_names)):
                    # 2026-12-06 diag: stream loop stale on real robot (runs 202720..203448)
                    diag = dict(img_age=now - st["img_t"], js_age=now - st.get("js_t", 0.0),
                                loops=loop_n, max_loop_s=loop_max, since_start=now - started,
                                n_img=st.get("n_img", 0), n_js=st.get("n_js", 0),
                                js_none=js is None,
                                bad_joint=None if js is None else [j for j in joint_names
                                                                    if not math.isfinite(js.get(j, math.nan))])
                    print(f"STREAM loop stale: {diag}")
                    log(event="stream_loop_stale", **diag)
                    return "HOLD(stale_frame)"
                q = np.array([js[j] for j in JOINTS])
                actual_g = (relative_gripper(js["gripper_left_joint"], a.gripper_closed, a.gripper_open_sign)
                            if model_gripper else 0.0)

                events = st["stream_events"]
                st["stream_events"] = []
                for channel, verdict, reason, source, stamp in events:
                    key = (stamp, channel)
                    if key not in issued:
                        continue
                    if verdict in ("accept", "reject"):
                        pending.pop(key, None)
                        if verdict == "reject" or source != "stream":
                            log(event="stream_gate_reject", channel=channel, reason=reason, source=source)
                            return "HOLD(gate_reject)"
                        if key in latest_goals:
                            latest_goals[key] = "accepted"
                        last_accept = now
                    elif verdict == "stop":
                        if key in timeout_goals and reason.startswith("취소됨"):
                            continue
                        if source != "stream" or not (
                                reason.startswith("연속 명령이 ") or
                                (key in latest_goals and reason.startswith("취소됨"))):
                            log(event="stream_gate_stop", channel=channel, reason=reason)
                            return "HOLD(gate_reject)"
                        timeout_goals.add(key)
                        if key in latest_goals:
                            latest_goals[key] = "canceled"
                        waiting_idle = now
                        log(event="stream_timeout", channel=channel, reason=reason)

                gate, gate_time = st["gate_status"]
                if a.execute and gate is not None and (gate.estop_latched or not gate.heartbeat_ok):
                    return "HOLD(gate_reject)"
                if a.execute and now - max(gate_time, started) > 1.5:
                    return "HOLD(gate_status)"
                if waiting_idle is None and any(now - published >= STREAM_TIMEOUT for published in pending.values()):
                    log(event="stream_timeout", reason="missing Gate verdict")
                    waiting_idle = now

                if future is not None and future.done():
                    try:
                        reply = future.result()
                        ms = reply.get("ms")
                        log(event="stream_inference", query=queries, ms=ms,
                            wall_ms=(now - latest_query) * 1000, error=reply.get("error"))
                        print(f"ACT stream query {queries}: server {ms} ms")
                        if draining or waiting_idle is not None:
                            continue
                        if "error" in reply:
                            return "ERROR(act)"
                        chunk = np.array(reply["chunk"], dtype=float)
                    except (KeyError, TypeError, ValueError, RuntimeError, OSError) as exc:
                        log(event="stream_act_error", reason=str(exc))
                        return "ERROR(act)"
                    finally:
                        future = None
                    if (chunk.ndim != 2 or not len(chunk) or chunk.shape[1] != expected_cols
                            or not np.isfinite(chunk).all()):
                        return "ERROR(act_chunk)"
                    if st.get("lock_j1") is not None:
                        chunk = lock_joint1(chunk, st["lock_j1"])
                    if latest_query >= prediction_after:
                        if max(clamp_check(row[:4].tolist())[1] for row in chunk) > a.max_excess:
                            log(event="stream_limit", reason="ACT chunk exceeds a joint limit")
                            return "HOLD(limit)"
                        targets.add(targets.tick(latest_query), chunk)
                        reach = float(np.max(np.abs(chunk[-1, :4] - q)))
                elif future is not None and now - latest_query >= STREAM_REPLY_TIMEOUT:
                    return "ERROR(act_timeout)"

                if waiting_idle is not None:
                    idle_after = max(waiting_idle, last_accept + STREAM_MOVE_TIME)
                    if gate is None or gate_time <= idle_after or gate.arm_busy:
                        if now - waiting_idle > 2.0:
                            return "HOLD(gate_busy)"
                        continue
                    if draining and not timeout_goals and not pending:
                        if future is not None or not all(v == "accepted" for v in latest_goals.values()):
                            continue
                        error = np.abs(q - last_arm_target)
                        if np.all(error <= 0.03):
                            return "ARRIVED"
                        log(event="stream_timeout", reason="last arm target not reached",
                            joint_error=error.tolist())
                    waiting_idle = None
                    if sent:
                        if resumes >= a.stream_resume:
                            return "HOLD(stream_timeout)"
                        resumes += 1
                        print(f"STREAM resume {resumes}/{a.stream_resume} from {q.round(3).tolist()}")
                        log(event="stream_resume", count=resumes, state=q.tolist())
                        draining = False
                        timeout_goals.clear()
                        issued.clear()
                        latest_goals.clear()
                        targets.chunks.clear()
                        pending.clear()
                        last_send = -math.inf
                        prediction_after = next_query = now
                        budget = max(budget, queries + 1)
                        last_motion_check, last_motion_q = now, q
                        reach = math.inf
                        calm = stall = floor_hits = 0
                        g_hist.clear()
                        grip_state_hist.clear()

                if not draining and queries < budget and future is None and now >= next_query:
                    grip_state = actual_g if model_gripper else (
                        0.0 if a.zero_gripper_state else js.get("gripper_left_joint", 0.0))
                    state = [*q.tolist(), grip_state]
                    future = ask_act_async(act, st["img"], act_input_state(state, st.get("lock_j1"), a.virtual_j1), env)
                    latest_query = now
                    next_query = now + STREAM_QUERY_PERIOD
                    queries += 1

                if not a.execute:
                    if queries == budget and future is None:
                        return "DRY_RUN"
                    continue

                desired = targets.take(now)
                if desired is None:
                    if queries == budget and future is None and not targets.chunks:
                        if not sent:
                            return "HOLD(stream_empty)"
                        draining = True
                        waiting_idle = max(now, last_send + STREAM_MOVE_TIME)
                    elif math.isfinite(last_send) and now - last_send >= STREAM_TIMEOUT:
                        # The goal may have completed before Gate's watchdog ran.
                        waiting_idle = now
                    continue

                target, excess = clamp_check(desired[:4].tolist())
                if excess > a.max_excess:
                    log(event="stream_limit", excess=excess)
                    return "HOLD(limit)"
                step = stream_step(q, target, min(0.09, min(a.vmax, 0.6) * STREAM_MOVE_TIME))
                held = 0
                if floor_enabled:
                    [step], held, heights = floor_hold(floor_table, q, [step], a.floor_z)
                    if held:
                        log(event="stream_floor_hold", z=heights[0])
                _, excess = clamp_check(list(step))
                if excess > 0:
                    return "HOLD(limit)"

                grip_target = None
                if model_gripper:
                    if check_grip_follow:
                        grip_state_hist.append(actual_g)
                        if gripper_follow_check(g_hist, grip_state_hist, a.grip_follow_min,
                                                a.grip_follow_ratio, a.grip_follow_n):
                            log(event="grip_follow_fail", cmd=g_hist[-1], actual=actual_g)
                            return "HOLD(gripper_follow)"
                    _, target = gripper_target(desired[4], a.gripper_closed, a.gripper_open_sign, a.open_span)
                    grip_target = float(stream_step([js["gripper_left_joint"]], [target], 0.0055)[0])

                last_stamp = max(time.time_ns(), last_stamp + 1)
                send_arm([step], [STREAM_MOVE_TIME], "act_stream", stamp=last_stamp)
                last_arm_target = step
                channels = ["arm"]
                if grip_target is not None:
                    send_gripper(grip_target, STREAM_MOVE_TIME, stamp=last_stamp)
                    g_hist.append(relative_gripper(grip_target, a.gripper_closed, a.gripper_open_sign))
                    channels.append("gripper")
                last_send = time.monotonic()
                targets.next_send = last_send + STREAM_PERIOD
                latest_goals.clear()
                for channel in channels:
                    key = (last_stamp, channel)
                    latest_goals[key] = "pending"
                    issued.add(key)
                    pending[key] = last_send
                log(event="stream_step", stamp=last_stamp, target=list(step), gripper=grip_target)
                sent = True

                moved = None
                if last_motion_q is None:
                    last_motion_q = q
                elif now - last_motion_check >= 0.6:
                    moved = float(np.max(np.abs(q - last_motion_q)))
                    if moved >= a.stall_tol:
                        path.append(q.tolist())
                    last_motion_check, last_motion_q = now, q
                if model_gripper:
                    arrived, gmax = model_arrival(g_hist, a.open_min, a.close_drop)
                    if arrived and (a.grasp_zmax <= 0 or ee_z(floor_table, q) <= a.grasp_zmax):
                        draining = True
                    if gmax < a.open_min:
                        continue
                if moved is not None:
                    floor_hits = floor_hits + 1 if held else 0
                    calm = calm + 1 if reach < a.converge_tol else 0
                    stall = stall + 1 if moved < a.stall_tol else 0
                    draining = draining or max(calm, stall) >= 2 or floor_hits >= 3 or (
                        floor_hits >= 2 and moved < a.stall_tol)
                if draining:
                    waiting_idle = last_send + STREAM_MOVE_TIME
        finally:
            if future is not None and not future.done():
                # An interrupted blocking read must never be reused by the pick daemon.
                act.failed = True
                if servers is not None:
                    act.close()
                    servers["act"] = None

    def ask_lens(lens, img, view_jpg, request_mask):
        view_jpg.write_bytes(img)
        request = {"image": str(view_jpg), "command": a.command, "think": a.think}
        if request_mask:
            request["mask"] = True
        if a.verify_class:
            request["verify"] = True
        try:
            result = lens.ask(request)
        finally:
            check_stop()
        fields = {k: result.get(k) for k in ("decision", "boxes", "center", "gen_s", "answer")}
        fields.update({k: result[k] for k in ("verify_class", "verify_answer", "verify_s") if k in result})
        log(event="lens", **fields)
        if a.lens_check:
            print(f"Lens-0: {result.get('decision')} center={result.get('center')} ({result.get('gen_s', 0):.1f} s)")
        return result

    def report_mask_axis(view_jpg, result, h, overlay_path):
        axis = mask_axis_from_lens(result, h)
        valid = axis != INVALID_AXIS
        print(f"MASK AXIS: {axis}" if valid else "MASK AXIS: invalid")
        log(event="mask_axis", axis=axis, mask_px=result.get("mask_px", 0))
        if draw_lens_overlay(view_jpg, {**result, "command": a.command}, axis, valid, overlay_path):
            print(f"OVERLAY: {overlay_path.resolve()}")
        return axis

    def get_lens():
        if servers is not None and servers["lens"] is not None:
            return servers["lens"]
        print("starting Lens-0 server ...")
        new_lens = start_lens_server()
        if servers is not None:
            servers["lens"] = new_lens
        return new_lens

    lens = act = None
    status = "ERROR"
    retries = 0
    sweep_results = []
    mask_axis = None
    retry_path = []
    last_cy = last_u = None

    def start_episode():
        nonlocal recorder, first_recorded_at, record_source_clock
        first_recorded_at = record_source_clock = None
        if a.execute and a.record and not record_failed:
            try:
                recorder = RunRecorder(a.command, cls, closed_raw=a.gripper_closed,
                                       open_sign=a.gripper_open_sign, root=a.record_dir)
            except Exception as exc:
                recording_error(exc)

    def finish_episode(episode_status):
        nonlocal recorder
        if recorder is None:
            return
        active, recorder = recorder, None
        try:
            episode = active.finish(episode_status, sweep_results=sweep_results, retry_count=retries,
                                    act_mask_axis=mask_axis, retry_path=retry_path)
            print(f"REAL_AUTO_EPISODE: {episode}", flush=True)
        except Exception as exc:
            print(f"Recorder error: {exc}", file=sys.stderr, flush=True)
            try:
                log(event="record_error", error=str(exc))
            except Exception as log_exc:
                print(f"Log write error: {log_exc}", file=sys.stderr, flush=True)

    try:
        if not rclpy.ok():
            if servers is None:
                rclpy.init()
            else:
                from rclpy.signals import SignalHandlerOptions
                rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
        node = rclpy.create_node("act_runner")
        if a.execute:
            stop_node = rclpy.create_node("act_runner_stop")
            stop_node.create_subscription(Empty, "/pick/stop", on_stop, 10)
        # 2026-12-06 (Gemini review): count every callback so spin_once can drain the whole queue
        def _counted(fn):
            def wrapped(m):
                st["n_cb"] = st.get("n_cb", 0) + 1
                return fn(m)
            return wrapped
        node.create_subscription(CompressedImage, "/camera/color/image_raw/compressed", _counted(on_img), qos_profile_sensor_data)
        if not a.lens_check:
            node.create_subscription(JointState, "/joint_states",
                                     _counted(on_js), qos_profile_sensor_data)
            node.create_subscription(CameraInfo, "/camera/color/camera_info",
                                     _counted(lambda m: st.__setitem__("info", m)), qos_profile_sensor_data)
            if SafetyEvent is not None:
                node.create_subscription(SafetyEvent, "/safety/events",
                                         _counted(on_event), 50)
            if a.execute and SafetyStatus is not None:
                node.create_subscription(SafetyStatus, "/safety/status", _counted(on_gate_status), 10)
        arm_pub = grip_pub = None
        if a.stream and a.execute and not a.lens_check and not gate_stream_enabled():
            status = "HOLD(stream_disabled)"
            return 1
        if a.execute and not a.lens_check:
            arm_pub = node.create_publisher(JointTrajectory, "/arm_controller/joint_trajectory", 10)
            grip_pub = node.create_publisher(JointTrajectory, "/gripper_controller/joint_trajectory", 10)
        if a.lens_check:
            for i in range(a.lens_check_loop or 1):
                img, _ = fresh_frame(time.monotonic(), timeout=8.0)
                if img is None:
                    print("NO camera frame")
                    status = "HOLD(no_data)"
                    return 1
                if lens is None:
                    lens = get_lens()
                suffix = "" if a.lens_check_loop is None else f"_{i:02d}"
                view_jpg = run / f"lens_view{suffix}.jpg"
                result = ask_lens(lens, img, view_jpg, request_mask=True)
                if a.verify_class:
                    picked = result.get("verify_class")
                    if picked is None:
                        print("VERIFY: unavailable")
                    else:
                        match = " ok" if picked == cls else ""
                        print(f"VERIFY: {picked}{match} ({result.get('verify_s', 0):.1f} s)")
                _, h = jpeg_size(view_jpg)
                report_mask_axis(view_jpg, result, h, run / f"lens_overlay{suffix}.jpg")
            status = "LENS_CHECK"
            return 0

        if a.execute or model_gripper:
            try:
                a.gripper_closed, a.gripper_open_sign = resolve_gripper_calibration(
                    node, a.gripper_closed, a.gripper_open_sign)
            except ValueError as exc:
                ap.error(str(exc))
        start_episode()
        spin(1.0)
        if a.no_lens:
            img, _ = fresh_frame(0.0, timeout=8.0)
            if img is None:
                print("NO camera/joint_states (bringup? ROS_STATIC_PEERS?)")
                status = "HOLD(no_data)"
                return 1
        # 1) Reuse the same fresh-frame confirmation at every viewpoint.
        axis = None
        if not a.no_lens:
            lens = get_lens()

        def confirm_target(phase):
            nonlocal last_cy, last_u
            suffix = "" if phase == "initial" else f"_{phase}"
            if retries:
                suffix = f"_retry{retries}{suffix}"
            results, attempt_log = [], []
            outcome = None
            for i in range(1, a.lens_tries + 1):
                img, _ = fresh_frame(time.monotonic(), timeout=8.0)
                if img is None:
                    print("NO fresh camera/joint_states")
                    log(event="target_check", phase=phase, outcome="no_data", tries=attempt_log)
                    return "HOLD(no_data)", None

                view_jpg = run / f"lens_view{suffix}_try{i}.jpg"
                overlay_path = run / f"lens_overlay{suffix}_try{i}.jpg"
                started = time.monotonic()
                is_first_recorded = st["img_t"] == first_recorded_at
                r = ask_lens(lens, img, view_jpg, request_mask=True)
                try:
                    w, h = jpeg_size(view_jpg)
                except (OSError, ValueError) as exc:
                    print(f"ERROR: {exc}", file=sys.stderr)
                    log(event="target_check", phase=phase, outcome="error", tries=attempt_log)
                    return "ERROR(lens_image)", None
                reason, u = classify_lens_try(
                    cls, r, w, h, verify=a.verify_class, use_mask=a.env_mask_axis,
                    min_mask_cy=a.min_mask_cy,
                )
                display_axis = mask_axis_from_lens(r, h)
                if is_first_recorded and not record_failed:
                    first_axis = display_axis
                    if first_axis is not None and len(first_axis) == 5 and all(map(math.isfinite, first_axis)):
                        try:
                            recorder.set_mask_axis(first_axis)
                        except Exception as exc:
                            recording_error(exc)
                elapsed = time.monotonic() - started
                print(f"LENS try {i}/{a.lens_tries}: {cls} {r.get('decision')} "
                      f"verify={r.get('verify_class')} -> {reason} ({elapsed:.1f} s)")
                results.append((reason, u))
                raw_axis = r.get("mask_axis")
                has_axis = isinstance(raw_axis, (list, tuple)) and len(raw_axis) == 5
                cy = raw_axis[1] if has_axis else None
                last_cy, last_u = None, u
                if has_axis and list(raw_axis) != INVALID_AXIS:
                    last_cy = cy if isinstance(cy, (int, float)) and math.isfinite(cy) else None
                    mask_u = raw_axis[0]
                    if isinstance(mask_u, (int, float)) and math.isfinite(mask_u):
                        last_u = mask_u
                attempt_log.append({"try": i, "decision": r.get("decision"), "verify_class": r.get("verify_class"),
                                    "result": reason, "u": u, "cy": cy, "elapsed_s": elapsed})
                valid = reason == "ok"
                saved = draw_lens_overlay(view_jpg, {**r, "command": a.command},
                                          display_axis if valid else INVALID_AXIS, valid, overlay_path)
                if saved:
                    print(f"OVERLAY: {overlay_path.resolve()}")
                outcome = reason if reason == "error" else decide_target(results, a.lens_agree, a.lens_tries)
                if outcome is not None:
                    break

            log(event="target_check", phase=phase, outcome=outcome, command_class=cls, tries=attempt_log)
            if outcome == "error":
                return "ERROR(lens)", None
            if outcome != "ok":
                print(f"TARGET {outcome} after {len(results)} tries: {[reason for reason, _ in results]}")
            if phase in ("plus", "minus"):
                sweep_results.append({"phase": phase, "outcome": outcome})
            return outcome, (saved, overlay_path, display_axis, r, w, h)

        def move_sweep(phase, position):
            q = q_now()
            target = [position, *q[1:]]
            print(f"SWEEP {phase}: joint1 {q[0]:.3f} -> {position:.3f}")
            failure = move_and_settle(
                target, max(1.0, abs(position - q[0]) / a.vmax), "sweep_move",
                busy_retries=3 if phase == "rest" else 0,
            )
            log(event="sweep", phase=phase, joint1=position, outcome=failure or "settled")
            sweep_results.append({"phase": phase, "joint1": position, "outcome": failure or "settled"})
            return failure

        def find_target_from_rest(path):
            outcome, detection = confirm_target("initial")
            if detection is not None:
                path.append(q_now())
            if outcome in ("absent", "far", "wrong_class") and a.sweep and a.execute:
                swept_outcome, swept_detection = check_sweep(q_now(), a.sweep_angle, move_sweep, confirm_target)
                if swept_detection is not None or swept_outcome != "absent":
                    outcome, detection = swept_outcome, swept_detection
                if outcome == "ok":
                    path.append(q_now())
            if detection is None:
                return outcome, None
            if outcome != "ok":
                return f"HOLD(target_{outcome})", None
            return None, detection

        def use_detection(detection):
            nonlocal axis, mask_axis
            saved, overlay_path, display_axis, r, w, h = detection
            if saved:
                confirmed_overlay = run / "lens_overlay.jpg"
                shutil.copyfile(overlay_path, confirmed_overlay)
                print(f"OVERLAY: {confirmed_overlay.resolve()}")
            if a.env_mask_axis:
                mask_axis = display_axis
                print(f"MASK AXIS: {mask_axis}")
                log(event="mask_axis", axis=mask_axis, mask_px=r.get("mask_px", 0))
            elif a.env_axis:
                axis = axis_from_lens(r, w, h)
                print(f"AXIS: {axis}")
                log(event="axis", axis=axis)
            return env_vector(cls, axis, mask_axis=mask_axis)

        path = [q_now()] if a.no_lens else []
        if not a.no_lens:
            # Confirmation collects joint feedback before a sweep can move the arm.
            failure, detection = find_target_from_rest(path)
            if failure:
                status = failure
                return exit_code(status)
        print(f"class={cls}  start q={np.round(q_now(), 3).tolist()}")
        if servers is not None and servers["act_ckpt"] == a.ckpt:
            act = servers["act"]
        if act is not None and not act.alive:
            act = None
        if act is None:
            print("starting ACT server ...")
            act = start_act_server(a.ckpt)
            if servers is not None:
                previous = servers["act"]
                servers.update(act=act, act_ckpt=a.ckpt)
                if previous is not None:
                    previous.close()

        def aim_target(detection):
            _, _, _, r, _, _ = detection
            # 2) pan joint1 toward the target (demos start looking at the object)
            aim = not a.no_aim  # 2026-12-06 user: aim also after a sweep (target centred before ACT)
            if aim and st["info"] is None:
                end = time.monotonic() + 3.0
                while st["info"] is None and time.monotonic() < end:
                    spin_once(0.05)
                if st["info"] is None:
                    print("AIM skipped: no /camera/color/camera_info received")
            if aim and st["info"] is not None:
                K = st["info"].k
                u = r["center"][0]
                dj1 = -math.atan((u - K[2]) / K[0])
                q0 = q_now()
                if a.aim_geom:
                    table = floor_table if floor_table is not None else load_urdf(a.urdf)
                    j1_geom, target = geom_aim_j1(table, q0, u, r["center"][1], K, a.aim_z)
                    if j1_geom is None:
                        print("AIM geom failed (ray does not hit the floor plane) -> pixel aim")
                        log(event="aim_geom_fail", u=u, v=r["center"][1])
                    else:
                        print(f"AIM geom: pixel {math.degrees(dj1):+.1f} deg -> arm-plane "
                              f"{math.degrees(j1_geom - q0[0]):+.1f} deg, target xy {np.round(target[:2], 3).tolist()}")
                        log(event="aim_geom", pixel_dj1=dj1, geom_dj1=j1_geom - q0[0], target=target.tolist())
                        dj1 = j1_geom - q0[0]
                tgt, _ = clamp_check([q0[0] + dj1, q0[1], q0[2], q0[3]])
                dur = max(1.0, abs(tgt[0] - q0[0]) / a.vmax)
                print(f"AIM: joint1 {q0[0]:.3f} -> {tgt[0]:.3f}  ({math.degrees(dj1):+.1f} deg)")
                log(event="aim", dj1=dj1, target=tgt)
                if a.execute:
                    tt, n0 = send_arm([tgt], [dur], "aim")
                    v, why = wait_arm_motion(tt, n0)
                    print(f"  Gate {v}: {why}")
                    if v in ("reject", "stop"):
                        return "HOLD(gate_reject_aim)"
                    path.append(q_now())

            return None

        env = env_vector(cls)
        if not a.no_lens:
            env = use_detection(detection)
            failure = aim_target(detection)
            if failure:
                status = failure
                return exit_code(status)

        # 3) open the gripper
        if a.execute:
            open_target = a.gripper_closed + a.gripper_open_sign * a.open_span
            if not model_gripper:
                gripper(open_target, "open")

        # 4) ACT loop
        while True:
            st["lock_j1"] = None
            if a.lock_j1:  # 2026-12-07: re-measured at every ACT (re)entry, kept through stream resumes
                try:
                    measured = q_now()
                except (TypeError, KeyError):
                    measured = None
                lock, failure = lock_j1_value(measured)
                if failure:
                    log(event="lock_j1_hold", status=failure)
                    status = failure
                    return stop_act(path)
                st["lock_j1"] = lock
                print(f"LOCK J1 {lock:.4f}")
                log(event="lock_j1", j1=lock)
            if a.stream:
                if not act.alive:
                    act.close()
                    act = start_act_server(a.ckpt)
                    if servers is not None:
                        servers["act"] = act
                outcome = run_stream(act, env, path)
                if outcome != "ARRIVED":
                    status = outcome
                    return exit_code(status)
                path.append(q_now())
            dt = 0.1 / a.speed if not a.stream else None
            calm = stall = floor_hits = 0
            g_hist = []
            grip_state_hist = []
            for cyc in range(0 if a.stream else a.max_cycles):
                check_stop()
                img, js = fresh_frame(time.monotonic() - 0.05)
                if img is None:
                    status = "HOLD(stale_frame)"
                    return stop_act(path)
                if model_gripper:
                    raw = js.get("gripper_left_joint")
                    if raw is None or not math.isfinite(raw):
                        print("NO valid gripper_left_joint in /joint_states")
                        status = "HOLD(no_gripper_state)"
                        return stop_act(path)
                    gripper_state = relative_gripper(raw, a.gripper_closed, a.gripper_open_sign)
                else:
                    gripper_state = 0.0 if a.zero_gripper_state else js.get("gripper_left_joint", 0.0)
                state = [js[j] for j in JOINTS] + [gripper_state]
                if check_grip_follow:
                    grip_state_hist.append(state[4])
                    if gripper_follow_check(g_hist, grip_state_hist, a.grip_follow_min,
                                            a.grip_follow_ratio, a.grip_follow_n):
                        cmd, actual = g_hist[-1], grip_state_hist[-1]
                        count = "twice" if a.grip_follow_n == 2 else f"{a.grip_follow_n} time(s)"
                        print(f"GRIPPER not following command (cmd {cmd:.4f} -> actual {actual:.4f}, {count}). "
                              "Check /gripper_calib open_sign; retry with "
                              "--gripper-closed <raw> --gripper-open-sign <+-1>")
                        status = "HOLD(gripper_follow)"
                        log(event="grip_follow_fail", cyc=cyc, cmd=cmd, actual=actual, status=status)
                        return stop_act(path)
                r = act.ask({"jpeg_b64": base64.b64encode(img).decode(),
                             "state": act_input_state(state, st.get("lock_j1"), a.virtual_j1), "env": env})
                if "error" in r:
                    print("ACT error:", r["error"])
                    status = "ERROR(act)"
                    return stop_act(path)
                chunk = np.array(r["chunk"])
                if model_gripper and (chunk.ndim != 2 or chunk.shape[1] != 5 or not len(chunk)):
                    print("ACT model gripper mode requires a nonempty 5-column chunk")
                    status = "ERROR(act_chunk)"
                    return stop_act(path)
                if st.get("lock_j1") is not None:
                    if chunk.ndim != 2 or not len(chunk) or not np.isfinite(chunk[:, :4]).all():
                        status = "ERROR(act_chunk)"
                        return stop_act(path)
                    raw_j1 = [float(chunk[0, 0]), float(chunk[-1, 0])]  # ACT joint1 before the lock (first, last)
                    chunk = lock_joint1(chunk, st["lock_j1"])
                q0 = np.array(state[:4])
                arm_for_reach = arm_chunk(chunk, None)  # chunk end (all 20 points), same as rule mode / converge_tol
                arm_points = smooth_arm(q0, arm_for_reach, window)[:a.exec_steps]
                grip_log = {}
                if model_gripper:
                    predicted = chunk[len(arm_points) - 1, 4]
                    if not math.isfinite(predicted):
                        print("ACT returned a non-finite gripper action")
                        status = "ERROR(act_chunk)"
                        return stop_act(path)
                    g, target = gripper_target(predicted, a.gripper_closed, a.gripper_open_sign, a.open_span)
                    grip_log["g"] = g
                if a.execute:
                    path.append(q0.tolist())
                pts, excess = [], 0.0
                for q in arm_points:
                    c, e = clamp_check(q.tolist())
                    pts.append(c)
                    excess = max(excess, e)
                if excess > a.max_excess:
                    print(f"cycle {cyc}: ACT asks {excess:.2f} rad past a limit -> stop")
                    status = "HOLD(limit)"
                    return stop_act(path)
                n_held = 0
                if floor_enabled:
                    pts, n_held, heights = floor_hold(floor_table, q0, pts, a.floor_z)
                    if n_held:
                        zmin = min(heights)
                        grip_log["floor"] = {"held": n_held, "zmin": zmin}
                        print(f"FLOOR hold: {n_held}/{len(pts)} (zmin {zmin:.3f} m)")
                # timing: dt per point, stretched so every segment <= vmax; first point >= 0.5 s (Gate)
                dts, prev = [], q0
                for i, q in enumerate(pts):
                    step = float(np.max(np.abs(np.array(q) - prev)))
                    dts.append(max(dt, step / a.vmax, 0.5 if i == 0 else 0.0))
                    prev = np.array(q)
                reach = float(np.max(np.abs(arm_for_reach[-1] - q0)))
                log(event="cycle", cyc=cyc, state=state, chunk=arm_for_reach.tolist(), ms=r.get("ms"), reach=reach,
                    raw_j1=raw_j1 if st.get("lock_j1") is not None else None,
                    sent=a.execute, **grip_log)
                grip_text = f"  g={g:.4f}" if model_gripper else ""
                next_point = np.round(pts[-1], 2).tolist()
                print(f"cycle {cyc:2d}: chunk-end vs now {reach:.3f} rad  next {next_point}  "
                      f"({r.get('ms', 0):.0f} ms){grip_text}")
                if not a.execute:
                    if cyc >= 2:
                        status = "DRY_RUN"
                        return 0
                    continue
                tt, n0 = send_arm(pts, dts, f"act{cyc}")
                if model_gripper:
                    tt = max(tt, send_gripper(target, tt))
                    g_hist.append(g)
                v, why = gate_verdict(n0)
                if v == "reject":
                    print(f"  Gate reject: {why}")
                    status = "HOLD(gate_reject)"
                    return stop_act(path)
                # Gate (topic path) rejects a new trajectory while one is running -> wait until this one ends
                spin(tt + 0.3)
                if model_gripper:
                    arrived, gmax = model_arrival(g_hist, a.open_min, a.close_drop)
                    if arrived and a.grasp_zmax > 0 and floor_table is not None:
                        z_now = ee_z(floor_table, q_now())
                        if z_now > a.grasp_zmax:
                            print(f"  grasp signal ignored: ee z {z_now:.3f} m > {a.grasp_zmax:.3f}")
                            arrived = False
                    if arrived:
                        print(f"ACT grasp (g {g:.4f} <= peak {gmax:.4f} - drop {a.close_drop:.4f})")
                        break
                    if gmax < a.open_min:
                        continue
                moved = float(np.max(np.abs(np.array(q_now()) - q0)))
                if floor_enabled:
                    floor_hits = floor_hits + 1 if n_held else 0
                    if floor_hits >= 3 or (floor_hits >= 2 and moved < a.stall_tol):
                        print("ACT reached floor limit")
                        break
                calm = calm + 1 if reach < a.converge_tol else 0
                stall = stall + 1 if moved < a.stall_tol else 0
                if calm >= 2 or stall >= 2:
                    print(f"ACT arrived (chunk-end {reach:.3f} rad, moved {moved:.3f} rad) -> close gripper")
                    break

            # 5) close the gripper (current-limited; stops on the object)
            if a.execute:
                check_stop()
                got = st["js"].get("gripper_left_joint")
                already_closed = (model_gripper and got is not None
                                  and relative_gripper(got, a.gripper_closed, a.gripper_open_sign) <= 0.0)
                if not already_closed:
                    if got is None or not math.isfinite(got):
                        status = "HOLD(gripper_close_failed)"
                        return 1
                    got = gripper(a.gripper_closed - a.gripper_open_sign * 0.004, "close")
                    if got is None:
                        status = "HOLD(gripper_close_failed)"
                        return 1
                holding = got is not None and a.gripper_open_sign * (got - a.gripper_closed) > 0.004
                print("HOLDING object" if holding else "EMPTY (gripper reached closed)")
                status = "DONE(holding)" if holding else "DONE(empty)"
                if retry_supported and retry_empty(status, retries, a.retry_empty):
                    q = q_now()
                    target = retry_lift_target(floor_table, q, max(0.0, a.floor_z))
                    if target is None:
                        status = "HOLD(retry_lift_unavailable)"
                        return exit_code(status)
                    retries += 1
                    log(event="retry_empty", retry=retries, from_pose=q, target=target)
                    print(f"EMPTY retry {retries}/{a.retry_empty}")
                    path.append(q)
                    duration = max(1.5, abs(target[1] - q[1]) / a.vmax)
                    failure = move_and_settle(target, duration, "retry_lift")
                    if failure:
                        status = failure
                        return exit_code(status)
                    path.append(q_now())
                    outcome, detection = confirm_target("retry")
                    retry_route = "in_place" if outcome == "ok" else "rest"
                    retry_path.append(retry_route)
                    log(event="retry_path", retry=retries, retry_path=retry_route, outcome=outcome)
                    if retry_route == "rest":
                        stop_recording()
                        failure = return_empty_to_rest(path)
                        if failure:
                            status = failure
                            return exit_code(status)
                        raw = st["js"].get("gripper_left_joint", math.nan)
                        if not math.isfinite(raw) or relative_gripper(
                            raw, a.gripper_closed, a.gripper_open_sign
                        ) > 0.004:
                            status = "HOLD(gripper_close_failed)"
                            return exit_code(status)
                        if outcome == "far":
                            status = "HOLD(target_far)"
                            return exit_code(status)
                        finish_episode(status)
                        retry_path = ["rest"]
                        sweep_results = []
                        mask_axis = None
                        start_episode()
                        path.clear()
                        failure, detection = find_target_from_rest(path)
                        if failure:
                            status = failure
                            return exit_code(status)
                    env = use_detection(detection)
                    failure = aim_target(detection)
                    if failure:
                        status = failure
                        return exit_code(status)
                    if retry_route == "rest" and model_gripper:
                        continue
                    opened = gripper(open_target, "retry_open")
                    if (opened is None or not math.isfinite(opened)
                            or abs(opened - open_target) > 0.004):
                        status = "HOLD(gripper_follow)"
                        return exit_code(status)
                    continue
            break

        if a.execute:
            if a.lift > 0:
                q0 = q_now()
                tgt, _ = clamp_check([q0[0], q0[1] - a.lift, q0[2], q0[3]])
                duration = max(1.5, max(abs(x - y) for x, y in zip(tgt, q0)) / a.vmax)
                tt, n0 = send_arm([tgt], [duration], "lift")
                verdict, why = wait_arm_motion(tt, n0)
                log(event="lift", target=tgt, verdict=verdict, reason=why)
                if verdict in ("reject", "stop"):
                    status = "HOLD(gate_reject)"
                    return 1
            stop_recording()
            # Empty runs retrace to rest after the retry budget. A zero budget keeps the legacy stop.
            if not holding and a.retry_empty:
                status = return_empty_to_rest(path) or status
            elif holding and a.return_to in ("carry", "start"):
                poses = path
                if a.return_to == "carry":
                    # stop before the folded rest region (object would hit the body), then the carry pose.
                    # CARRY_POSE = observation pose reached yesterday holding a can (replay --reverse, 2026-12-03)
                    cut = next((i for i, q in enumerate(reversed(path)) if q[1] < -2.0), len(path))
                    poses = [CARRY_POSE] + path[len(path) - cut:]
                verdict = return_along_path(poses, "RETURN", "return")
                if verdict in ("reject", "stop"):
                    status = "HOLD(gate_reject)"
        if not a.execute:
            status = "DRY_RUN"
        return exit_code(status)
    except StopRequested:
        status = "HOLD(stopped)"
        print("STOP requested -> stop", flush=True)
        log(event="stop", status=status)
        return 1
    finally:
        finish_episode(status)
        if status == "HOLD(target_far)":
            cy_text = "nan" if last_cy is None else str(last_cy)
            u_text = "nan" if last_u is None else str(last_u)
            print(f"REAPPROACH target_far cls={cls} cy={cy_text} u={u_text}", flush=True)
            try:
                log(event="reapproach", status=status, cls=cls, cy=last_cy, u=last_u)
            except Exception as exc:
                print(f"Log write error: {exc}", file=sys.stderr, flush=True)
        try:
            log(event="end", status=status)
        except Exception as exc:
            print(f"Log write error: {exc}", file=sys.stderr, flush=True)
        try:
            logf.close()
        except Exception as exc:
            print(f"Log close error: {exc}", file=sys.stderr, flush=True)
        if servers is None:
            for name, server in (("Lens", lens), ("ACT", act)):
                if server is not None:
                    try:
                        server.close()
                    except Exception as exc:
                        print(f"{name} server close error: {exc}", file=sys.stderr, flush=True)
        for active_node in (node, stop_node):
            if active_node is not None:
                try:
                    active_node.destroy_node()
                except Exception as exc:
                    print(f"Node destroy error: {exc}", file=sys.stderr, flush=True)
        if servers is None:
            try:
                rclpy.try_shutdown()
            except Exception as exc:
                print(f"Shutdown error: {exc}", file=sys.stderr, flush=True)
        if status.startswith("HOLD(target_"):
            print(f"LOG: {run}/log.jsonl")
            print(f"END {status}")
        else:
            print(f"END {status}  (log {run}/log.jsonl)")


if __name__ == "__main__":
    sys.exit(main())

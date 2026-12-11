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
import io
import os
import shutil
import base64
import json
import math
import random
import re
import subprocess
import sys
import time

import joint_zero
from concurrent.futures import Future
from pathlib import Path
from threading import Thread

import numpy as np

from floor_guard import ZERO as FG_ZERO, _axang, ee_z, floor_hold, load_urdf
from lens_server import H, INVALID_AXIS, MIN_PX
from replay_episode import resolve_gripper_calibration
from rest import FOLDED, REST as FRONT_REST, plan as plan_rest, rest_error, rest_reached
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
ACT_SERVER = (HERE.parent / "act_pick" / "act_server.py"
              if (HERE.parent / "act_pick" / "act_server.py").is_file()
              else HERE / "act_server.py")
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
ANY_CLASS = "any"
# Carry pose (joint1~4 as read on this robot): half-folded, camera ahead. Same as replay_episode OBSERVE_POSE;
# reached with a can held on 2026-12-03 (replay --reverse). Verified on the robot, not computed from the URDF.
CARRY_POSE = [-2.3676, -1.96, -0.25, 0.918]
FRONT_X = 0.069  # URDF base_link collision box: center x = -0.064 m, length = 0.266 m.
PLACE_REF = [-2.75, -0.104, -0.799, 0.46]  # Closed pose from the successful 2026-12-07 12:20 run.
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


def mask_box_in_jpeg(jpg_bytes, box, pad=8, fill=(128, 128, 128)):
    """Mask out a bounding box in JPEG bytes with neutral gray; return new JPEG bytes or None."""
    try:
        from PIL import Image, ImageDraw
        with Image.open(io.BytesIO(jpg_bytes)) as src:
            img = src.convert("RGB")
        w, h = img.size
        x1, y1, x2, y2 = box
        rect = [
            max(0, int(math.floor(x1 - pad))),
            max(0, int(math.floor(y1 - pad))),
            min(w - 1, int(math.ceil(x2 + pad))),
            min(h - 1, int(math.ceil(y2 + pad))),
        ]
        if rect[0] >= rect[2] or rect[1] >= rect[3]:
            return None
        ImageDraw.Draw(img).rectangle(rect, fill=fill)
        buf = io.BytesIO()
        img.save(buf, format="JPEG", quality=92)
        return buf.getvalue()
    except Exception:
        return None


def classify_lens_try(cls, result, w, h, *, verify=True, use_mask=False, min_mask_cy=None, trust=False):
    """Return the outcome and the normalized horizontal center of an ok detection."""
    decision = result.get("decision")
    if decision == "none":
        return "absent", None
    if trust and decision in ("found", "ambiguous") and (result.get("boxes") or []):
        # 12-11: 재판정 없이 Lens 첫 응답을 그대로 쓴다 (클래스 재검증·far·ambiguous 로 집기 포기하던 것 제거)
        if use_mask:
            axis = mask_axis_from_lens(result, h)
            if axis and axis != INVALID_AXIS and len(axis) == len(INVALID_AXIS) and all(map(math.isfinite, axis)):
                return "ok", axis[0]
        return "ok", box_to_axis(result["boxes"][0], w, h)[0]
    if decision == "ambiguous" or (decision == "found" and len(result.get("boxes") or []) > 1):
        return "ambiguous", None
    if decision != "found":
        return "error", None
    if verify and cls in CLASSES and result.get("verify_class") != cls:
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
    if all(any(abs(q - rest) >= 0.15 for q, rest in zip(initial_pose[1:], pose[1:])) for pose in (FOLDED, FRONT_REST)):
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
    if status in ("DONE(holding)", "DONE(placed)", "DRY_RUN", "LENS_CHECK"):
        return 0
    if status == "DONE(empty)":
        return 2
    if status in ("HOLD(target_far)", "HOLD(measure)", "HOLD(target_wrong_class)"):  # 12-11: 도달 불가도 물체로 다시 접근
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
    rest_target, _ = clamp_check([q[0], FOLDED[1], *q[2:]])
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
    if cls in CLASSES:
        v[CLASSES.index(cls)] = 1.0
    if mask_axis is not None:
        return v[:3] + list(mask_axis) + [0.0]
    if axis is not None:
        v[3:6] = axis
    return v


def env3d_vector(cls, grasp_xyz, j1_xy, is_lying):
    """9D physical 3D target env vector for real_v7: [can, pet, carton, x, y, z, r_j1, bearing, is_lying]."""
    v = [0.0] * 3
    if cls in CLASSES:
        v[CLASSES.index(cls)] = 1.0
    x, y, z = float(grasp_xyz[0]), float(grasp_xyz[1]), float(grasp_xyz[2])
    dx = x - float(j1_xy[0])
    dy = y - float(j1_xy[1])
    return v + [x, y, z, math.hypot(dx, dy), math.atan2(dy, dx), 1.0 if is_lying else 0.0]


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


def sample_place_target(rng, dist_min, dist_max, j1_range, axis_xy=(-0.08, 0.0)):
    delta = rng.uniform(-j1_range, j1_range)
    d = rng.uniform(dist_min, dist_max)
    r = (FRONT_X + d - axis_xy[0]) / math.cos(delta)
    xy = (axis_xy[0] + r * math.cos(delta), axis_xy[1] + r * math.sin(delta))
    return delta, d, r, xy


def place_ref(grasp_q):
    if grasp_q is not None and len(grasp_q) == 4 and all(map(math.isfinite, grasp_q)):
        return grasp_q
    return PLACE_REF


def place_ik(table, delta, r, z, ref=PLACE_REF):
    """Solve the radial reach, height and wrist inclination in lens joint coordinates."""
    j1 = AIM_J1_ZERO + delta
    lower, upper = np.asarray([LIMITS[j] for j in JOINTS]).T
    lower, upper = lower + MARGIN, upper - MARGIN
    if not lower[0] <= j1 <= upper[0] or not all(map(math.isfinite, (r, z))):
        return None
    axis_link = next(child for child, joint in table.items() if joint[1] == "joint1")
    axis_xy = frame_pose(table, ref, axis_link)[:2, 3]
    frame = "end_effector_link"
    ref_vertical = frame_pose(table, ref, frame)[2, 0]
    weights = np.array([1.0, 1.0, 0.02])
    target = np.array([r, z, ref_vertical])

    def features(joints):
        transform = frame_pose(table, [j1, *joints], frame)
        return np.array([np.linalg.norm(transform[:2, 3] - axis_xy),
                         transform[2, 3], transform[2, 0]])

    joints = np.clip(ref[1:], lower[1:], upper[1:])
    perturbations = np.eye(3) * 1e-5
    for _ in range(60):
        current = features(joints)
        error = (target - current) * weights
        if np.linalg.norm(error) < 1e-6:
            break
        jacobian = np.column_stack([
            (features(joints + step) - features(joints - step)) * weights / 2e-5
            for step in perturbations
        ])
        update = np.linalg.solve(jacobian.T @ jacobian + 1e-5 * np.eye(3), jacobian.T @ error)
        next_joints = np.clip(joints + np.clip(update, -0.2, 0.2), lower[1:], upper[1:])
        if np.linalg.norm(next_joints - joints) < 1e-8:
            break
        joints = next_joints

    actual = features(joints)
    direction_error = abs(math.asin(np.clip(actual[2], -1, 1))
                          - math.asin(np.clip(ref_vertical, -1, 1)))
    if np.linalg.norm(actual[:2] - target[:2]) <= 0.005 and direction_error <= 0.3:
        return [j1, *joints.tolist()]
    return None


def place_plan(table, a, log, ref=PLACE_REF):
    seed = time.time_ns() if a.place_seed is None else a.place_seed
    rng = random.Random(seed)
    frame = "end_effector_link"
    z = frame_pose(table, ref, frame)[2, 3] + a.place_release
    if a.floor_z > 0:
        z = max(z, a.floor_z + 0.005)
    for tries in range(1, 21):
        delta, d, r, xy = sample_place_target(rng, a.place_dist_min, a.place_dist_max, a.place_j1_range)
        pose = place_ik(table, delta, r, z, ref=ref)
        above = place_ik(table, delta, r, z + 0.05, ref=ref) if pose is not None else None
        if above is not None and all(frame_pose(table, q, frame)[2, 3] >= a.floor_z
                                     for q in (pose, above)):
            log(event="place", seed=seed, delta=delta, d=d, r=r, xy=xy, z=z,
                j1=pose[0], pose=pose, above=above, tries=tries, ref=ref)
            return pose, above
    log(event="place", seed=seed, z=z, tries=20, status="HOLD(place_no_ik)", ref=ref)
    return None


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


def classify_gripper_probe(start, plus, minus, d):
    """2026-12-07: gripper direction from a two-sided probe, robust to a slightly open start.

    The open side moves (almost) the full step d; the closed side stops at the hard stop, so it moves
    clearly less. Returns (closed_raw, open_sign) or None when the probe is inconclusive.
    """
    mp, mm = plus - start, start - minus
    if mp >= 0.6 * d and mm < 0.5 * mp:
        return minus, 1
    if mm >= 0.6 * d and mp < 0.5 * mm:
        return plus, -1
    return None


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


def model_lift_grasp(g_hist, z_now, z_low, open_min, grasp_zmax, lift_rise=0.03, min_drop=0.0015):
    """Detect arm lifting back up with an open gripper after reaching object height."""
    if not g_hist or not (math.isfinite(z_now) and math.isfinite(z_low)):
        return False
    gmax = max(g_hist)
    if gmax < open_min:
        return False
    z_cap = grasp_zmax if grasp_zmax > 0 else 0.12
    return z_low <= z_cap and z_now >= z_low + lift_rise and (gmax - g_hist[-1]) >= min_drop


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
    ap.add_argument("--any-class", action="store_true",
                    help="allow arbitrary objects outside can/pet/carton (generic [0,0,0] class vector, skips 3-class verify)")
    ap.add_argument("--ckpt", default=os.environ.get("ACT_CKPT"),
                    help=".../pretrained_model (default: $ACT_CKPT)")
    ap.add_argument("--execute", action="store_true")
    ap.add_argument("--stream", action="store_true", help="send ACT approach as 5 Hz Safety Gate steps")
    ap.add_argument("--sweep", action=argparse.BooleanOptionalAction, default=True,
                    help="check either side when the target is absent")
    ap.add_argument("--sweep-angle", type=float, default=0.5, help="joint1 sweep offset in radians")
    ap.add_argument("--retry-empty", type=int, default=2,
                    help="Lens-confirmed retries after an empty grasp (0 disables retry and empty return)")
    ap.add_argument("--retry-mode", choices=["rest", "in_place"], default="rest",
                    help="empty-grasp retry path: rest returns to folded rest before re-detecting; "
                         "in_place lifts 5 cm and re-aims without returning to rest")
    ap.add_argument("--min-mask-cy", type=float, default=0.45,
                    help="minimum normalized vertical mask center for target confirmation")
    ap.add_argument("--near-retry", action=argparse.BooleanOptionalAction, default=False,
                    help="when Lens-0 picks a far object, mask that box out and re-query once for a nearer one")
    ap.add_argument("--settle-tol", type=float, default=0.08,
                    help="maximum per-joint arrival error in radians")
    ap.add_argument("--no-limit-hold", action="store_true",
                    help="관절 한계를 넘는 ACT 출력은 HOLD(limit) 로 멈추지 않고 한계 안으로 잘라 계속한다 (12-11 papimon)")
    ap.add_argument("--gate-topic-ok", action="store_true",
                    help="Gate 가 arm.bypass 로 떠 스트림 걸음을 topic 으로 받아도 거부로 보지 않는다 (12-11 papimon: 팔 차단 제거)")
    ap.add_argument("--busy-pad", type=float, default=0.3,
                    help="s: extra wait after each ACT chunk before sending the next one (solo BUSY)")
    ap.add_argument("--stream-arrive-tol", type=float, default=0.03,
                    help="rad: per-joint error counted as reaching the last stream target (solo BUSY)")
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
    ap.add_argument("--probe-gripper", action=argparse.BooleanOptionalAction, default=False,
                    help="measure the gripper closed raw and opening direction at start (do not trust bringup/rest)")
    ap.add_argument("--grip-follow-min", type=float, default=0.008,
                    help="minimum opening command to check")
    ap.add_argument("--grip-follow-n", type=int, default=2,
                    help="consecutive gripper shortfalls before stopping")
    ap.add_argument("--open-min", type=float, default=0.015, help="model arrival minimum gripper opening")
    ap.add_argument("--close-drop", type=float, default=0.0035, help="model arrival drop from peak opening")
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
    ap.add_argument("--close-always", action="store_true",
                    help="12-11: arm motion ended any way (stream stuck on floor/object, IK finish failed) -> still close "
                         "the gripper; fingers blocked open by the object = holding (no probe needed)")
    ap.add_argument("--trust-lens", action="store_true",
                    help="use the first Lens answer as is (no class verify / far / ambiguous hold)")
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
    ap.add_argument("--env3d-pitch-fix", type=float, default=float(os.environ.get("ENV3D_PITCH_FIX", "0")),
                    help="rad: env_3d 학습 데이터 URDF 카메라 pitch - 지금 URDF pitch (12-09 papimon: -0.065)")
    ap.add_argument("--env-3d", action="store_true",
                    help="measure 3D target (x,y,z,r_j1,bearing,is_lying) via Depth+Lens-0 for 9D ACT env_state (real_v7)")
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
    ap.add_argument("--return-to", choices=["carry", "start", "none", "place"], default="carry",
                    help="after closing: back along the path the arm took. carry = stop before the folded region "
                         "and finish at the carry/observation pose (holding the object); start = all the way back; "
                         "place = carry, release at a random target, then rest")
    ap.add_argument("--place-dist-min", type=float, default=0.10)
    ap.add_argument("--place-dist-max", type=float, default=0.15)
    ap.add_argument("--place-j1-range", type=float, default=0.5)
    ap.add_argument("--place-release", type=float, default=0.015)
    ap.add_argument("--place-seed", type=int)
    ap.add_argument("--ik-finish", action="store_true",
                    help="measure target with Lens-0 box + aligned wrist depth, then finish grasp via ik_finish_pa22 "
                         "(use --max-cycles 0 for pure Lens+Depth+IK without ACT approach cycles)")
    ap.add_argument("--ik-switch", type=float, default=0.08,
                    help="m: tip-to-pre-grasp distance that hands over from ACT to ik_finish_pa22")
    ap.add_argument("--finish-speed", type=float, default=0.13, help="m/s final straight-in approach speed")
    ap.add_argument("--finish-vmax", type=float, default=0.57, help="rad/s peak joint speed for ik_finish_pa22")
    ap.add_argument("--finish-pregrasp", type=float, default=0.08, help="m pre-grasp pullback distance")
    ap.add_argument("--finish-lateral", type=float, default=0.0, help="m sideways shift (+ = robot left)")
    ap.add_argument("--finish-radius", type=float, default=0.033, help="m front-surface to object-center offset")
    ap.add_argument("--finish-pitch", type=float, default=45.0,
                    help="deg preferred standing approach pitch (45 deg clears bottle cap while keeping LiDAR >22 cm)")
    ap.add_argument("--finish-height", type=float, default=0.075, help="m standing grasp height")
    ap.add_argument("--lying", action="store_true", help="force steep grasp for a lying object (--ik-finish)")
    ap.add_argument("--auto-lying", action=argparse.BooleanOptionalAction, default=True,
                    help="auto-detect standing vs lying from 3D depth height when --ik-finish is set without --lying")
    ap.add_argument("--max-jaw-m", type=float, default=0.068,
                    help="m: effective gripper jaw span used to diagnose wide/broadside objects from Lens-0 mask")
    ap.add_argument("--reject-wide", action="store_true",
                    help="reject grasp when mask jaw span exceeds --max-jaw-m (returns base orbit recommendation)")
    ap.add_argument("--hold-return", choices=["rest", "none"], default="none",
                    help="after an ACT hold or error, retrace the arm path to rest (default: none; manual: rest command)")
    ap.add_argument("--think", action=argparse.BooleanOptionalAction, default=True)
    ap.add_argument("--zero-gripper-state", action=argparse.BooleanOptionalAction, default=True,
                    help="send 0 as the gripper input (must match training; recycle_v2 = on)")
    a = ap.parse_args(argv)
    if a.no_limit_hold:
        a.max_excess = float('inf')  # HOLD(limit) 대신 clamp_check 가 한계 안으로 잘라 계속
    place_table = None
    if a.return_to == "place":
        if (not math.isfinite(a.place_dist_max) or not 0 <= a.place_dist_min <= a.place_dist_max
                or not 0 <= a.place_j1_range < math.pi / 2
                or not math.isfinite(a.place_release) or a.place_release < 0
                or not math.isfinite(a.floor_z) or not math.isfinite(a.vmax) or a.vmax <= 0):
            ap.error("invalid place distance, angle, release height, floor height or speed")
        try:
            place_table = load_urdf(a.urdf)
        except OSError as exc:
            ap.error(f"cannot load --urdf: {exc}")
        if not a.execute and not a.lens_check:
            place_plan(place_table, a, lambda **entry: print(json.dumps(entry)))
            print("END DRY_RUN")
            return exit_code("DRY_RUN")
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
    if cls is None and a.any_class:
        cls = ANY_CLASS
    if cls is None and not a.lens_check:
        ap.error("could not tell can/pet/carton from --command; add --class or --any-class")
    effective_verify = a.verify_class and cls in CLASSES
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
        if a.exec_steps <= 0 and not (a.ik_finish and a.max_cycles == 0):
            ap.error("--exec-steps must be positive in model gripper mode")
        print("WARNING: --zero-gripper-state is ignored in model gripper mode", file=sys.stderr)
    retry_supported = not a.lens_check and not a.no_lens and a.execute and a.retry_empty > 0
    if floor_enabled or retry_supported or a.ik_finish or (model_gripper and a.grasp_zmax > 0):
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
        st["js"], st["js_t"] = joint_zero.from_robot(m.name, m.position), time.monotonic()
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
            pt.positions = joint_zero.to_robot(JOINTS, q)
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

    def wait_arm_motion(tt, n0, sent_at=None):
        verdict, reason = gate_verdict(n0, wait=0.5)
        if verdict in ("reject", "stop"):
            return verdict, reason
        remaining = tt + 0.5 if sent_at is None else max(0.0, sent_at + tt + 0.5 - time.monotonic())
        spin(remaining)
        for ch, verdict_after, reason_after, source in st["events"][n0:]:
            if ch == "arm" and source in ("", "topic") and verdict_after in ("reject", "stop"):
                return verdict_after, reason_after
        return verdict, reason

    def wait_arm_idle(timeout):
        """solo BUSY: Gate 가 팔이 쉰다고 알릴 때까지 (최대 timeout 초) 기다린다."""
        start = time.monotonic()
        while time.monotonic() - start < timeout:
            spin_once(0.02)
            gate, gate_time = st["gate_status"]
            if gate is not None and gate_time > start and not gate.arm_busy:
                return True
        return False

    def move_and_settle(target, duration, label, *, busy_retries=0, verdict_wait=1.5, settle_pad=0.5):
        for attempt in range(busy_retries + 1):
            sent_at = time.monotonic()
            tt, n0 = send_arm([target], [duration], label)
            verdict, why = gate_verdict(n0, wait=verdict_wait)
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
        spin(max(0.0, sent_at + tt + settle_pad - time.monotonic()))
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
        sent_at = time.monotonic()
        tt, n0 = send_arm(back, dts, event)
        v, why = wait_arm_motion(tt, n0, sent_at)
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
        return exit_code(status)  # 12-11: 항상 1 이라 HOLD(measure) 가 4 (물체로 다시 접근) 로 안 갔다

    def place_held_object(open_target, ref):
        plan = place_plan(place_table, a, log, ref=ref)
        if plan is None:
            return "HOLD(place_no_ik)"
        pose, above = plan
        carry_deadline = time.monotonic() + 1.0
        while True:
            if time.monotonic() - st["js_t"] >= STREAM_STALE:
                return "HOLD(stale_frame)"
            actual = q_now()
            if all(abs(q - goal) <= a.settle_tol for q, goal in zip(actual, CARRY_POSE)):
                break
            if time.monotonic() >= carry_deadline:
                log(event="place_carry", verdict="motion_not_reached", actual=actual)
                return "HOLD(motion_not_reached)"
            spin_once(0.02)

        def move(target, vmax, label):
            delta = max(abs(x - y) for x, y in zip(target, q_now()))
            failure = move_and_settle(
                target, max(0.8, delta / vmax), label,
                verdict_wait=0.4, settle_pad=0.15,
            )
            log(event="place_step", step=label, verdict=failure or "reached")
            return failure

        def set_gripper(target, label):
            n0 = len(st["events"])
            sent_at = time.monotonic()
            got = gripper(target, label)
            rejected = any(ch == "gripper" and source in ("", "topic")
                           and verdict in ("reject", "stop")
                           for ch, verdict, _, source in st["events"][n0:])
            reached = (st["js_t"] > sent_at and time.monotonic() - st["js_t"] < STREAM_STALE
                       and got is not None and math.isfinite(got) and abs(got - target) <= 0.004)
            log(event=label, verdict="reject" if rejected else "reached" if reached else "not_reached")
            return rejected, reached

        turn = [pose[0], *CARRY_POSE[1:]]
        for target, vmax, label in ((turn, a.vmax, "place_turn"),
                                    (above, a.vmax, "place_above"),
                                    (pose, min(a.vmax, 0.45), "place_lower")):
            failure = move(target, vmax, label)
            if failure:
                return failure
        rejected, reached = set_gripper(open_target, "place_open")
        if rejected or not reached:
            return "HOLD(place_open_failed)"
        failure = move(above, a.vmax, "place_raise")
        if failure:
            return failure
        # 2026-12-08 run 091805: closing at `above` (~15 cm) re-grabbed the top of a tall PET bottle
        # (after=0.0525). Lift to carry height (`turn`, z=28 cm) before closing the gripper.
        failure = move(turn, a.vmax, "place_clear")
        if failure:
            return failure
        rejected, reached = set_gripper(a.gripper_closed, "place_close")
        if rejected:
            return "HOLD(gate_reject)"
        if not reached:
            return "HOLD(place_close_failed)"
        poses, _ = plan_rest(q_now())
        for target in poses:
            failure = move(target, a.vmax, "place_rest")
            if failure:
                return "HOLD(rest_not_reached)" if failure == "HOLD(motion_not_reached)" else failure
        reached = rest_reached(rest_error(q_now()))
        log(event="place_rest_check", verdict="reached" if reached else "not_reached")
        return "DONE(placed)" if reached else "HOLD(rest_not_reached)"

    def send_gripper(target, dur, stamp=None):
        g = JointTrajectory()
        if stamp is not None:
            g.header.stamp.sec, g.header.stamp.nanosec = divmod(stamp, 10**9)
        g.joint_names = ["gripper_left_joint"]
        points, dts = [[target]], [dur]
        if stamp is None:
            current = st["js"]["gripper_left_joint"]
            # 2026-12-08 run 091056: after closing onto an object, ros2_control joint_limits keeps
            # previous_command at the close target (e.g. 0.0278) while actual stops at 0.0514;
            # jumping directly from 0.0514 triggers velocity=0.1 clamp on place_open. Ramp from
            # last_grip_cmd when reopening after a blocked close so velocity stays <= 0.025 m/s.
            prev_cmd = st.get("last_grip_cmd")
            start_pos = current
            if (prev_cmd is not None and math.isfinite(prev_cmd)
                    and abs(target - prev_cmd) > abs(target - current) + 0.004):
                start_pos = prev_cmd
                dur = max(dur, abs(target - start_pos) / 0.025)
            points, dts = split_trajectory_step([start_pos], [target], dur, 0.3, 0.025)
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
            st["last_grip_cmd"] = float(target)
        return total

    def gripper(target, label):
        now = (st["js"] or {}).get("gripper_left_joint")
        if now is None or not math.isfinite(now):
            log(event="gripper", label=label, target=target, after=None, error="no_gripper_state")
            return None
        dur = max(0.9, abs(target - now) / 0.025)
        n0 = len(st["events"])
        dur = send_gripper(target, dur)
        print(f"GRIPPER {label}: {now:.4f} -> {target:.4f}")
        spin(dur + (0.6 if label == "close" else 0.35))
        got = st["js"].get("gripper_left_joint")
        log(event="gripper", label=label, target=target, after=got)
        if label == "close":
            rejected = any(ch == "gripper" and source in ("", "topic")
                           and verdict in ("reject", "stop")
                           for ch, verdict, _, source in st["events"][n0:])
            if rejected or got is None or not math.isfinite(got):
                return None
            if not a.gripper_open_sign * (now - got) >= 0.003:
                # 2026-12-07 run 122253: fingers already on a wide object (pet) -> no travel, still 2.2 cm open.
                # Still open by > 4 mm = blocked by the object -> holding; near closed = gripper did not move.
                if ((st.get("gripper_probed") or a.close_always)
                        and a.gripper_open_sign * (got - a.gripper_closed) > 0.004):
                    log(event="gripper_close_blocked", now=now, after=got)
                    print("GRIPPER close blocked by the object (no travel, still open) -> holding")
                    return got
                return None
        return got

    def gate_stream_enabled():
        from rclpy.parameter_client import AsyncParameterClient

        client = AsyncParameterClient(node, "/safety_gate")
        # Wi-Fi 너머 조회가 2 s 를 넘겨 꺼짐으로 오판했다 (12-08): 5 s 씩 3 번까지 묻는다
        for _ in range(3):
            if not client.wait_for_services(timeout_sec=5.0):
                continue
            reply = client.get_parameters(["stream.enabled", "stream.allow_hardware", "use_sim_time"])
            deadline = time.monotonic() + 5.0
            while not reply.done() and time.monotonic() < deadline:
                spin_once(0.02)
            if reply.done() and reply.exception() is None:
                break
        else:
            return False
        requested, hardware, sim = reply.result().values
        return requested.bool_value and (hardware.bool_value or sim.bool_value)

    def run_stream(act, env, path, ik_plan=None, planner_fn=None):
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
        ik_handoff_triggered = False
        sent = False
        pending = {}
        issued = set()
        timeout_goals = set()
        latest_goals = {}
        last_arm_target = None
        reach = math.inf
        g_hist, grip_state_hist = [], []
        calm = stall = floor_hits = 0
        z_low = math.inf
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
                        if verdict == "reject" and source == "stream" and reason.startswith("스트림 걸음 간격"):
                            log(event="stream_jitter_skip", channel=channel, reason=reason)
                            continue
                        if verdict == "reject" or (source != "stream" and not a.gate_topic_ok):
                            log(event="stream_gate_reject", channel=channel, reason=reason, source=source)
                            return "HOLD(gate_reject)"
                        if key in latest_goals:
                            latest_goals[key] = "accepted"
                        last_accept = now
                    elif verdict == "stop":
                        if key in timeout_goals and reason.startswith("취소됨"):
                            continue
                        if a.gate_topic_ok and reason.startswith("취소됨"):
                            continue  # 새 걸음이 앞 걸음을 대신함 (Gate 가 topic 으로 받을 때)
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
                if a.execute and gate is not None and gate.estop_latched:
                    return "HOLD(gate_reject)"
                # heartbeat 는 미션 시작·정지 때 1 초 안팎 깜박인다 → 2 초 넘게 끊겨야 멈춤 (E-stop 은 즉시)
                if a.execute and gate is not None and not gate.heartbeat_ok:
                    st.setdefault("hb_bad", now)
                    if now - st["hb_bad"] > 2.0:
                        return "HOLD(gate_reject)"
                else:
                    st.pop("hb_bad", None)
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
                        if ik_handoff_triggered:
                            return "ARRIVED"
                        error = np.abs(q - last_arm_target)
                        if np.all(error <= a.stream_arrive_tol):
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
                        ik_handoff_triggered = False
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
                        z_low = math.inf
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
                max_step = min(0.09, a.vmax * STREAM_MOVE_TIME) if a.vmax <= 0.6 else min(0.24, a.vmax * STREAM_MOVE_TIME)
                step = stream_step(q, target, max_step)
                held = 0
                if floor_enabled:
                    [step], held, heights = floor_hold(floor_table, q, [step], a.floor_z)
                    if held:
                        log(event="stream_floor_hold", z=heights[0])
                _, excess = clamp_check(list(step))
                if excess > 0 and not a.no_limit_hold:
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
                    z_now = ee_z(floor_table, q) if floor_table is not None else None
                    if arrived and a.grasp_zmax > 0 and z_now is not None and z_now > a.grasp_zmax:
                        arrived = False
                    if not arrived and z_now is not None and gmax >= a.open_min:
                        z_low = min(z_low, z_now)
                        if model_lift_grasp(g_hist, z_now, z_low, a.open_min, a.grasp_zmax):
                            log(event="lift_grasp", z_low=z_low, z_now=z_now, g=g_hist[-1], peak=gmax)
                            arrived = True
                    if arrived:
                        draining = True
                    if gmax < a.open_min:
                        continue
                if moved is not None:
                    floor_hits = floor_hits + 1 if held else 0
                    calm = calm + 1 if reach < a.converge_tol else 0
                    stall = stall + 1 if moved < a.stall_tol else 0
                    draining = draining or max(calm, stall) >= 2 or floor_hits >= 3 or (
                        floor_hits >= 2 and moved < a.stall_tol)
                if ik_plan is not None and planner_fn is not None and not draining and q[1] > -1.4:
                    tip_xyz, _ = planner_fn().tip(q)
                    dist_pre = float(np.linalg.norm(tip_xyz - ik_plan["pre"]))
                    if dist_pre <= a.ik_switch:
                        print(f"IK handoff (stream, j2={q[1]:.2f}, within {a.ik_switch:.2f} m of pre-grasp)")
                        log(event="ik_handoff_stream", dist=dist_pre, j2=float(q[1]))
                        ik_handoff_triggered = True
                        draining = True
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
        if effective_verify:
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
        # 2026-12-07: keep BEST_EFFORT (sensor_data) + 4 MB UDP buffer (fastdds_udp_4mb.xml);
        # RELIABLE on Pi's KEEP_LAST(1) compressed publisher deadlocked mid-run (174309/174934).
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
                if effective_verify:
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
        wait_js_end = time.monotonic() + 4.0
        while st["js"] is None and time.monotonic() < wait_js_end:
            spin_once(0.05)
        spin(0.3)
        if a.execute and a.probe_gripper:  # 2026-12-07: bringup flipped open_sign (12:03) -> gripper pushed shut
            def grip_raw():
                spin(0.2)
                v = (st["js"] or {}).get("gripper_left_joint")
                return v if v is not None and math.isfinite(v) else None

            def grip_rejected(since):
                return any(ch == "gripper" and source in ("", "topic")
                           and verdict in ("reject", "stop")
                           for ch, verdict, _, source in st["events"][since:])

            d = 0.02
            start = grip_raw()
            if start is None:
                status = "HOLD(gripper_probe_failed)"
                log(event="gripper_probe", status=status, reason="no gripper state")
                print("GRIPPER probe failed: no gripper_left_joint")
                return 1
            n0 = len(st["events"])
            spin(send_gripper(start + d, 1.5) + 0.8)
            plus_rejected = grip_rejected(n0)
            plus = grip_raw()
            n1 = len(st["events"])
            spin(send_gripper(start, 1.5) + 0.8)
            mid_rejected = grip_rejected(n1)
            n2 = len(st["events"])
            spin(send_gripper(start - d, 1.5) + 0.8)
            minus_rejected = grip_rejected(n2)
            minus = grip_raw()
            gate_rejected = plus_rejected or mid_rejected or minus_rejected
            probe = (None if gate_rejected or plus is None or minus is None
                     else classify_gripper_probe(start, plus, minus, d))
            log(event="gripper_probe", start=start, plus=plus, minus=minus, result=probe,
                gate_reject=gate_rejected, prior=[a.gripper_closed, a.gripper_open_sign])
            if probe is None:
                if not gate_rejected:
                    spin(send_gripper(start, 1.5) + 0.8)
                status = "HOLD(gripper_probe_failed)"
                print(f"GRIPPER probe failed (start={start}, plus={plus}, minus={minus}, "
                      f"gate_reject={gate_rejected}): "
                      "close the gripper by hand-check / power-cycle, then retry")
                return 1
            closed, sign = probe
            if a.gripper_open_sign is not None and sign != a.gripper_open_sign:
                print(f"GRIPPER probe: open_sign {a.gripper_open_sign:+d} from calibration was wrong -> {sign:+d}")
            a.gripper_closed, a.gripper_open_sign = float(closed), int(sign)
            n3 = len(st["events"])
            spin(send_gripper(a.gripper_closed - a.gripper_open_sign * 0.002, 1.5) + 0.8)
            if grip_rejected(n3):
                status = "HOLD(gripper_probe_failed)"
                log(event="gripper_probe", status=status, reason="close_gate_reject",
                    closed_raw=a.gripper_closed, open_sign=a.gripper_open_sign)
                print("GRIPPER probe failed: close command rejected by Gate")
                return 1
            st["gripper_probed"] = True
            print(f"GRIPPER probe: closed_raw={a.gripper_closed:.4f} open_sign={a.gripper_open_sign:+d}")
        start_episode()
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
                    now = time.monotonic()
                    diag = dict(n_img=st.get("n_img", 0),
                                img_age=round(now - st["img_t"], 2) if st.get("n_img") else None,
                                n_js=st.get("n_js", 0),
                                js_age=round(now - st["js_t"], 2) if st.get("n_js") else None)
                    print(f"NO fresh camera/joint_states {diag}")
                    log(event="target_check", phase=phase, outcome="no_data", tries=attempt_log, diag=diag)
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
                    cls, r, w, h, verify=effective_verify, use_mask=a.env_mask_axis,
                    min_mask_cy=a.min_mask_cy, trust=a.trust_lens,
                )
                if reason == "far" and a.near_retry and (r.get("boxes") or []):
                    masked_img = mask_box_in_jpeg(img, r["boxes"][0])
                    if masked_img is not None:
                        near_jpg = run / f"lens_view{suffix}_try{i}_near.jpg"
                        r_near = ask_lens(lens, masked_img, near_jpg, request_mask=True)
                        reason_near, u_near = classify_lens_try(
                            cls, r_near, w, h, verify=effective_verify, use_mask=a.env_mask_axis,
                            min_mask_cy=a.min_mask_cy, trust=a.trust_lens,
                        )
                        print(f"LENS near-retry {i}/{a.lens_tries}: {cls} {r_near.get('decision')} "
                              f"verify={r_near.get('verify_class')} -> {reason_near}")
                        if reason_near == "ok":
                            r, reason, u = r_near, reason_near, u_near
                            view_jpg = near_jpg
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
            if failure is None and phase != "rest":
                spin(0.25)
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
            if outcome == "absent":  # 지금 사진에 물체가 없음 (앞 사진의 상자뿐) → 잡을 것이 없다
                return "HOLD(target_absent)", None
            if outcome != "ok":  # 12-11 22:45 사용자: 시도 전에 막지 말 것 → 상자가 있으면 판정 (far·wrong_class·ambiguous) 무시하고 집기
                print(f"LENS 판정 {outcome} 무시 → 그대로 집기")
                log(event="target_check_ignored", outcome=outcome)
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
                        st["aim_xy"] = [float(target[0]), float(target[1])]
                        dj1 = j1_geom - q0[0]
                tgt, _ = clamp_check([q0[0] + dj1, q0[1], q0[2], q0[3]])
                dur = max(1.0, abs(tgt[0] - q0[0]) / a.vmax)
                print(f"AIM: joint1 {q0[0]:.3f} -> {tgt[0]:.3f}  ({math.degrees(dj1):+.1f} deg)")
                log(event="aim", dj1=dj1, target=tgt)
                if a.execute:
                    for _try in range(3):  # 12-11: AIM 이 앞 궤적 (팔 둘러보기 복귀 등) 과 겹쳐 취소되면 쉬길 기다려 다시
                        sent_at = time.monotonic()
                        tt, n0 = send_arm([tgt], [dur], "aim")
                        v, why = wait_arm_motion(tt, n0, sent_at)
                        print(f"  Gate {v}: {why}")
                        if v not in ("reject", "stop"):
                            break
                        wait_arm_idle(3.0)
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
                if gripper(open_target, "open") is None:
                    status = "HOLD(gripper_open_failed)"
                    return exit_code(status)

        ik_planner = None

        def get_ik_planner():
            nonlocal ik_planner
            if ik_planner is None:
                import ik_finish_pa22
                ik_planner = ik_finish_pa22.PA22Planner(a.urdf)
            return ik_planner

        def measure_object_ik(det, reask_lens):
            import ik_finish_pa22

            if st["info"] is None:
                end = time.monotonic() + 3.0
                while st["info"] is None and time.monotonic() < end:
                    spin_once(0.05)
                if st["info"] is None:
                    print("MEASURE: no /camera/color/camera_info received")
                    log(event="ik_measure_fail", reason="no_camera_info")
                    return None

            depth_box = {"raw": None, "t": 0.0}
            need_t = time.monotonic()

            def on_depth(msg):
                depth_box["raw"] = bytes(msg.data)
                depth_box["t"] = time.monotonic()

            sub = node.create_subscription(
                CompressedImage,
                "/camera/aligned_depth_to_color/image_raw/compressedDepth",
                _counted(on_depth),
                qos_profile_sensor_data,
            )
            try:
                end = need_t + 4.0
                while time.monotonic() < end and depth_box["t"] < need_t:
                    spin_once(0.02)
            finally:
                node.destroy_subscription(sub)

            if depth_box["raw"] is None:
                print("MEASURE: no aligned depth frame (bringup enable_depth:=true required)")
                log(event="ik_measure_fail", reason="no_depth")
                return None

            depth_m = ik_finish_pa22.decode_depth(depth_box["raw"])
            if depth_m is None:
                print("MEASURE: failed to decode compressedDepth")
                log(event="ik_measure_fail", reason="bad_depth")
                return None

            box = None
            mask_path = None
            if not reask_lens and det is not None:
                _, _, _, det_r, _, _ = det
                boxes = det_r.get("boxes") or []
                box = valid_lens_box(det_r, depth_m.shape[0]) or (boxes[0] if boxes else None)
                mask_path = det_r.get("mask_path")
            use_auto_lying = a.auto_lying and not a.lying
            if box is None:
                img_m, _ = fresh_frame(time.monotonic() - 0.1, timeout=4.0)
                if img_m is None or lens is None:
                    print("MEASURE: no fresh color frame or Lens-0")
                    log(event="ik_measure_fail", reason="no_color")
                    return None
                r_m = ask_lens(lens, img_m, run / "ik_measure_view.jpg", request_mask=(a.lying or use_auto_lying))
                boxes = r_m.get("boxes") or []
                if r_m.get("decision") != "found" or not boxes:
                    print(f"MEASURE: Lens-0 {r_m.get('decision')}")
                    log(event="ik_measure_fail", reason="lens_not_found")
                    return None
                box = valid_lens_box(r_m, depth_m.shape[0]) or boxes[0]
                mask_path = r_m.get("mask_path")

            obj_mask = None
            if mask_path:
                try:
                    from PIL import Image
                    with Image.open(mask_path) as m_img:
                        obj_mask = np.asarray(m_img.convert("L")) > 127
                except Exception as exc:
                    print(f"MEASURE warning: failed to load mask {mask_path}: {exc}")
                    obj_mask = None

            P = get_ik_planner()
            q = np.array(q_now(), dtype=float)
            T_base_opt = P.camera_optical_pose(q)
            if use_auto_lying:
                is_lying, est_top, n_cls = ik_finish_pa22.classify_lying(
                    depth_m, st["info"].k, T_base_opt, box, mask=obj_mask,
                )
                print(f"MEASURE pose: {'lying' if is_lying else 'standing'} "
                      f"(auto top={est_top:.3f} m, {n_cls} pts)")
            else:
                is_lying = a.lying
            loc = ik_finish_pa22.localize(
                depth_m, st["info"].k, T_base_opt, box,
                radius=a.finish_radius, lying=is_lying,
                length=ik_finish_pa22.LENGTH.get(cls),
                mask=obj_mask,
            )
            if loc is None:
                print("MEASURE: no valid depth points on object")
                log(event="ik_measure_fail", reason="no_depth_points", lying=is_lying,
                    used_mask=(obj_mask is not None))
                return None
            axis_xy, top, npts = loc
            bad = ik_finish_pa22.sane(axis_xy, top, npts, is_lying, used_mask=(obj_mask is not None))
            if bad:  # 12-11 22:45: 막지 않고 경고만 (시도 전에 멈추지 말 것)
                print(f"MEASURE warning (무시하고 계속): {bad}")
                log(event="ik_measure_warn", reason=bad, axis_xy=axis_xy.tolist(), top=top, npts=npts,
                    lying=is_lying, used_mask=(obj_mask is not None))
            shape_info = ik_finish_pa22.analyze_mask_grasp(
                depth_m, st["info"].k, T_base_opt, obj_mask, axis_xy,
                j1_xy=P.j1[:2], z_plane=(0.035 if is_lying else 0.055), max_jaw_m=a.max_jaw_m,
            )
            if shape_info is not None:
                orbit_hint = (f", recommend base orbit {shape_info['orbit_deg']:+.0f} deg"
                              if shape_info["status"] == "orbit_needed" else "")
                print(f"MEASURE shape ({shape_info['source']}): "
                      f"{shape_info['major_len_m']:.3f}x{shape_info['minor_len_m']:.3f} m, "
                      f"jaw_span={shape_info['jaw_span_m']:.3f} m [{shape_info['status']}{orbit_hint}]")
                if a.reject_wide and shape_info["status"] != "ok":
                    reason_w = f"wide_object({shape_info['status']},jaw={shape_info['jaw_span_m']:.3f}m)"
                    print(f"MEASURE rejected: {reason_w}")
                    log(event="ik_measure_fail", reason=reason_w, axis_xy=axis_xy.tolist(), top=top,
                        npts=npts, lying=is_lying, used_mask=True, shape=shape_info)
                    return None
            # Prefer the user's real_v5 elbow-up grasp posture (j3=-1.20, j4=+0.76) so wrist never flips.
            near_demo = np.array([q[0], 0.18, -1.20, 0.76], dtype=float)
            pl = ik_finish_pa22.plan_grasp(
                P, axis_xy, top, near_demo,
                grasp_height=a.finish_height,
                pitch_pref=a.finish_pitch,
                pregrasp=a.finish_pregrasp,
                lying=is_lying,
                lateral_shift=a.finish_lateral,
                floor_z=max(0.0, a.floor_z),
            )
            if pl is None:
                # 12-11 22:40 사용자: 판단으로 멈추지 말고 그냥 실행 — 닿는 곳이 나올 때까지 목표를 joint1 쪽으로 1 cm 씩 당겨
                # (최대 15 cm) 팔을 끝까지 뻗고, 그 뒤는 --close-always 로 그리퍼를 닫는다
                j1xy = np.asarray(P.j1[:2], dtype=float)
                far = np.asarray(axis_xy, dtype=float) - j1xy
                dist0 = float(np.linalg.norm(far))
                for pull in np.arange(0.01, max(0.02, dist0 - 0.05), 0.01):
                    if dist0 - pull <= 0.05:
                        break
                    xy_try = j1xy + far * (dist0 - pull) / dist0
                    pl = ik_finish_pa22.plan_grasp(
                        P, xy_try, top, near_demo,
                        grasp_height=a.finish_height,
                        pitch_pref=a.finish_pitch,
                        pregrasp=a.finish_pregrasp,
                        lying=is_lying,
                        lateral_shift=a.finish_lateral,
                        floor_z=max(0.0, a.floor_z),
                    )
                    if pl is not None:
                        print(f"MEASURE: object {np.round(axis_xy, 3).tolist()} {dist0:.3f} m from joint1 → "
                              f"닿는 곳까지 {pull * 100:.0f} cm 당겨 그냥 실행")
                        log(event="ik_measure_pulled", axis_xy=axis_xy.tolist(), pull=float(pull), top=top, lying=is_lying)
                        break
            if pl is None:
                dist_j1 = math.hypot(axis_xy[0] - P.j1[0], axis_xy[1] - P.j1[1])
                print(f"MEASURE: object {np.round(axis_xy, 3).tolist()} top {top:.3f} m ({npts} pts) "
                      f"NO reachable grasp ({dist_j1:.3f} m from joint1)")
                log(event="ik_measure_fail", reason="unreachable", axis_xy=axis_xy.tolist(), top=top, npts=npts,
                    lying=is_lying, used_mask=(obj_mask is not None))
                return None
            print(f"MEASURE: object {np.round(axis_xy, 3).tolist()} top {top:.3f} m ({npts} pts) "
                  f"{'lying' if is_lying else 'standing'} grasp {np.round(pl['grasp'], 3).tolist()} "
                  f"pitch {math.degrees(pl['pitch']):.0f} deg")
            pl["lying"] = bool(is_lying)
            if shape_info is not None:
                pl["shape"] = shape_info
            log(event="ik_measure", axis_xy=axis_xy.tolist(), top=top, npts=npts,
                lying=is_lying, used_mask=(obj_mask is not None), shape=shape_info,
                grasp=pl["grasp"].tolist(), pre=pl["pre"].tolist(), pitch=pl["pitch"])
            return pl

        def aim_fallback_plan():
            """12-11 22:45 사용자: 측정 실패로 멈추지 말 것 → AIM 이 바닥에서 찾은 위치를 누운 물체로 보고 닿는 곳까지 당겨 집기."""
            import ik_finish_pa22

            xy = st.get("aim_xy")
            if xy is None:
                return None
            P = get_ik_planner()
            q = np.array(q_now(), dtype=float)
            near_demo = np.array([q[0], 0.18, -1.20, 0.76], dtype=float)
            j1xy = np.asarray(P.j1[:2], dtype=float)
            far = np.asarray(xy, dtype=float) - j1xy
            dist0 = float(np.linalg.norm(far))
            for pull in np.arange(0.0, max(0.01, dist0 - 0.05), 0.01):
                pl = ik_finish_pa22.plan_grasp(
                    P, j1xy + far * (dist0 - pull) / dist0, 0.06, near_demo,
                    grasp_height=a.finish_height, pitch_pref=a.finish_pitch, pregrasp=a.finish_pregrasp,
                    lying=True, lateral_shift=a.finish_lateral, floor_z=max(0.0, a.floor_z),
                )
                if pl is not None:
                    pl["lying"] = True
                    print(f"MEASURE 실패 → AIM 위치 {np.round(xy, 3).tolist()} 로 대신 집기 ({pull * 100:.0f} cm 당김)")
                    log(event="ik_measure_aim_fallback", aim_xy=list(xy), pull=float(pull), grasp=pl["grasp"].tolist())
                    return pl
            return None

        def estop_latched():
            gate = st["gate_status"][0]
            return gate is not None and bool(getattr(gate, "estop_latched", False))

        def run_ik_finish(pl, why):
            import ik_finish_pa22

            P = get_ik_planner()
            q0 = np.array(q_now(), dtype=float)
            need_open = False
            open_cmd = a.gripper_closed + a.gripper_open_sign * a.open_span
            if a.execute:
                got = (st["js"] or {}).get("gripper_left_joint")
                rel = (relative_gripper(got, a.gripper_closed, a.gripper_open_sign)
                       if got is not None and math.isfinite(got) else -1.0)
                need_open = rel < max(a.open_min, a.open_span - 0.005)
            # 2026-12-08 run 091056: going straight from folded REST (j2=-2.85) to q_pre swept
            # through z=0.14..0.17 m at x=0.05..0.08 m and grazed the LiDAR. Lift to CARRY height
            # (z=0.28 m) first so the approach clears the LiDAR by >10 cm before descending in front.
            from_carry = False
            if a.execute and q0[1] < -2.1:
                if need_open:
                    g_now = (st["js"] or {}).get("gripper_left_joint")
                    g_dur = max(0.8, abs(open_cmd - g_now) / 0.025) if (g_now is not None and math.isfinite(g_now)) else 1.0
                    send_gripper(open_cmd, g_dur)
                    print(f"GRIPPER open (parallel): {g_now:.4f} -> {open_cmd:.4f}" if g_now is not None else "GRIPPER open (parallel)")
                    need_open = False
                carry_clear = [float(q0[0]), *CARRY_POSE[1:]]
                delta = max(abs(x - y) for x, y in zip(carry_clear, q0))
                sent_c = time.monotonic()
                tt_c, n0_c = send_arm([carry_clear], [max(0.8, delta / a.finish_vmax)], "ik_clear_lidar")
                v_c, why_c = wait_arm_motion(tt_c, n0_c, sent_c)
                print(f"IK CLEAR LIDAR: -> carry height {tt_c:.1f} s, Gate {v_c}: {why_c}")
                log(event="ik_clear_lidar", target=carry_clear, verdict=v_c, reason=why_c)
                if v_c in ("reject", "stop"):
                    return "HOLD(gate_reject)"
                q0 = np.array(q_now(), dtype=float)
                path.append(q0.tolist())
                from_carry = True
            if a.execute and need_open:
                if gripper(open_cmd, "open") is None:
                    return "HOLD(gripper_open_failed)"
            bt = None
            if not from_carry and max(abs(x - y) for x, y in zip(q0.tolist(), FOLDED)) >= 0.1:  # 접힌 자세가 아니면 바로
                bt = ik_finish_pa22.direct(
                    P, pl, q0, vmax=a.finish_vmax, approach_speed=a.finish_speed,
                    floor_z=max(0.0, a.floor_z),
                )
            if bt is None:
                bt = ik_finish_pa22.blend(
                    P, pl, q0, vmax=a.finish_vmax, approach_speed=a.finish_speed,
                    floor_z=max(0.0, a.floor_z),
                )
            if bt is None:
                print("IK FINISH: no valid trajectory (IK/limits/floor)")
                log(event="ik_finish", why=why, status="no_trajectory")
                return "HOLD(ik_finish)"
            pts, times, info = bt
            if not a.execute:
                print(f"IK FINISH dry run ({info['mode']}): {len(pts)} pts, "
                      f"T={times[-1]:.2f} s, peak={info['peak']:.2f} rad/s")
                return None
            max_v = min(a.finish_vmax, 1.25)
            dts, prev_q = [], q0
            for i, p in enumerate(pts):
                p_arr = np.asarray(p, dtype=float)
                step = float(np.max(np.abs(p_arr - prev_q)))
                base_dt = float(times[0]) if i == 0 else float(times[i] - times[i - 1])
                dts.append(max(base_dt, step / max_v, 0.5 if i == 0 else 0.02))
                prev_q = p_arr
            sent_at = time.monotonic()
            arm_pts = [np.asarray(p, dtype=float).tolist() for p in pts]
            tt, n0 = send_arm(arm_pts, dts, "ik_finish")
            v, why_g = wait_arm_motion(tt, n0, sent_at)
            if v == "reject" and "joint_states" in (why_g or ""):
                print(f"IK FINISH retry after transient Gate reject: {why_g}")
                spin(0.4)
                sent_at = time.monotonic()
                tt, n0 = send_arm(arm_pts, dts, "ik_finish")
                v, why_g = wait_arm_motion(tt, n0, sent_at)
            print(f"IK FINISH ({why}, {info['mode']}): {len(pts)} pts {tt:.1f} s, "
                  f"peak {info['peak']:.2f} rad/s, Gate {v}: {why_g}")
            log(event="ik_finish", why=why, verdict=v, reason=why_g, **info)
            if v in ("reject", "stop"):
                return "HOLD(gate_reject)"
            # Wait until arm actually settles at the grasp pose before closing the gripper.
            target_last = np.asarray(pts[-1], dtype=float)
            settle_end = time.monotonic() + 1.5
            while time.monotonic() < settle_end:
                if float(np.max(np.abs(np.array(q_now(), dtype=float) - target_last))) <= 0.035:
                    break
                spin_once(0.02)
            # 2026-12-08 run 091056: retracting through low q_pre (z=0.105 m) bumped the LiDAR
            # with the held bottle. Insert a vertical lift pose (+12 cm above grasp, well in front
            # of base_link) so return_along_path lifts straight up first before moving to CARRY_POSE.
            q_end = np.array(q_now(), dtype=float)
            g_xyz, g_pitch = P.tip(q_end)
            q_lift = None
            for dz in (0.12, 0.10, 0.08):
                cand = P.ik([g_xyz[0], g_xyz[1], g_xyz[2] + dz], g_pitch, q_end)
                if cand is not None:
                    q_lift = cand
                    break
            path.append(np.asarray(q_lift if q_lift is not None else pl["q_pre"], dtype=float).tolist())
            path.append(q_end.tolist())
            err = float(np.max(np.abs(q_end - np.asarray(pts[-1]))))
            print(f"IK FINISH: at grasp (joint err {err:.3f} rad)")
            return None

        # 4) ACT loop
        aimed_this_round = not a.no_aim and a.execute
        while True:
            ik_plan = None
            if a.ik_finish or a.env_3d:
                measured_plan = measure_object_ik(detection if not a.no_lens else None, aimed_this_round)
                if measured_plan is None:
                    measured_plan = aim_fallback_plan()
                if measured_plan is None:
                    status = "HOLD(measure)"
                    return stop_act(path)
                if a.env_3d:
                    g = measured_plan["grasp"]
                    if a.env3d_pitch_fix:  # 모델 입력만 학습 URDF 카메라 pitch 로 (IK 는 실제 위치)
                        P_, q_ = get_ik_planner(), q_now()
                        g = train_frame_point(P_.fk(q_, tip="wrist_bracket"),
                                              P_.fk(q_, tip="camera_link", base="wrist_bracket")[:3, 3], g, a.env3d_pitch_fix)
                    env = env3d_vector(cls, g, get_ik_planner().j1, measured_plan.get("lying", a.lying))
                    print(f"ENV 3D: {[round(x, 4) for x in env]}")
                    log(event="env_3d", env=env)
                if a.ik_finish:
                    ik_plan = measured_plan
                    if not a.execute and a.max_cycles == 0:
                        run_ik_finish(ik_plan, "dry_run")
                        status = "DRY_RUN"
                        return 0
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
                outcome = run_stream(act, env, path, ik_plan=ik_plan, planner_fn=get_ik_planner)
                if outcome != "ARRIVED" and a.close_always and a.execute and not estop_latched():
                    print(f"STREAM ended {outcome} -> arm stopped, close the gripper anyway (--close-always)")
                    log(event="close_always", after=outcome)
                    outcome = "ARRIVED"
                if outcome != "ARRIVED":
                    status = outcome
                    return exit_code(status)
                path.append(q_now())
            dt = 0.1 / a.speed if not a.stream else None
            calm = stall = floor_hits = 0
            z_low = math.inf
            g_hist = []
            grip_state_hist = []
            for cyc in range(0 if a.stream else a.max_cycles):
                check_stop()
                img, js = fresh_frame(time.monotonic() - 0.05)
                if img is None:
                    now = time.monotonic()
                    diag = dict(cyc=cyc, n_img=st.get("n_img", 0),
                                img_age=round(now - st["img_t"], 2) if st.get("n_img") else None,
                                n_js=st.get("n_js", 0),
                                js_age=round(now - st["js_t"], 2) if st.get("n_js") else None)
                    print(f"STALE frame {diag}")
                    log(event="stale_frame", **diag)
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
                              "Check /gripper_calib open_sign (I-037); retry with "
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
                if model_gripper and floor_table is not None and len(pts) > 1:
                    will_grasp, _ = model_arrival(g_hist + [g], a.open_min, a.close_drop)
                    if will_grasp:
                        zs = [ee_z(floor_table, p) for p in pts]
                        i_min = int(np.argmin(zs))
                        if (a.grasp_zmax <= 0 or zs[i_min] <= a.grasp_zmax) and i_min + 1 < len(pts):
                            pts, dts = pts[:i_min + 1], dts[:i_min + 1]
                sent_at = time.monotonic()
                tt, n0 = send_arm(pts, dts, f"act{cyc}")
                if model_gripper:
                    tt = max(tt, send_gripper(target, tt))
                    g_hist.append(g)
                v, why = gate_verdict(n0)
                for _ in range(2):  # solo BUSY: 앞 궤적이 아직 도는 중이면 끝나길 기다려 같은 궤적을 다시 보낸다
                    if v != "reject" or not (why or "").startswith("이전 arm 궤적 실행 중"):
                        break
                    print(f"  Gate busy -> wait and resend ({why})")
                    wait_arm_idle(3.0)
                    sent_at = time.monotonic()
                    tt, n0 = send_arm(pts, dts, f"act{cyc}_resend")
                    v, why = gate_verdict(n0)
                if v == "reject":
                    print(f"  Gate reject: {why}")
                    status = "HOLD(gate_reject)"
                    return stop_act(path)
                # Gate (topic path) rejects a new trajectory while one is running -> wait until this one ends
                spin(max(0.0, sent_at + tt + a.busy_pad - time.monotonic()))
                if model_gripper:
                    arrived, gmax = model_arrival(g_hist, a.open_min, a.close_drop)
                    z_now = ee_z(floor_table, q_now()) if floor_table is not None else None
                    if arrived and a.grasp_zmax > 0 and z_now is not None and z_now > a.grasp_zmax:
                        print(f"  grasp signal ignored: ee z {z_now:.3f} m > {a.grasp_zmax:.3f}")
                        arrived = False
                    if arrived:
                        print(f"ACT grasp (g {g:.4f} <= peak {gmax:.4f} - drop {a.close_drop:.4f})")
                        break
                    if z_now is not None and gmax >= a.open_min:
                        z_low = min(z_low, z_now)
                        if model_lift_grasp(g_hist, z_now, z_low, a.open_min, a.grasp_zmax):
                            print(f"ACT grasp (lift after low z {z_low:.3f} -> {z_now:.3f} m, "
                                  f"g {g:.4f}, peak {gmax:.4f})")
                            log(event="lift_grasp", z_low=z_low, z_now=z_now, g=g, peak=gmax)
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
                if ik_plan is not None:
                    q_cur = q_now()
                    tip_xyz, _ = get_ik_planner().tip(q_cur)
                    if q_cur[1] > -1.4 and float(np.linalg.norm(tip_xyz - ik_plan["pre"])) <= a.ik_switch:
                        print(f"IK handoff at cycle {cyc} (j2={q_cur[1]:.2f}, within {a.ik_switch:.2f} m of pre-grasp)")
                        break
                if calm >= 2 or stall >= 2:
                    print(f"ACT arrived (chunk-end {reach:.3f} rad, moved {moved:.3f} rad) -> close gripper")
                    break

            if ik_plan is not None and a.execute:
                ik_why = "direct" if a.max_cycles == 0 else "handed_over"
                ik_fail = run_ik_finish(ik_plan, ik_why)
                if ik_fail is not None and a.close_always and not estop_latched():
                    print(f"IK FINISH ended {ik_fail} -> close the gripper anyway (--close-always)")
                    log(event="close_always", after=ik_fail)
                    ik_fail = None
                if ik_fail is not None:
                    status = ik_fail
                    return stop_act(path)

            # 5) close the gripper (current-limited; stops on the object)
            grasp_q = None
            if a.execute:
                check_stop()
                got = st["js"].get("gripper_left_joint")
                already_closed = (model_gripper and got is not None
                                  and relative_gripper(got, a.gripper_closed, a.gripper_open_sign) <= 0.0)
                if not already_closed:
                    if got is None or not math.isfinite(got):
                        status = "HOLD(gripper_close_failed)"
                        return 1
                    grasp_q = q_now()
                    grasp_z = (ee_z(floor_table, grasp_q)
                               if floor_table is not None and place_ref(grasp_q) is not PLACE_REF else None)
                    log(event="grasp_pose", q=grasp_q, ee_z=grasp_z)
                    got = gripper(a.gripper_closed - a.gripper_open_sign * 0.004, "close")
                    if got is None:
                        status = "HOLD(gripper_close_failed)"
                        return 1
                holding = got is not None and a.gripper_open_sign * (got - a.gripper_closed) > 0.004
                print("HOLDING object" if holding else "EMPTY (gripper reached closed)")
                status = "DONE(holding)" if holding else "DONE(empty)"
                if retry_supported and retry_empty(status, retries, a.retry_empty):
                    q = q_now()
                    if a.retry_mode == "in_place":
                        target = retry_lift_target(floor_table, q, max(0.0, a.floor_z))
                        if target is None:
                            status = "HOLD(retry_lift_unavailable)"
                            return exit_code(status)
                        retries += 1
                        log(event="retry_empty", retry=retries, from_pose=q, target=target, mode="in_place")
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
                    else:
                        retries += 1
                        log(event="retry_empty", retry=retries, from_pose=q, mode="rest")
                        print(f"EMPTY retry {retries}/{a.retry_empty} (rest)")
                        path.append(q)
                        outcome = None
                        retry_route = "rest"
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
                        if a.retry_mode == "in_place" and outcome == "far":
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
                sent_at = time.monotonic()
                tt, n0 = send_arm([tgt], [duration], "lift")
                verdict, why = wait_arm_motion(tt, n0, sent_at)
                log(event="lift", target=tgt, verdict=verdict, reason=why)
                if verdict in ("reject", "stop"):
                    status = "HOLD(gate_reject)"
                    return 1
            stop_recording()
            # Empty runs retrace to rest when retrying or in place-loop mode so the next round starts at rest.
            if not holding and (a.retry_empty or a.return_to == "place"):
                status = return_empty_to_rest(path) or status
            elif holding and a.return_to in ("carry", "start", "place"):
                poses = path
                if a.return_to in ("carry", "place"):
                    # stop before the folded rest region (object would hit the body), then the carry pose.
                    # CARRY_POSE = observation pose reached yesterday holding a can (replay --reverse, 2026-12-03)
                    cut = next((i for i, q in enumerate(reversed(poses)) if q[1] < -2.0), len(poses))
                    poses = [CARRY_POSE] + poses[len(poses) - cut:]
                verdict = return_along_path(poses, "RETURN", "return")
                if verdict in ("reject", "stop"):
                    status = "HOLD(gate_reject)"
                elif a.return_to == "place":
                    ref = place_ref(grasp_q)
                    if ref is PLACE_REF:
                        log(event="place_ref_fallback", warning="Invalid grasp pose; using PLACE_REF",
                            q=grasp_q, ref=ref)
                    status = place_held_object(open_target, ref)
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

#!/usr/bin/env python3
"""Lens-0 + ACT 를 한 번 띄워 두고 ROS 로 제공하는 노드 (2026-12-05). 노트북(GPU)에서 실행.

  1) /act_pick 액션 (recycle_interfaces/action/ActPick): act_runner.py --execute --return-to carry 와 같은 집기.
     접힌 시작 자세 → 그리퍼 닫힘값 측정 → Lens-0 로 대상 찾기 → joint1 조준 → 그리퍼 열기 → ACT → 닫기 → 운반 자세.
  2) 탐지기: 손목 카메라 사진에서 Lens-0 로 물품 상자를 찾아 바닥 평면에 투영 → /recycle/objects (odom).
     mission_manager 의 SEARCH·REOBSERVE·VERIFY 입력. 깊이(Wi-Fi 로 무거움)를 쓰지 않는다.
     Pi·노트북 시계가 0.5~1 s 어긋나 있어 촬영 시각의 TF 대신, 촬영부터 판정 끝까지 로봇(odom)과 팔이
     멈춰 있었던 사진만 최신 TF 로 계산한다 (미션은 멈춰서 관측한다).

  source ~/act_pick_env/env.bash   # ACT_PY, LENS_*, ACT_CKPT
  python3 tools/act_pick/act_pick_server.py --ros-args --params-file tools/act_pick/cfg/act_pick_pa05.yaml

모든 팔·그리퍼 명령은 Safety Gate 토픽을 거친다. ACT 궤적 때문에 bringup 은 충돌 검사를 끈 Gate 설정
(safety_params:=.../safety_gate_nocollision.yaml) 으로 띄운다 (act_runner.py 와 같음).
"""
import base64
import json
import math
import os
import threading
import socket
import time
from pathlib import Path

import numpy as np
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CameraInfo, CompressedImage, JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
import tf2_ros
from recycle_interfaces.action import ActPick
from recycle_interfaces.msg import DetectedObject, DetectedObjectArray, MissionStatus, SafetyEvent

import ik_finish as ikf
import act_runner as ar  # Server, clamp_check, env_vector, infer_class, CARRY_POSE, JOINTS, ACT_PY, LENS_PY
ROBOT_LIMIT_MARGIN = 0.06  # rad. Safety Gate limit_margin 0.05 + 여유 (ik_finish.gate_ok 와 같음)

HERE = Path(__file__).resolve().parent
# 탐지기가 Lens-0 에 줄 설명 (영어 프롬프트 틀에 들어감). 골판지 상자를 종이팩으로 본 적이 있어 따로 적는다 (12-05 스캔)
DEFAULT_PROMPTS = {
    "can": "aluminum beverage can lying or standing on the floor",
    "pet": "plastic PET drink bottle on the floor",
    "carton": ("small standalone milk or juice drink carton on the floor. Ignore paper walls, "
               "cardboard panels, partitions, shipping boxes, and any part of those objects"),
}
# 집기 명령 기본값 (goal.command 가 비었을 때)
DEFAULT_COMMANDS = {"can": "캔을 집어", "pet": "페트병을 집어", "carton": "종이팩을 집어"}
# env_mode mask_axis (pa22 real_v5, 2026-12-07): 대상 마스크 중심축. 값·판정은 act_pick_pa22 의
# mask_axis.py (INVALID_AXIS, MIN_PX) · act_runner.py (valid_lens_box, mask_axis_from_lens) 와 같다
INVALID_AXIS = [-1.0, -1.0, 0.0, 0.0, -1.0]
MASK_MIN_PX = 50


def mask_axis_from_lens(r, h):
    """Lens 결과 → mask_axis 5 개. 상자 하나·아래끝 y2/h ≥ 0.45·높이 ≥ 0.12 h·마스크 ≥ 50 px 가 아니면 무효 축"""
    boxes = r.get("boxes") or []
    if r.get("decision") == "found" and len(boxes) == 1:
        _, y1, _, y2 = boxes[0]
        if y2 / h >= 0.45 and (y2 - y1) / h >= 0.12 and r.get("mask_px", 0) >= MASK_MIN_PX:
            return list(r.get("mask_axis", INVALID_AXIS))
    return list(INVALID_AXIS)


def env_mask_axis(cls, axis):
    """real_v5 environment_state 9 개 = 종류 one-hot 3 + mask_axis 5 + 0"""
    v = [0.0] * 3
    v[ar.CLASSES.index(cls)] = 1.0
    return v + list(axis) + [0.0]


def env_3d_vector(cls, grasp_xyz, j1_xy, is_lying):
    """real_v7c environment_state 9 개 = 종류 one-hot 3 + [x, y, z, r_j1, bearing, is_lying]"""
    v = [0.0] * 3
    if cls in ar.CLASSES:
        v[ar.CLASSES.index(cls)] = 1.0
    x, y, z = float(grasp_xyz[0]), float(grasp_xyz[1]), float(grasp_xyz[2])
    dx = x - float(j1_xy[0])
    dy = y - float(j1_xy[1])
    return v + [x, y, z, math.hypot(dx, dy), math.atan2(dy, dx), 1.0 if is_lying else 0.0]


train_frame_point = ar.train_frame_point  # env_3d 학습 조건 맞춤 (act_runner 와 같은 식)


def projected_axis_feature(K, R, t, center, yaw, length, box, image_size):
    """저장한 바닥 장축을 현재 카메라로 투영해 real_v5 입력 형식으로 변환한다.

    방향은 저장한 축에서 얻고, 영상 중심은 새 Lens 상자에서 읽는다.
    마스크의 영상 모멘트 대신 투영 길이와 상자 크기로 스케일을 근사한다.
    """
    if not math.isfinite(yaw) or not math.isfinite(length) or length <= 0:
        return None
    direction = np.array([math.cos(yaw), math.sin(yaw), 0.0])
    endpoints = np.asarray(center) + np.array([-0.5, 0.5])[:, None] * length * direction
    optical = (endpoints - t) @ R
    if not np.isfinite(optical).all() or np.any(optical[:, 2] <= 1e-3):
        return None
    uv = optical[:, :2] / optical[:, 2, None] * [K[0], K[4]] + [K[2], K[5]]
    delta = uv[1] - uv[0]
    major = float(np.linalg.norm(delta))
    if major < 1.0:
        return None
    angle = math.atan2(delta[1], delta[0])
    x0, y0, x1, y1 = box
    diagonal = math.hypot(x1 - x0, y1 - y0)
    major = min(major, diagonal)
    if major < 1.0:
        return None
    minor = math.sqrt(max(0.0, diagonal**2 - major**2))
    eccentricity = max(0.0, 1.0 - minor / major)
    width, height = image_size
    return [(x0 + x1) / (2 * width), (y0 + y1) / (2 * height),
            eccentricity * math.cos(2 * angle), eccentricity * math.sin(2 * angle), major / height]


def floor_point(K, R, t, u, v, z0=0.0):
    """픽셀 (u, v) 의 시선이 바닥 z = z0 (odom) 과 만나는 점과 광학축 깊이. 위를 보면 None.
    K = [fx, 0, cx, 0, fy, cy, 0, 0, 1], R·t = odom ← 카메라 광학 좌표계."""
    fx, cx, fy, cy = K[0], K[2], K[4], K[5]
    ray = R @ np.array([(u - cx) / fx, (v - cy) / fy, 1.0])
    if ray[2] > -1e-3:
        return None, None
    s = (z0 - t[2]) / ray[2]  # 광학축 방향 깊이 (ray 의 카메라 z 성분 = 1)
    return t + s * ray, s


def carton_needs_context(box, image_width, image_height, width, height, distance,
                         max_width, max_height, max_distance):
    x0, y0, x1, y1 = box
    clipped = min(x0, y0, image_width - x1, image_height - y1) <= 4
    near_limit = (width >= 0.8 * max_width or height >= 0.8 * max_height
                  or distance >= 0.8 * max_distance)
    return clipped, clipped or near_limit


CLASS_PRIORITY = ("carton", "can", "pet")  # 같은 자리를 두 종류가 주장하면 앞의 것 (pet 질의가 종이팩도 잡음)


def iou(a, b):
    w = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
    h = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = w * h
    return inter / ((a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter + 1e-9)


def ambiguous_box(box, image_width, taken):
    """지도에 올리면 안 되는 상자면 이유, 아니면 None (12-08 실물: 3 개가 5 개 넘게 등록)."""
    x0, y0, x1, y1 = box
    # ponytail: 40 px·4 px·IoU 0.5 는 640x480 실물 한 번의 값. 해상도·자세가 바뀌면 다시 잰다
    if y0 <= 4 and y1 - y0 < 40:
        return "sliver"
    if x0 <= 4 or x1 >= image_width - 4:
        return "side_clipped"
    if any(iou(box, b) > 0.5 for b in taken):
        return "other_class"
    return None


def claimed_by_higher(cls, xy, claims, now, radius=0.12, ttl=120.0):
    """다른 사진에서 앞 우선순위 종류가 이미 본 자리인가. claims = [(시각, 종류, xy)] (odom)."""
    # ponytail: 12 cm 안에 붙은 서로 다른 물체는 뒤 순위가 가려진다
    rank = CLASS_PRIORITY.index
    return any(now - t < ttl and rank(c) < rank(cls) and math.hypot(xy[0] - p[0], xy[1] - p[1]) < radius
               for t, c, p in claims)


def red_share(bgr, box):
    """상자 안의 진한 빨강 비율. 콜라 캔 0.15~0.50, 종이팩 0.04~0.11 (12-08 실측, 경계 0.13)."""
    # ponytail: 오늘 쓰는 두 제품 전용 색 규칙. 제품이 바뀌면 다시 재거나 지운다
    import cv2

    x0, y0, x1, y1 = (int(v) for v in box)
    crop = bgr[y0 + 3:y1 - 3, x0 + 3:x1 - 3]
    if not crop.size:
        return 0.0
    h, s, v = cv2.split(cv2.cvtColor(crop, cv2.COLOR_BGR2HSV))
    return float(((s > 120) & (v > 50) & ((h < 6) | (h > 166))).mean())


def height_mismatch(cls, box, h):
    """세운 모양(상자가 세로로 긺)이면 키로 종이팩(0.137 m)과 페트병(0.182 m)을 가른다. 누운 것은 판단 안 함."""
    # ponytail: 오늘 쓰는 두 제품 기준. 제품이 바뀌면 경계값 0.16 을 다시 잰다
    if box[3] - box[1] < 1.6 * (box[2] - box[0]):
        return None
    if cls in ("carton", "can") and h > 0.16:
        return f"tall_for_{cls}"
    if cls == "pet" and h < 0.16 and box[1] > 4:  # 위가 잘린 상자는 키를 모른다
        return "short_for_pet"
    return None


def box_to_object(K, R, t, box, half_depth):
    """Lens 상자 [x1, y1, x2, y2] (픽셀) → (중심 xy, 폭, 높이, 거리) 또는 None.
    상자 아래 가운데 = 물체가 바닥에 닿은 앞쪽 가장자리로 보고, 시선의 수평 방향으로 half_depth 만큼 더 들어간 곳을 중심으로."""
    x1, y1, x2, y2 = box
    p, depth = floor_point(K, R, t, (x1 + x2) / 2.0, y2)
    if p is None:
        return None
    h = p[:2] - t[:2]
    dist = float(np.linalg.norm(h))
    if dist < 1e-6:
        return None
    center = p[:2] + h / dist * half_depth
    width = (x2 - x1) * depth / K[0]
    height = (y2 - y1) * depth / K[4]
    return center, float(width), float(height), dist


def lying_center(K, R, t, box, radius):
    """누운 물체 중심 xy: 상자 아래 가운데 = 바닥(z 0)에 닿은 앞 끝, 상자 위 가운데 = 윗면(z 2r)의 먼 끝 → 두 점의 가운데.
    시선을 따라 누우면 길이의 가운데, 가로로 누우면 축에서 r/2 앞. 길이가 0.30 m 를 넘으면(위가 잘림 등) None"""
    x1, y1, x2, y2 = box
    near, _ = floor_point(K, R, t, (x1 + x2) / 2.0, y2)
    far, _ = floor_point(K, R, t, (x1 + x2) / 2.0, y1, 2.0 * radius)
    if near is None or far is None or np.linalg.norm(far[:2] - near[:2]) > 0.30:
        return None
    return (near[:2] + far[:2]) / 2.0


def mask_axis_to_ground(K, R, t, axis):
    """Lens mask_axis(image PCA) -> floor major-axis yaw and length, or None.

    mask_axis is normalized to a 640x480 image.  Its final value encodes four
    standard deviations along the image major axis.  Project those two ends
    onto the floor so perspective is accounted for before calculating yaw.
    """
    if (not axis or len(axis) != 5 or not all(math.isfinite(v) for v in axis)
            or axis[4] <= 0.0 or math.hypot(axis[2], axis[3]) < 0.2):
        return None
    cx, cy = axis[0] * 640.0, axis[1] * 480.0
    theta = 0.5 * math.atan2(axis[3], axis[2])
    half_px = axis[4] * 480.0 / 2.0
    dx, dy = math.cos(theta) * half_px, math.sin(theta) * half_px
    a, _ = floor_point(K, R, t, cx - dx, cy - dy)
    b, _ = floor_point(K, R, t, cx + dx, cy + dy)
    if a is None or b is None:
        return None
    delta = b[:2] - a[:2]
    length = float(np.linalg.norm(delta))
    if not 0.04 <= length <= 0.35:
        return None
    yaw = math.atan2(delta[1], delta[0])
    yaw = (yaw + math.pi / 2.0) % math.pi - math.pi / 2.0
    return float(yaw), length


def set_time_from_start(pt, t):
    """궤적 점 pt 의 time_from_start 를 t [s] 로 (초·나노초로 나눠 넣는다)."""
    pt.time_from_start.sec = int(t)
    pt.time_from_start.nanosec = int(round((t - int(t)) * 1e9))


def quat_to_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


class ActPickServer(Node):
    def __init__(self):
        super().__init__("act_pick_server")
        d = self.declare_parameter
        self.ckpt = d("ckpt", os.environ.get("ACT_CKPT", "")).value
        self.offset = list(d("joint_offset", [0.0, 0.0, 0.0, 0.0]).value)
        self.gripper_dir = int(d("gripper_dir", 1).value)
        lim = list(d("gripper_limits", [-math.inf, math.inf]).value)
        self.grip_lo, self.grip_hi = lim[0], lim[1]
        self.open_span = d("open_span", 0.028).value
        self.start_pose = list(d("start_pose_model", [0.89, -2.581, 0.63, 0.712]).value)  # 학습 로봇 기준 접힌 자세
        self.exec_steps = d("exec_steps", 10).value
        d("measure_only", False)
        self.aim = d("aim", True).value  # false: joint1 조준 생략 (real_v6 은 --no-aim 으로 학습)
        self.speed = d("speed", 0.5).value
        self.vmax = d("vmax", 0.4).value
        self.max_cycles = d("max_cycles", 25).value
        self.converge_tol = d("converge_tol", 0.08).value
        self.stall_tol = d("stall_tol", 0.02).value
        self.max_excess = d("max_excess", 0.15).value
        self.think = d("think", True).value
        # ACT 모델 입력 방식 (2026-12-07). class = recycle_v2 (env 7 = one-hot + 0, 그리퍼 입력 0, 기본값)
        # mask_axis = pa22 real_v5 (env 9 = one-hot + 대상 Lens 마스크 중심축 + 0). Lens 는 마스크를 내는
        # act_pick_pa22/lens_server.py 로 띄운다 (탐지 요청은 팀 lens_server 와 같은 결과)
        self.env_mode = d("env_mode", "class").value
        # ACT 에 줄 그리퍼 값: zero = 0 (recycle_v2 학습), relative = 닫힘 기준값에서 열린 만큼 (+ = 열림, real_v5)
        self.grip_state_mode = d("gripper_state", "zero").value
        # 이 서버 기준(joint_offset 을 더한 값) → ACT 모델 기준 관절 차이. real_v5 는 pa22 joint1 재조립(12-04)
        # 뒤 데이터라 joint1 이 −π (pa22 CARRY_POSE·LIMITS 가 팀 값과 정확히 π 차이). 한계·자세는 이 서버 기준 그대로
        self.act_offset = [float(v) for v in d("act_offset", [0.0, 0.0, 0.0, 0.0]).value]
        if self.env_mode not in ("class", "mask_axis", "env_3d"):
            raise ValueError("env_mode 는 class, mask_axis 또는 env_3d")
        if self.grip_state_mode not in ("zero", "relative"):
            raise ValueError("gripper_state 는 zero 또는 relative")
        if len(self.act_offset) != 4:
            raise ValueError("act_offset 은 4 개")
        # 마지막 몇 cm 는 Lens 상자 + 손목 깊이로 잰 자리로 IK 이동 → 수직 들기 (act_runner --ik-finish, 12-05 성공 방식)
        self.ik_finish = d("ik_finish", False).value
        self.ik_switch = d("ik_switch", 0.08).value      # m: 손끝이 잰 pre-grasp 에 이만큼 오면 ACT 에서 넘겨받음
        self.floor_z = float(d("floor_z", 0.03).value)
        # 12-11 pa3: 손끝을 물체 중심에 맞추면 패드가 앞쪽에서 닫혀 캔을 밀었다 → 접근 방향으로 이만큼 더 들어감 (m)
        self.tip_advance = float(d("tip_advance", 0.0).value)
        # 12-13 종이팩: 면이 정면이면 손가락 끝이 면을 밀어내 4/4 빈손 → 세운 종이팩은 더 깊이(패드 안쪽까지), 더 천천히 들어간다
        self.carton_extra_advance = float(d("carton_extra_advance", 0.015).value)  # m
        self.carton_approach_speed = float(d("carton_approach_speed", 0.08).value)  # m/s. 12-14: 0.04 면 IK 12 s 동안 종이팩을 밀어 엎음 → 0.08 (5~7 s)
        # 12-13 22:36 before_ik 사진: 서 있던 캔이 IK 마무리 중 넘어짐 — pregrasp 0.07 이면 들어가기 전 손끝이 물체 앞면 -0.6~0.9 cm.
        # 0.12 는 30° 로 빼서 종이팩 윗면보다 최대 +0.8 cm 높아 윗모서리를 눌러 엎음 (23:29). 수평으로 빼면 Gate 가 손목-몸체 충돌로 거부 (23:41).
        # 0.10 (비스듬): 앞면 2.0~3.5 cm 앞, 실제 키보다 0.2~9.6 cm 아래, Gate 와 같은 충돌 검사 36/36 통과 (12-13 기록 재계산)
        self.pregrasp = float(d("pregrasp", 0.10).value)
        self.carton_assume_held = bool(d("carton_assume_held", True).value)  # 세운 종이팩은 위치로 쥠 판단 못 함 → 쥔 것으로
        # 그리퍼 속도 (m/s) 와 멈춘 뒤 기다림 (s). Gate gripper.max_velocity 0.03 을 넘으면 거부되므로 그 아래로
        self.grip_speed = min(float(d("grip_speed", 0.025).value), 0.058)  # 12-11 Gate 0.06
        self.grip_settle = float(d("grip_settle", 0.8).value)
        # rad: env_3d 학습 데이터 URDF 의 카메라 pitch − 지금 URDF pitch (12-09: 학습 0.4851, 실물 0.5501 → -0.065).
        # 모델 입력만 학습 조건으로 바꾸고 IK 는 실제 위치를 쓴다
        self.env3d_pitch_fix = float(d("env3d_train_cam_pitch_offset", 0.0).value)   # m: 눕힌 물체 최소 파지 높이 (납작한 페트·캔은 0.022 권장)
        self.lift_z = d("lift_z", 0.05).value
        self.finish_lateral = d("finish_lateral", 0.015).value  # m, + = 로봇 왼쪽 (act_runner 기본)
        self.planner = None
        self.odom_frame = d("odom_frame", "odom").value
        self.det_enabled = d("detect.enabled", True).value
        self.det_classes = list(d("detect.classes", ["carton"]).value)
        self.det_period = d("detect.period_s", 0.5).value
        self.det_min_range = d("detect.min_range_m", 0.30).value
        self.det_max_range = d("detect.max_range_m", 2.5).value
        self.det_max_width = d("detect.max_width_m", 0.15).value    # 골판지 상자 (≈0.3 m) 거르기
        self.det_max_height = d("detect.max_height_m", 0.28).value
        self.det_half_depth = d("detect.half_depth_m", 0.02).value   # 앞 가장자리 → 중심
        # 손목 카메라에 늘 찍히는 자기 부품(그리퍼 손가락) 영역 [u0, v0, u1, v1, ...] (4 개씩, px).
        # 상자 넓이의 self_overlap 이상이 이 안이면 버린다 (12-05: 오른쪽 손가락을 종이팩으로 봄)
        m = [int(v) for v in d("detect.self_mask_px", [0]).value]
        self.det_self_masks = [m[i:i + 4] for i in range(0, len(m) - 3, 4)]
        self.det_self_overlap = d("detect.self_overlap", 0.6).value
        self.still_lin = d("detect.still_m", 0.005).value
        self.still_ang = d("detect.still_rad", 0.01).value
        # 이동 중 사진도 쓴다 (12-07): 팔만 멈춰 있으면 되고, 차체 위치는 사진이 들어온 순간의 /odom 으로 보정한다.
        # 물체로 가는 동안 바닥 보는 자세로 계속 보며 목표를 고치려고 (control_master drive_look_q)
        self.det_moving = d("detect.moving", False).value
        self.det_mask_axis = d("detect.mask_axis", False).value
        self.det_searching = False
        self.det_only = d("detect.only", False).value
        self.det_same_frame = d("detect.same_frame", False).value
        self.det_verify_carton = d("detect.verify_carton", False).value
        # 집기 직전 Lens 상자의 종류 재확인 (act_pick_pa22 lens_server 일 때만 됨: env_mode mask_axis·env_3d 등)
        self.verify_class = d("detect.verify_class", True).value
        self.base_frame = d("base_frame", "base_footprint").value
        self.det_score = d("detect.score", 0.9).value
        self.prompts = dict(DEFAULT_PROMPTS)
        for c in ar.CLASSES:
            self.prompts[c] = d(f"detect.prompt_{c}", DEFAULT_PROMPTS[c]).value
        if len(self.offset) != 4:
            raise ValueError("joint_offset 은 4 개")
        if not (math.isfinite(self.grip_lo) and math.isfinite(self.grip_hi)):
            raise ValueError("gripper_limits [lo, hi] 가 필요 (닫힘 기준값을 잴 때 끝까지 닫는 목표)")
        if not self.ckpt and not self.det_only:
            raise ValueError("ckpt (또는 ACT_CKPT) 가 필요")

        self.run = Path(d("log_dir", str(ar.RUNS_DIR)).value) / time.strftime("server_%Y%m%d_%H%M%S")
        self.run.mkdir(parents=True, exist_ok=True)
        self.logf = (self.run / "log.jsonl").open("w")
        self.log_lock = threading.Lock()

        self.st = {"js": None, "js_raw": None, "img": None, "img_t": 0.0, "img_frame": "", "info": None,
                   "odom": None, "img_odom": None, "img_js": None, "events": []}
        self.lock = threading.Lock()        # st
        self.lens_lock = threading.Lock()   # Lens 서브프로세스 (집기와 탐지가 같이 씀)
        self.picking = threading.Event()
        cb = ReentrantCallbackGroup()
        self.create_subscription(JointState, "/joint_states", self.on_js, qos_profile_sensor_data, callback_group=cb)
        self.create_subscription(CompressedImage, "/camera/color/image_raw/compressed", self.on_img,
                                 qos_profile_sensor_data, callback_group=cb)
        self.create_subscription(CameraInfo, "/camera/color/camera_info", self.on_info, qos_profile_sensor_data,
                                 callback_group=cb)
        # /odom 은 센서 QoS (best_effort) 로: reliable 로 받으면 Wi-Fi 손실 때 Pi 의 /odom 전송이 막혀
        # 미션(control_master)이 "/odom 없음" 으로 시작 거부 (12-05 실물: 이 노드를 끄자 바로 들어옴)
        self.create_subscription(Odometry, "/odom", self.on_odom, qos_profile_sensor_data, callback_group=cb)
        self.create_subscription(SafetyEvent, "/safety/events", self.on_event, 50, callback_group=cb)
        if self.det_mask_axis or self.det_same_frame:
            self.create_subscription(MissionStatus, "/mission/status", self.on_mission_status, 10, callback_group=cb)
        if not self.det_only:
            self.arm_pub = self.create_publisher(JointTrajectory, "/arm_controller/joint_trajectory", 10)
            self.grip_pub = self.create_publisher(JointTrajectory, "/gripper_controller/joint_trajectory", 10)
        self.obj_pub = self.create_publisher(DetectedObjectArray, d("detect.topic", "/recycle/objects").value, 10)
        from std_msgs.msg import String
        self._String = String
        # 12-12 pa3: 낮은 자세에서 먼 캔이 사진 위쪽 끝에 얇게 잘려(sliver) 버려짐 → 그 종류를 알려 스캔이 높은 자세로 다시 본다
        self.clipped_pub = self.create_publisher(String, "/recycle/objects_clipped", 10)
        # solo 미션이 미션 동안 띄우는 depth_object_node (base_footprint) — 깊이로 못 재는 투명 페트의 위치 대체용
        from geometry_msgs.msg import PoseStamped
        from geometry_msgs.msg import Vector3Stamped
        self.create_subscription(PoseStamped, "/solo/object", self.on_solo_object, 10)
        self.create_subscription(Vector3Stamped, "/solo/object_size", self.on_solo_object_size, 10)
        # 탐지 하나하나 보기 (12-07): RViz 마커 (받음 초록·버림 빨강+이유·거리·폭) + 상자 그린 사진 (토픽 + 파일).
        # 왜 못 봤는지 실물에서 바로 확인하려고. 파일은 노트북 act_runs/<서버>/detect/ 에만 (Pi 에 안 씀)
        from visualization_msgs.msg import Marker, MarkerArray
        self._Marker, self._MarkerArray = Marker, MarkerArray
        self.det_marker_pub = self.create_publisher(MarkerArray, "/recycle/detect_markers", 5)
        self.det_img_pub = self.create_publisher(CompressedImage, "/recycle/detect_image/compressed", 2)
        self.det_save = d("detect.save_images", True).value
        # 결과를 그리기 전 원본 사진 (Lens 전후 비교용). 회차(server_*)마다 최대 장수까지, 최근 keep_raw_runs 회차만 남김
        self.raw_save = d("detect.save_raw_frames", True).value
        self.raw_max = d("detect.max_raw_frames", 100).value
        self.raw_count = 0
        self.prune_raw(d("detect.keep_raw_runs", 20).value)
        self.det_marker_life = d("detect.marker_life_s", 8.0).value
        # 집기 결과 부저 (2026-12-07): 실물 하드웨어 플러그인이 OpenCR 소리로 울림 (control_master 액션과 같은 값)
        from std_msgs.msg import UInt8
        self._UInt8 = UInt8
        self.buzz_pub = self.create_publisher(UInt8, "/recycle/buzzer", 10) if d("action_buzzer", True).value else None
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.act = None
        if not self.det_only:
            self.get_logger().info("ACT 서버 시작 중 ...")
            self.act = ar.Server([ar.ACT_PY, str(HERE / "act_server.py"), "--ckpt", self.ckpt], 120)
        self.get_logger().info("Lens-0 서버 시작 중 ...")
        lens_py = HERE / "lens_server.py"
        if self.env_mode in ("mask_axis", "env_3d") or self.det_mask_axis or self.det_verify_carton:
            lens_py = HERE.parent / "act_pick_pa22" / "lens_server.py"
        self.lens = ar.Server([ar.LENS_PY, "-B", str(lens_py)], 300)
        self.lens_lent_until = 0.0
        threading.Thread(target=self.serve_lens, daemon=True).start()
        if not self.det_only:
            self.action = ActionServer(self, ActPick, "/act_pick", execute_callback=self.execute,
                                       goal_callback=self.on_goal, cancel_callback=lambda _: CancelResponse.ACCEPT,
                                       callback_group=cb)
        self.det_thread = threading.Thread(target=self.detect_loop, daemon=True)
        self.det_thread.start()
        self.get_logger().info(f"준비: {'관측 전용' if self.det_only else '/act_pick'}, 탐지 {'켬 ' + str(self.det_classes) if self.det_enabled else '끔'}, "
                               f"joint_offset {self.offset}, 기록 {self.run}")
        if self.env_mode != "class":
            self.get_logger().info(f"env {self.env_mode}, gripper_state {self.grip_state_mode}, "
                                   f"act_offset {self.act_offset}, ckpt {self.ckpt}")

    # ---------------- 입력 ----------------
    def on_js(self, m):
        raw = dict(zip(m.name, m.position))
        js = dict(raw)
        for name, off in zip(ar.JOINTS, self.offset):  # 이 로봇 값 → 학습 로봇 기준 값 (이후 계산은 모두 이 기준)
            if name in js:
                js[name] += off
        with self.lock:
            self.st["js"], self.st["js_raw"] = js, raw

    def on_img(self, m):
        with self.lock:
            self.st["img"], self.st["img_t"], self.st["img_frame"] = bytes(m.data), time.monotonic(), m.header.frame_id
            self.st["img_odom"] = self.st["odom"]  # 이동 중 사진: 찍힌 때 차체 위치 (Wi-Fi 지연만큼 늦음, 0.1 m/s 에서 1~2 cm)
            self.st["img_js"] = self.st["js"]

    def on_info(self, m):
        with self.lock:
            self.st["info"] = m

    def on_odom(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        with self.lock:
            self.st["odom"] = (p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def on_event(self, m):
        with self.lock:
            self.st["events"].append((m.channel, m.verdict, m.reason))

    def on_mission_status(self, m):
        with self.lock:
            self.det_searching = m.run_active and m.task == "Search"
            # 이동·집기 중에는 대상 종류만 (돌아가며 물으면 재관측 3 프레임이 14 s 안에 빠듯, 12-08 2/3 실패)
            self.det_target = m.target_class if m.run_active and m.task != "Search" else ""

    def log(self, **kw):
        kw["t"] = time.time()
        with self.log_lock:
            self.logf.write(json.dumps(kw, ensure_ascii=False) + "\n")
            self.logf.flush()

    def get(self, key):
        with self.lock:
            return self.st[key]

    # ---------------- 팔·그리퍼 ----------------
    def q_now(self):
        js = self.get("js")
        return [js[j] for j in ar.JOINTS]

    def fresh_frame(self, after, timeout=6.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            with self.lock:
                if self.st["img"] is not None and self.st["img_t"] > after and self.st["js"] is not None:
                    return self.st["img"], dict(self.st["js"])
            time.sleep(0.02)
        return None, None

    def send_arm(self, points, dts):
        """points: 학습 로봇 기준 4 관절 목표들, dts: 앞 점에서 걸리는 시간. (총 시간, 보내기 전 이벤트 수)"""
        msg = JointTrajectory()
        msg.joint_names = ar.JOINTS
        t = 0.0
        for q, dt in zip(points, dts):
            t += dt
            pt = JointTrajectoryPoint()
            pt.positions = [float(v) - off for v, off in zip(q, self.offset)]  # 학습 로봇 기준 → 이 로봇 값
            set_time_from_start(pt, t)
            msg.points.append(pt)
        with self.lock:
            n0 = len(self.st["events"])
        self.arm_pub.publish(msg)
        return t, n0

    def gate_verdict(self, n0, wait=1.5):
        end = time.monotonic() + wait
        while time.monotonic() < end:
            with self.lock:
                for ch, verdict, reason in self.st["events"][n0:]:
                    if ch == "arm":
                        return verdict, reason
            time.sleep(0.02)
        return None, None

    def move_arm(self, points, dts):
        """보내고 Gate 판정을 본 뒤 끝날 때까지 기다린다. 거부면 사유 문자열, 아니면 None"""
        tt, n0 = self.send_arm(points, dts)
        v, why = self.gate_verdict(n0)
        if v == "reject":
            return f"Gate 거부: {why}"
        time.sleep(tt + 0.3)  # Gate(토픽)는 실행 중인 궤적 위에 새 궤적을 거부한다
        return None

    def gripper(self, target):
        target = min(max(target, self.grip_lo), self.grip_hi)  # 한계 밖 목표는 Gate 가 거부하므로 안쪽으로
        now = self.get("js").get("gripper_left_joint")
        dur = max(0.4, abs(target - now) / self.grip_speed)  # Gate 첫 점 최소 0.3 s. 12-11: 최소 1.0 → 0.4 s
        g = JointTrajectory()
        g.joint_names = ["gripper_left_joint"]
        pt = JointTrajectoryPoint()
        pt.positions = [float(target)]
        set_time_from_start(pt, dur)
        g.points = [pt]
        self.grip_pub.publish(g)
        time.sleep(dur + self.grip_settle)
        return self.get("js").get("gripper_left_joint")

    def timed(self, points, start, min_dt=0.3):
        """vmax 를 넘지 않게 각 구간 시간. 구간마다 min_dt 이상, 첫 점은 0.5 s 이상 (Gate)"""
        dts, prev = [], np.array(start)
        for i, q in enumerate(points):
            step = float(np.max(np.abs(np.array(q) - prev)))
            dts.append(max(min_dt, step / self.vmax, 0.5 if i == 0 else 0.0))
            prev = np.array(q)
        return dts

    # ---------------- /act_pick ----------------
    def on_goal(self, goal):
        if self.picking.is_set():
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def execute(self, gh):
        self.picking.set()
        try:
            r = self.pick(gh)
        except Exception as e:  # 노드는 살려 둔다
            self.get_logger().error(f"집기 중 예외: {e}")
            r = (False, False, f"예외: {e}", math.nan)
        finally:
            self.picking.clear()
        res = ActPick.Result()
        res.success, res.holding, res.message, res.gripper_position = r
        self.log(event="result", success=res.success, holding=res.holding, message=res.message,
                 gripper=res.gripper_position)
        if self.buzz_pub is not None:  # 1 = 올라감(성공) · 0 = 내려감(취소) · 3 = ERROR(실패)
            # 미션이 다가가거나 물러나 다시 하는 실패(멂·too close)는 에러음을 안 낸다 (12-13 첫 페트 "물체가 멂" 뒤 재시도 성공)
            # 12-14 사용자: 가까이 보니 종류가 달라 안 집은 경우(미션이 그 종류로 다시 집음)도 경고음을 끈다
            retry = "멂" in res.message or "too close" in res.message or "종류 다름" in res.message
            if not retry or res.success:
                self.buzz_pub.publish(self._UInt8(data=0 if gh.is_cancel_requested else 1 if res.success else 3))
        if gh.is_cancel_requested:
            gh.canceled()
        elif res.success:
            gh.succeed()
        else:
            gh.abort()
        return res

    def pick(self, gh):
        g = gh.request
        cls = g.class_name or ar.infer_class(g.command)
        if cls not in ar.CLASSES:
            return False, False, f"종류를 모름: class '{g.class_name}', command '{g.command}'", math.nan
        command = g.command or DEFAULT_COMMANDS[cls]
        if cls == "carton":
            command += ". " + self.prompts["carton"]
        fb = ActPick.Feedback()

        def stage(name):
            fb.stage = name
            gh.publish_feedback(fb)
            self.get_logger().info(f"[{cls}] {name}")

        def cancelled():
            return gh.is_cancel_requested

        img, js = self.fresh_frame(0.0, timeout=8.0)
        if img is None:
            return False, False, "카메라·joint_states 없음 (bringup? ROS_STATIC_PEERS?)", math.nan
        self.log(event="start", cls=cls, command=command, q_model=self.q_now())
        # 1) 접힌 시작 자세 (ACT 시연이 여기서 시작). 그리퍼는 아직 비어 있다
        stage("start_pose")
        q0 = self.q_now()
        tgt, _ = self.clamp(self.start_pose)
        err = self.move_arm([tgt], self.timed([tgt], q0))
        if err:
            return False, False, "시작 자세: " + err, math.nan
        # 그리퍼 닫힘 기준값 (부팅마다 바뀐다): 빈손으로 끝까지 닫아서 읽는다
        closed = self.gripper(self.grip_hi - 0.001 if self.gripper_dir > 0 else self.grip_lo + 0.001)
        self.log(event="gripper_closed_ref", value=closed)
        if cancelled():
            return False, False, "취소", math.nan
        path = [self.q_now()]
        # 2) Lens-0: 대상 찾기
        stage("lens")
        img, js = self.fresh_frame(time.monotonic())
        view = self.run / f"pick_{time.strftime('%H%M%S')}.jpg"
        view.write_bytes(img)
        req = {"image": str(view), "command": command, "think": self.think}
        target = g.target_geometry
        cached_axis = target.class_name == cls and target.axis_length_m > 0
        if self.env_mode == "mask_axis" and not cached_axis:
            req["mask"] = True  # act_pick_pa22/lens_server.py: mask_axis·mask_px·mask_path (<사진>.mask.png)
        # 찾은 상자를 잘라 종류를 한 번 더 묻는다 (act_pick_pa22/lens_server.py classify).
        # 12-12 pa05: "페트병" 지시에 Lens-0 이 앞의 종이팩 하나를 pet 상자로 돌려줘 종이팩을 페트병 수거함에 넣었다
        # (탐색 때 화면 아래에 잘린 상자를 bottle 로 분류). 가까이서 다른 종류로 보이면 집지 않는다
        if self.verify_class:
            req["verify"] = True
        with self.lens_lock:
            r = self.lens.ask(req)
        self.log(event="lens", **{k: r.get(k) for k in ("decision", "boxes", "center", "gen_s", "verify_class", "verify_answer")})
        if r.get("decision") != "found":
            return False, False, f"Lens-0: {r.get('decision')} (대상을 하나로 못 찾음)", math.nan
        seen = r.get("verify_class")
        if self.verify_class and seen in ("can", "pet", "carton") and seen != cls:
            return False, False, f"종류 다름: {cls} 를 찾았는데 가까이 보니 {seen} — 집지 않음", math.nan
        if self.env_mode == "mask_axis" and cached_axis:
            info = self.get("info")
            if info is None or not info.width or not info.height:
                return False, False, "저장한 장축을 투영할 카메라 정보 없음", math.nan
            try:
                tf = self.tf_buffer.lookup_transform(
                    target.pose.header.frame_id, self.get("img_frame"), rclpy.time.Time())
            except tf2_ros.TransformException as exc:
                return False, False, f"저장한 장축 좌표 변환 실패: {exc}", math.nan
            p, tr = target.pose.pose.position, tf.transform.translation
            axis = projected_axis_feature(
                info.k, quat_to_matrix(tf.transform.rotation), np.array([tr.x, tr.y, tr.z]),
                [p.x, p.y, p.z], target.axis_yaw_rad, target.axis_length_m,
                r["boxes"][0], (info.width, info.height))
            if axis is None:
                return False, False, "저장한 장축이 현재 카메라에 투영되지 않음", math.nan
            env = env_mask_axis(cls, axis)
            self.log(event="mask_axis", source="mission", axis=axis, valid=True)
        elif self.env_mode == "mask_axis":
            # 학습 라벨처럼 첫(접힌 자세) 사진의 축 하나를 끝까지 쓴다. 멀거나 마스크가 작으면 무효 축
            # (real_v5 91 개 중 29 개가 무효 축으로 학습됨. pa22 runner 는 이때 집지 않고 "far" 로 멈춘다)
            import cv2
            h = cv2.imdecode(np.frombuffer(img, np.uint8), cv2.IMREAD_GRAYSCALE).shape[0]
            axis = mask_axis_from_lens(r, h)
            env = env_mask_axis(cls, axis)
            self.log(event="mask_axis", axis=axis, mask_px=r.get("mask_px", 0), valid=axis != INVALID_AXIS)
        else:
            env = ar.env_vector(cls)
        # 3) joint1 조준
        stage("aim")
        info = self.get("info")
        if info is not None and self.aim:
            dj1 = -math.atan((r["center"][0] - info.k[2]) / info.k[0])
            q0 = self.q_now()
            tgt, _ = self.clamp([q0[0] + dj1, q0[1], q0[2], q0[3]])
            self.log(event="aim", dj1=dj1, target=tgt)
            err = self.move_arm([tgt], [max(1.0, abs(tgt[0] - q0[0]) / self.vmax)])
            if err:
                return False, False, "조준: " + err, math.nan
            path.append(self.q_now())
        plan = None
        if self.ik_finish or self.env_mode == "env_3d":  # 팔이 물체를 가리기 전에 잰다
            stage("measure")
            measured_plan, why = self.measure_grasp(cls, command)
            if measured_plan is None:
                return False, False, f"파지 위치 측정 실패: {why}", math.nan
            if self.env_mode == "env_3d":
                g = measured_plan["grasp"]
                if self.env3d_pitch_fix != 0.0:
                    qj = dict(zip(ar.JOINTS, self.q_robot()))
                    T_bp = self.planner.robot.fk("base_footprint", "wrist_bracket", qj)
                    t_j = self.planner.robot.fk("wrist_bracket", "camera_link", qj)[:3, 3]
                    g = train_frame_point(T_bp, t_j, g, self.env3d_pitch_fix)
                env = env_3d_vector(cls, g, self.planner.j1, measured_plan.get("lying", False))
                self.log(event="env_3d", env=env, grasp_true=list(map(float, measured_plan["grasp"])),
                         pitch_fix=self.env3d_pitch_fix)
            if self.ik_finish:
                plan = measured_plan
            if self.get_parameter("measure_only").value:  # 위치 보정용: 재기만 하고 끝
                return False, False, "측정만", math.nan
        # 4) 그리퍼 열기
        stage("open")
        self.gripper(closed - self.gripper_dir * self.open_span)
        # 5) ACT
        stage("act")
        dt = 0.1 / self.speed
        calm = stall = 0
        for cyc in range(self.max_cycles):
            if cancelled():
                return False, False, "취소", math.nan
            img, js = self.fresh_frame(time.monotonic() - 0.05)
            if img is None:
                return False, False, "카메라 끊김", math.nan
            state = [js[j] for j in ar.JOINTS] + [0.0]  # 학습 때 그리퍼 입력은 0 (recycle_v2)
            if self.grip_state_mode == "relative":  # real_v5: 열린 만큼 (0 = 닫힘, + = 열림)
                state[4] = -self.gripper_dir * (js["gripper_left_joint"] - closed)
            act_state = state
            if any(self.act_offset):  # 이 서버 기준 → 모델 기준
                act_state = [v + o for v, o in zip(state[:4], self.act_offset)] + state[4:]
            a = self.act.ask({"jpeg_b64": base64.b64encode(img).decode(), "state": act_state, "env": env})
            if "error" in a:
                return False, False, f"ACT 오류: {a['error']}", math.nan
            chunk = np.array(a["chunk"])
            g_pred = None
            if chunk.shape[1] > 4:  # real_v5 는 5 열 (관절 4 + 그리퍼). 그리퍼는 기록만, 열고 닫기는 규칙대로
                g_pred = round(float(chunk[min(self.exec_steps, len(chunk)) - 1, 4]), 4)
                chunk = chunk[:, :4]
            if any(self.act_offset):  # 모델 기준 → 이 서버 기준
                chunk = chunk - np.array(self.act_offset)
            q0 = np.array(state[:4])
            path.append(q0.tolist())
            pts, excess = [], 0.0
            for q in chunk[: self.exec_steps]:
                c, e = self.clamp(q.tolist())
                pts.append(c)
                excess = max(excess, e)
            if excess > self.max_excess:
                return False, False, f"ACT 가 관절 한계 밖 {excess:.2f} rad 를 요구", math.nan
            dts = self.timed(pts, q0, min_dt=dt)
            reach = float(np.max(np.abs(chunk[-1] - q0)))
            self.log(event="cycle", cyc=cyc, state=state, reach=reach, ms=a.get("ms"),
                     **({} if g_pred is None else {"g_pred": g_pred}))
            err = self.move_arm(pts, dts)
            if err:
                return False, False, "ACT: " + err, math.nan
            calm = calm + 1 if reach < self.converge_tol else 0
            moved = float(np.max(np.abs(np.array(self.q_now()) - q0)))
            stall = stall + 1 if moved < self.stall_tol else 0
            if calm >= 2 or stall >= 2:
                break
            if plan is not None:
                T = self.planner.arm.robot.fk(self.planner.arm.base, self.planner.arm.tip,
                                              dict(zip(ar.JOINTS, self.q_robot())))
                if np.linalg.norm(T[:3, 3] - plan["pre"]) < self.ik_switch:
                    break
        if plan is not None:
            stage("ik_finish")
            self.snap("before_ik")  # 12-13 22:10: 세운 캔이 손이 닫히기 전에 넘어짐 — ACT 단계인지 IK 단계인지 가르려고
            # 세운 캔도 천천히 (12-13 22:10 캔이 들어가는 손에 넘어짐, 위치·계획은 성공한 캔과 같음)
            slow = cls in ("carton", "can") and not plan.get("lying")
            bt = ikf.blend(self.planner, plan, self.q_robot(), vmax=self.vmax, clamp=ar.clamp_check,
                           approach_speed=self.carton_approach_speed if slow else 0.08)
            if bt is None:
                return False, False, "IK 마무리 궤적 없음", math.nan
            err = self.move_timed(bt[0], bt[1], "ik_finish")
            if err:
                return False, False, "IK 마무리: " + err, math.nan
        # 6) 닫기: 물체에 막혀 닫힘값보다 0.002 이상 덜 닫혔으면 잡은 것
        stage("close")
        self.snap("close_before")  # 12-13 17:25: 닿았다 빠진 캔 — 손가락이 캔 어느 쪽에 있었는지 사진이 없어 원인 확정 못 함
        got = self.gripper(closed + self.gripper_dir * 0.004)
        self.snap("close_after")
        # 12-13 15:59: 세운 종이팩은 눌려서 닫힘값보다 0.0035 만 덜 닫혔는데 0.004 기준에 빈손 → 놓아 버림.
        # 빈손은 0.0007 (5 번), 캔·페트 0.017~0.021 → 0.002
        holding = got is not None and self.gripper_dir * (got - closed) < -0.002
        # 12-13 22:17 사용자: 세운 종이팩을 잘 쥐었는데 빈손 판정 → 그리퍼를 열어 놓아 버림. 종이팩은 눌려서 빈손과 똑같이
        # 끝까지 닫힌다 (빈손 판정 5 건 모두 닫힘 기준 ±0.0012, 빈손 캔 -0.0007). effort 는 안 온다(nan) → 위치로는 구분 못 함.
        # 세운 종이팩은 끝까지 닫혀도 쥔 것으로 본다 (빈손이었으면 수거함에서 빈손으로 넣고 다음 스캔에서 다시 찾음)
        if got is not None and not holding and cls == "carton" and not (plan or {}).get("lying") and self.carton_assume_held:
            holding = True
            self.log(event="carton_assume_held", got=got, closed=closed)
        self.log(event="close", got=got, closed=closed, holding=holding)
        if plan is not None and holding and self.lift_z > 0:  # 수직으로 먼저 들어야 끌리지 않는다
            q = self.q_robot()
            T = self.planner.arm.robot.fk(self.planner.arm.base, self.planner.arm.tip, dict(zip(ar.JOINTS, q)))
            up = self.planner.line_move(T[:3, 3], T[:3, 3] + np.array([0, 0, self.lift_z]),
                                        math.atan2(-T[2, 0], math.hypot(T[0, 0], T[1, 0])), 0.06, q, vmax=self.vmax)
            if up is not None and not self.move_timed(up[0], up[1], "lift"):
                path.append(self.q_now())
            self.snap("after_lift")  # 12-14: 종이팩은 끝까지 닫혀 위치로 쥠을 못 가림 → 들어 올린 뒤 사진으로 판정 기준을 정하려고 남김
        # 7) 지나온 자세를 거슬러 운반 자세로 (접힌 영역 앞에서 끊고 CARRY_POSE)
        stage("return")
        back = list(reversed(path))
        cut = next((i for i, q in enumerate(back) if q[1] < -2.0), len(back))
        back = back[:cut] + [ar.CARRY_POSE]
        err = self.move_arm(back, self.timed(back, self.q_now()))
        raw = self.get("js_raw").get("gripper_left_joint", math.nan)
        if err:
            return False, holding, "복귀: " + err, raw
        if not holding:
            return False, False, f"빈손 (그리퍼 {got:.4f}, 닫힘 기준 {closed:.4f})", raw
        return True, True, f"집음 (그리퍼 {got:.4f}, 닫힘 기준 {closed:.4f})", raw

    def clamp(self, q):
        """학습 로봇 기준 관절값 q 를 자른다 → (자른 값, 한계를 넘은 최대량 rad).
        ar.clamp_check 는 학습 로봇 기준 한계라, joint_offset 을 뺀 이 로봇 값이 Gate 한계(URDF − 0.05)를 넘을 수 있다
        (12-12 pa05: joint_offset joint2 −0.767 → 자른 −2.90 이 이 로봇 −2.133, Gate 하한 −2.10 에 거부).
        그래서 이 로봇 값으로 바꿔 URDF 한계 − ROBOT_LIMIT_MARGIN 안으로 한 번 더 자르고 학습 기준으로 되돌린다."""
        out, worst = ar.clamp_check(q)
        P = None if getattr(self, "_no_urdf", False) else self.load_planner()
        if P is None:  # /robot_description 을 못 받으면 예전처럼 학습 기준 한계만 (매번 8 s 기다리지 않게 한 번만 시도)
            self._no_urdf = True
            return out, worst
        m = ROBOT_LIMIT_MARGIN
        for i, (name, off) in enumerate(zip(ar.JOINTS, self.offset)):
            j = P.robot.joints[name]
            lo = -math.inf if j.lower is None else j.lower + m
            hi = math.inf if j.upper is None else j.upper - m
            v = out[i] - off  # 이 로봇 값
            worst = max(worst, lo - (q[i] - off), (q[i] - off) - hi, 0.0)
            out[i] = min(max(v, lo), hi) + off
        return out, worst

    # ---------------- IK 마무리 (관절은 이 로봇 값 = 서버 값 − joint_offset) ----------------
    def q_robot(self):
        return np.array(self.q_now(), float) - np.array(self.offset)

    def load_planner(self):
        if self.planner is None:
            from std_msgs.msg import String
            from rclpy.qos import DurabilityPolicy, QoSProfile
            got = []
            sub = self.create_subscription(String, "/robot_description", lambda m: got.append(m.data),
                                           QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
                                           callback_group=ReentrantCallbackGroup())
            end = time.monotonic() + 8.0
            while not got and time.monotonic() < end:
                time.sleep(0.05)
            self.destroy_subscription(sub)
            if not got:
                return None
            urdf = self.run / "robot_kin.urdf"
            urdf.write_text(got[0])
            from demo_core import Planner
            self.planner = Planner(urdf)
        return self.planner

    def snap(self, name):
        """지금 손목 사진을 회차 폴더에 남긴다 (집기 원인 분석용, 1 s 안에 새 사진이 없으면 건너뜀)"""
        img, _ = self.fresh_frame(time.monotonic(), timeout=1.0)
        if img is not None:
            path = self.run / f"{name}_{time.strftime('%H%M%S')}.jpg"
            path.write_bytes(img)
            self.log(event="snap", path=path.name)

    def depth_after(self, stamp_min, timeout=8.0):
        """깊이는 잴 때만 구독 (계속 받으면 컬러가 굶는다, 12-05)"""
        got = []
        sub = self.create_subscription(
            CompressedImage, "/camera/aligned_depth_to_color/image_raw/compressedDepth",
            lambda m: got.append(bytes(m.data)) if m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 >= stamp_min
            else None, qos_profile_sensor_data, callback_group=ReentrantCallbackGroup())
        end = time.monotonic() + timeout
        while not got and time.monotonic() < end:
            time.sleep(0.05)
        self.destroy_subscription(sub)
        return ikf.decode_depth(got[-1]) if got else None

    def measure_grasp(self, cls, command):
        """(plan, None) 또는 (None, 이유). 이유가 있으면 팔을 더 움직이지 않는다."""
        P, info = self.load_planner(), self.get("info")
        if P is None or info is None:
            return None, "URDF 또는 camera_info 없음"
        t_img = self.get_clock().now().nanoseconds * 1e-9
        img, _ = self.fresh_frame(time.monotonic() + 0.8)
        d = self.depth_after(t_img)
        if img is None or d is None:
            return None, "새 컬러·깊이 사진 없음"
        view = self.run / f"measure_{time.strftime('%H%M%S')}.jpg"
        view.write_bytes(img)
        # 투명 페트는 깊이가 거의 안 잡혀 마스크도 같이 받는다 (아래 깊이 없을 때 대체)
        req = {"image": str(view), "command": command, "think": False}
        if cls == "pet":
            req["mask"] = True
        with self.lens_lock:
            r = self.lens.ask(req)
        if r.get("decision") != "found":
            return None, f"Lens-0 {r.get('decision')}"
        tf = self.tf_buffer.lookup_transform("camera_link", "camera_color_optical_frame", rclpy.time.Time())
        T_lo = np.eye(4)
        T_lo[:3, :3] = quat_to_matrix(tf.transform.rotation)
        T_lo[:3, 3] = [tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z]
        q = self.q_robot()
        T = P.robot.fk("base_footprint", "camera_link", dict(zip(ar.JOINTS, q))) @ T_lo
        got = box_to_object(info.k, T[:3, :3], T[:3, 3], r["boxes"][0], self.det_half_depth)
        self.log(event="ray", xy=None if got is None else got[0][:2].tolist(), q_robot=list(q))  # 미션과 같은 바닥 투영
        loc, bad = None, None
        # 12-13: 누운 물체는 깊이가 바닥 잡음에 묻혀(누운 캔 윗면 0.025 m 로 재짐) 위치가 틀린다 → 누움이면 깊이를 안 쓰고 Lens 위치
        lying_hint, why_posture = self.posture(None if got is None else got[0][:2], r["boxes"][0])
        self.log(event="posture", lying=lying_hint, why=why_posture)
        for lying in (() if lying_hint else (False,)):
            got_loc = ikf.localize(d, info.k, T, r["boxes"][0], lying=lying, length=ikf.LENGTH.get(cls),
                                   radius=0.022 if cls == "carton" else 0.033)  # 앞면 → 중심
            # 12-12 pa05: 누운 종이팩(높이 4.5 cm)은 세운 물체로 재면 점이 없어 None 인데, 바로 "깊이 없음" 으로
            # 끝내 누운 쪽은 재 보지도 않았다 → 한쪽이 None 이면 다른 쪽을 잰다
            if got_loc is None:
                continue
            loc = got_loc
            axis_xy, top, npts = loc
            bad = ikf.sane(axis_xy, top, npts, lying)
            if not bad:
                break
        # 누운 투명 페트의 마스크·solo 덩어리 대체(12-12~13)는 뺐다: 누움이면 위에서 깊이를 안 쓰고 아래 Lens 위치로 간다
        # 12-13 20:23 페트: 깊이로 0.200 m "너무 가까움" 인데 Lens 앞면 위치(0.163)로 대신 집으려다 손가락이 차체에 닿아 Gate 거부
        # → 깊이가 가깝다고 했으면 대체하지 않고 미션이 물러나게 한다
        if bad and "too close" in bad:
            return None, f"{bad} (too close)"
        if loc is None or bad:
            # 12-13 pa3: 캔 0.19~0.23 m 에서 깊이 점 47 개·0 개(D435 최소 거리 근처) → 집기를 안 함. Lens 바닥 시선은 줄자로
            # 맞았다 (42.4 vs 42 cm) → 깊이가 안 되면 상자 모양(세움/누움)과 Lens 위치로 무조건 집는다
            box = r["boxes"][0]
            # 12-13 15:38: 사진 왼쪽 끝에 잘린 누운 캔 상자 [3, 158, 210, 236] 로 집어 엉뚱한 자리로 팔을 뻗음 → 잘린 상자는 위치를 모른다
            if box[0] <= 4 or box[2] >= info.width - 4:
                return None, "상자가 사진 옆에 잘림 (위치 모름)"
            rad = 0.022 if cls == "carton" else 0.033
            got = box_to_object(info.k, T[:3, :3], T[:3, 3], box, rad)
            if got is None:
                return None, "물체에 깊이 없음"
            lying = lying_hint
            axis_xy = np.asarray(got[0][:2], dtype=float)
            if lying:  # 12-13 17:29: 카메라 쪽을 향해 누운 캔의 앞 끝(+반지름)을 집어 빈손 → 앞 끝과 먼 끝의 가운데
                mid = lying_center(info.k, T[:3, :3], T[:3, 3], box, rad)
                if mid is not None:
                    axis_xy = mid
                # 12-14: 누운 물체 4 번 모두 빈손 — Lens 위치가 깊이 노드(depth_object_node, 같은 base_footprint)가 잰 가운데보다
                # 4.7~9.2 cm 짧아 물체 앞 바닥에서 닫힘. 최근 2 s 깊이 노드 위치(Lens 위치 0.15 m 안)가 있으면 그걸 쓴다
                # (4 건 재계산: 계획·Gate 충돌 검사 모두 통과, 종이팩 1 건은 미션이 2.5 cm 다가간 뒤)
                with self.lock:
                    shapes = list(self.st.get("solo_shape", []))
                # 0.10 m 안만: 01:58 누운 페트 대상 옆 0.17 m 에 선 종이팩을 깊이 노드가 봄 → 다른 물체 위치로 집지 않게
                near = [xy for t, xy, _ in shapes if time.monotonic() - t < 2.0 and np.linalg.norm(np.asarray(xy) - axis_xy) < 0.10]
                if near:
                    self.log(event="lying_depth", lens=axis_xy.tolist(), depth=np.asarray(near[-1]).tolist())
                    axis_xy = np.asarray(near[-1], dtype=float)
            self.log(event="ray_fallback", xy=axis_xy.tolist(), lying=lying, depth=None if loc is None else bad)
            top, npts, bad = (2 * rad if lying else ikf.LENGTH.get(cls, 0.12)), 0, None
        if not bad:
            yaw = math.atan2(axis_xy[1] - P.j1[1], axis_xy[0] - P.j1[0])
            axis_xy = axis_xy + self.finish_lateral * np.array([-math.sin(yaw), math.cos(yaw)])
        # 세운 종이팩은 더 깊이 먼저, 팔이 안 닿으면 (가운데 약 0.235 m 넘음) 예전 깊이로
        advances = [self.tip_advance + self.carton_extra_advance] if cls == "carton" and not lying else []
        pl = None
        for adv in ([] if bad else advances + [self.tip_advance]):
            pl = ikf.plan_grasp(P, axis_xy, top, q, lying=lying, floor_z=self.floor_z, tip_advance=adv, pregrasp=self.pregrasp,
                                pulls=(0.0,) if cls == "carton" else (0.0, 0.02, 0.04))
            if pl is not None:
                break
        if pl is not None:
            pl["lying"] = bool(lying)
        self.log(event="measure", box=r["boxes"][0], axis_xy=axis_xy.tolist(), top=top, npts=npts, lying=lying,
                 bad=bad, grasp=None if pl is None else pl["grasp"].tolist())
        if bad:
            # 깊이 점이 너무 적으면 물체가 카메라 아래로 잘릴 만큼 가깝다 (12-12 누운 종이팩 0.175 m, 40 점)
            # → "too close" 로 알려 미션이 물러나게 한다 (act_pick_action.py reason near)
            if bad.startswith("only") and lying:
                return None, f"{bad} (too close)"
            return None, bad
        return (pl, None) if pl is not None else (None, "닿는 파지 자세 없음 (물체가 멂)")

    def on_solo_object(self, m):
        # 크기(/solo/object_size, 같은 stamp)가 뒤따라 온다 → 짝이 맞으면 그때 받는다
        with self.lock:
            self.st["solo_object_pending"] = ((m.header.stamp.sec, m.header.stamp.nanosec),
                                              np.array([m.pose.position.x, m.pose.position.y]))

    def on_solo_object_size(self, m):
        # 높이(z)를 세움/누움 판단에 쓴다 (posture). ACT 시작 자세에서는 일부만 보여 낮게 잴 수 있어 최근 것을 다 모아 둔다
        with self.lock:
            p = self.st.get("solo_object_pending")
            if p and p[0] == (m.header.stamp.sec, m.header.stamp.nanosec):
                now = time.monotonic()
                self.st["solo_shape"] = [x for x in self.st.get("solo_shape", []) if now - x[0] < 15.0] + [(now, p[1], float(m.vector.z))]

    def posture(self, ray_xy, box):
        """(누움?, 근거). 1) solo depth_object_node 가 맞춤 때 잰 높이 (15 s 안, Lens 위치 8 cm 안 — 다른 물체 값 아님)
        2) 상자 세로/가로 < 2.2 (12-13 기록: 세움 2.33~3.02, 카메라 쪽을 향해 누운 병 2.12)"""
        with self.lock:
            shapes = list(self.st.get("solo_shape", []))
        if ray_xy is not None:
            hs = [h for t, xy, h in shapes if time.monotonic() - t < 15.0 and np.linalg.norm(xy - np.asarray(ray_xy)) < 0.08]
            if hs:  # 한 번이라도 높게 보였으면 세움 (누운 물체는 0.075 m 를 안 넘었다, 12-13 로그)
                return max(hs) < 0.09, f"solo 높이 최대 {max(hs):.3f} m ({len(hs)} 번)"
        ratio = (box[3] - box[1]) / max(1.0, box[2] - box[0])
        return ratio < 2.2, f"상자 세로/가로 {ratio:.2f}"

    def move_timed(self, points, times, label):
        """이 로봇 값 궤적을 보냄. 거부면 사유, 아니면 None"""
        if times[0] < 0.5:  # Gate: 첫 점 0.5 s 이상
            times = [t + 0.5 - times[0] for t in times]
        dts = np.diff([0.0] + list(times)).tolist()
        err = self.move_arm([(np.asarray(q) + np.array(self.offset)).tolist() for q in points], dts)
        self.log(event=label, points=len(points), seconds=times[-1], error=err)
        return err

    # ---------------- 탐지기 ----------------
    def in_self_mask(self, box):
        """영상 상자가 자기 부품 영역과 넓이 self_overlap 이상 겹치나"""
        u0, v0, u1, v1 = box
        area = max(u1 - u0, 1) * max(v1 - v0, 1)
        for a0, b0, a1, b1 in self.det_self_masks:
            iw = min(u1, a1) - max(u0, a0)
            ih = min(v1, b1) - max(v0, b0)
            if iw > 0 and ih > 0 and iw * ih >= self.det_self_overlap * area:
                return True
        return False

    def reject_reason(self, rng, width, height, cls=""):
        """탐지 상자를 버릴 이유 (near·far·wide·tall). 받아들이면 빈 문자열"""
        if rng < self.det_min_range:
            return "near"
        if rng > self.det_max_range:
            return "far"
        # 12-13: 가로로 누운 페트(길이 0.182 m)는 폭 0.15~0.23 m 로 재져 거의 모든 회차에서 "wide" 로 버려졌다 (골판지 ≈0.3 m 는 계속 버림)
        if width > max(self.det_max_width, 0.24 if cls == "pet" else 0.0):
            return "wide"
        if height > self.det_max_height:
            return "tall"
        return ""

    def still_since(self, ref, require_base_still=False):
        """ref = (odom, q) 이후 로봇·팔이 움직이지 않았나 (detect.moving 이면 팔만 본다)"""
        o0, q0 = ref
        o1, js = self.get("odom"), self.get("js")
        if o0 is None or o1 is None or js is None:
            return False
        q1 = [js[j] for j in ar.JOINTS]
        if self.det_moving and not require_base_still:
            return max(abs(a - b) for a, b in zip(q0, q1)) < 0.01
        lin = math.hypot(o1[0] - o0[0], o1[1] - o0[1])
        ang = abs(math.atan2(math.sin(o1[2] - o0[2]), math.cos(o1[2] - o0[2])))
        return lin < self.still_lin and ang < self.still_ang and max(abs(a - b) for a, b in zip(q0, q1)) < 0.01

    def serve_lens(self, path="/tmp/lv3_lens.sock"):
        """팀 pa22 집기 실행기에 Lens 를 빌려준다 (act_pick_pa22/lens_proxy.py). 빌려 간 동안 탐지는 멈춘다."""
        if os.path.exists(path):
            os.unlink(path)
        srv = socket.socket(socket.AF_UNIX)
        srv.bind(path)
        srv.listen(4)
        def lend(conn):  # 접속마다 한 스레드. pickd 는 접속을 계속 쥐고 있으므로 '요청이 오는 동안'만 탐지를 멈춘다
            try:
                with conn, conn.makefile("r") as lines:
                    for line in lines:
                        self.lens_lent_until = time.monotonic() + 8.0  # ponytail: 요청 사이 공백 8 s
                        with self.lens_lock:
                            r = self.lens.ask(json.loads(line))
                        conn.sendall((json.dumps(r) + "\n").encode())
            except Exception as e:
                self.get_logger().warning(f"Lens 빌려주기 실패: {e}")

        while True:
            conn, _ = srv.accept()
            threading.Thread(target=lend, args=(conn,), daemon=True).start()

    def detect_loop(self):
        self.claims = []
        k = 0
        previous_frame = 0.0
        while rclpy.ok():
            time.sleep(self.det_period)
            if not self.det_enabled or self.picking.is_set() or time.monotonic() < self.lens_lent_until or not self.det_classes:
                continue
            with self.lock:
                img, frame, info, odom, js = (self.st["img"], self.st["img_frame"], self.st["info"],
                                              self.st["img_odom"], self.st["img_js"])
                img_t = self.st["img_t"]
                searching = self.det_searching
                target = getattr(self, "det_target", "")
            if img is None or info is None or odom is None or js is None:
                continue
            if img_t <= previous_frame or time.monotonic() - img_t > 1.0 or not all(j in js for j in ar.JOINTS):
                continue
            ref = (odom, [js[j] for j in ar.JOINTS])
            time.sleep(0.2)  # 사진이 멈춘 뒤 찍혔는지: 잠깐 뒤에도 그대로여야 한다
            if not self.still_since(ref):
                continue
            previous_frame = img_t
            if self.det_only or (self.det_same_frame and searching):
                classes = self.det_classes
            elif target in self.det_classes:
                classes = [target]
            else:
                classes = [self.det_classes[k % len(self.det_classes)]]
                k += 1
            try:
                self.detect_frame(classes, img, frame, info, ref, searching or self.det_only, img_t)
            except Exception as e:
                self.get_logger().warning(f"탐지 실패 ({','.join(classes)}): {e}", throttle_duration_sec=5.0)

    def prune_raw(self, keep):
        """오래된 회차의 원본 사진(detect/*_raw.jpg)만 지운다. 결과 사진·로그는 그대로. keep ≤ 0 이면 지우지 않음."""
        if keep <= 0:
            return
        runs = sorted(p for p in self.run.parent.glob("server_*") if p.is_dir() and p != self.run)
        removed = 0
        for old in runs[:max(0, len(runs) - (keep - 1))]:  # 이번 회차 포함 keep 개
            for f in old.glob("detect/*_raw.jpg"):
                try:
                    f.unlink()
                    removed += 1
                except OSError:
                    pass
        if removed:
            self.log(event="raw_pruned", removed=removed, keep_runs=keep)

    def verify_carton(self, path, box):
        with self.lens_lock:
            if self.picking.is_set():
                return "interrupted"
            result = self.lens.ask({"image": str(path), "command": self.prompts["carton"],
                                    "think": False, "carton_box": list(map(float, box))})
        return result.get("carton_class") or "unknown"

    def detect_frame(self, classes, img, frame, info, ref, observing, img_t):
        path = self.run / "detect.jpg"
        path.write_bytes(img)
        if self.raw_save and self.raw_count < self.raw_max:
            d = self.run / "detect"
            d.mkdir(exist_ok=True)
            raw = d / f"{time.strftime('%H%M%S')}_{int(time.time() * 10) % 10}_raw.jpg"
            raw.write_bytes(img)
            self.raw_count += 1
            self.log(event="raw_frame", path=raw.name, frame=img_t, n=self.raw_count)
        responses = []
        require_base_still = len(classes) > 1 or self.det_only
        if self.picking.is_set() or not self.still_since(ref, require_base_still=require_base_still):
            self.log(event="detect_discarded", classes=classes, completed=0, reason="motion_or_pick")
            return
        with self.lens_lock:
            if self.picking.is_set():
                return
            found = self.lens.ask({"image": str(path), "command": "all", "think": False, "all": True})
        if found.get("decision") == "error":
            self.log(event="detect_discarded", classes=classes, completed=0, reason="lens_error")
            return
        self.log(event="detect_all", gen_s=found.get("gen_s"),
                 seen=[o.get("verify_class") for o in found.get("objects", [])])
        for cls in classes:
            boxes = [o["box"] for o in found.get("objects", []) if o.get("verify_class") == cls]
            responses.append((cls, {"decision": "found" if boxes else "none", "boxes": boxes, "verify_class": cls}))
        if not self.still_since(ref, require_base_still=require_base_still) or self.picking.is_set():
            self.log(event="detect_discarded", classes=classes, completed=len(responses), reason="motion_or_pick")
            return
        tf = self.tf_buffer.lookup_transform(self.odom_frame, frame, rclpy.time.Time())
        R = quat_to_matrix(tf.transform.rotation)
        tv = tf.transform.translation
        t = np.array([tv.x, tv.y, tv.z])
        if self.det_moving:
            # 최신 TF 의 카메라 = 지금 차체 기준. 사진을 찍은 때 차체(ref odom)로 옮긴다: T_then · T_now⁻¹
            bt = self.tf_buffer.lookup_transform(self.odom_frame, self.base_frame, rclpy.time.Time())
            q = bt.transform.rotation
            yaw_now = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            x0, y0, yaw0 = ref[0]
            dyaw = yaw0 - yaw_now
            c_, s_ = math.cos(dyaw), math.sin(dyaw)
            Rz = np.array([[c_, -s_, 0.0], [s_, c_, 0.0], [0.0, 0.0, 1.0]])
            now_xy = np.array([bt.transform.translation.x, bt.transform.translation.y, 0.0])
            R = Rz @ R
            t = Rz @ (t - now_xy) + np.array([x0, y0, 0.0])
        robot = np.array(ref[0][:2])
        out = DetectedObjectArray()
        out.header.frame_id = self.odom_frame
        out.header.stamp = self.get_clock().now().to_msg()
        vis = []  # (상자, 받음?, 글, 위치 또는 None)
        import cv2

        bgr = cv2.imdecode(np.frombuffer(img, np.uint8), cv2.IMREAD_COLOR)
        taken = []  # 앞 우선순위 종류가 가져간 상자
        clipped = set()  # 사진 위쪽 끝에 잘린(sliver) 종류 → /recycle/objects_clipped (스캔이 그 각도를 높은 자세로 다시 봄)
        for cls, r in sorted(responses, key=lambda x: CLASS_PRIORITY.index(x[0]) if x[0] in CLASS_PRIORITY else 9):
            kept, dropped = [], []
            boxes = r.get("boxes") or []
            ground_axis = (mask_axis_to_ground(info.k, R, t, r.get("mask_axis"))
                           if r.get("decision") == "found" and len(boxes) == 1 else None)
            for box in boxes:
                if self.in_self_mask(box):
                    dropped.append((box, "self"))
                    vis.append((box, False, "self", None))
                    continue
                got = box_to_object(info.k, R, t, box, self.det_half_depth)
                if got is None:
                    dropped.append((box, "above_horizon"))
                    vis.append((box, False, "horizon", None))
                    continue
                c, w, h, _ = got
                rng = float(np.linalg.norm(c - robot))
                why = self.reject_reason(rng, w, h, cls)
                if why:
                    dropped.append((box, f"{why} r{rng:.2f} w{w:.3f} h{h:.3f}"))
                    vis.append((box, False, f"{why} {rng:.2f}m w{w * 100:.0f}cm", c))
                    continue
                if cls == "carton" and self.det_verify_carton and observing:
                    clipped, uncertain = carton_needs_context(
                        box, info.width, info.height, w, h, rng,
                        self.det_max_width, self.det_max_height, self.det_max_range)
                    if uncertain:
                        if not self.still_since(ref, require_base_still=require_base_still):
                            self.log(event="detect_discarded", classes=classes, reason="motion_or_pick")
                            return
                        label = self.verify_carton(path, box)
                        if label != "carton" or clipped:
                            reason = "carton_wall" if label == "wall" else (
                                "carton_clipped" if clipped else "carton_unverified")
                            dropped.append((box, reason))
                            vis.append((box, False, reason, c))
                            continue
                seen = r.get("verify_class")
                if seen != cls:  # 상자를 잘라 다시 물은 답이 다르면 버림 (Lens 는 묻는 종류를 있다고 답하는 경향)
                    dropped.append((box, f"verify_{seen}"))
                    vis.append((box, False, f"verify {seen}", c))
                    continue
                # 높이·색 규칙은 뺐다: 종류는 상자 분류(verify)가 가리고, 높이 추정 오차로 진짜 캔이 계속 버려졌다 (12-08)
                why = ambiguous_box(box, info.width, taken)
                if not why and claimed_by_higher(cls, c, self.claims, time.monotonic()):
                    why = "other_class"
                if why == "sliver":
                    clipped.add(cls)
                if why:
                    dropped.append((box, f"{why} h{h:.3f}"))
                    vis.append((box, False, f"{why} {h * 100:.0f}cm", c))
                    continue
                taken.append(box)
                self.claims = [x for x in self.claims if time.monotonic() - x[0] < 120.0]
                self.claims.append((time.monotonic(), cls, (float(c[0]), float(c[1]))))
                vis.append((box, True, f"{cls} {rng:.2f}m w{w * 100:.0f} h{h * 100:.0f}cm", c))
                o = DetectedObject()
                o.class_name, o.source_label, o.score = cls, "lens0", float(self.det_score)
                o.position.x, o.position.y, o.position.z = float(c[0]), float(c[1]), 0.0
                o.width_m, o.height_m = w, h
                if ground_axis is not None:
                    o.axis_yaw_rad, o.length_m = ground_axis
                o.u_min, o.v_min, o.u_max, o.v_max = (int(v) for v in box)
                out.objects.append(o)
                kept.append([round(float(c[0]), 3), round(float(c[1]), 3), round(w, 3), round(rng, 2),
                             [int(v) for v in box], round(float(o.axis_yaw_rad), 3), round(float(o.length_m), 3)])
            self.log(event="detect", frame=img_t, cls=cls, decision=r.get("decision"), gen_s=r.get("gen_s"), kept=kept,
                     dropped=[[list(map(int, b)), why] for b, why in dropped])
        if self.picking.is_set() or not self.still_since(ref, require_base_still=require_base_still):
            self.log(event="detect_discarded", classes=classes, reason="motion_or_pick")
            return
        self.obj_pub.publish(out)
        if clipped:  # 팔이 멈춘 채 찍은 사진만 여기 온다 (위 still_since) → 받는 쪽은 지금 팔 각도로 보면 된다
            self.clipped_pub.publish(self._String(data=json.dumps(sorted(clipped))))
        try:
            self.show_detection("+".join(classes), img, vis, out.header)
        except Exception as e:  # 보기용 — 탐지 자체는 막지 않는다
            self.get_logger().warning(f"탐지 표시 실패: {e}", throttle_duration_sec=10.0)

    def show_detection(self, cls, img, vis, header):
        """탐지 한 번을 RViz 마커와 상자 그린 사진으로 낸다 (받음 초록, 버림 빨강 + 이유·거리·폭)."""
        Marker, MarkerArray = self._Marker, self._MarkerArray
        ma = MarkerArray()
        from rclpy.duration import Duration
        life = Duration(seconds=self.det_marker_life).to_msg()
        for i, (box, ok, text, c) in enumerate(vis):
            if c is None:
                continue
            for kind in (Marker.CYLINDER, Marker.TEXT_VIEW_FACING):
                m = Marker()
                m.header = header
                m.ns = f"{cls}_{'ok' if ok else 'drop'}_{'txt' if kind == Marker.TEXT_VIEW_FACING else 'obj'}"
                m.id = i
                m.type = kind
                m.action = Marker.ADD
                m.lifetime = life
                m.pose.position.x, m.pose.position.y = float(c[0]), float(c[1])
                m.pose.orientation.w = 1.0
                m.color.a = 0.9
                m.color.r, m.color.g, m.color.b = (0.1, 0.9, 0.2) if ok else (0.95, 0.2, 0.1)
                if kind == Marker.CYLINDER:
                    m.pose.position.z = 0.05
                    m.scale.x = m.scale.y = 0.07
                    m.scale.z = 0.10
                else:
                    m.pose.position.z = 0.25
                    m.scale.z = 0.07
                    m.text = text
                ma.markers.append(m)
        if ma.markers:
            self.det_marker_pub.publish(ma)
        import cv2
        im = cv2.imdecode(np.frombuffer(img, np.uint8), cv2.IMREAD_COLOR)
        # 채택한 상자에 겹치는 버린 답은 그리지 않는다 (글자가 덧그려져 읽을 수 없음, 이유는 log.jsonl 에 남음)
        vis = [v for v in vis if v[1] or not any(o[1] and iou(o[0], v[0]) > 0.5 for o in vis)]
        if im is None:
            return
        for box, ok, text, _ in vis:
            u0, v0, u1, v1 = (int(v) for v in box)
            col = (40, 220, 60) if ok else (30, 50, 240)
            cv2.rectangle(im, (u0, v0), (u1, v1), col, 2)
            cv2.putText(im, text, (u0, max(14, v0 - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 2)
        cv2.putText(im, f"{cls} {time.strftime('%H:%M:%S')} ({len(vis)} box)", (6, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                    (255, 255, 255), 2)
        ok_, jpg = cv2.imencode(".jpg", im, [cv2.IMWRITE_JPEG_QUALITY, 80])
        if not ok_:
            return
        msg = CompressedImage()
        msg.header, msg.format, msg.data = header, "jpeg", jpg.tobytes()
        self.det_img_pub.publish(msg)
        if self.det_save:
            d = self.run / "detect"
            d.mkdir(exist_ok=True)
            (d / f"{time.strftime('%H%M%S')}_{int(time.time() * 10) % 10}_{cls}.jpg").write_bytes(jpg.tobytes())

    def close(self):
        for s in (self.lens, self.act):
            if s is not None:
                s.close()


def main():
    rclpy.init()
    node = ActPickServer()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

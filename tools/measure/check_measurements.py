#!/usr/bin/env python3
"""실측값(tools/measure/measurements.yaml)을 지금 코드·설정·URDF 값과 비교한다.

파일을 읽기만 하고 아무것도 고치지 않는다. 로봇·ROS 가 없어도 된다 (python3 + numpy + pyyaml).

  python3 tools/measure/check_measurements.py
  python3 tools/measure/check_measurements.py --urdf <다른 URDF> --strict   # 차이·위험이 있으면 종료 코드 1

판정
  일치      허용 오차 안
  차이      실측과 코드 값이 허용 오차보다 다름 → "고칠 곳" 을 실측값으로
  위험      실측 기준으로 코드 전제가 깨짐 (예: footprint 가 실물보다 작음, 물체가 그리퍼보다 큼)
  미측정    measurements.yaml 값이 null
"""
from __future__ import annotations

import argparse
import math
import os
import re
import statistics
import sys
import xml.etree.ElementTree as ET
from dataclasses import dataclass

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, os.path.join(ROOT, "tools", "analysis"))
from grip_check import finger_gap, gripper_range  # noqa: E402
from urdf_kin import Robot, rpy_matrix  # noqa: E402

DEFAULT_URDF = os.path.join(ROOT, "models", "robot", "turtlebot3_manipulation_wrist_d435.urdf")
MISSION_YAML = os.path.join(ROOT, "ros2", "recycle_mission", "config", "mission.yaml")
MISSION_HPP = os.path.join(ROOT, "ros2", "recycle_mission", "include", "recycle_mission", "mission_params.hpp")
PERCEPTION_YAML = os.path.join(ROOT, "ros2", "recycle_perception", "config", "perception.yaml")
ROBOT_LAUNCH = os.path.join(ROOT, "ros2", "recycle_bringup", "launch", "robot.launch.py")
OBJECTS_YAML = os.path.join(ROOT, "tools", "analysis", "objects.yaml")
D435_YAML = os.path.join(ROOT, "tools", "analysis", "d435.yaml")

OK, DIFF, DANGER, MISSING, NEW = "일치", "차이", "위험", "미측정", "반영필요"
ARM = ("joint1", "joint2", "joint3", "joint4")
WRIST_LINK = "link5"  # 손목 카메라 기준 링크 (joint4 다음, 그리퍼가 붙는 링크)


@dataclass
class Row:
    group: str
    item: str
    measured: str
    code: str
    verdict: str
    note: str = ""


def rel(path: str) -> str:
    return os.path.relpath(path, ROOT)


def mm(v_m: float) -> str:
    return f"{v_m * 1000:.1f} mm"


# ---------------------------------------------------------------- 코드 값 읽기
@dataclass
class CodeValues:
    urdf_path: str
    robot: Robot
    wheel_radius_m: float
    wheel_separation_m: float
    wheel_width_m: float
    camera_xyz: tuple
    camera_front_m: float
    camera_mount_xyz: tuple
    camera_mount_pitch_deg: float
    scan_xyz: tuple
    joint1_xyz: tuple
    footprint: list
    wheel_clear_m: float
    scan_yaw_offset_rad: float
    standoff_m: float
    final_pre_m: float
    classes: dict
    min_depth_m: float
    center_offsets: dict
    d435_min_z_m: float
    objects: dict
    gripper: dict


def _wheel_geometry(urdf_path: str) -> tuple[float, float]:
    """wheel_left_link 충돌 원기둥의 (반지름, 두께)."""
    root = ET.parse(urdf_path).getroot()
    for link in root.findall("link"):
        if link.get("name") == "wheel_left_link":
            cyl = link.find("collision/geometry/cylinder")
            if cyl is not None:
                return float(cyl.get("radius")), float(cyl.get("length"))
    raise ValueError(f"{urdf_path}: wheel_left_link 충돌 원기둥 없음")


def _camera_front(robot: Robot) -> float:
    """camera_link 원점 → D435 앞면 유리까지 x (URDF camera_link 충돌 상자). 사람은 앞면을 재므로 이만큼 보정."""
    for b in robot.boxes:
        if b.link == "camera_link":
            return float(b.origin[0, 3] + b.size[0] / 2)
    return 0.0


def _hpp_default(name: str) -> float:
    with open(MISSION_HPP) as f:
        m = re.search(rf"double\s+{name}\s*=\s*([-0-9.eE]+)", f.read())
    if not m:
        raise ValueError(f"{rel(MISSION_HPP)}: {name} 기본값 없음")
    return float(m.group(1))


def _launch_default(name: str) -> str:
    with open(ROBOT_LAUNCH) as f:
        m = re.search(rf"DeclareLaunchArgument\('{name}',\s*default_value='([^']*)'", f.read())
    if not m:
        raise ValueError(f"{rel(ROBOT_LAUNCH)}: {name} 기본값 없음")
    return m.group(1)


def load_code(urdf_path: str) -> CodeValues:
    robot = Robot.from_file(urdf_path)
    radius, width = _wheel_geometry(urdf_path)
    wl = robot.joints["wheel_left_joint"].xyz
    wr = robot.joints["wheel_right_joint"].xyz
    with open(MISSION_YAML) as f:
        mission = yaml.safe_load(f)["mission_manager"]["ros__parameters"]
    with open(PERCEPTION_YAML) as f:
        loc = yaml.safe_load(f)["object_localizer"]["ros__parameters"]
    with open(OBJECTS_YAML) as f:
        objects = yaml.safe_load(f)
    with open(D435_YAML) as f:
        d435 = yaml.safe_load(f)
    offsets = {}
    for s in loc.get("center_offsets", []):
        k, v = s.split(":")
        offsets[k] = float(v)
    mount_rpy = [float(v) for v in _launch_default("camera_mount_rpy").split()]

    def pos(link: str) -> tuple:
        return tuple(float(v) for v in robot.fk("base_footprint", link)[:3, 3])

    return CodeValues(
        urdf_path=urdf_path, robot=robot,
        wheel_radius_m=radius, wheel_separation_m=float(wl[1] - wr[1]), wheel_width_m=width,
        camera_xyz=pos("camera_color_optical_frame"),
        camera_front_m=_camera_front(robot),
        camera_mount_xyz=tuple(float(v) for v in _launch_default("camera_mount_xyz").split()),
        camera_mount_pitch_deg=math.degrees(mount_rpy[1]),
        scan_xyz=pos("base_scan"), joint1_xyz=pos("link2"),
        footprint=list(mission["footprint_empty"]),
        wheel_clear_m=float(mission.get("wheel_clear_m", _hpp_default("wheel_clear_m"))),
        scan_yaw_offset_rad=float(mission.get("scan_yaw_offset_rad", 0.0)),
        standoff_m=float(mission["standoff_m"]), final_pre_m=float(mission["final_pre_m"]),
        classes={c: mission[c] for c in mission["classes"]},
        min_depth_m=float(loc["min_depth_m"]), center_offsets=offsets,
        d435_min_z_m=float(d435["depth"]["min_z_m"]),
        objects=objects["objects"], gripper=objects["gripper"],
    )


# ---------------------------------------------------------------- 비교
def _m(v):
    """mm → m (None 그대로)."""
    return None if v is None else float(v) / 1000.0


def compare(group: str, item: str, measured_m, code_m: float, tol_m: float, where: str, rows: list[Row],
            unit: str = "mm") -> None:
    if measured_m is None:
        rows.append(Row(group, item, "-", _fmt(code_m, unit), MISSING, where))
        return
    d = measured_m - code_m
    verdict = OK if abs(d) <= tol_m else DIFF
    note = f"허용 ±{_fmt(tol_m, unit)}" if verdict == OK else f"차이 {_fmt(d, unit, sign=True)} → {where}"
    rows.append(Row(group, item, _fmt(measured_m, unit), _fmt(code_m, unit), verdict, note))


def _fmt(v: float, unit: str, sign: bool = False) -> str:
    s = "+" if sign else ""
    if unit == "mm":
        return f"{v * 1000:{s}.1f} mm"
    if unit == "deg":
        return f"{v:{s}.1f}°"
    if unit == "g":
        return f"{v * 1000:{s}.0f} g"
    return f"{v:{s}.3f}"


def check_robot(m: dict, c: CodeValues, rows: list[Row]) -> None:
    r = m.get("robot") or {}
    urdf = rel(c.urdf_path)
    d = _m(r.get("wheel_diameter_mm"))
    compare("차체", "바퀴 반지름", None if d is None else d / 2, c.wheel_radius_m, 0.0005,
            "URDF wheel 원기둥 + upstream hardware_controller_manager.yaml wheel_radius (1 mm 차이 ≈ 거리 3 %)", rows)
    compare("차체", "바퀴 중심 간격", _m(r.get("wheel_center_distance_mm")), c.wheel_separation_m, 0.002,
            f"{urdf} wheel_*_joint y + upstream hardware_controller_manager.yaml wheel_separation (회전 오차)", rows)

    outer = _m(r.get("wheel_outer_y_mm"))
    code_outer = c.wheel_separation_m / 2 + c.wheel_width_m / 2
    compare("차체", "바퀴 바깥면 y", outer, code_outer, 0.003, "mission_params.hpp wheel_clear_m 주석 (0.153)", rows)
    if outer is not None:
        margin = c.wheel_clear_m - outer
        verdict = OK if margin >= 0.02 else DANGER
        rows.append(Row("차체", "wheel_clear_m 여유", mm(margin), mm(c.wheel_clear_m), verdict,
                        "받침대 면 ↔ 바퀴 바깥면 ≥ 20 mm 필요" if verdict == OK else
                        f"20 mm 미만 → mission.yaml wheel_clear_m ≥ {mm(outer + 0.02)}"))

    fp = c.footprint
    xs, ys = fp[0::2], fp[1::2]
    for key, item, code_v in (("body_front_mm", "앞 끝 (footprint)", max(xs)),
                              ("body_rear_mm", "뒤 끝 (footprint)", -min(xs)),
                              ("body_half_width_mm", "옆 끝 (footprint)", max(abs(y) for y in ys))):
        v = _m(r.get(key))
        if v is None:
            rows.append(Row("차체", item, "-", mm(code_v), MISSING, "mission.yaml footprint_empty"))
            continue
        d = v - code_v
        if d > 0.005:
            verdict, note = DANGER, (f"실물이 {mm(d)} 더 큼 → mission.yaml footprint_empty·footprint_carry, "
                                     "upstream nav2 footprint 를 넓힐 것 (충돌)")
        elif d < -0.02:
            verdict, note = DIFF, f"footprint 가 {mm(-d)} 넉넉함 (좁은 통로 통과에 불리)"
        else:
            verdict, note = OK, "-5 ~ +20 mm 여유 안"
        rows.append(Row("차체", item, mm(v), mm(code_v), verdict, note))
    for key, item in (("deck_height_mm", "데크 높이"), ("robot_mass_g", "로봇 무게")):
        v = r.get(key)
        rows.append(Row("차체", item, "-" if v is None else f"{v}", "(코드에서 안 씀)", MISSING if v is None else OK,
                        "참고 기록"))


def check_camera(m: dict, c: CodeValues, rows: list[Row]) -> None:
    """데크(차체 앞) D435. 발제(2026-12-02)는 손목 D435 → measurements.yaml 에 camera: 가 없으면 건너뜀."""
    if "camera" not in m:
        return
    if _urdf_has_wrist_camera(c.robot):
        # 팀 URDF(12-02): camera_link 가 손목에 있으면 데크 카메라 실측과 비교할 URDF 값이 없다
        rows.append(Row("D435", "데크 카메라", "-", "URDF 카메라는 손목", MISSING,
                        "measurements.yaml camera: 는 wrist_d435:=false 일 때만 비교 (손목은 wrist_camera:)"))
        return
    cam = m.get("camera") or {}
    launch = f"{rel(ROBOT_LAUNCH)} camera_mount_xyz (지금 {' '.join(f'{v:g}' for v in c.camera_mount_xyz)})"
    # 코드 값: 컬러 광학 프레임 위치. x 만 사람이 재는 앞면 유리 기준으로 바꿔 비교 (camera_front_m)
    code_lens = (c.camera_xyz[0] + c.camera_front_m, c.camera_xyz[1], c.camera_xyz[2])
    for i, (key, item) in enumerate((("lens_x_mm", "렌즈 앞면 x"), ("lens_y_mm", "렌즈 y"), ("lens_z_mm", "렌즈 z"))):
        v = _m(cam.get(key))
        where = launch
        if v is not None:
            new = list(c.camera_mount_xyz)
            new[i] += v - code_lens[i]
            where = f"{launch} → {' '.join(f'{x:.4f}' for x in new)}"
        compare("D435", item, v, code_lens[i], 0.01, where, rows)
    p = cam.get("pitch_down_deg")
    compare("D435", "아래로 숙인 각", None if p is None else float(p), c.camera_mount_pitch_deg, 2.0,
            f"{rel(ROBOT_LAUNCH)} camera_mount_rpy 의 pitch [rad] (아래 + )", rows, unit="deg")

    dmin = _m(cam.get("depth_min_mm"))
    check_depth_sensor(dmin, c, rows, "D435")
    if dmin is not None:
        cam_x = _m(cam.get("lens_x_mm")) or (c.camera_xyz[0] + c.camera_front_m)
        near = c.standoff_m - cam_x
        verdict = OK if near >= dmin + 0.05 else DANGER
        rows.append(Row("D435", "재관측 거리에서 깊이", mm(near), f"standoff {mm(c.standoff_m)}", verdict,
                        "최소거리 + 50 mm 이상" if verdict == OK else
                        "재관측(standoff_m) 때 물체가 최소거리 안 → mission.yaml standoff_m 늘릴 것"))

    samples = cam.get("depth_samples") or []
    if not samples:
        rows.append(Row("D435", "위치 오차 (줄자 vs point)", "-", "", MISSING, "measure_ros.py point, 0.5/0.7/1.0 m"))
    else:
        errs, redone = [], 0
        for s in samples:
            rx, ry = recompute_read(s, c.robot)
            redone += (rx, ry) != (s["read_x_mm"], s["read_y_mm"])
            errs.append(math.hypot(rx - s["tape_x_mm"], ry - s["tape_y_mm"]) / 1000)
        worst = max(errs)
        verdict = OK if worst <= 0.02 else (DIFF if worst <= 0.04 else DANGER)
        how = f", {redone}점은 이 URDF 로 다시 계산" if redone else ""
        rows.append(Row("D435", f"위치 오차 ({len(samples)}점{how})", f"평균 {mm(statistics.mean(errs))}, 최대 {mm(worst)}",
                        "≤ 20 mm 목표", verdict,
                        "파지 y 여유 ±25 mm 안" if verdict == OK else
                        "카메라 장착 위치·각(위 항목) 먼저 맞추고 다시 측정. 40 mm 넘으면 파지 불가 수준"))


def recompute_read(sample: dict, robot: Robot) -> tuple[float, float]:
    """카메라 원값(cam_mm, frame)이 있으면 비교 대상 URDF 로 base_footprint 위치를 다시 계산 [mm].

    측정 때 로봇이 쓰던 URDF 와 지금 비교하는 URDF 가 달라도 다시 잴 필요가 없게 한다.
    원값이 없거나 그 프레임이 URDF 에 없으면 측정 때 읽은 값(read_*)을 그대로 쓴다.
    """
    cam, frame = sample.get("cam_mm"), sample.get("frame")
    if not cam or not frame or all(j.child != frame for j in robot.joints.values()):
        return float(sample["read_x_mm"]), float(sample["read_y_mm"])
    t = robot.fk("base_footprint", frame)
    p = t[:3, :3] @ (np.array(cam, dtype=float) / 1000) + t[:3, 3]
    return float(p[0] * 1000), float(p[1] * 1000)


def _optical_from_camera_link() -> np.ndarray:
    """ROS 카메라 관례: camera_link(x 앞, y 왼쪽, z 위) → 광학 프레임(x 오른쪽, y 아래, z 앞)."""
    t = np.eye(4)
    t[:3, :3] = rpy_matrix(-math.pi / 2, 0.0, -math.pi / 2)
    return t


def _arm_q(values) -> dict:
    return dict(zip(ARM, (float(v) for v in values)))


def wrist_mount(cam: dict, robot: Robot) -> np.ndarray | None:
    """실측(기준 자세 관절값 + 그 자세에서 잰 렌즈 위치·숙인 각) → link5 에서 본 camera_link 4x4.

    렌즈 위치는 바퀴축 중심(base_footprint) 기준, 방향은 팔 평면(joint1 방향) 안에서 pitch 만 있다고 본다
    (카메라를 그리퍼에 똑바로 붙였다는 가정. 옆으로 돌아가 붙었으면 depth_samples 오차로 드러난다).
    """
    q = cam.get("ref_joints")
    xyz = [cam.get(k) for k in ("lens_x_mm", "lens_y_mm", "lens_z_mm")]
    pitch = cam.get("pitch_down_deg")
    if not q or len(q) != 4 or any(v is None for v in xyz) or pitch is None:
        return None
    qd = _arm_q(q)
    base_cam = np.eye(4)
    base_cam[:3, :3] = rpy_matrix(0.0, math.radians(float(pitch)), qd["joint1"])
    base_cam[:3, 3] = np.array(xyz, dtype=float) / 1000
    base_wrist = robot.fk("base_footprint", WRIST_LINK, qd)
    return np.linalg.inv(base_wrist) @ base_cam


def wrist_point(sample: dict, mount: np.ndarray, robot: Robot, optical: np.ndarray | None = None) -> np.ndarray:
    """손목 카메라 원값(광학 프레임, mm) + 그때 관절값 → base_footprint 위치 [m].

    optical: link5 → 광학 프레임 4x4. 없으면 mount(link5 → camera_link) 에 ROS 카메라 관례 회전을 붙인다.
    """
    base_wrist = robot.fk("base_footprint", WRIST_LINK, _arm_q(sample["joints"]))
    p = np.append(np.array(sample["cam_mm"], dtype=float) / 1000, 1.0)
    if optical is None:
        optical = mount @ _optical_from_camera_link()
    return (base_wrist @ optical @ p)[:3]


def urdf_wrist_optical(robot: Robot, frame: str) -> np.ndarray | None:
    """URDF 의 link5 → 손목 카메라 광학 프레임 (렌즈 실측이 비었을 때 depth_samples 판정에 쓴다)."""
    if not _urdf_has_wrist_camera(robot):
        return None
    try:
        return robot.fk(WRIST_LINK, frame)
    except Exception:  # noqa: BLE001 — 그 프레임이 없는 URDF
        return None


def _xyz_rpy(t: np.ndarray) -> tuple[list[float], list[float]]:
    r = t[:3, :3]
    pitch = math.asin(max(-1.0, min(1.0, -r[2, 0])))
    roll = math.atan2(r[2, 1], r[2, 2])
    yaw = math.atan2(r[1, 0], r[0, 0])
    return [float(v) for v in t[:3, 3]], [roll, pitch, yaw]


def _urdf_has_wrist_camera(robot: Robot) -> bool:
    try:
        return any(j.name == ARM[-1] for j in robot.chain("base_footprint", "camera_link"))
    except Exception:  # noqa: BLE001 — camera_link 가 없는 URDF
        return False


def check_depth_sensor(dmin, c: CodeValues, rows: list[Row], group: str) -> None:
    """D435 자체 성질 (어디에 달든 같음): 최소 측정거리."""
    compare(group, "최소 측정거리 (d435.yaml)", dmin, c.d435_min_z_m, 0.03, f"{rel(D435_YAML)} depth.min_z_m", rows)
    if dmin is not None:
        verdict = OK if c.min_depth_m >= dmin - 0.01 else DIFF
        rows.append(Row(group, "localizer min_depth_m", mm(dmin), mm(c.min_depth_m), verdict,
                        "실측 이상" if verdict == OK else f"{rel(PERCEPTION_YAML)} min_depth_m 을 {dmin:.2f} 로 (그 아래는 잡음)"))


def check_wrist_camera(m: dict, c: CodeValues, rows: list[Row]) -> None:
    """손목 D435 (발제 평가표 4: 손목 D435 관측을 촬영 시각 TF 로 로봇 좌표로)."""
    if "wrist_camera" not in m:
        return
    g = "손목 D435"
    cam = m.get("wrist_camera") or {}
    check_depth_sensor(_m(cam.get("depth_min_mm")), c, rows, g)

    mount = wrist_mount(cam, c.robot)
    if mount is None:
        rows.append(Row(g, "장착 위치 (link5 기준)", "-", "", MISSING,
                        "ref_joints(measure_ros.py joints) + lens_x/y/z_mm + pitch_down_deg "
                        "(URDF 에 손목 카메라가 있으면 depth_samples 로 대신 검증 가능)"))
    else:
        xyz, rpy = _xyz_rpy(mount)
        text = f"xyz {' '.join(f'{v:.4f}' for v in xyz)} rpy {' '.join(f'{v:.3f}' for v in rpy)}"
        if _urdf_has_wrist_camera(c.robot):
            code = c.robot.fk(WRIST_LINK, "camera_link")
            dist = float(np.linalg.norm(code[:3, 3] - mount[:3, 3]))
            verdict = OK if dist <= 0.01 else DIFF
            rows.append(Row(g, "장착 위치 (link5 기준)", f"{dist * 1000:.1f} mm 차이", "URDF camera_link", verdict,
                            "" if verdict == OK else f"URDF 의 link5→camera_link 를 {text} 로"))
        else:
            rows.append(Row(g, "장착 위치 (link5 기준)", text, "URDF 에 손목 카메라 없음", NEW,
                            "URDF/xacro 에 link5 → camera_link 고정 joint 로 추가할 값 (m, rad)"))

    samples = cam.get("depth_samples") or []
    if not samples:
        rows.append(Row(g, "위치 오차 (줄자 vs point)", "-", "", MISSING,
                        "measure_ros.py point, 바닥 물체 3곳 이상"))
    else:
        # 렌즈 실측(장착 위치)이 비어 있으면 URDF 의 카메라 위치로 판정 — 카메라→로봇 좌표 전체를 줄자로 바로 검증
        optical = None if mount is not None else urdf_wrist_optical(c.robot, samples[0].get("frame", ""))
        if mount is None and optical is None:
            rows.append(Row(g, f"위치 오차 ({len(samples)}점)", "-", "", MISSING, "장착 위치를 먼저 채워야 계산됨"))
            return
        errs = []
        for s in samples:
            p = wrist_point(s, mount, c.robot, optical)
            errs.append(math.hypot(p[0] * 1000 - s["tape_x_mm"], p[1] * 1000 - s["tape_y_mm"]) / 1000)
        worst = max(errs)
        verdict = OK if worst <= 0.02 else (DIFF if worst <= 0.04 else DANGER)
        basis = ", URDF 카메라 위치" if optical is not None else ""
        rows.append(Row(g, f"위치 오차 ({len(samples)}점{basis})", f"평균 {mm(statistics.mean(errs))}, 최대 {mm(worst)}",
                        "≤ 20 mm 목표", verdict,
                        ("URDF 카메라 위치와 카메라 원값이 줄자와 맞음" if optical is not None else
                         "장착 위치 실측과 카메라 원값이 서로 맞음") if verdict == OK else
                        "렌즈 위치·숙인 각을 다시 재거나, 카메라가 옆으로 돌아가 붙었는지 확인"))


def check_lidar(m: dict, c: CodeValues, rows: list[Row]) -> None:
    li = m.get("lidar") or {}
    urdf = rel(c.urdf_path)
    compare("LiDAR", "회전 중심 x", _m(li.get("center_x_mm")), c.scan_xyz[0], 0.01, f"{urdf} scan_joint xyz", rows)
    z = _m(li.get("center_z_mm"))
    compare("LiDAR", "높이", z, c.scan_xyz[2], 0.01, f"{urdf} scan_joint xyz (base_link 기준, base_joint +0.01)", rows)
    height = z if z is not None else c.scan_xyz[2]
    low = []
    for cls, o in (m.get("objects") or {}).items():
        dims = [o.get(k) for k in ("diameter_mm", "depth_mm") if o.get(k) is not None]
        if dims and min(dims) / 1000 < height:
            low.append(f"{cls} 누우면 {min(dims):.0f} mm")
    if low:
        rows.append(Row("LiDAR", "누운 물체가 스캔 아래", mm(height), "", DANGER,
                        ", ".join(low) + " → 전방 장애물 검사에 안 잡힘 (todo 9절, 바퀴로 밟을 수 있음)"))
    # 미션 전방 검사는 (scan 각 + scan_yaw_offset_rad) 를 차체 각으로 본다 (mission_logic.cpp sector_min_range)
    # → 정면 물체가 scan 에서 θ 로 보이면 offset = -θ 이어야 한다. 코드가 기대하는 θ = -offset.
    yaw = li.get("yaw_offset_deg")
    where = "mission.yaml scan_yaw_offset_rad"
    if yaw is not None:
        where += f" = {-math.radians(float(yaw)):.4f}, Nav2·costmap 쓰면 URDF scan_joint yaw 도 {-float(yaw):.1f}°"
    compare("LiDAR", "정면 물체의 scan 각", None if yaw is None else float(yaw), -math.degrees(c.scan_yaw_offset_rad),
            2.0, where, rows, unit="deg")


def check_arm(m: dict, c: CodeValues, rows: list[Row]) -> None:
    a = m.get("arm") or {}
    urdf = rel(c.urdf_path)
    compare("팔", "joint1 축 x", _m(a.get("joint1_x_mm")), c.joint1_xyz[0], 0.005, f"{urdf} base_fixed·joint1 origin", rows)
    compare("팔", "joint1 축 y", _m(a.get("joint1_y_mm")), c.joint1_xyz[1], 0.005, f"{urdf} base_fixed·joint1 origin", rows)


def finger_offset(samples: list[dict], robot: Robot) -> tuple[float, float] | None:
    """(손가락 안쪽 면 오프셋 평균 [m], 표본 간 최대 편차 [m]). 오프셋 = (URDF 관절 프레임 간격 - 실측 안쪽 간격) / 2."""
    offs = [(finger_gap(robot, float(s["joint_m"])) - float(s["inner_gap_mm"]) / 1000) / 2 for s in samples]
    if not offs:
        return None
    mean = statistics.mean(offs)
    return mean, max(abs(o - mean) for o in offs)


def check_gripper(m: dict, c: CodeValues, rows: list[Row]) -> None:
    g = m.get("gripper") or {}
    samples = g.get("samples") or []
    gap_min, gap_max = gripper_range(c.robot)
    code_off = c.gripper.get("finger_inner_offset_m")
    res = finger_offset(samples, c.robot)
    if res is None:
        rows.append(Row("그리퍼", "손가락 안쪽 면 오프셋", "-", "null" if code_off is None else mm(code_off), MISSING,
                        "measure_ros.py gripper + 캘리퍼스, 3 자세 이상"))
        return
    off, spread = res
    if len(samples) < 3 or spread > 0.002:
        rows.append(Row("그리퍼", "오프셋 표본 일관성", f"{len(samples)}개, 편차 {mm(spread)}", "3개↑, ≤ 2 mm",
                        DIFF, "관절 값 ↔ 간격이 선형이 아님 (백래시·재는 위치) → 같은 위치(손끝)에서 다시"))
    if off < 0:
        rows.append(Row("그리퍼", "오프셋 부호", mm(off), "≥ 0", DIFF,
                        "실측 간격이 URDF 관절 프레임 간격보다 큼 → 손끝 안쪽 면을 쟀는지, URDF 그리퍼 치수 확인"))
    if code_off is None:
        rows.append(Row("그리퍼", "손가락 안쪽 면 오프셋", mm(off), "null", DIFF,
                        f"{rel(OBJECTS_YAML)} gripper.finger_inner_offset_m: {off:.4f}"))
    else:
        compare("그리퍼", "손가락 안쪽 면 오프셋", off, float(code_off), 0.001,
                f"{rel(OBJECTS_YAML)} gripper.finger_inner_offset_m", rows)
    inner_max, inner_min = gap_max - 2 * off, gap_min - 2 * off
    rows.append(Row("그리퍼", "안쪽 간격 (계산)", f"{mm(inner_min)} ~ {mm(inner_max)}", "", OK,
                    "URDF 관절 한계 + 실측 오프셋"))
    margin = float(c.gripper.get("required_margin_m", 0.01))
    objs = m.get("objects") or {}
    for cls, key in (("can", "diameter_mm"), ("pet", "diameter_mm"), ("pet", "cap_diameter_mm"), ("carton", "width_mm")):
        w = _m((objs.get(cls) or {}).get(key))
        if w is None:
            continue
        item = f"{cls} {key.replace('_mm', '')} 들어감"
        if w + margin > inner_max:
            rows.append(Row("그리퍼", item, mm(w), f"최대 {mm(inner_max)}", DANGER,
                            f"폭 + 여유 {mm(margin)} > 최대 열림 → 이 방향으로 못 집음"))
        elif w <= inner_min:
            rows.append(Row("그리퍼", item, mm(w), f"최소 {mm(inner_min)}", DANGER, "끝까지 닫아도 안 쥐어짐"))
        else:
            rows.append(Row("그리퍼", item, mm(w), f"{mm(inner_min)} ~ {mm(inner_max)}", OK,
                            f"양쪽 여유 {mm((inner_max - w) / 2)}"))


def odom_errors(samples: list[dict], key_odom: str, key_real: str) -> list[float]:
    """(odom - 실제) / 실제 비율 목록."""
    return [(float(s[key_odom]) - float(s[key_real])) / float(s[key_real]) for s in samples if float(s[key_real]) != 0]


def check_odometry(m: dict, c: CodeValues, rows: list[Row]) -> None:
    o = m.get("odometry") or {}
    st = odom_errors(o.get("straight") or [], "odom_mm", "tape_mm")
    ro = odom_errors(o.get("rotation") or [], "odom_deg", "actual_deg")
    hint = "upstream wheel_radius(직진)·wheel_separation(회전) 보정 후보"
    if st:
        e = statistics.mean(st)
        verdict = OK if abs(e) <= 0.01 else DIFF
        rows.append(Row("오도메트리", f"직진 오차 ({len(st)}회)", f"{e * 100:+.2f} %", "≤ ±1 %", verdict,
                        "" if verdict == OK else f"odom 이 {'길게' if e > 0 else '짧게'} 셈 → {hint}"))
    else:
        rows.append(Row("오도메트리", "직진 오차", "-", "≤ ±1 %", MISSING, "measure_ros.py odom, 1 m × 3"))
    if ro:
        e = statistics.mean(ro)
        verdict = OK if abs(e) <= 0.01 else DIFF
        rows.append(Row("오도메트리", f"회전 오차 ({len(ro)}회)", f"{e * 100:+.2f} %", "≤ ±1 % (Isaac 0.8 %)", verdict,
                        "" if verdict == OK else f"odom 이 {'많이' if e > 0 else '적게'} 셈 → {hint}"))
    else:
        rows.append(Row("오도메트리", "회전 오차", "-", "≤ ±1 %", MISSING, "measure_ros.py odom, 360° × 3"))
    if st or ro:
        # 재관측 후 파지 자리까지: 대략 90° 회전 + final_pre_m 직진 → 옆 방향 어긋남
        yaw_err = abs(statistics.mean(ro)) * math.pi / 2 if ro else 0.0
        lat = c.final_pre_m * math.sin(yaw_err) + (abs(statistics.mean(st)) * c.final_pre_m if st else 0.0)
        verdict = OK if lat <= 0.007 else (DIFF if lat <= 0.025 else DANGER)
        rows.append(Row("오도메트리", "파지 자리 어긋남 (추정)", mm(lat), "손가락 ±7 mm / y ±25 mm", verdict,
                        f"90° 회전 + {c.final_pre_m:.2f} m 직진 기준 (todo 9·10절)"))


def check_objects(m: dict, c: CodeValues, rows: list[Row]) -> None:
    objs = m.get("objects") or {}
    payload = float(c.gripper.get("payload_kg", 0.5))
    ref = {"can": "can_355ml", "pet": "pet_500ml_empty", "carton": "milk_carton_200ml"}
    mission = rel(MISSION_YAML)
    for cls, o in objs.items():
        o = o or {}
        cp = c.classes.get(cls, {})
        ob = c.objects.get(ref.get(cls, ""), {})
        g = f"물체 {cls}"
        if cls in ("can", "pet"):
            dia = _m(o.get("diameter_mm"))
            compare(g, "지름 (objects.yaml)", dia, float(ob.get("diameter_m", 0)), 0.002,
                    f"{rel(OBJECTS_YAML)} {ref[cls]}.diameter_m (measured: true 로)", rows)
            compare(g, "grasp_width_m", dia, float(cp.get("grasp_width_m", 0)), 0.002, f"{mission} {cls}.grasp_width_m", rows)
            compare(g, "누운 높이 중심 grasp_height_m", None if dia is None else dia / 2,
                    float(cp.get("grasp_height_m", 0)), 0.003, f"{mission} {cls}.grasp_height_m", rows)
            compare(g, "center_offsets (반지름)", None if dia is None else dia / 2, c.center_offsets.get(cls, 0.0),
                    0.002, f"{rel(PERCEPTION_YAML)} center_offsets", rows)
            if cls == "pet":
                compare(g, "뚜껑 지름", _m(o.get("cap_diameter_mm")), 0.030, 0.003,
                        f"{rel(OBJECTS_YAML)} pet grasps width_m (뚜껑 파지)", rows)
        else:
            w, d = _m(o.get("width_mm")), _m(o.get("depth_mm"))
            compare(g, "폭 grasp_width_m", w, float(cp.get("grasp_width_m", 0)), 0.002, f"{mission} {cls}.grasp_width_m", rows)
            compare(g, "깊이 (objects.yaml)", d, float(ob.get("depth_m", 0)), 0.002,
                    f"{rel(OBJECTS_YAML)} {ref.get(cls)}.depth_m", rows)
            compare(g, "center_offsets (깊이/2)", None if d is None else d / 2, c.center_offsets.get(cls, 0.0), 0.002,
                    f"{rel(PERCEPTION_YAML)} center_offsets", rows)
        compare(g, "길이 object_length_m", _m(o.get("height_mm")), float(cp.get("object_length_m", 0)), 0.003,
                f"{mission} {cls}.object_length_m (바퀴 간섭 검사)", rows)
        mass = o.get("mass_g")
        if mass is None:
            rows.append(Row(g, "무게", "-", f"가반 {payload * 1000:.0f} g", MISSING, ""))
        else:
            verdict = OK if mass / 1000 <= payload else DANGER
            rows.append(Row(g, "무게", f"{mass:.0f} g", f"가반 {payload * 1000:.0f} g", verdict,
                            f"objects.yaml mass_kg {ob.get('mass_kg')}" if verdict == OK else "가반하중 초과"))


CHECKS = (check_robot, check_camera, check_wrist_camera, check_lidar, check_arm, check_gripper, check_odometry, check_objects)


def run_checks(meas: dict, code: CodeValues) -> list[Row]:
    rows: list[Row] = []
    for fn in CHECKS:
        fn(meas, code, rows)
    return rows


def _width(s: str) -> int:
    """터미널 표시 폭 (한글 2칸)."""
    return sum(2 if ord(ch) > 0x1100 else 1 for ch in s)


def _pad(s: str, n: int) -> str:
    return s + " " * max(0, n - _width(s))


def print_rows(rows: list[Row], show_missing: bool) -> None:
    group = None
    for r in rows:
        if r.verdict == MISSING and not show_missing:
            continue
        if r.group != group:
            group = r.group
            print(f"\n[{group}]")
        mark = {OK: "  ", DIFF: "△ ", DANGER: "✗ ", MISSING: "· ", NEW: "+ "}[r.verdict]
        print(f" {mark}{_pad(r.item, 30)} {_pad(r.measured, 24)} {_pad(r.code, 22)} {_pad(r.verdict, 6)} {r.note}")


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--measurements", default=os.path.join(HERE, "measurements.yaml"))
    ap.add_argument("--urdf", default=DEFAULT_URDF, help="비교할 URDF (펼쳐진 것). 새 URDF 가 나오면 이것만 바꾼다")
    ap.add_argument("--hide-missing", action="store_true", help="미측정 줄 숨기기")
    ap.add_argument("--strict", action="store_true", help="차이·위험이 하나라도 있으면 종료 코드 1")
    args = ap.parse_args(argv)

    with open(args.measurements) as f:
        meas = yaml.safe_load(f) or {}
    code = load_code(args.urdf)
    rows = run_checks(meas, code)
    print(f"실측: {rel(args.measurements)} ({meas.get('measured_on') or '날짜 미기입'})   URDF: {rel(args.urdf)}")
    print(" 표시: (공백) 일치 · △ 차이 · ✗ 위험 · · 미측정 · + 반영필요(코드에 아직 없는 값)   항목 / 실측 / 코드 / 판정 / 고칠 곳")
    print_rows(rows, not args.hide_missing)
    count = {v: sum(r.verdict == v for r in rows) for v in (OK, DIFF, DANGER, MISSING, NEW)}
    print(f"\n합계: 일치 {count[OK]} · 차이 {count[DIFF]} · 위험 {count[DANGER]} · 미측정 {count[MISSING]} · 반영필요 {count[NEW]}")
    print("이 도구는 아무 파일도 고치지 않습니다. 차이·위험 항목은 '고칠 곳' 을 보고 직접 바꾼 뒤 다시 실행하세요.")
    return 1 if args.strict and (count[DIFF] or count[DANGER]) else 0


if __name__ == "__main__":
    sys.exit(main())

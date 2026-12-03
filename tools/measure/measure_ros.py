#!/usr/bin/env python3
"""실물 측정용 ROS 2 읽기 도구 — 토픽을 **구독만** 한다 (발행·서비스·액션 없음 → 로봇을 움직이지 않는다).

로봇을 움직여야 하는 측정(주행·그리퍼 열고 닫기)은 사람이 기존 경로(텔레옵·Safety Gate 액션)로 움직이고,
이 도구는 그 전후 값을 읽어 measurements.yaml 에 붙여 넣을 줄을 출력한다.

  python3 tools/measure/measure_ros.py depth             # D435 최소 측정거리
  python3 tools/measure/measure_ros.py joints            # 팔 관절값 (손목 카메라 기준 자세 기록)
  python3 tools/measure/measure_ros.py point [--u U --v V]  # 화면 한 점의 카메라 원값 + 그때 관절값
  python3 tools/measure/measure_ros.py scan              # 정면 물체의 LiDAR 각
  python3 tools/measure/measure_ros.py odom              # 직진·회전 오도메트리 (Enter 로 시작·끝)
  python3 tools/measure/measure_ros.py gripper           # 그리퍼 관절 값 + 캘리퍼스 입력 → 손가락 오프셋

필요: ROS 2 (rclpy, sensor_msgs, nav_msgs, tf2_ros), numpy. Pi 또는 같은 ROS_DOMAIN_ID 의 노트북에서.
"""
from __future__ import annotations

import argparse
import math
import os
import statistics
import sys
import threading
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, os.path.join(ROOT, "tools", "analysis"))
DEFAULT_URDF = os.path.join(ROOT, "models", "robot", "turtlebot3_manipulation_wrist_d435.urdf")


# ---------------------------------------------------------------- ROS 없이 테스트하는 계산
def depth_roi_stats(depth: np.ndarray, u: int, v: int, half: int, unit_m: float) -> tuple[float | None, float]:
    """(u, v) 중심 (2·half+1)² 영역의 (유효 깊이 중앙값 [m], 유효 비율). 0 = 측정 없음."""
    h, w = depth.shape
    roi = depth[max(0, v - half):min(h, v + half + 1), max(0, u - half):min(w, u + half + 1)]
    valid = roi[roi > 0]
    ratio = valid.size / roi.size if roi.size else 0.0
    return (float(np.median(valid)) * unit_m if valid.size else None), ratio


def deproject(u: float, v: float, z: float, k: list[float]) -> np.ndarray:
    """핀홀 역투영: 광학 프레임(x 오른쪽, y 아래, z 앞) 의 3D 점."""
    fx, cx, fy, cy = k[0], k[2], k[4], k[5]
    return np.array([(u - cx) / fx * z, (v - cy) / fy * z, z])


def quat_rotate(q: tuple[float, float, float, float], p: np.ndarray) -> np.ndarray:
    """쿼터니언 (x, y, z, w) 로 벡터 회전."""
    x, y, z, w = q
    r = np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])
    return r @ p


def yaw_of(q) -> float:
    x, y, z, w = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


class YawAccumulator:
    """매 샘플의 yaw 변화를 더해 360° 이상 회전도 센다."""

    def __init__(self, yaw0: float):
        self.last = yaw0
        self.total = 0.0

    def add(self, yaw: float) -> float:
        self.total += wrap(yaw - self.last)
        self.last = yaw
        return self.total


def front_object_angle(ranges, angle_min: float, inc: float, rmin: float, rmax: float,
                       window_rad: float) -> tuple[float, float] | None:
    """±window 안에서 가장 가까운 물체 덩어리의 (중심 각 [rad], 거리 [m]).

    가장 가까운 빔에서 2 cm 안의 이웃 빔을 묶어 그 각의 가운데를 쓴다 (빔 하나보다 안정)."""
    best_i, best_r = None, math.inf
    vals = []
    for i, r in enumerate(ranges):
        a = wrap(angle_min + i * inc)
        ok = math.isfinite(r) and rmin <= r <= rmax and abs(a) <= window_rad
        vals.append((a, r if ok else None))
        if ok and r < best_r:
            best_i, best_r = i, r
    if best_i is None:
        return None
    n = len(vals)
    lo = hi = best_i
    while vals[(lo - 1) % n][1] is not None and abs(vals[(lo - 1) % n][1] - best_r) < 0.02 and best_i - lo < n // 4:
        lo -= 1
    while vals[(hi + 1) % n][1] is not None and abs(vals[(hi + 1) % n][1] - best_r) < 0.02 and hi - best_i < n // 4:
        hi += 1
    angles = [vals[i % n][0] for i in range(lo, hi + 1)]
    # 각이 ±π 를 넘나드는 경우를 피하려고 가장 가까운 빔 기준 상대각으로 평균
    a0 = vals[best_i][0]
    mean = a0 + statistics.mean(wrap(a - a0) for a in angles)
    rs = [vals[i % n][1] for i in range(lo, hi + 1)]
    return wrap(mean), statistics.mean(rs)


# ---------------------------------------------------------------- ROS
def _ros():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    return rclpy, Node, qos_profile_sensor_data


class Reader:
    """구독만 하는 노드. 백그라운드 스레드에서 spin."""

    def __init__(self, name: str):
        rclpy, Node, self.qos = _ros()
        self.rclpy = rclpy
        rclpy.init()
        self.node = Node(name)
        self.latest = {}
        self.lock = threading.Lock()
        from rclpy.executors import SingleThreadedExecutor
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self._spin, daemon=True)

    def _spin(self):
        try:
            self.executor.spin()
        except Exception:  # noqa: BLE001 — 종료 중 컨텍스트가 닫히며 나는 예외는 무시
            pass

    def sub(self, msg_type, topic: str, key: str, cb=None):
        def on(msg):
            with self.lock:
                self.latest[key] = msg
            if cb:
                cb(msg)
        self.node.create_subscription(msg_type, topic, on, self.qos)

    def get(self, key: str):
        with self.lock:
            return self.latest.get(key)

    def start(self):
        self.thread.start()

    def wait(self, keys: list[str], timeout: float = 10.0) -> bool:
        end = time.time() + timeout
        while time.time() < end:
            if all(self.get(k) is not None for k in keys):
                return True
            time.sleep(0.1)
        missing = [k for k in keys if self.get(k) is None]
        print(f"토픽이 오지 않습니다: {missing} (robot.launch.py 실행·ROS_DOMAIN_ID 확인)", file=sys.stderr)
        return False

    def close(self):
        # spin 스레드를 먼저 멈추고 기다린 뒤 노드·컨텍스트를 닫는다 (반대 순서면 종료 때 core dump)
        self.executor.shutdown()
        if self.thread.is_alive():
            self.thread.join(timeout=2.0)
        self.node.destroy_node()
        self.rclpy.try_shutdown()


def depth_image(msg) -> np.ndarray:
    if msg.encoding not in ("16UC1", "mono16"):
        raise ValueError(f"깊이 인코딩 {msg.encoding} 미지원 (16UC1 기대)")
    dt = np.dtype(np.uint16).newbyteorder(">" if msg.is_bigendian else "<")
    return np.frombuffer(bytes(msg.data), dtype=dt).reshape(msg.height, msg.step // 2)[:, :msg.width]


def cmd_depth(a) -> int:
    from sensor_msgs.msg import Image
    r = Reader("measure_depth")
    r.sub(Image, a.depth_topic, "depth")
    r.start()
    if not r.wait(["depth"]):
        r.close()
        return 1
    print("평평한 상자(무늬 있는 면)를 렌즈 정면에 대고 천천히 가까이 가져오세요. Ctrl-C 로 끝.")
    print("유효 비율이 50 % 아래로 떨어지기 직전의 깊이가 최소 측정거리입니다.\n")
    best = None
    try:
        while True:
            img = depth_image(r.get("depth"))
            u = a.u if a.u is not None else img.shape[1] // 2
            v = a.v if a.v is not None else img.shape[0] // 2
            z, ratio = depth_roi_stats(img, u, v, a.half, a.unit)
            if z is not None and ratio >= 0.5:
                best = z if best is None else min(best, z)
            zs = "  ---  " if z is None else f"{z * 1000:6.0f} mm"
            bs = "-" if best is None else f"{best * 1000:.0f} mm"
            print(f"\r중앙 깊이 {zs}  유효 {ratio * 100:5.1f} %   지금까지 유효한 최소 {bs}   ", end="", flush=True)
            time.sleep(0.3)
    except KeyboardInterrupt:
        pass
    finally:
        r.close()
    print()
    if best is not None:
        print("\nmeasurements.yaml 에 (깊이 원점은 렌즈 앞면 약 4 mm 뒤):")
        print(f"  camera.depth_min_mm: {best * 1000:.0f}")
    return 0


ARM_JOINTS = ("joint1", "joint2", "joint3", "joint4")


def arm_positions(msg) -> list[float] | None:
    """JointState → [joint1..joint4] (하나라도 없으면 None)."""
    pos = dict(zip(msg.name, msg.position))
    if not all(n in pos and math.isfinite(pos[n]) for n in ARM_JOINTS):
        return None
    return [float(pos[n]) for n in ARM_JOINTS]


def cmd_joints(a) -> int:
    from sensor_msgs.msg import JointState
    r = Reader("measure_joints")
    r.sub(JointState, a.joint_topic, "js")
    r.start()
    if not r.wait(["js"]):
        r.close()
        return 1
    vals = []
    end = time.time() + 2.0
    while time.time() < end:
        q = arm_positions(r.get("js"))
        if q:
            vals.append(q)
        time.sleep(0.05)
    r.close()
    if not vals:
        print(f"{a.joint_topic} 에 joint1~4 가 없습니다.", file=sys.stderr)
        return 1
    q = np.median(np.array(vals), axis=0)
    print("팔 관절값 (rad, 2 s 중앙값):", " ".join(f"{n}={v:+.4f}" for n, v in zip(ARM_JOINTS, q)))
    print("measurements.yaml wrist_camera 에 (이 자세 그대로 두고 렌즈 위치·숙인 각을 잰다):")
    print(f"  ref_joints: [{', '.join(f'{v:.4f}' for v in q)}]")
    return 0


def cmd_point(a) -> int:
    import rclpy.duration
    import tf2_ros
    from sensor_msgs.msg import CameraInfo, Image, JointState
    r = Reader("measure_point")
    r.sub(Image, a.depth_topic, "depth")
    r.sub(CameraInfo, a.info_topic, "info")
    r.sub(JointState, a.joint_topic, "js")
    buf = tf2_ros.Buffer()
    listener = tf2_ros.TransformListener(buf, r.node)  # noqa: F841 — 참조를 잡아 둬야 TF 를 계속 받는다
    r.start()
    if not r.wait(["depth", "info", "js"]):
        r.close()
        return 1
    info = r.get("info")
    u = a.u if a.u is not None else info.width // 2
    v = a.v if a.v is not None else info.height // 2
    print(f"픽셀 ({u}, {v}) 의 위치를 {a.frames} 프레임 모아 {a.target_frame} 기준으로 냅니다.")
    print("물체를 줄자로 잰 자리에 두고, 화면 해당 픽셀이 물체 앞면 가운데에 오게 하세요 (rqt_image_view 로 확인).")
    pts, cams, joints, last_stamp, frame, tf_err = [], [], [], None, "", None
    end = time.time() + 30
    while len(cams) < a.frames and time.time() < end:  # TF 실패해도 원값 프레임 수로 끝낸다
        msg = r.get("depth")
        if msg is None or msg.header.stamp == last_stamp:
            time.sleep(0.05)
            continue
        last_stamp = msg.header.stamp
        z, ratio = depth_roi_stats(depth_image(msg), u, v, a.half, a.unit)
        if z is None or ratio < 0.5:
            continue
        q_arm = arm_positions(r.get("js"))
        if q_arm is None:
            continue
        p = deproject(u, v, z, list(info.k))
        cams.append(p)
        joints.append(q_arm)
        frame = msg.header.frame_id
        # TF 는 참고용: 손목 카메라가 아직 URDF 에 없으면 실패한다 (원값·관절값으로 check_measurements 가 계산)
        if tf_err is None:
            try:
                t = buf.lookup_transform(a.target_frame, msg.header.frame_id, msg.header.stamp,
                                         timeout=rclpy.duration.Duration(seconds=0.2))
                q = t.transform.rotation
                tr = t.transform.translation
                pts.append(quat_rotate((q.x, q.y, q.z, q.w), p) + np.array([tr.x, tr.y, tr.z]))
            except Exception as e:  # noqa: BLE001 — 이유만 한 번 보여 준다
                tf_err = str(e)
    r.close()
    if not cams:
        print("유효한 깊이를 못 얻었습니다 (픽셀이 물체 위인지, 최소 거리보다 먼지, /joint_states 가 오는지 확인).",
              file=sys.stderr)
        return 1
    cam = np.median(np.array(cams), axis=0) * 1000
    q = np.median(np.array(joints), axis=0)
    spread = np.array(joints).max(axis=0) - np.array(joints).min(axis=0)
    print(f"\n{len(cams)} 프레임: 카메라 원값 x {cam[0]:.0f}, y {cam[1]:.0f}, z(앞) {cam[2]:.0f} mm  ← 보이는 앞면 (중심 아님)")
    if spread.max() > 0.01:
        print(f"주의: 측정 중 팔이 움직였습니다 (관절 변화 최대 {spread.max():.3f} rad). 팔을 멈춘 채 다시 재세요.")
    if pts:
        med = np.median(np.array(pts), axis=0)
        print(f"(참고, 지금 URDF 의 TF 로 본 위치: x {med[0] * 1000:.0f}, y {med[1] * 1000:.0f} mm — 손목 카메라가 URDF 에 없으면 틀린 값)")
    elif tf_err:
        print("(참고: TF 로는 변환하지 못했습니다 — 손목 카메라가 아직 URDF 에 없으면 정상. 아래 원값으로 계산합니다)")
    print("measurements.yaml wrist_camera.depth_samples 에 아래 줄을 통째로 붙이고, ? 두 곳만 줄자 값(바퀴축 중심 기준 mm)으로:")
    print(f"    - {{tape_x_mm: ?, tape_y_mm: ?, cam_mm: [{cam[0]:.1f}, {cam[1]:.1f}, {cam[2]:.1f}], frame: {frame}, "
          f"joints: [{', '.join(f'{v:.4f}' for v in q)}]}}")
    return 0


def cmd_scan(a) -> int:
    from sensor_msgs.msg import LaserScan
    r = Reader("measure_scan")
    r.sub(LaserScan, a.scan_topic, "scan")
    r.start()
    if not r.wait(["scan"]):
        r.close()
        return 1
    print(f"좁은 물체(캔)를 차체 중심선 위 정면 {a.distance:.1f} m 쯤에 두세요 (바닥 테이프로 중심선 표시).")
    print(f"주변 ±{a.window:.0f}° 안에 다른 물체가 없어야 합니다. {a.count} 스캔을 모읍니다.")
    out, last = [], None
    end = time.time() + 30
    while len(out) < a.count and time.time() < end:
        s = r.get("scan")
        if s is last:
            time.sleep(0.05)
            continue
        last = s
        res = front_object_angle(list(s.ranges), s.angle_min, s.angle_increment, s.range_min, s.range_max,
                                 math.radians(a.window))
        if res:
            out.append(res)
    r.close()
    if not out:
        print("창 안에서 물체를 못 찾았습니다.", file=sys.stderr)
        return 1
    ang = statistics.median(math.degrees(o[0]) for o in out)
    rng = statistics.median(o[1] for o in out)
    print(f"\n정면 물체: scan 각 {ang:+.2f}°, 거리 {rng * 1000:.0f} mm ({len(out)} 스캔 중앙값)")
    print("measurements.yaml 에:")
    print(f"  lidar.yaw_offset_deg: {ang:.1f}")
    return 0


def cmd_odom(a) -> int:
    from nav_msgs.msg import Odometry
    r = Reader("measure_odom")
    acc = {"yaw": None}

    def on(msg):
        q = msg.pose.pose.orientation
        y = yaw_of((q.x, q.y, q.z, q.w))
        with r.lock:
            if acc["yaw"] is not None:
                acc["yaw"].add(y)

    r.sub(Odometry, a.odom_topic, "odom", on)
    r.start()
    if not r.wait(["odom"]):
        r.close()
        return 1
    print("이 도구는 로봇을 움직이지 않습니다. 다른 터미널에서 텔레옵(Gate 경유)으로 움직이세요:")
    print("  ros2 run turtlebot3_manipulation_bringup teleop")
    print("직진: 바닥 테이프 시작선에 차체 앞 모서리를 맞추고 1 m 이상 곧게. 회전: 제자리 360°.\n")
    lines = {"straight": [], "rotation": []}
    try:
        while True:
            cmd = input("Enter = 시작 (q = 끝): ").strip().lower()
            if cmd == "q":
                break
            m0 = r.get("odom")
            p0 = m0.pose.pose.position
            q0 = m0.pose.pose.orientation
            with r.lock:
                acc["yaw"] = YawAccumulator(yaw_of((q0.x, q0.y, q0.z, q0.w)))
            stop = threading.Event()

            def live():
                while not stop.is_set():
                    m = r.get("odom").pose.pose.position
                    d = math.hypot(m.x - p0.x, m.y - p0.y)
                    with r.lock:
                        t = acc["yaw"].total
                    print(f"\r  거리 {d * 1000:7.0f} mm   누적 회전 {math.degrees(t):+8.1f}°   (멈춘 뒤 Enter)  ",
                          end="", flush=True)
                    time.sleep(0.2)
            th = threading.Thread(target=live, daemon=True)
            th.start()
            input()
            stop.set()
            th.join()
            m = r.get("odom").pose.pose.position
            d = math.hypot(m.x - p0.x, m.y - p0.y) * 1000
            with r.lock:
                t = math.degrees(acc["yaw"].total)
                acc["yaw"] = None
            print(f"\n  odom: 거리 {d:.0f} mm, 회전 {t:+.1f}°")
            if abs(t) >= 90:
                real = input("  실제 회전 각 (deg, 예 360. 빈칸 = 건너뜀): ").strip()
                if real:
                    lines["rotation"].append(f"    - {{odom_deg: {abs(t):.1f}, actual_deg: {abs(float(real)):.1f}}}")
            else:
                real = input("  줄자로 잰 실제 거리 (mm, 빈칸 = 건너뜀): ").strip()
                if real:
                    lines["straight"].append(f"    - {{odom_mm: {d:.0f}, tape_mm: {float(real):.0f}}}")
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        r.close()
    print("\nmeasurements.yaml odometry 에:")
    for k in ("straight", "rotation"):
        if lines[k]:
            print(f"  {k}:")
            print("\n".join(lines[k]))
    return 0


def cmd_gripper(a) -> int:
    from sensor_msgs.msg import JointState
    from grip_check import finger_gap
    from urdf_kin import Robot
    robot = Robot.from_file(a.urdf)
    r = Reader("measure_gripper")
    r.sub(JointState, a.joint_topic, "js")
    r.start()
    if not r.wait(["js"]):
        r.close()
        return 1

    def joint() -> float | None:
        js = r.get("js")
        if js and a.joint in js.name:
            return float(js.position[js.name.index(a.joint)])
        return None

    print("이 도구는 그리퍼를 움직이지 않습니다. Safety Gate 경유로 열고 닫으세요 (docs/real_robot_test.md 3절):")
    print("  ros2 action send_goal /safety/gripper/follow_joint_trajectory control_msgs/action/FollowJointTrajectory \\")
    print("   \"{trajectory: {joint_names: [gripper_left_joint], points: [{positions: [0.018], "
          "time_from_start: {sec: 2}}]}}\"")
    print("끝까지 열림 · 중간 · 끝까지 닫힘 등 3 자세 이상에서, 손끝 쪽 안쪽 면 간격을 캘리퍼스로 잽니다.\n")
    samples = []
    try:
        while True:
            q = joint()
            qs = "없음" if q is None else f"{q:+.4f} m (URDF 프레임 간격 {finger_gap(robot, q) * 1000:.1f} mm)"
            s = input(f"지금 {a.joint} = {qs}\n  캘리퍼스 안쪽 간격 mm 입력 (Enter = 다시 읽기, q = 끝): ").strip()
            if s.lower() == "q":
                break
            if not s or q is None:
                continue
            samples.append({"joint_m": round(q, 4), "inner_gap_mm": float(s)})
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        r.close()
    if samples:
        offs = [(finger_gap(robot, x["joint_m"]) - x["inner_gap_mm"] / 1000) / 2 for x in samples]
        print(f"\n손가락 안쪽 면 오프셋 (한쪽): 평균 {statistics.mean(offs) * 1000:.1f} mm, "
              f"범위 {min(offs) * 1000:.1f} ~ {max(offs) * 1000:.1f} mm")
        print("measurements.yaml gripper.samples 에:")
        for x in samples:
            print(f"    - {{joint_m: {x['joint_m']}, inner_gap_mm: {x['inner_gap_mm']}}}")
    return 0


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sp = ap.add_subparsers(dest="cmd", required=True)
    for name in ("depth", "point"):
        p = sp.add_parser(name)
        p.add_argument("--depth-topic", default="/camera/aligned_depth_to_color/image_raw")
        p.add_argument("--u", type=int, help="픽셀 열 (기본 가운데)")
        p.add_argument("--v", type=int, help="픽셀 행 (기본 가운데)")
        p.add_argument("--half", type=int, default=5, help="ROI 반폭 px")
        p.add_argument("--unit", type=float, default=0.001, help="깊이 한 단위 [m] (realsense 기본 1 mm)")
    sp.choices["point"].add_argument("--info-topic", default="/camera/color/camera_info")
    sp.choices["point"].add_argument("--joint-topic", default="/joint_states")
    p = sp.add_parser("joints")
    p.add_argument("--joint-topic", default="/joint_states")
    sp.choices["point"].add_argument("--target-frame", default="base_footprint")
    sp.choices["point"].add_argument("--frames", type=int, default=30)
    p = sp.add_parser("scan")
    p.add_argument("--scan-topic", default="/scan")
    p.add_argument("--window", type=float, default=30.0, help="정면 ±deg")
    p.add_argument("--distance", type=float, default=0.5)
    p.add_argument("--count", type=int, default=30)
    p = sp.add_parser("odom")
    p.add_argument("--odom-topic", default="/odom")
    p = sp.add_parser("gripper")
    p.add_argument("--joint-topic", default="/joint_states")
    p.add_argument("--joint", default="gripper_left_joint")
    p.add_argument("--urdf", default=DEFAULT_URDF)
    a = ap.parse_args(argv)
    return {"depth": cmd_depth, "joints": cmd_joints, "point": cmd_point, "scan": cmd_scan, "odom": cmd_odom, "gripper": cmd_gripper}[a.cmd](a)


if __name__ == "__main__":
    sys.exit(main())

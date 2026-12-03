#!/usr/bin/env python3
"""제자리 회전 보정 — LiDAR 스캔 정합(ICP)을 정답으로 IMU 자이로·회전 중심을 실측한다. 엔코더는 비교용으로만 기록.

  python3 tools/measure/rotation_calib.py check                       # 구동 없음: 센서·Gate·TF·정지 잡음 확인
  python3 tools/measure/rotation_calib.py run --run-id 20261203-CAL-001 --plan 360x3,-360x3
  python3 tools/measure/rotation_calib.py run --run-id 20261203-CAL-002 --plan 180,-180x... --speed 0.30
  python3 tools/measure/rotation_calib.py analyze ~/lv3_runs/20261203-CAL-001 ~/lv3_runs/20261203-CAL-002

run 은 /cmd_vel(Safety Gate 입력)로 회전시킨다. Gate 가 /cmd_vel 을 구독하지 않으면 시작하지 않는다.
정지는 IMU 적분각으로 판단하고, 멈출 때마다 직전 정지 스캔과 ICP 를 해서 실제 회전각·이동을 잰다.
절차·기록 규칙: docs/rotation_calibration.md
"""
from __future__ import annotations

import argparse
import csv
import datetime as dt
import math
import os
import subprocess
import sys
import threading
import time
import warnings

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
SCAN_XY_URDF = (-0.024, 0.0)   # models/robot/turtlebot3_manipulation_wrist_d435.urdf scan_joint (TF 없을 때만)
FIELDS = ["k", "target_deg", "imu_deg", "lidar_deg", "odom_deg", "gyro_scale", "icp_tx_mm", "icp_ty_mm",
          "icp_rmse_mm", "icp_pairs", "icr_x_mm", "icr_y_mm", "base_shift_mm", "turn_s", "peak_rate",
          "stop_err_deg", "fix_n", "fix_s"]


# ---------------------------------------------------------------- ROS 없이 테스트하는 계산
def rot(th: float) -> np.ndarray:
    c, s = math.cos(th), math.sin(th)
    return np.array([[c, -s], [s, c]])


def scan_points(ranges, angle_min: float, inc: float, rmin: float, rmax: float) -> np.ndarray:
    """LaserScan → 레이저 좌표 점 (N,2). 스캔 순서 유지."""
    r = np.asarray(ranges, float)
    a = angle_min + inc * np.arange(r.size)
    ok = np.isfinite(r) & (r > rmin) & (r < rmax)
    return np.c_[r * np.cos(a), r * np.sin(a)][ok]


def resample_ranges(ranges, angle_min: float, inc: float, ref_min: float, ref_inc: float, ref_n: int) -> np.ndarray:
    """스캔을 기준 각도 격자(ref)로 옮긴다: 각 기준 각에 가장 가까운 빔, 반 칸보다 멀면 NaN.

    LDS-03 은 스캔마다 점 개수(따라서 angle_increment)가 달라 인덱스끼리 맞출 수 없다.
    보간하지 않는 이유: 물체 경계에서 앞·뒤 거리를 섞으면 허공에 가짜 점이 생긴다."""
    r = np.asarray(ranges, float)
    r = np.where(np.isfinite(r), r, np.nan)
    if r.size == ref_n and math.isclose(angle_min, ref_min, abs_tol=1e-9) and math.isclose(inc, ref_inc, rel_tol=1e-9):
        return r
    out = np.full(ref_n, np.nan)
    if r.size == 0 or inc == 0:
        return out
    a_ref = ref_min + ref_inc * np.arange(ref_n)
    full = abs(inc) * r.size >= 2 * math.pi - abs(inc) * 1.5  # 한 바퀴 스캔이면 끝과 처음이 이웃
    rel = a_ref - angle_min
    if full:
        rel = np.mod(rel, 2 * math.pi) if inc > 0 else -np.mod(-rel, 2 * math.pi)
    idx = np.rint(rel / inc).astype(int)
    if full:
        idx %= r.size
    ok = (idx >= 0) & (idx < r.size)
    beam = angle_min + inc * idx
    err = np.abs(np.angle(np.exp(1j * (beam - a_ref))))
    ok &= err <= 0.5 * max(abs(inc), abs(ref_inc)) + 1e-9
    out[ok] = r[idx[ok]]
    return out


def median_ranges(scans: list, ref: tuple | None = None) -> np.ndarray:
    """스캔 여러 장의 거리 중앙값 (정지 상태 잡음 감소).

    scans 는 거리 배열 목록(모두 같은 격자) 또는 (거리, angle_min, inc) 목록.
    ref=(angle_min, inc, n) 이면 그 격자로, 없으면 첫 스캔 격자로 맞춘 뒤 중앙값을 낸다."""
    items = [s if isinstance(s, tuple) else (s, None, None) for s in scans]
    if ref is None and items[0][1] is not None:
        ref = (items[0][1], items[0][2], len(items[0][0]))
    if ref is None:
        rows = [np.where(np.isfinite(r), np.asarray(r, float), np.nan) for r, _, _ in items]
    else:
        rows = [resample_ranges(r, am, inc, *ref) for r, am, inc in items]
    with np.errstate(all="ignore"), warnings.catch_warnings():
        warnings.simplefilter("ignore", RuntimeWarning)  # 모든 장에서 NaN 인 빔
        return np.nanmedian(np.array(rows, float), axis=0)


def line_normals(p: np.ndarray, gap: float = 0.08) -> tuple[np.ndarray, np.ndarray]:
    """스캔 순서 이웃으로 구한 법선과 유효 여부 (이웃이 끊긴 점은 제외)."""
    d = np.roll(p, -1, 0) - np.roll(p, 1, 0)
    ln = np.linalg.norm(d, axis=1)
    valid = (ln > 1e-6) & (ln < 2 * gap + 0.03 * np.linalg.norm(p, axis=1))
    valid[[0, -1]] = False
    n = np.c_[-d[:, 1], d[:, 0]] / np.maximum(ln, 1e-9)[:, None]
    return n, valid


def icp2d(src: np.ndarray, dst: np.ndarray, init=(0.0, 0.0, 0.0), iters: int = 40,
          max_d=(0.30, 0.05), max_pts: int = 600) -> dict:
    """점-선 ICP. src 를 dst 에 맞추는 (theta, tx, ty): dst ≈ R(theta)·src + t.
    theta 는 init 에서 이어지므로 감싸지 않는다 (360° 회전 = 2π 근처 그대로)."""
    src = src[:: max(1, len(src) // max_pts)]
    n, valid = line_normals(dst)
    dst, n = dst[valid], n[valid]
    dst, n = dst[:: max(1, len(dst) // max_pts)], n[:: max(1, len(n) // max_pts)]
    th, tx, ty = map(float, init)
    keep = np.zeros(len(src), bool)
    d = np.zeros(len(src))
    for it in range(iters):
        md = max_d[0] + (max_d[1] - max_d[0]) * min(1.0, it / 15)
        p = src @ rot(th).T + (tx, ty)
        d2 = ((p[:, None, :] - dst[None, :, :]) ** 2).sum(-1)
        j = d2.argmin(1)
        d = np.sqrt(d2[np.arange(len(p)), j])
        keep = d < md
        if keep.sum() > 20:
            keep &= d <= np.percentile(d[keep], 90)
        if keep.sum() < 20:
            raise RuntimeError(f"ICP 짝 부족 ({keep.sum()}) — 주변 특징이 적거나 초기값이 크게 틀림")
        q, nn, s = dst[j[keep]], n[j[keep]], src[keep]
        r = ((p[keep] - q) * nn).sum(1)
        c, si = math.cos(th), math.sin(th)
        dpdth = np.c_[-si * s[:, 0] - c * s[:, 1], c * s[:, 0] - si * s[:, 1]]
        jac = np.c_[(dpdth * nn).sum(1), nn]
        delta = np.linalg.lstsq(jac, -r, rcond=None)[0]
        th, tx, ty = th + delta[0], tx + delta[1], ty + delta[2]
        if it > 15 and abs(delta[0]) < 1e-6 and np.hypot(delta[1], delta[2]) < 1e-5:
            break
    return {"theta": th, "tx": tx, "ty": ty, "rmse": float(np.sqrt((d[keep] ** 2).mean())), "pairs": int(keep.sum())}


def icr_in_base(theta: float, t, scan_xy=SCAN_XY_URDF):
    """회전 전 레이저 좌표에서 본 이동 (theta, t) → 회전 중심 (base 기준, m). 0°·360° 근처는 계산 불가 → None."""
    if abs(math.sin(theta / 2)) < 0.5:
        return None
    c = np.linalg.solve(np.eye(2) - rot(theta), np.asarray(t, float))
    return c + np.asarray(scan_xy, float)


def base_shift(theta: float, t, scan_xy=SCAN_XY_URDF) -> float:
    """회전 한 번 동안 base 원점(바퀴축 중심)이 바닥에서 움직인 거리 (m)."""
    b = -np.asarray(scan_xy, float)          # 레이저 좌표에서 base 원점 (레이저 yaw 0 가정)
    return float(np.linalg.norm(rot(theta) @ b + np.asarray(t, float) - b))


def parse_plan(text: str) -> list[float]:
    """'360x3,-360x3' → [360,360,360,-360,-360,-360] (deg, + = CCW)."""
    out = []
    for part in text.split(","):
        a, _, n = part.strip().partition("x")
        out += [float(a)] * (int(n) if n else 1)
    return out


def summarize(rows: list[dict]) -> dict:
    """방향별 자이로 스케일 제안 · 엔코더 비율 · 회전 중심 · 이동."""
    out = {}
    for name, sgn in (("ccw", 1), ("cw", -1)):
        rs = [r for r in rows if np.sign(float(r["target_deg"])) == sgn]
        if not rs:
            continue
        lid = np.array([float(r["lidar_deg"]) for r in rs])
        imu = np.array([float(r["imu_deg"]) for r in rs])
        odo = np.array([float(r["odom_deg"]) for r in rs])
        scale = np.array([float(r["gyro_scale"]) for r in rs])
        icr = np.array([[float(r["icr_x_mm"]), float(r["icr_y_mm"])] for r in rs if r["icr_x_mm"] not in ("", None)])
        out[name] = {
            "n": len(rs),
            "imu_err_deg": float((abs(imu) - abs(lid)).mean()),   # + = 실제보다 많이 셈
            "gyro_scale_new": float((scale * lid / imu).mean()),
            "gyro_scale_spread": float((scale * lid / imu).std()),
            "odom_err_deg": float((abs(odo) - abs(lid)).mean()),
            "icr_mm": icr.mean(0).round(1).tolist() if len(icr) else None,
            "icr_std_mm": icr.std(0).round(1).tolist() if len(icr) else None,
            "base_shift_mm": float(np.mean([float(r["base_shift_mm"]) for r in rs])),
        }
    return out


# ---------------------------------------------------------------- ROS
class Rig:
    """/scan·/imu·/odom 구독, /cmd_vel 발행, IMU 적분."""

    def __init__(self, a):
        sys.path.insert(0, HERE)
        from measure_ros import Reader, yaw_of, YawAccumulator
        from sensor_msgs.msg import Imu, LaserScan
        from nav_msgs.msg import Odometry
        from geometry_msgs.msg import TwistStamped
        self.yaw_of, self.YawAcc = yaw_of, YawAccumulator
        self.r = Reader("rotation_calib")
        self.a = a
        self.bias, self.scale = 0.0, {1: a.gyro_scale_ccw, -1: a.gyro_scale_cw}
        self.imu_yaw, self.imu_rate, self.imu_t, self.imu_n = 0.0, 0.0, None, 0
        self.rates: list[float] = []
        self.scans: list = []
        self.ref_scan = None  # still_scan 기준 각도 격자 (첫 정지 스캔)
        self.goal = None      # IMU 콜백 정지 판단 (arm_goal)
        self.goal_lock = threading.Lock()
        self.imu_dt = 1 / 26.0
        self.odom = None
        self.r.sub(Imu, a.imu_topic, "imu", self._on_imu)
        self.r.sub(LaserScan, a.scan_topic, "scan", self._on_scan)
        self.r.sub(Odometry, a.odom_topic, "odom", self._on_odom)
        self.pub = self.r.node.create_publisher(TwistStamped, a.cmd_topic, 10)
        self.Twist = TwistStamped
        self.r.start()

    def _on_imu(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        w = m.angular_velocity.z - self.bias
        w *= self.scale[1 if w >= 0 else -1]
        with self.r.lock:
            if self.imu_t is not None and 0 < t - self.imu_t < 0.2:
                self.imu_yaw += 0.5 * (w + self.imu_rate) * (t - self.imu_t)
                self.imu_dt += 0.05 * ((t - self.imu_t) - self.imu_dt)
            self.imu_t, self.imu_rate, self.imu_n = t, w, self.imu_n + 1
            self.rates.append(m.angular_velocity.z)
            del self.rates[:-2000]
            yaw, dt_s = self.imu_yaw, self.imu_dt
        self._check_goal(yaw, w, dt_s)

    # ---- (a) 정지 판단을 IMU 샘플마다: 정지 명령 뒤 더 도는 각 ≈ 각속도 × brake_time 을 미리 뺀다
    def arm_goal(self, y0: float, amount: float, sgn: int, brake_time: float):
        with self.goal_lock:
            self.goal = {"y0": y0, "amount": amount, "sgn": sgn, "bt": brake_time, "fired": False}

    def goal_fired(self) -> bool:
        with self.goal_lock:
            return self.goal is None or self.goal["fired"]

    def send_unless_fired(self, wz: float):
        with self.goal_lock:   # 콜백이 0 을 보낸 뒤 이쪽이 속도를 다시 보내는 일이 없게
            if self.goal is not None and not self.goal["fired"]:
                self.send(wz)

    def _check_goal(self, yaw: float, w: float, dt_s: float):
        with self.goal_lock:
            g = self.goal
            if g is None or g["fired"]:
                return
            r = abs(w)
            # 다음 샘플까지 반 주기만큼도 앞당겨 샘플 간격(≈ 38 ms)에 따른 늦음을 평균 0 으로
            if g["sgn"] * (yaw - g["y0"]) + r * (g["bt"] + 0.5 * dt_s) >= g["amount"]:
                g["fired"] = True
                self.send(0.0)

    def _on_scan(self, m):
        with self.r.lock:
            self.scans.append((time.time(), np.array(m.ranges, float), m))
            del self.scans[:-20]

    def _on_odom(self, m):
        q = m.pose.pose.orientation
        y = self.yaw_of((q.x, q.y, q.z, q.w))
        with self.r.lock:
            if self.odom is None:
                self.odom = self.YawAcc(y)
            else:
                self.odom.add(y)

    def get(self, attr):
        with self.r.lock:
            return getattr(self, attr)

    def odom_total(self) -> float:
        with self.r.lock:
            return self.odom.total if self.odom else float("nan")

    def stale(self) -> str | None:
        with self.r.lock:
            if not self.scans or time.time() - self.scans[-1][0] > 0.5:
                return "/scan 끊김"
            if self.imu_t is None or not self.rates:
                return "/imu 없음"
        return None

    def send(self, wz: float):
        m = self.Twist()
        m.header.stamp = self.r.node.get_clock().now().to_msg()
        m.header.frame_id = "base_link"
        m.twist.angular.z = float(wz)
        self.pub.publish(m)

    def stop(self, sec: float = 0.5):
        end = time.time() + sec
        while time.time() < end:
            self.send(0.0)
            time.sleep(0.05)

    def still_scan(self, n: int = 5, timeout: float = 5.0):
        """새 스캔 n 장의 거리 중앙값과 메타데이터."""
        with self.r.lock:
            t0 = self.scans[-1][0] if self.scans else 0
        end = time.time() + timeout
        while time.time() < end:
            with self.r.lock:
                new = [s for s in self.scans if s[0] > t0]
            if len(new) >= n:
                # 기준 격자는 처음 받은 정지 스캔으로 고정: 이후 모든 정지 스캔·저장 파일이 같은 각도 격자를 쓴다
                if self.ref_scan is None:
                    self.ref_scan = new[0][2]
                m = self.ref_scan
                ref = (m.angle_min, m.angle_increment, len(m.ranges))
                return median_ranges([(s[1], s[2].angle_min, s[2].angle_increment) for s in new[:n]], ref), m
            time.sleep(0.05)
        raise RuntimeError("정지 스캔을 모으지 못함")

    def points(self, ranges, meta):
        return scan_points(ranges, meta.angle_min, meta.angle_increment, max(meta.range_min, 0.05),
                           min(meta.range_max, self.a.max_range))

    def gate_ok(self) -> bool:
        infos = self.r.node.get_subscriptions_info_by_topic(self.a.cmd_topic)
        return any(i.node_name == "safety_gate" for i in infos)

    def scan_xy(self):
        """TF base_footprint → 레이저 프레임. 실패하면 URDF 값."""
        try:
            import tf2_ros
            from rclpy.duration import Duration
            buf = tf2_ros.Buffer()
            tf2_ros.TransformListener(buf, self.r.node)
            with self.r.lock:
                frame = self.scans[-1][2].header.frame_id
            end = time.time() + 3
            while time.time() < end:
                try:
                    tr = buf.lookup_transform(self.a.base_frame, frame, rclpy_time_zero(), Duration(seconds=0.5))
                    return (tr.transform.translation.x, tr.transform.translation.y), f"TF {self.a.base_frame}→{frame}"
                except Exception:  # noqa: BLE001
                    time.sleep(0.2)
        except Exception:  # noqa: BLE001
            pass
        return SCAN_XY_URDF, "URDF 기본값 (TF 조회 실패)"

    def close(self):
        self.r.close()


def rclpy_time_zero():
    from rclpy.time import Time
    return Time()


def static_phase(rig: Rig, sec: float) -> dict:
    """정지 sec 초: 자이로 영점·잡음, 정지 ICP 잡음."""
    r0, m0 = rig.still_scan()
    with rig.r.lock:
        rig.rates.clear()
    time.sleep(sec)
    with rig.r.lock:
        rates = np.array(rig.rates)
        n_imu = rig.imu_n
    r1, m1 = rig.still_scan()
    icp = icp2d(rig.points(r1, m1), rig.points(r0, m0))
    return {"bias": float(rates.mean()), "noise": float(rates.std()), "imu_hz": len(rates) / sec,
            "icp_noise_mm": 1000 * math.hypot(icp["tx"], icp["ty"]), "icp_noise_deg": math.degrees(icp["theta"]),
            "icp_rmse_mm": icp["rmse"] * 1000, "n_imu": n_imu}


def cmd_check(a) -> int:
    rig = Rig(a)
    try:
        if not rig.r.wait(["scan", "imu"]):
            return 1
        ok = True
        print(f"Gate 가 {a.cmd_topic} 구독: {'예' if rig.gate_ok() else '아니오 — run 불가 (robot.launch.py 확인)'}")
        ok &= rig.gate_ok()
        xy, src = rig.scan_xy()
        print(f"레이저 위치 (base 기준): x {xy[0] * 1000:+.1f} mm, y {xy[1] * 1000:+.1f} mm  [{src}]")
        print(f"정지 {a.static:.0f} 초 측정 중 — 로봇·LiDAR 시야의 사람이 움직이지 않게 …")
        s = static_phase(rig, a.static)
        print(f"IMU {s['imu_hz']:.0f} Hz, 자이로 영점 {s['bias']:+.5f} rad/s, 잡음 {s['noise']:.5f} rad/s")
        print(f"정지 ICP: 이동 {s['icp_noise_mm']:.1f} mm, 각 {s['icp_noise_deg']:+.3f}°, 잔차 {s['icp_rmse_mm']:.1f} mm")
        if s["icp_noise_mm"] > 5 or abs(s["icp_noise_deg"]) > 0.2:
            print("  ⚠ 정지 상태에서도 ICP 가 흔들림 — 특징이 많은 곳으로 옮기거나 시야의 움직임을 없앨 것")
            ok = False
        print("결과:", "준비됨" if ok else "확인 필요")
        return 0 if ok else 1
    finally:
        rig.close()


def git_commit() -> str:
    try:
        return subprocess.check_output(["git", "-C", ROOT, "rev-parse", "--short", "HEAD"], text=True).strip()
    except Exception:  # noqa: BLE001
        return "unknown"


def wait_still(rig: Rig, t_limit: float):
    """0 명령을 보내며 0.5 s 동안 |ω| < 0.02 rad/s 이면 정지로 본다."""
    still = None
    while still is None or time.time() - still < 0.5:
        rig.send(0.0)
        if abs(rig.get("imu_rate")) > 0.02:
            still = None
        elif still is None:
            still = time.time()
        if time.time() > t_limit:
            raise RuntimeError("정지 확인 실패")
        time.sleep(0.05)


def drive_to(rig: Rig, amount: float, sgn: int, speed: float, brake_time: float, t_limit: float) -> float:
    """(a) IMU 콜백 정지 판단으로 amount(rad) 회전. 최대 각속도를 돌려준다."""
    rig.arm_goal(rig.get("imu_yaw"), amount, sgn, brake_time)
    peak = 0.0
    try:
        while not rig.goal_fired():
            why = rig.stale() or ("시간 초과" if time.time() > t_limit else None)
            if why:
                rig.stop()
                raise RuntimeError(f"회전 중단: {why}")
            rig.send_unless_fired(sgn * speed)
            peak = max(peak, abs(rig.get("imu_rate")))
            time.sleep(0.02)
    finally:
        with rig.goal_lock:
            rig.goal = None
    return peak


def drive_profile(rig: Rig, amount: float, sgn: int, a, w_max: float, t_limit: float) -> float:
    """감속 계획 + 피드백: 남은 각 e 로 명령을 매 주기 다시 계산한다.

    e_pred = e − |ω|·delay           (명령이 바퀴에 닿기까지 더 도는 각을 미리 뺌)
    ω_cmd  = clip(√(2·accel·e_pred), w_min, w_max)
    정지   : 지금 0 을 보내면 설 위치 e_pred − ω²/(2·stop_decel) ≤ 0 이면 0 명령 후 종료.
    끝에서는 속도가 낮아 지연이 남기는 오차가 작다 (10 ms × 0.2 rad/s ≈ 0.1°).
    넘쳤으면(e < 0) 같은 규칙으로 반대로 돈다."""
    y0 = rig.get("imu_yaw")
    peak, last_t, tries = 0.0, None, 0
    while True:
        why = rig.stale() or ("시간 초과" if time.time() > t_limit else None)
        if why:
            rig.stop()
            raise RuntimeError(f"회전 중단: {why}")
        with rig.r.lock:
            yaw, w, t_imu = rig.imu_yaw, rig.imu_rate, rig.imu_t
        if t_imu == last_t:          # 새 IMU 샘플이 올 때만 다시 계산
            time.sleep(0.005)
            continue
        last_t = t_imu
        e = amount - sgn * (yaw - y0)            # + = 아직 남음
        r = abs(w)
        peak = max(peak, r)
        e_pred = abs(e) - r * a.profile_delay if (e > 0) == (sgn * w >= 0) else abs(e) + r * a.profile_delay
        if e_pred - r * r / (2 * a.profile_stop_decel) <= math.radians(a.profile_tol):
            # 0 을 보내 세운 뒤 실제 남은 각을 다시 본다: 덜 돌았거나 넘쳤으면 저속으로 이어서 맞춘다
            rig.send(0.0)
            settle_end = time.time() + 2.0
            while abs(rig.get("imu_rate")) > 0.02 and time.time() < settle_end:
                rig.send(0.0)
                time.sleep(0.02)
            e = amount - sgn * (rig.get("imu_yaw") - y0)
            tries += 1
            if abs(e) <= math.radians(a.profile_done) or tries > 3:
                return peak
            last_t = None
            continue
        w_cmd = min(w_max, max(a.profile_wmin, math.sqrt(2 * a.profile_accel * max(e_pred, 0.0))))
        rig.send(sgn * (1 if e > 0 else -1) * w_cmd)


def turn(rig: Rig, target: float, a) -> dict:
    """IMU 적분각이 target(rad) 에 닿을 때까지 회전 → 정지 확인.

    --brake-time 0: 50 ms 주기로 확인, 선행각 = speed²/(2·decel) (기존 방식)
    --brake-time T: (a) IMU 샘플마다 확인, 선행각 = 현재 각속도 × T
    --fix-tol D   : (c) 정지 후 IMU 오차가 D° 를 넘을 때만 저속(--fix-speed) 보정 회전 (최대 --fix-max 번)"""
    sgn = 1 if target > 0 else -1
    y0, o0, t0 = rig.get("imu_yaw"), rig.odom_total(), time.time()
    limit = abs(target) / a.speed * 2 + 5
    peak = 0.0
    if a.profile:
        peak = drive_profile(rig, abs(target), sgn, a, a.speed, t0 + limit)
    elif a.brake_time > 0:
        peak = drive_to(rig, abs(target), sgn, a.speed, a.brake_time, t0 + limit)
    else:
        lead = a.speed ** 2 / (2 * a.decel)
        while abs(rig.get("imu_yaw") - y0) < abs(target) - lead:
            why = rig.stale() or ("시간 초과" if time.time() - t0 > limit else None)
            if why:
                rig.stop()
                raise RuntimeError(f"회전 중단: {why}")
            rig.send(sgn * a.speed)
            peak = max(peak, abs(rig.get("imu_rate")))
            time.sleep(0.05)
    t_cmd = time.time() - t0
    wait_still(rig, t0 + limit + 5)
    stop_err = sgn * (rig.get("imu_yaw") - y0) - abs(target)   # + = 넘침 (회전 방향 기준)
    fix_n, t_fix = 0, time.time()
    while a.fix_tol > 0 and fix_n < a.fix_max:
        err = abs(target) - sgn * (rig.get("imu_yaw") - y0)      # + = 모자람
        if abs(err) <= math.radians(a.fix_tol):
            break
        fix_n += 1
        d = sgn * (1 if err > 0 else -1)
        t_lim = time.time() + abs(err) / a.fix_speed * 3 + 3
        if a.profile:
            drive_profile(rig, abs(err), d, a, a.fix_speed, t_lim)
        else:
            drive_to(rig, abs(err), d, a.fix_speed, a.fix_brake_time, t_lim)
        wait_still(rig, t_lim + 5)
    return {"imu": rig.get("imu_yaw") - y0, "odom": rig.odom_total() - o0, "turn_s": t_cmd, "peak": peak,
            "stop_err": stop_err, "fix_n": fix_n, "fix_s": time.time() - t_fix if fix_n else 0.0}


def cmd_run(a) -> int:
    plan = [math.radians(d) for d in parse_plan(a.plan)]
    if a.speed > 1.82 or a.speed <= 0:  # diff_drive_controller angular.z 상한
        print("--speed 는 0~1.82 rad/s", file=sys.stderr)
        return 2
    out = a.out or os.path.join(os.environ.get("LV3_RUN_DIR") or os.path.expanduser("~/lv3_runs"), a.run_id)
    os.makedirs(out, exist_ok=False)
    rig = Rig(a)
    rows, scans_saved = [], {}
    meta, s, xy, xy_src = {}, None, None, None
    try:
        if not rig.r.wait(["scan", "imu", "odom"]):
            return 1
        if not rig.gate_ok():
            print(f"Safety Gate 가 {a.cmd_topic} 를 구독하지 않음 → 시작하지 않습니다.", file=sys.stderr)
            return 1
        xy, xy_src = rig.scan_xy()
        print(f"[{a.run_id}] 계획 {[round(math.degrees(p)) for p in plan]}°, {a.speed} rad/s. 정지 {a.static:.0f} 초 측정 …")
        s = static_phase(rig, a.static)
        rig.bias = s["bias"]
        print(f"  자이로 영점 {s['bias']:+.5f} rad/s, 정지 ICP {s['icp_noise_mm']:.1f} mm / {s['icp_noise_deg']:+.3f}°")
        prev_r, prev_m = rig.still_scan()
        scans_saved["stop00"] = prev_r
        meta = {"angle_min": prev_m.angle_min, "angle_increment": prev_m.angle_increment,
                "range_min": prev_m.range_min, "range_max": prev_m.range_max, "frame": prev_m.header.frame_id}
        for k, tgt in enumerate(plan, 1):
            m = turn(rig, tgt, a)
            cur_r, cur_m = rig.still_scan()
            scans_saved[f"stop{k:02d}"] = cur_r
            icp = icp2d(rig.points(cur_r, cur_m), rig.points(prev_r, prev_m), init=(m["imu"], 0.0, 0.0))
            th, t = icp["theta"], (icp["tx"], icp["ty"])
            icr = icr_in_base(th, t, xy)
            row = {"k": k, "target_deg": round(math.degrees(tgt), 1), "imu_deg": round(math.degrees(m["imu"]), 3),
                   "lidar_deg": round(math.degrees(th), 3), "odom_deg": round(math.degrees(m["odom"]), 3),
                   "gyro_scale": rig.scale[1 if tgt > 0 else -1],
                   "icp_tx_mm": round(t[0] * 1000, 1), "icp_ty_mm": round(t[1] * 1000, 1),
                   "icp_rmse_mm": round(icp["rmse"] * 1000, 1), "icp_pairs": icp["pairs"],
                   "icr_x_mm": "" if icr is None else round(icr[0] * 1000, 1),
                   "icr_y_mm": "" if icr is None else round(icr[1] * 1000, 1),
                   "base_shift_mm": round(base_shift(th, t, xy) * 1000, 1),
                   "turn_s": round(m["turn_s"], 2), "peak_rate": round(m["peak"], 3),
                   "stop_err_deg": round(math.degrees(m["stop_err"]), 2), "fix_n": m["fix_n"],
                   "fix_s": round(m["fix_s"], 2)}
            rows.append(row)
            icr_txt = "" if icr is None else f"  중심 x {row['icr_x_mm']:+.1f} y {row['icr_y_mm']:+.1f} mm"
            print(f"  #{k:02d} 목표 {row['target_deg']:+.0f}° | IMU {row['imu_deg']:+.2f}° LiDAR {row['lidar_deg']:+.2f}° "
                  f"odom {row['odom_deg']:+.2f}° | 이동 {row['base_shift_mm']:.0f} mm{icr_txt}"
                  f" | 정지 오차 {row['stop_err_deg']:+.2f}° 보정 {row['fix_n']} 회 {row['fix_s']:.1f} s")
            prev_r, prev_m = cur_r, cur_m
            time.sleep(a.pause)
        status = "completed"
    except KeyboardInterrupt:
        status = "aborted: Ctrl-C"
    except Exception as e:  # noqa: BLE001
        status = f"aborted: {e}"
    finally:
        try:
            rig.stop(1.0)
        finally:
            rig.close()
    save_run(out, a, rows, scans_saved, meta, status, s, xy, xy_src)
    print(f"\n{status} — 기록: {out}")
    return 0 if status == "completed" else 1


def save_run(out, a, rows, scans, meta, status, static, xy, xy_src):
    import yaml
    with open(os.path.join(out, "stops.csv"), "w", newline="", encoding="utf-8-sig") as f:
        w = csv.DictWriter(f, FIELDS)
        w.writeheader()
        w.writerows(rows)
    if scans:
        np.savez_compressed(os.path.join(out, "stop_scans.npz"), **scans, **{f"meta_{k}": v for k, v in meta.items()})
    run = {
        "run_id": a.run_id, "run_kind": "practice", "test_type": "unit_rotation_calib", "env": "real",
        "mission_version": a.mission_version, "input_source": "live_sensor", "commit": git_commit(),
        "operator": a.operator, "t_start": a.t_start, "t_end": dt.datetime.now().astimezone().isoformat(timespec="seconds"),
        "expected": "정지마다 ICP 수렴, LiDAR 회전각·회전 중심 기록",
        "outcome": "pass" if status == "completed" else "fail", "status": status,
        "interventions": [], "bag": a.bag or "", "video": a.video or "",
        "settings": {"plan": a.plan, "speed_rad_s": a.speed, "decel_rad_s2": a.decel,
                     "brake_time_s": a.brake_time, "profile": a.profile, "profile_accel": a.profile_accel,
                     "profile_stop_decel": a.profile_stop_decel, "profile_delay_s": a.profile_delay,
                     "profile_wmin": a.profile_wmin, "profile_tol_deg": a.profile_tol,
                     "profile_done_deg": a.profile_done, "fix_tol_deg": a.fix_tol, "fix_speed_rad_s": a.fix_speed,
                     "fix_brake_time_s": a.fix_brake_time, "fix_max": a.fix_max,
                     "gyro_scale_ccw": a.gyro_scale_ccw, "gyro_scale_cw": a.gyro_scale_cw,
                     "scan_xy_m": list(xy) if xy else None, "scan_xy_source": xy_src, "floor": a.floor},
        "measurements": {"static": static, "summary": summarize(rows) if rows else {}},
        "notes": a.notes or "",
    }
    with open(os.path.join(out, "run.yaml"), "w", encoding="utf-8") as f:
        yaml.safe_dump(run, f, allow_unicode=True, sort_keys=False)


def cmd_analyze(a) -> int:
    rows = []
    for d in a.runs:
        with open(os.path.join(d, "stops.csv"), encoding="utf-8-sig") as f:
            rows += list(csv.DictReader(f))
    if not rows:
        print("기록 없음", file=sys.stderr)
        return 1
    s = summarize(rows)
    lines = [f"# 회전 보정 요약 ({', '.join(os.path.basename(os.path.normpath(d)) for d in a.runs)})", "",
             "| 방향 | 회차 | IMU 과다 회전 (°) | 자이로 스케일 제안 | 엔코더 과다 회전 (°) | 회전 중심 x, y (mm) | 1회 이동 (mm) |",
             "|---|---|---|---|---|---|---|"]
    for k, v in s.items():
        icr = "—" if v["icr_mm"] is None else f"{v['icr_mm'][0]:+.1f} ± {v['icr_std_mm'][0]:.1f}, {v['icr_mm'][1]:+.1f} ± {v['icr_std_mm'][1]:.1f}"
        lines.append(f"| {k.upper()} | {v['n']} | {v['imu_err_deg']:+.3f} | {v['gyro_scale_new']:.5f} (±{v['gyro_scale_spread']:.5f}) "
                     f"| {v['odom_err_deg']:+.3f} | {icr} | {v['base_shift_mm']:.1f} |")
    lines += ["", "measurements.yaml `odometry.rotation` 에 붙일 줄 (actual = LiDAR):", "```yaml"]
    lines += [f"    - {{odom_deg: {abs(float(r['odom_deg'])):.1f}, actual_deg: {abs(float(r['lidar_deg'])):.1f}}}" for r in rows]
    lines += ["```"]
    text = "\n".join(lines)
    print(text)
    if a.out:
        with open(a.out, "w", encoding="utf-8") as f:
            f.write(text + "\n")
    return 0


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sp = p.add_subparsers(dest="cmd", required=True)
    for name in ("check", "run"):
        q = sp.add_parser(name)
        q.add_argument("--scan-topic", default="/scan")
        q.add_argument("--imu-topic", default="/imu")
        q.add_argument("--odom-topic", default="/odom")
        q.add_argument("--cmd-topic", default="/cmd_vel")
        q.add_argument("--base-frame", default="base_footprint")
        q.add_argument("--max-range", type=float, default=8.0, help="ICP 에 쓸 최대 거리 [m]")
        q.add_argument("--static", type=float, default=30.0, help="정지 측정 시간 [s]")
        q.add_argument("--gyro-scale-ccw", type=float, default=1.0)
        q.add_argument("--gyro-scale-cw", type=float, default=1.0)
    q = sp.choices["run"]
    q.add_argument("--run-id", required=True, help="예: 20261203-CAL-001 (docs/test_plan_v1.md 형식)")
    q.add_argument("--plan", default="360x3,-360x3", help="deg, + = CCW. 예: 180,-180,180,-180")
    q.add_argument("--speed", type=float, default=0.30, help="rad/s")
    q.add_argument("--decel", type=float, default=2.0, help="Gate 각감속 [rad/s²] (drive_speed.yaml max_angular_accel)")
    q.add_argument("--pause", type=float, default=2.0, help="회차 사이 대기 [s]")
    q.add_argument("--brake-time", type=float, default=0.0,
                   help="(a) >0 이면 IMU 샘플마다 정지 판단, 선행각 = 각속도 × 이 값 [s]. 1.82 명령 실측 0.616 (12-03)")
    q.add_argument("--profile", action="store_true",
                   help="감속 계획 + 피드백으로 회전 (--speed = 실제 낼 수 있는 최고 각속도로)")
    q.add_argument("--profile-accel", type=float, default=1.75, help="계획 감속도 [rad/s²] (실측 1.85 보다 조금 낮게)")
    q.add_argument("--profile-stop-decel", type=float, default=1.85, help="0 명령 뒤 실제 감속도 [rad/s²] (12-03 실측)")
    q.add_argument("--profile-delay", type=float, default=0.11, help="명령→바퀴 순수 지연 [s] (12-03 실측 0.08~0.12)")
    q.add_argument("--profile-wmin", type=float, default=0.12, help="끝부분 최소 각속도 [rad/s]")
    q.add_argument("--profile-tol", type=float, default=0.2, help="정지 판단 여유 [°]")
    q.add_argument("--profile-done", type=float, default=0.5, help="섰을 때 남은 각이 이보다 크면 저속으로 이어서 맞춤 [°]")
    q.add_argument("--fix-tol", type=float, default=0.0, help="(c) >0 이면 정지 오차가 이 값[°]을 넘을 때만 보정 회전")
    q.add_argument("--fix-speed", type=float, default=0.3, help="보정 회전 속도 [rad/s]")
    q.add_argument("--fix-brake-time", type=float, default=0.25, help="보정 회전 선행 시간 [s]")
    q.add_argument("--fix-max", type=int, default=2, help="회전당 보정 최대 횟수")
    q.add_argument("--operator", default=os.environ.get("USER", ""))
    q.add_argument("--mission-version", default="v1")
    q.add_argument("--floor", default="", help="바닥 재질 (예: 카펫, 아레나 바닥)")
    q.add_argument("--bag", default="", help="동시에 녹화한 bag 경로")
    q.add_argument("--video", default="")
    q.add_argument("--notes", default="")
    q.add_argument("--out", default="", help="기본 $LV3_RUN_DIR 또는 ~/lv3_runs 아래 <run_id>")
    q = sp.add_parser("analyze")
    q.add_argument("runs", nargs="+", help="회차 폴더 ($LV3_RUN_DIR 또는 ~/lv3_runs 아래 <run_id>)")
    q.add_argument("--out", default="", help="요약 markdown 저장 경로")
    a = p.parse_args(argv)
    if a.cmd == "run":
        a.t_start = dt.datetime.now().astimezone().isoformat(timespec="seconds")
    return {"check": cmd_check, "run": cmd_run, "analyze": cmd_analyze}[a.cmd](a)


if __name__ == "__main__":
    sys.exit(main())

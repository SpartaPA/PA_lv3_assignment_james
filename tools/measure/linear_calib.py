#!/usr/bin/env python3
"""직진(전진·후진) 보정 — LiDAR 스캔 정합(ICP)을 정답으로 엔코더 거리·직진 중 휨·정지 거리를 실측한다.

  python3 tools/measure/linear_calib.py check
  python3 tools/measure/linear_calib.py run --run-id 20261203-LIN-001 --plan 0.5,-0.5x3 --speed 0.10
  python3 tools/measure/linear_calib.py run --run-id 20261203-LIN-002 --plan 0.5,-0.5x3 --speed 0.26 --profile
  python3 tools/measure/linear_calib.py analyze ~/lv3_runs/20261203-LIN-001 ~/lv3_runs/20261203-LIN-002

run 은 /cmd_vel(Safety Gate 입력)로 직진한다 (각속도 0, 방향은 잡지 않는다 → 휨을 그대로 잰다).
거리 판단은 엔코더(odom) 로, 멈출 때마다 직전 정지 스캔과 ICP 를 해서 실제 이동·방향 변화를 잰다.
진행 방향 앞(또는 뒤)에 장애물이 --clear 보다 가까우면 즉시 멈춘다.
회전 보정과 같은 ICP·정지 스캔 방식: docs/rotation_calibration.md, 직진: docs/linear_calibration.md
"""
from __future__ import annotations

import argparse
import csv
import datetime as dt
import math
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from rotation_calib import SCAN_XY_URDF, Rig, git_commit, icp2d, rot, static_phase  # noqa: E402

FIELDS = ["k", "target_mm", "odom_mm", "lidar_mm", "lateral_mm", "lidar_yaw_deg", "imu_yaw_deg", "odom_yaw_deg",
          "icp_rmse_mm", "icp_pairs", "move_s", "peak_v", "v_at_stop", "coast_mm", "stop_err_mm", "finish_n"]
BODY_FRONT, BODY_REAR = 0.125, 0.205   # base_footprint → 앞·뒤 끝 (nav2 footprint)


# ---------------------------------------------------------------- ROS 없이 테스트하는 계산
def parse_plan(text: str) -> list[float]:
    """'0.5,-0.5x3' → [0.5, -0.5, -0.5, -0.5] (m, + = 전진)."""
    out = []
    for part in text.split(","):
        a, _, n = part.strip().partition("x")
        out += [float(a)] * (int(n) if n else 1)
    return out


def base_motion(theta: float, t, scan_xy=SCAN_XY_URDF) -> tuple[float, float, float]:
    """정지 스캔 ICP (현재 스캔 → 이전 스캔: 이전 ≈ R·현재 + t) → 이전 base 기준 현재 base 위치 (x, y, yaw).

    레이저는 base 에서 scan_xy 만큼 떨어져 있고 yaw 0 이라 가정."""
    s = np.asarray(scan_xy, float)
    p = rot(theta) @ (-s) + np.asarray(t, float) + s
    return float(p[0]), float(p[1]), float(theta)


def odom_progress(x0, y0, yaw0, x, y) -> float:
    """출발 방향으로 투영한 odom 이동 (m, + = 전진)."""
    return (x - x0) * math.cos(yaw0) + (y - y0) * math.sin(yaw0)


def profile_speed(e: float, v: float, accel: float, delay: float, v_min: float, v_max: float) -> float:
    """감속 계획 속도: 남은 거리 e(m) 에서 지연 동안 갈 거리를 뺀 뒤 √(2·a·e) (회전 보정 profile 과 같은 식)."""
    e_pred = e - abs(v) * delay
    return min(v_max, max(v_min, math.sqrt(2 * accel * max(e_pred, 0.0))))


def should_stop(e: float, v: float, delay: float, stop_decel: float, tol: float) -> bool:
    """지금 0 을 보내면 지연 + 감속 동안 갈 거리 |v|·delay + v²/(2·stop_decel) 가 남은 거리(−tol)에 닿는가."""
    return e - abs(v) * delay - v * v / (2 * stop_decel) <= tol


def summarize(rows: list[dict]) -> dict:
    """방향별 엔코더 배율 (실제/odom) · 1 m 당 방향 변화 · 옆 밀림 · 정지 거리."""
    out = {}
    for name, sgn in (("forward", 1), ("backward", -1)):
        rs = [r for r in rows if np.sign(float(r["target_mm"])) == sgn]
        if not rs:
            continue
        f = lambda k: np.array([float(r[k]) for r in rs])  # noqa: E731
        lid, odo = np.abs(f("lidar_mm")), np.abs(f("odom_mm"))
        ratio = lid / odo
        dist_m = lid / 1000
        out[name] = {
            "n": len(rs),
            "odom_err_mm": float((odo - lid).mean()),             # + = odom 이 실제보다 많이 셈
            "scale": float(ratio.mean()), "scale_std": float(ratio.std()),
            "yaw_deg_per_m": float((f("lidar_yaw_deg") / dist_m).mean()),   # + = 왼쪽(CCW)으로 휨
            "yaw_deg_per_m_std": float((f("lidar_yaw_deg") / dist_m).std()),
            "imu_yaw_deg_per_m": float((f("imu_yaw_deg") / dist_m).mean()),
            "odom_yaw_deg_per_m": float((f("odom_yaw_deg") / dist_m).mean()),
            "lateral_mm_per_m": float((f("lateral_mm") / dist_m).mean()),
            "stop_err_mm": float(f("stop_err_mm").mean()), "stop_err_std": float(f("stop_err_mm").std()),
            "stop_err_max": float(np.abs(f("stop_err_mm")).max()),
            "coast_mm": float(f("coast_mm").mean()), "v_at_stop": float(f("v_at_stop").mean()),
            "peak_v": float(f("peak_v").mean()), "move_s": float(f("move_s").mean()),
            "finish_n": float(f("finish_n").mean()),
        }
    return out


def corrections(s: dict, rot_actual_over_odom: float | None = None) -> dict:
    """diff_drive_controller 보정값.

    - wheel_radius_multiplier = 실제/odom (전·후진 평균): odom 거리가 실제와 같아진다.
    - 직진 중 휨 (실제 방향 변화 φ, 거리 d): 좌우 바퀴 실제 반지름 차 Δ ≈ φ·sep/d
      → left/right 배율을 1 ∓ φ·sep/(2d) 로 (휨을 odom 이 따라 세게).
    - 제자리 회전 실제/odom(rot) 이 있으면 wheel_separation_multiplier = 반지름 배율 / rot."""
    fw, bw = s.get("forward"), s.get("backward")
    both = [v for v in (fw, bw) if v]
    if not both:
        return {}
    k = float(np.mean([v["scale"] for v in both]))
    sep = 0.288
    # 실제 휨에서 odom 이 본 휨을 뺀 것이 반지름 차 때문 (odom 은 같은 반지름 가정이라 바퀴 회전 차만 본다)
    phi = float(np.mean([(v["yaw_deg_per_m"] - v["odom_yaw_deg_per_m"]) * (1 if v is fw else -1) for v in both]))
    d = math.radians(phi) * sep / 2        # 1 m 당 (좌우 반지름 차)/(평균 반지름)/2 ≈ φ·sep/2
    out = {"wheel_radius_multiplier": k,
           "left_wheel_radius_multiplier": k * (1 - d), "right_wheel_radius_multiplier": k * (1 + d),
           "yaw_deg_per_m_forward_frame": phi}
    if rot_actual_over_odom:
        out["wheel_separation_multiplier"] = k / rot_actual_over_odom
    return out


# ---------------------------------------------------------------- ROS
class LinRig(Rig):
    """회전 보정 Rig + odom 위치, 직진 명령, 진행 방향 장애물 확인."""

    def __init__(self, a):
        self.pos = None
        self.v = 0.0
        super().__init__(a)

    def _on_odom(self, m):
        super()._on_odom(m)
        p = m.pose.pose.position
        q = m.pose.pose.orientation
        with self.r.lock:
            self.pos = (p.x, p.y, self.yaw_of((q.x, q.y, q.z, q.w)))
            self.v = m.twist.twist.linear.x

    def send_v(self, vx: float):
        m = self.Twist()
        m.header.stamp = self.r.node.get_clock().now().to_msg()
        m.header.frame_id = "base_link"
        m.twist.linear.x = float(vx)
        self.pub.publish(m)

    def clearance(self, sgn: int, xy) -> float:
        """진행 방향(sgn) 몸 끝에서 가장 가까운 장애물까지 거리 (몸 폭 ±0.18 m 띠 안, m)."""
        return self.clearance_scan(sgn, xy)[0]

    def clearance_scan(self, sgn: int, xy):
        """(clearance, 스캔 시각). 같은 스캔인지 구분해 연속 스캔 판정에 쓴다."""
        with self.r.lock:
            if not self.scans:
                return 0.0, None
            _, r, m = self.scans[-1]
        stamp = (m.header.stamp.sec, m.header.stamp.nanosec)
        a = m.angle_min + m.angle_increment * np.arange(len(r))
        ok = np.isfinite(r) & (r > max(m.range_min, 0.12)) & (r < 3.0)
        x = r[ok] * np.cos(a[ok]) + xy[0]
        y = r[ok] * np.sin(a[ok]) + xy[1]
        band = np.abs(y) < 0.18
        if sgn > 0:
            d = x[band & (x > 0)] - BODY_FRONT
        else:
            d = -x[band & (x < 0)] - BODY_REAR
        return (float(d.min()) if d.size else 3.0), stamp


def wait_still_v(rig: LinRig, t_limit: float):
    """0 명령을 보내며 0.5 s 동안 |v| < 0.005 m/s, |ω| < 0.02 이면 정지."""
    still = None
    while still is None or time.time() - still < 0.5:
        rig.send_v(0.0)
        if abs(rig.get("v")) > 0.005 or abs(rig.get("imu_rate")) > 0.02:
            still = None
        elif still is None:
            still = time.time()
        if time.time() > t_limit:
            raise RuntimeError("정지 확인 실패")
        time.sleep(0.02)


def move(rig: LinRig, target: float, a, xy) -> dict:
    """odom 진행 거리가 target(m) 이 될 때까지 직진.

    --profile 없음: speed 로 가다가 남은 거리가 speed·brake_time 이하면 0 (고정 선행)
    --profile     : 감속 계획 + 피드백 (profile_speed / should_stop), 섰을 때 남은 거리가 profile_done 을
                    넘으면 같은 방식으로 이어서 맞춘다 (최대 3 번)."""
    sgn = 1 if target > 0 else -1
    with rig.r.lock:
        x0, y0, yaw0 = rig.pos
    imu0, odo_yaw0, t0 = rig.get("imu_yaw"), rig.odom_total(), time.time()
    limit = t0 + abs(target) / max(a.speed * 0.5, 0.02) + 8
    peak, v_stop, d_stop, finish_n = 0.0, None, None, 0
    close_n, close_stamp = 0, None           # 여유 부족이 연속 몇 스캔인지 (한 스캔 튐은 무시)

    def prog():
        with rig.r.lock:
            x, y, _ = rig.pos
            v = rig.v
        return sgn * odom_progress(x0, y0, yaw0, x, y), v

    while True:
        if time.time() > limit or rig.stale():
            rig.stop()
            raise RuntimeError(f"직진 중단: {rig.stale() or '시간 초과'}")
        c, stamp = rig.clearance_scan(sgn, xy)
        if c >= a.clear:
            close_n = 0
        elif stamp != close_stamp:
            close_n, close_stamp = close_n + 1, stamp
        if close_n >= 2:
            rig.stop()
            raise RuntimeError(f"직진 중단: 진행 방향 장애물 {c * 100:.0f} cm (연속 2 스캔)")
        d, v = prog()
        e = abs(target) - d                  # + = 아직 남음, − = 넘침
        go = 1 if e > 0 else -1              # 목표 쪽 (넘쳤으면 되돌아감)
        v_tow = sgn * go * v                 # 목표 쪽으로의 속도 (+ = 다가감)
        peak = max(peak, abs(v))
        if a.profile:
            stop_now = v_tow >= 0 and should_stop(abs(e), v_tow, a.profile_delay, a.profile_stop_decel,
                                                  a.profile_tol / 1000)
        else:
            stop_now = e <= abs(v) * a.brake_time
        if stop_now:
            if v_stop is None:
                v_stop, d_stop = abs(v), d
            settle = time.time() + 3.0
            while (abs(rig.get("v")) > 0.005) and time.time() < settle:
                rig.send_v(0.0)
                time.sleep(0.02)
            d, _ = prog()
            e = abs(target) - d
            if not a.profile or abs(e) * 1000 <= a.profile_done or finish_n >= 3:
                break
            finish_n += 1                    # 모자라거나 넘쳤으면 같은 규칙으로 이어서 (넘치면 반대로)
            continue
        if a.profile:
            vc = profile_speed(abs(e), v_tow, a.profile_accel, a.profile_delay, a.profile_vmin, a.speed)
            rig.send_v(sgn * go * vc)
        else:
            rig.send_v(sgn * a.speed)
        time.sleep(0.02)
    t_move = time.time() - t0
    wait_still_v(rig, time.time() + 5)
    d, _ = prog()
    with rig.r.lock:
        x, y, _ = rig.pos
    return {"odom": sgn * d, "odom_xy": (x - x0, y - y0, yaw0), "imu_yaw": rig.get("imu_yaw") - imu0,
            "odom_yaw": rig.odom_total() - odo_yaw0, "move_s": t_move, "peak": peak,
            "v_stop": v_stop or 0.0, "coast": (d - d_stop) if d_stop is not None else 0.0,
            "stop_err": d - abs(target), "finish_n": finish_n}


def cmd_check(a) -> int:
    rig = LinRig(a)
    try:
        if not rig.r.wait(["scan", "imu", "odom"]):
            return 1
        ok = rig.gate_ok()
        print(f"Gate 가 {a.cmd_topic} 구독: {'예' if ok else '아니오'}")
        xy, src = rig.scan_xy()
        print(f"레이저 위치 (base 기준): x {xy[0] * 1000:+.1f} mm, y {xy[1] * 1000:+.1f} mm  [{src}]")
        print(f"앞 여유 {rig.clearance(1, xy) * 100:.0f} cm, 뒤 여유 {rig.clearance(-1, xy) * 100:.0f} cm (몸 끝 기준)")
        s = static_phase(rig, a.static)
        print(f"정지 ICP: 이동 {s['icp_noise_mm']:.1f} mm, 각 {s['icp_noise_deg']:+.3f}°, 잔차 {s['icp_rmse_mm']:.1f} mm")
        ok &= s["icp_noise_mm"] <= 5
        print("결과:", "준비됨" if ok else "확인 필요")
        return 0 if ok else 1
    finally:
        rig.close()


def cmd_run(a) -> int:
    plan = parse_plan(a.plan)
    if not 0 < a.speed <= 0.26:
        print("--speed 는 0~0.26 m/s (Gate·하드웨어 상한)", file=sys.stderr)
        return 2
    out = a.out or os.path.join(os.environ.get("LV3_RUN_DIR") or os.path.expanduser("~/lv3_runs"), a.run_id)
    os.makedirs(out, exist_ok=False)
    rig = LinRig(a)
    rows, scans_saved, meta, s, xy, xy_src = [], {}, {}, None, None, None
    try:
        if not rig.r.wait(["scan", "imu", "odom"]):
            return 1
        if not rig.gate_ok():
            print(f"Safety Gate 가 {a.cmd_topic} 를 구독하지 않음 → 시작하지 않습니다.", file=sys.stderr)
            return 1
        xy, xy_src = rig.scan_xy()
        need = max([sum(plan[:i + 1]) for i in range(len(plan))] + [0])
        back = -min([sum(plan[:i + 1]) for i in range(len(plan))] + [0])
        print(f"[{a.run_id}] 계획 {plan} m, {a.speed} m/s{' profile' if a.profile else ''}. "
              f"앞 여유 {rig.clearance(1, xy):.2f} m (필요 {need + a.clear:.2f}), "
              f"뒤 {rig.clearance(-1, xy):.2f} m (필요 {back + a.clear:.2f})")
        if rig.clearance(1, xy) < need + a.clear or rig.clearance(-1, xy) < back + a.clear:
            print("공간 부족 → 시작하지 않습니다.", file=sys.stderr)
            return 1
        s = static_phase(rig, a.static)
        rig.bias = s["bias"]
        print(f"  자이로 영점 {s['bias']:+.5f} rad/s, 정지 ICP {s['icp_noise_mm']:.1f} mm / {s['icp_noise_deg']:+.3f}°")
        prev_r, prev_m = rig.still_scan()
        scans_saved["stop00"] = prev_r
        meta = {"angle_min": prev_m.angle_min, "angle_increment": prev_m.angle_increment,
                "range_min": prev_m.range_min, "range_max": prev_m.range_max, "frame": prev_m.header.frame_id}
        for k, tgt in enumerate(plan, 1):
            m = move(rig, tgt, a, xy)
            cur_r, cur_m = rig.still_scan()
            scans_saved[f"stop{k:02d}"] = cur_r
            # 초기값: 레이저가 odom 만큼 앞(뒤)으로 → 이전 스캔 기준 현재 레이저 ≈ (odom, 0)
            icp = icp2d(rig.points(cur_r, cur_m), rig.points(prev_r, prev_m), init=(m["imu_yaw"], m["odom"], 0.0))
            bx, by, byaw = base_motion(icp["theta"], (icp["tx"], icp["ty"]), xy)
            row = {"k": k, "target_mm": round(tgt * 1000, 1), "odom_mm": round(m["odom"] * 1000, 1),
                   "lidar_mm": round(bx * 1000, 1), "lateral_mm": round(by * 1000, 1),
                   "lidar_yaw_deg": round(math.degrees(byaw), 3), "imu_yaw_deg": round(math.degrees(m["imu_yaw"]), 3),
                   "odom_yaw_deg": round(math.degrees(m["odom_yaw"]), 3),
                   "icp_rmse_mm": round(icp["rmse"] * 1000, 1), "icp_pairs": icp["pairs"],
                   "move_s": round(m["move_s"], 2), "peak_v": round(m["peak"], 3), "v_at_stop": round(m["v_stop"], 3),
                   "coast_mm": round(m["coast"] * 1000, 1),
                   "stop_err_mm": round((abs(bx) - abs(tgt)) * 1000, 1), "finish_n": m["finish_n"]}
            rows.append(row)
            print(f"  #{k:02d} 목표 {row['target_mm']:+.0f} mm | LiDAR {row['lidar_mm']:+.1f} odom {row['odom_mm']:+.1f} "
                  f"옆 {row['lateral_mm']:+.1f} mm | 방향 LiDAR {row['lidar_yaw_deg']:+.2f}° IMU {row['imu_yaw_deg']:+.2f}° "
                  f"odom {row['odom_yaw_deg']:+.2f}° | 최고 {row['peak_v']:.3f} m/s, 정지 요청 때 {row['v_at_stop']:.3f}, "
                  f"이후 {row['coast_mm']:.0f} mm | 오차 {row['stop_err_mm']:+.1f} mm 마무리 {row['finish_n']} | "
                  f"{row['move_s']:.2f} s")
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
    s = summarize(rows) if rows else {}
    run = {
        "run_id": a.run_id, "run_kind": "practice", "test_type": "unit_linear_calib", "env": "real",
        "mission_version": a.mission_version, "input_source": "live_sensor", "commit": git_commit(),
        "operator": a.operator, "t_start": a.t_start, "t_end": dt.datetime.now().astimezone().isoformat(timespec="seconds"),
        "expected": "정지마다 ICP 수렴, LiDAR 이동 거리·방향 변화 기록",
        "outcome": "pass" if status == "completed" else "fail", "status": status,
        "interventions": [], "bag": a.bag or "", "video": a.video or "",
        "settings": {k: getattr(a, k) for k in ("plan", "speed", "brake_time", "profile", "profile_accel",
                                                 "profile_stop_decel", "profile_delay", "profile_vmin", "profile_tol",
                                                 "profile_done", "clear", "floor")}
        | {"scan_xy_m": list(xy) if xy else None, "scan_xy_source": xy_src},
        "measurements": {"static": static, "summary": s, "corrections": corrections(s)},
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
    c = corrections(s, a.rot_ratio)
    names = ", ".join(os.path.basename(os.path.normpath(d)) for d in a.runs)
    lines = [f"# 직진 보정 요약 ({names})", "",
             "| 방향 | 회 | odom 과다 (mm) | 실제/odom | 휨 (°/m, + 왼쪽) | IMU 휨 | odom 휨 | 옆 밀림 (mm/m) "
             "| 정지 오차 (mm) | 정지 요청 때 속도 | 이후 이동 (mm) | 최고 속도 | 시간 (s) | 마무리 |",
             "|---|---|---|---|---|---|---|---|---|---|---|---|---|---|"]
    for k, v in s.items():
        lines.append(f"| {k} | {v['n']} | {v['odom_err_mm']:+.1f} | {v['scale']:.4f} (±{v['scale_std']:.4f}) "
                     f"| {v['yaw_deg_per_m']:+.2f} (±{v['yaw_deg_per_m_std']:.2f}) | {v['imu_yaw_deg_per_m']:+.2f} "
                     f"| {v['odom_yaw_deg_per_m']:+.2f} | {v['lateral_mm_per_m']:+.1f} "
                     f"| {v['stop_err_mm']:+.1f} ± {v['stop_err_std']:.1f} (최대 {v['stop_err_max']:.1f}) "
                     f"| {v['v_at_stop']:.3f} | {v['coast_mm']:.1f} | {v['peak_v']:.3f} | {v['move_s']:.2f} "
                     f"| {v['finish_n']:.1f} |")
    lines += ["", "diff_drive_controller 보정값 제안:", "```yaml"]
    lines += [f"{k}: {v:.4f}" for k, v in c.items()]
    lines += ["```", "", "measurements.yaml `odometry.straight` 에 붙일 줄 (actual = LiDAR):", "```yaml"]
    lines += [f"    - {{odom_mm: {abs(float(r['odom_mm'])):.1f}, actual_mm: {abs(float(r['lidar_mm'])):.1f}}}"
              for r in rows]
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
        q.add_argument("--max-range", type=float, default=8.0)
        q.add_argument("--static", type=float, default=10.0, help="정지 측정 시간 [s]")
        q.add_argument("--gyro-scale-ccw", type=float, default=1.0015)
        q.add_argument("--gyro-scale-cw", type=float, default=1.0015)
    q = sp.choices["run"]
    q.add_argument("--run-id", required=True, help="예: 20261203-LIN-001")
    q.add_argument("--plan", default="0.5,-0.5,0.5,-0.5,0.5,-0.5", help="m, + = 전진")
    q.add_argument("--speed", type=float, default=0.10, help="m/s (상한 0.26)")
    q.add_argument("--brake-time", type=float, default=0.0, help="고정 선행: 남은 거리 ≤ 속도×이 값 이면 정지 [s]")
    q.add_argument("--profile", action="store_true", help="감속 계획 + 피드백")
    q.add_argument("--profile-accel", type=float, default=0.45, help="계획 감속도 [m/s²] (Gate 0.5 보다 조금 낮게)")
    q.add_argument("--profile-stop-decel", type=float, default=0.5, help="0 명령 뒤 실제 감속도 [m/s²]")
    q.add_argument("--profile-delay", type=float, default=0.11, help="명령→바퀴 지연 [s] (회전 실측 0.11)")
    q.add_argument("--profile-vmin", type=float, default=0.02, help="끝부분 최소 속도 [m/s]")
    q.add_argument("--profile-tol", type=float, default=1.0, help="정지 판단 여유 [mm]")
    q.add_argument("--profile-done", type=float, default=5.0, help="섰을 때 남은 거리가 이보다 크면 이어서 맞춤 [mm]")
    q.add_argument("--clear", type=float, default=0.10, help="진행 방향 몸 끝 ↔ 장애물 최소 여유 [m]")
    q.add_argument("--pause", type=float, default=1.5)
    q.add_argument("--operator", default=os.environ.get("USER", ""))
    q.add_argument("--mission-version", default="v1")
    q.add_argument("--floor", default="")
    q.add_argument("--bag", default="")
    q.add_argument("--video", default="")
    q.add_argument("--notes", default="")
    q.add_argument("--out", default="")
    q = sp.add_parser("analyze")
    q.add_argument("runs", nargs="+")
    q.add_argument("--rot-ratio", type=float, default=0.904,
                   help="제자리 회전 실제/odom (docs/rotation_calibration.md, 12-03 카펫 0.904)")
    q.add_argument("--out", default="")
    a = p.parse_args(argv)
    if a.cmd == "run":
        a.t_start = dt.datetime.now().astimezone().isoformat(timespec="seconds")
    return {"check": cmd_check, "run": cmd_run, "analyze": cmd_analyze}[a.cmd](a)


if __name__ == "__main__":
    sys.exit(main())

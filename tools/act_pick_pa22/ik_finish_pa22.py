"""pa22-adapted measured-object IK finish for the last centimetres.

Ports tools/act_pick/ik_finish.py to the pa22 (lens) joint convention:
  q_urdf = q_pa22 - PA22_ZERO
  q_pa22 = q_urdf + PA22_ZERO

All public planner/trajectory functions accept and return pa22 joint angles
and validate against pa22 LIMITS (minus SafetyGate margin) and floor_z.
"""
from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import joint_zero  # noqa: E402

HERE = Path(__file__).resolve().parent
PA22_JOINTS = ("joint1", "joint2", "joint3", "joint4")
# pa22 (lens) zero offset relative to team URDF: q_urdf = q_pa22 - PA22_ZERO.
PA22_ZERO = np.array([-2.356, -0.788, -0.764, -0.072], dtype=float)
# pa22 URDF limits (matches act_runner.LIMITS; SafetyGate enforces MARGIN = 0.05).
PA22_LIMITS = joint_zero.narrow({  # 로봇 URDF 가 더 좁으면 그쪽으로 (PICK_URDF_LIMITS)
    "joint1": (-4.7124, -1.5708),
    "joint2": (-2.95, 1.5708),
    "joint3": (-1.75, 1.3823),
    "joint4": (-1.30, 2.0420),
})
DEFAULT_URDF = HERE.parents[1] / "models/robot/recycle_bot.urdf"  # 이 저장소의 URDF (pa22 절대 경로 대신)
LENGTH = {"can": 0.146, "pet": 0.182, "carton": 0.137}
# LiDAR dome center in base_footprint and minimum safe clearance for wrist/camera/tip links.
LIDAR_CENTER = np.array([-0.064, 0.0, 0.15], dtype=float)
LIDAR_MIN_DIST = 0.095
LIDAR_CHECK_LINKS = ("link5", "end_effector_link", "camera_link")


def _import_kinematics():
    candidates = [
        HERE.parent / "PA_james_test/PA_lv3_assignment_james/tools/analysis",
        HERE.parent / "analysis",
    ]
    for path in candidates:
        if path.is_dir() and str(path) not in sys.path:
            sys.path.insert(0, str(path))
    from arm_ik import ArmModel  # noqa: E402
    from urdf_kin import Robot  # noqa: E402

    return Robot, ArmModel


def pa22_to_urdf(q_pa22) -> np.ndarray:
    return np.asarray(q_pa22, dtype=float) - PA22_ZERO


def urdf_to_pa22(q_urdf) -> np.ndarray:
    return np.asarray(q_urdf, dtype=float) + PA22_ZERO


def gate_ok(q_pa22, margin: float = 0.06, limits=PA22_LIMITS) -> bool:
    """True when all 4 joints lie strictly inside pa22 limits minus SafetyGate margin."""
    for name, val in zip(PA22_JOINTS, q_pa22):
        if not math.isfinite(float(val)):
            return False
        lo, hi = limits[name]
        if val < lo + margin or val > hi - margin:
            return False
    return True


def decode_depth(raw: bytes) -> np.ndarray | None:
    """Decode ROS compressedDepth PNG payload into depth in metres."""
    import cv2

    k = raw.find(b"\x89PNG")
    d = cv2.imdecode(np.frombuffer(raw[max(k, 0):], np.uint8), cv2.IMREAD_UNCHANGED)
    return None if d is None else d.astype(float) / 1000.0


def lying_mid(along: np.ndarray, length: float | None) -> float:
    near, far = np.percentile(along, 3), np.percentile(along, 97)
    if length and far - near < 0.8 * length:
        return float(far - 0.5 * length)
    return float(0.5 * (near + far))


def classify_lying(
    depth_m: np.ndarray,
    K,
    T_base_opt: np.ndarray,
    box,
    mask: np.ndarray | None = None,
    z_thresh: float = 0.092,
) -> tuple[bool, float, int]:
    """Auto-detect whether target is lying (< z_thresh) or standing (>= z_thresh) from 3D height.

    Returns (is_lying, estimated_top_z_m, n_depth_points).
    """
    h_img, w_img = depth_m.shape
    mask_bool = None
    if mask is not None:
        m = np.asarray(mask)
        if m.ndim == 3:
            m = m[..., 0]
        if m.shape[:2] != (h_img, w_img):
            import cv2
            m = cv2.resize(m.astype(np.uint8), (w_img, h_img), interpolation=cv2.INTER_NEAREST)
        mask_bool = m > 0

    x1, y1, x2, y2 = box
    w, h = x2 - x1, y2 - y1
    if mask_bool is not None and int(mask_bool.sum()) >= 40:
        use_mask = mask_bool
        try:
            import cv2
            eroded = cv2.erode(mask_bool.astype(np.uint8), np.ones((3, 3), np.uint8), iterations=1) > 0
            if int(eroded.sum()) >= 40:
                use_mask = eroded
        except Exception:
            pass
        V, U = np.nonzero(use_mask)
        if len(U) > 4000:
            step = max(1, len(U) // 4000)
            U, V = U[::step], V[::step]
    else:
        us = np.arange(int(x1 + 0.15 * w), int(x2 - 0.15 * w) + 1, 2)
        vs = np.arange(int(y1 + 0.05 * h), int(y2 - 0.05 * h) + 1, 2)
        if len(us) == 0 or len(vs) == 0:
            return (w > 1.15 * max(1.0, h)), 0.055, 0
        U, V = np.meshgrid(us, vs)
        U, V = U.clip(0, w_img - 1).ravel(), V.clip(0, h_img - 1).ravel()

    Z = depth_m[V, U]
    ok = (Z > 0.17) & (Z < 1.5)
    if ok.sum() >= 20:
        ok &= Z > np.median(Z[ok]) - 0.09
    if ok.sum() < 20:
        # Transparent lying bottles often drop stereo depth completely; mask-ray fallback requires lying=True.
        return True, 0.055, int(ok.sum())
    pts_cam = np.stack([
        (U[ok] - K[2]) * Z[ok] / K[0],
        (V[ok] - K[5]) * Z[ok] / K[4],
        Z[ok],
        np.ones(int(ok.sum())),
    ])
    W = (T_base_opt @ pts_cam)[:3].T
    keep = (W[:, 2] > 0.015) & (W[:, 2] < 0.30)
    W = W[keep]
    if len(W) < 20:
        return True, 0.055, int(len(W))
    top_z = float(np.percentile(W[:, 2], 90))
    return (top_z < z_thresh), top_z, int(len(W))


def localize(
    depth_m: np.ndarray,
    K,
    T_base_opt: np.ndarray,
    box,
    radius: float = 0.033,
    lying: bool = False,
    length: float | None = None,
    mask: np.ndarray | None = None,
):
    """Estimate (axis_xy, top_z, n_points) in base_footprint from aligned depth + Lens-0 box/mask."""
    h_img, w_img = depth_m.shape[:2]
    mask_bool = None
    if mask is not None:
        m = np.asarray(mask)
        if m.ndim == 3:
            m = m[..., 0]
        if m.shape[:2] != (h_img, w_img):
            import cv2
            m = cv2.resize(m.astype(np.uint8), (w_img, h_img), interpolation=cv2.INTER_NEAREST)
        mask_bool = m > 0

    x1, y1, x2, y2 = box
    w, h = x2 - x1, y2 - y1
    if lying and mask_bool is not None and int(mask_bool.sum()) >= 20:
        # Lying objects can sit diagonally or next to the gripper finger; sample inside Lens-0 mask at stride 1.
        use_mask = mask_bool
        try:
            import cv2
            for iters in (2, 1):
                eroded = cv2.erode(mask_bool.astype(np.uint8), np.ones((3, 3), np.uint8), iterations=iters) > 0
                if int(eroded.sum()) >= 40:
                    use_mask = eroded
                    break
        except Exception:
            pass
        V, U = np.nonzero(use_mask)
    elif lying:
        us = np.arange(int(x1 + 0.1 * w), int(x2 - 0.1 * w) + 1, 1)
        vs = np.arange(int(y1 + 0.1 * h), int(y2 - 0.1 * h) + 1, 1)
        if len(us) == 0 or len(vs) == 0:
            return None
        U, V = np.meshgrid(us, vs)
        U, V = U.clip(0, w_img - 1).ravel(), V.clip(0, h_img - 1).ravel()
    else:
        us = np.arange(int(x1 + 0.3 * w), int(x2 - 0.3 * w) + 1, 2)
        vs = np.arange(int(y1 + 0.05 * h), int(y2 - 0.05 * h) + 1, 2)
        if len(us) == 0 or len(vs) == 0:
            return None
        U, V = np.meshgrid(us, vs)
        U, V = U.clip(0, w_img - 1).ravel(), V.clip(0, h_img - 1).ravel()
        if mask_bool is not None:
            in_m = mask_bool[V, U]
            if int(in_m.sum()) >= 50:
                U, V = U[in_m], V[in_m]

    if len(U) == 0:
        return None
    cam = T_base_opt[:3, 3]

    def _lying_mask_fallback(top_est: float, n_depth: int):
        vs_m, us_m = np.nonzero(mask_bool)
        uc, vc = float(np.mean(us_m)), float(np.mean(vs_m))
        d_cam = np.array([(uc - K[2]) / K[0], (vc - K[5]) / K[4], 1.0], dtype=float)
        d_w = T_base_opt[:3, :3] @ d_cam
        z_plane = min(0.045, max(0.030, 0.65 * top_est))
        if d_w[2] < -0.05:
            t_hit = (z_plane - cam[2]) / d_w[2]
            if 0.12 < t_hit < 1.5:
                return (cam + t_hit * d_w)[:2], top_est, n_depth
        return None

    def _standing_mask_fallback(top_est: float, n_depth: int):
        vs_m, us_m = np.nonzero(mask_bool)
        # Lower-middle portion of a standing bottle mask corresponds to z ~ 0.055 m
        v_cut = np.percentile(vs_m, 65)
        low = vs_m >= v_cut
        uc = float(np.mean(us_m[low])) if np.any(low) else float(np.mean(us_m))
        vc = float(np.mean(vs_m[low])) if np.any(low) else float(np.mean(vs_m))
        d_cam = np.array([(uc - K[2]) / K[0], (vc - K[5]) / K[4], 1.0], dtype=float)
        d_w = T_base_opt[:3, :3] @ d_cam
        z_plane = 0.055
        if d_w[2] < -0.05:
            t_hit = (z_plane - cam[2]) / d_w[2]
            if 0.12 < t_hit < 1.5:
                return (cam + t_hit * d_w)[:2], top_est, n_depth
        return None

    can_mask_ray = mask_bool is not None and int(mask_bool.sum()) >= 500

    Z = depth_m[V, U]
    ok = (Z > 0.17) & (Z < 1.5)
    if ok.sum() >= 20:
        ok &= Z > np.median(Z[ok]) - 0.09
    if ok.sum() < 20:
        if can_mask_ray:
            return _lying_mask_fallback(0.055, 0) if lying else _standing_mask_fallback(0.145, 0)
        return None
    pts_cam = np.stack([
        (U[ok] - K[2]) * Z[ok] / K[0],
        (V[ok] - K[5]) * Z[ok] / K[4],
        Z[ok],
        np.ones(int(ok.sum())),
    ])
    W = (T_base_opt @ pts_cam)[:3].T
    if lying:
        # Reject both floor points (<=1.2 cm) and foreground stereo/gripper outliers (>=9.5 cm).
        keep = (W[:, 2] > 0.012) & (W[:, 2] < 0.095)
    else:
        keep = W[:, 2] > 0.015
    W, Zc = W[keep], Z[ok][keep]
    if len(W) < 20:
        if can_mask_ray:
            return _lying_mask_fallback(0.055, int(len(W))) if lying else _standing_mask_fallback(0.145, int(len(W)))
        return None
    front = W[Zc <= np.percentile(Zc, 30) + 0.02]
    surf = np.median(front, axis=0)
    ray = surf[:2] - cam[:2]
    norm = float(np.linalg.norm(ray))
    if norm < 1e-6:
        return None
    ray = ray / norm
    axis_xy = surf[:2] + ray * radius
    if lying:
        if mask_bool is not None and int(mask_bool.sum()) >= 20:
            # Transparent lying PET bottles have patchy stereo depth; intersect the full RGB mask
            # centroid ray with z = max(0.030, 0.65 * top) so missing depth on one end never shifts XY.
            res = _lying_mask_fallback(float(np.percentile(W[:, 2], 85)), len(W))
            if res is not None:
                return res
        rel = W[:, :2] - cam[:2]
        side = np.array([-ray[1], ray[0]])
        along = rel @ ray
        mid = lying_mid(along, length) if y2 >= h_img - 10 else float(0.5 * (np.percentile(along, 3) + np.percentile(along, 97)))
        axis_xy = cam[:2] + ray * mid + side * float(np.median(rel @ side))
    return axis_xy, float(np.percentile(W[:, 2], 95)), len(W)


def analyze_mask_grasp(
    depth_m: np.ndarray,
    K,
    T_base_opt: np.ndarray,
    mask: np.ndarray | None,
    axis_xy,
    j1_xy=(-0.08, 0.0),
    z_plane: float = 0.035,
    max_jaw_m: float = 0.068,
) -> dict | None:
    """Estimate object footprint (major/minor length, jaw span, orbit angle) in base_footprint.

    Uses valid 3D depth points inside the Lens-0 mask when available, and falls back to
    camera-ray intersection with z=z_plane for transparent/0-depth objects.
    """
    if mask is None:
        return None
    h_img, w_img = depth_m.shape[:2]
    m = np.asarray(mask)
    if m.ndim == 3:
        m = m[..., 0]
    if m.shape[:2] != (h_img, w_img):
        import cv2
        m = cv2.resize(m.astype(np.uint8), (w_img, h_img), interpolation=cv2.INTER_NEAREST)
    mask_bool = m > 0
    if int(mask_bool.sum()) < 40:
        return None

    V, U = np.nonzero(mask_bool)
    if len(U) > 2000:
        step = max(1, len(U) // 2000)
        U, V = U[::step], V[::step]

    Z = depth_m[V, U]
    ok = (Z > 0.17) & (Z < 1.5)
    pts_xy = None
    source = "depth"
    if int(ok.sum()) >= 40:
        ok &= Z > np.median(Z[ok]) - 0.09
    if int(ok.sum()) >= 40:
        pts_cam = np.stack([
            (U[ok] - K[2]) * Z[ok] / K[0],
            (V[ok] - K[5]) * Z[ok] / K[4],
            Z[ok],
            np.ones(int(ok.sum())),
        ])
        W = (T_base_opt @ pts_cam)[:3].T
        keep = (W[:, 2] > 0.012) & (W[:, 2] < 0.30)
        if int(keep.sum()) >= 40:
            pts_xy = W[keep, :2]

    if pts_xy is None:
        source = "mask_ray"
        cam = T_base_opt[:3, 3]
        d_cam = np.stack([(U - K[2]) / K[0], (V - K[5]) / K[4], np.ones(len(U))], axis=0)
        d_w = (T_base_opt[:3, :3] @ d_cam).T
        valid_ray = d_w[:, 2] < -0.05
        if int(valid_ray.sum()) < 40:
            return None
        d_w = d_w[valid_ray]
        t_hit = (z_plane - cam[2]) / d_w[:, 2]
        in_range = (t_hit > 0.12) & (t_hit < 1.5)
        if int(in_range.sum()) < 40:
            return None
        pts_xy = cam[:2] + t_hit[in_range, None] * d_w[in_range, :2]

    ray = np.asarray(axis_xy, dtype=float)[:2] - np.asarray(j1_xy, dtype=float)[:2]
    rn = float(np.linalg.norm(ray))
    if rn < 1e-6:
        return None
    ray = ray / rn
    jaw = np.array([-ray[1], ray[0]], dtype=float)

    centered = pts_xy - np.median(pts_xy, axis=0)
    cov = np.cov(centered, rowvar=False)
    vals, vecs = np.linalg.eigh(cov)
    v_maj = vecs[:, 1]
    v_min = vecs[:, 0]

    proj_maj = centered @ v_maj
    proj_min = centered @ v_min
    proj_jaw = centered @ jaw
    major_len = float(np.percentile(proj_maj, 95) - np.percentile(proj_maj, 5))
    minor_len = float(np.percentile(proj_min, 95) - np.percentile(proj_min, 5))
    jaw_span = float(np.percentile(proj_jaw, 95) - np.percentile(proj_jaw, 5))

    dot_mr = float(np.dot(v_maj, ray))
    v_dir = v_maj if dot_mr >= 0.0 else -v_maj
    angle_off = float(math.acos(min(1.0, max(-1.0, abs(dot_mr)))))
    orbit_rad = float(math.atan2(
        ray[0] * v_dir[1] - ray[1] * v_dir[0],
        ray[0] * v_dir[0] + ray[1] * v_dir[1],
    ))

    graspable_now = jaw_span <= max_jaw_m
    graspable_after_orbit = minor_len <= max_jaw_m
    if graspable_now:
        status = "ok"
    elif graspable_after_orbit and major_len > 1.2 * max(minor_len, 1e-4):
        status = "orbit_needed"
    else:
        status = "too_wide"

    return {
        "source": source,
        "n_pts": int(len(pts_xy)),
        "major_len_m": round(major_len, 4),
        "minor_len_m": round(minor_len, 4),
        "jaw_span_m": round(jaw_span, 4),
        "max_jaw_m": float(max_jaw_m),
        "angle_off_deg": round(math.degrees(angle_off), 1),
        "orbit_deg": round(math.degrees(orbit_rad), 1),
        "orbit_rad": round(orbit_rad, 4),
        "graspable_now": bool(graspable_now),
        "graspable_after_orbit": bool(graspable_after_orbit),
        "status": status,
    }


def sane(
    axis_xy,
    top: float,
    npts: int,
    lying: bool,
    min_x: float | None = None,
    used_mask: bool = False,
) -> str | None:
    """Return None if measurement passes physical safety bounds (allows crushed/varied shapes)."""
    min_pts = 0 if used_mask else (30 if lying else 50)
    if npts < min_pts:
        return f"only {npts} depth points"
    if min_x is not None:
        if axis_xy[0] < min_x:
            return f"object {axis_xy[0]:.3f} m in front of the base: too close (chassis/fingers)"
    else:
        # Check radial distance from joint1 (-0.08, 0) so swept +/-30 deg targets aren't falsely rejected.
        r_j1 = math.hypot(float(axis_xy[0]) + 0.08, float(axis_xy[1]))
        if r_j1 < 0.185 or float(axis_xy[0]) < 0.08:
            return f"object [{axis_xy[0]:.3f}, {axis_xy[1]:.3f}] (r={r_j1:.3f} m): too close (chassis/fingers)"
        if r_j1 > 0.345:
            return f"object [{axis_xy[0]:.3f}, {axis_xy[1]:.3f}] (r={r_j1:.3f} m): out of reach (>0.345 m)"
    if lying and not 0.015 <= top <= 0.15:
        return f"top {top:.3f} m outside lying range (0.015..0.15 m)"
    if not lying and not 0.05 <= top <= 0.30:
        return f"top {top:.3f} m outside standing range (0.05..0.30 m)"
    return None


class PA22Planner:
    """Analytic URDF FK/IK wrapper using pa22 joint angles and pa22 limits."""

    def __init__(self, urdf_path: Path | str = DEFAULT_URDF, limits=PA22_LIMITS, margin: float = 0.06):
        Robot, ArmModel = _import_kinematics()
        self.urdf_path = Path(urdf_path)
        self.robot = Robot.from_file(str(self.urdf_path))
        self.arm = ArmModel(self.robot)
        self.j1 = self.arm.T_base_j1[:3, 3]
        self.limits = limits
        self.margin = float(margin)

    def fk(self, q_pa22, tip: str = "end_effector_link", base: str = "base_footprint") -> np.ndarray:
        q_map = dict(zip(PA22_JOINTS, pa22_to_urdf(q_pa22)))
        return self.robot.fk(base, tip, q_map)

    def camera_optical_pose(self, q_pa22, T_link_opt: np.ndarray | None = None) -> np.ndarray:
        if T_link_opt is not None:
            return self.fk(q_pa22, tip="camera_link") @ np.asarray(T_link_opt, dtype=float)
        return self.fk(q_pa22, tip="camera_color_optical_frame")

    def tip(self, q_pa22) -> tuple[np.ndarray, float]:
        T = self.fk(q_pa22, tip="end_effector_link")
        tool = T[:3, 0]
        pitch = math.atan2(-float(tool[2]), math.hypot(float(tool[0]), float(tool[1])))
        return T[:3, 3].copy(), pitch

    def gate_ok(self, q_pa22, margin: float | None = None) -> bool:
        return gate_ok(q_pa22, self.margin if margin is None else margin, self.limits)

    def lidar_ok(self, q_pa22, min_dist: float = LIDAR_MIN_DIST) -> bool:
        """True when wrist/camera/tip links stay at least min_dist from the LiDAR dome."""
        for link in LIDAR_CHECK_LINKS:
            p = self.fk(q_pa22, tip=link)[:3, 3]
            if float(np.linalg.norm(p - LIDAR_CENTER)) < min_dist:
                return False
        return True

    def ik(self, target_xyz, pitch: float, near_pa22, margin: float | None = None) -> np.ndarray | None:
        near = np.asarray(near_pa22, dtype=float)
        best = None
        for sol in self.arm.solve(np.asarray(target_xyz, dtype=float), float(pitch), check_limits=False):
            q_u = np.array([sol.q[j] for j in PA22_JOINTS], dtype=float)
            q_p = urdf_to_pa22(q_u)
            if not self.gate_ok(q_p, margin):
                continue
            if best is None or np.sum(np.abs(q_p - near)) < np.sum(np.abs(best - near)):
                best = q_p
        return best


def _line(planner: PA22Planner, pre, grasp, pitch: float, q_pre, n: int, floor_z: float = 0.03):
    out, prev = [], np.asarray(q_pre, dtype=float)
    for k in range(1, n + 1):
        u = k / n
        p = pre + (grasp - pre) * (1.0 - (1.0 - u) ** 2)
        if floor_z > 0 and p[2] < floor_z - 1e-6:
            return None
        q = planner.ik(p, pitch, prev)
        if q is None or not planner.gate_ok(q) or not planner.lidar_ok(q):
            return None
        if floor_z > 0 and planner.tip(q)[0][2] < floor_z - 0.002:
            return None
        out.append(np.asarray(q, dtype=float))
        prev = out[-1]
    return out


def plan_grasp(
    planner: PA22Planner,
    axis_xy,
    top: float,
    near_pa22,
    grasp_height: float = 0.07,
    top_margin: float = 0.03,
    pitch_pref: float = 30.0,
    pregrasp: float = 0.07,
    lying: bool = False,
    lying_pitch: float = 75.0,
    tip_advance: float = 0.0,
    lateral_shift: float = 0.0,
    floor_z: float = 0.03,
):
    """Plan pre-grasp and grasp pose in pa22 joint space; returns dict or None."""
    z = min(grasp_height, top - top_margin)
    if lying:
        z, pitch_pref = min(0.055, max(floor_z, 0.5 * top + 0.005)), lying_pitch
    else:
        z = max(floor_z, z)
    xy = np.asarray(axis_xy, dtype=float).copy()
    yaw = math.atan2(xy[1] - planner.j1[1], xy[0] - planner.j1[0])
    if lateral_shift != 0.0:
        xy = xy + np.array([-math.sin(yaw), math.cos(yaw)]) * lateral_shift
        yaw = math.atan2(xy[1] - planner.j1[1], xy[0] - planner.j1[0])
    for pd in sorted(range(45 if lying else 0, 81, 5), key=lambda p: abs(p - pitch_pref)):
        p = math.radians(pd)
        d = np.array([math.cos(p) * math.cos(yaw), math.cos(p) * math.sin(yaw), -math.sin(p)])
        grasp = np.array([xy[0], xy[1], z]) + d * tip_advance
        if floor_z > 0 and grasp[2] < floor_z:
            continue
        pre = grasp - d * pregrasp
        qg = planner.ik(grasp, p, near_pa22)
        qp = planner.ik(pre, p, near_pa22) if qg is not None else None
        if (
            qg is not None
            and qp is not None
            and planner.gate_ok(qg)
            and planner.gate_ok(qp)
            and planner.lidar_ok(qg)
            and planner.lidar_ok(qp)
            and _line(planner, pre, grasp, p, qp, 12, floor_z=floor_z) is not None
        ):
            return dict(
                pitch=p,
                yaw=yaw,
                grasp=grasp,
                pre=pre,
                q_grasp=np.asarray(qg, dtype=float),
                q_pre=np.asarray(qp, dtype=float),
            )
    return None


def _quintic(x0, x1, v1, T: float, ts):
    M = np.array([[1, 1, 1], [3, 4, 5], [6, 12, 20]], dtype=float)
    u = np.asarray(ts, dtype=float) / T
    out = []
    for j in range(len(x0)):
        c3, c4, c5 = np.linalg.solve(M, [x1[j] - x0[j], v1[j] * T, 0.0])
        out.append(x0[j] + c3 * u ** 3 + c4 * u ** 4 + c5 * u ** 5)
    return np.array(out).T


def blend(
    planner: PA22Planner,
    pl: dict,
    q0_pa22,
    vmax: float = 0.55,
    approach_speed: float = 0.08,
    floor_z: float = 0.03,
):
    """Smooth joint-space blend q0 -> q_pre followed by straight Cartesian line to grasp."""
    pre, grasp = np.asarray(pl["pre"], dtype=float), np.asarray(pl["grasp"], dtype=float)
    q0 = np.asarray(q0_pa22, dtype=float)
    dist = float(np.linalg.norm(grasp - pre))
    T2 = max(0.8, 2.0 * dist / approach_speed)
    n2 = max(3, int(math.ceil(T2 / 0.1)))
    line = _line(planner, pre, grasp, pl["pitch"], pl["q_pre"], n2, floor_z=floor_z)
    if line is None:
        return None
    qp = np.asarray(pl["q_pre"], dtype=float)
    v_line = (line[0] - qp) / (T2 / n2)
    lo, hi = np.minimum(q0, qp) - 0.03, np.maximum(q0, qp) + 0.03
    seg = t1 = None
    T1 = peak = scale = 0.0
    for scale in (1.0, 0.6, 0.35, 0.15, 0.0):
        v1 = v_line * scale
        T1 = max(0.8, 1.875 * float(np.max(np.abs(qp - q0))) / vmax)
        for _ in range(12):
            n1 = max(2, int(math.ceil(T1 / 0.1)))
            t1 = [T1 * k / n1 for k in range(1, n1 + 1)]
            seg = _quintic(q0, qp, v1, T1, t1)
            peak = float(np.max(np.abs(np.diff(np.vstack([q0, seg]), axis=0)) / (T1 / n1)))
            if peak <= max(vmax, float(np.max(np.abs(v1)))) * 1.05:
                break
            T1 *= 1.15
        if np.all(seg >= lo) and np.all(seg <= hi):
            break
    pts = [np.asarray(p, dtype=float) for p in seg] + line
    times = t1 + [T1 + T2 * k / n2 for k in range(1, n2 + 1)]
    if any(not planner.gate_ok(q) or not planner.lidar_ok(q) for q in pts):
        return None
    if floor_z > 0 and any(planner.tip(q)[0][2] < floor_z - 0.002 for q in pts):
        return None
    return pts, times, dict(T1=T1, T2=T2, peak=peak, carry=scale, mode="blend")


def _minjerk(u):
    u = np.clip(u, 0.0, 1.0)
    return u ** 3 * (10.0 - 15.0 * u + 6.0 * u ** 2)


def direct(
    planner: PA22Planner,
    pl: dict,
    q0_pa22,
    vmax: float = 0.55,
    approach_speed: float = 0.08,
    lead: float = 0.15,
    dt: float = 0.1,
    floor_z: float = 0.03,
):
    """Single Cartesian cubic-Bezier approach from current tip directly onto the grasp axis."""
    q0 = np.asarray(q0_pa22, dtype=float)
    p0, ph0 = planner.tip(q0)
    grasp, pre, pitch = np.asarray(pl["grasp"], dtype=float), np.asarray(pl["pre"], dtype=float), float(pl["pitch"])
    d = grasp - pre
    d = d / np.linalg.norm(d)
    b2 = grasp - d * lead
    b1 = p0 + (b2 - p0) * 0.4
    u = np.linspace(0.0, 1.0, 400)[:, None]
    curve = (1 - u) ** 3 * p0 + 3 * (1 - u) ** 2 * u * b1 + 3 * (1 - u) * u ** 2 * b2 + u ** 3 * grasp
    seg = np.linalg.norm(np.diff(curve, axis=0), axis=1)
    s = np.concatenate([[0.0], np.cumsum(seg)])
    L = float(s[-1])
    if L < 0.045:
        return None
    tail = curve[s >= L - 0.06]
    off = tail - grasp
    if np.max(np.linalg.norm(off - np.outer(off @ d, d), axis=1)) > 0.004:
        return None
    s_pre = L - float(np.linalg.norm(grasp - pre))
    T = max(1.5, 1.875 * L / 0.25)
    for _ in range(15):
        n = max(4, int(math.ceil(T / dt)))
        times = [T * k / n for k in range(1, n + 1)]
        pts, prev, ok = [], q0, True
        for t in times:
            sv = L * float(_minjerk(t / T))
            p = np.array([np.interp(sv, s, curve[:, i]) for i in range(3)])
            ph = ph0 + (pitch - ph0) * float(_minjerk(sv / max(s_pre, 1e-6)))
            q = planner.ik(p, ph, prev)
            if q is None or not planner.gate_ok(q) or not planner.lidar_ok(q) or np.max(np.abs(q - prev)) > 0.5:
                ok = False
                break
            if floor_z > 0 and planner.tip(q)[0][2] < floor_z - 0.002:
                ok = False
                break
            pts.append(q)
            prev = q
        if not ok:
            return None
        peak = float(np.max(np.abs(np.diff(np.vstack([q0, pts]), axis=0)) / (T / n)))
        t_in = T * (1.0 - float(np.interp(1.0 - 0.04 / L, _minjerk(np.linspace(0, 1, 200)), np.linspace(0, 1, 200))))
        if peak <= vmax * 1.05 and 0.04 / max(t_in, 1e-6) <= approach_speed * 1.1:
            return pts, times, dict(T=T, L=L, peak=peak, mode="direct")
        T *= 1.15
    return None

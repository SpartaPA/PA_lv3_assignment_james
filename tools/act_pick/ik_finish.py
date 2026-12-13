"""Measured-object grasp for the last centimetres (2026-12-05).

ACT brings the arm near the object; this finishes with a computed move to a grasp measured from the Lens-0 box and
the wrist depth (same method as auto_demo.py, whose pre-grasp checks put both fingers evenly around a can).

  decode_depth(raw)                       compressedDepth bytes -> depth image in metres
  localize(d, K, T_base_opt, box, ...)    object axis (x, y) in base_footprint, top z, #points
  plan_grasp(P, axis_xy, top, near, ...)  grasp / pre-grasp tip points and joints (P = demo_core.Planner)
  blend(P, pl, q0, ...)                   one smooth trajectory q0 -> through the pre-grasp -> rest at the grasp
"""
import math

import numpy as np


def decode_depth(raw):
    import cv2
    k = raw.find(b"\x89PNG")
    d = cv2.imdecode(np.frombuffer(raw[max(k, 0):], np.uint8), cv2.IMREAD_UNCHANGED)
    return None if d is None else d.astype(float) / 1000.0


# body length of each class (its standing height measured on papimon, 2026-12-05)
LENGTH = {"can": 0.146, "pet": 0.182, "carton": 0.137}


def axis_cos(rel, ray, min_ratio=1.5):
    """|cos| of the angle between a lying object's long axis (main direction of its visible points on the floor
    plane) and the view ray. 1.0 (= along the ray, the old assumption) when the points are not clearly elongated."""
    c = rel - rel.mean(axis=0)
    evals, evecs = np.linalg.eigh(c.T @ c)
    if evals[0] <= 0.0 or math.sqrt(evals[1] / evals[0]) < min_ratio:
        return 1.0
    return float(abs(evecs[:, 1] @ ray))


def lying_mid(along, length, cos_t=1.0, radius=0.033):
    """centre along the view ray of a lying object: the middle of the visible extent, unless its near end is
    hidden (by the fingers in view) - then half the expected extent in front of the far end.
    expected extent along the ray = length·|cos θ| + diameter·|sin θ| (θ = long axis vs ray). The near end can only
    be hidden when the object is not across the ray (|cos θ| > 0.25, θ < 75°); across it the visible extent is about the
    diameter and its middle is the axis. 2026-12-10: with θ = 0 always assumed, a bottle lying across the ray was
    taken as hidden and its centre pulled 9 cm toward the robot → ik_finish 'too close'."""
    near, far = np.percentile(along, 3), np.percentile(along, 97)
    if length and abs(cos_t) > 0.25:
        expect = length * abs(cos_t) + 2.0 * radius * math.sqrt(max(0.0, 1.0 - cos_t * cos_t))
        if far - near < 0.8 * expect:
            return far - 0.5 * expect
    return 0.5 * (near + far)


def localize(d, K, T_base_opt, box, radius=0.033, lying=False, length=None):
    h_img, w_img = d.shape[:2]
    x1, y1, x2, y2 = box
    w, h = x2 - x1, y2 - y1
    us = np.arange(int(x1 + 0.3 * w), int(x2 - 0.3 * w) + 1, 2)
    vs = np.arange(int(y1 + 0.05 * h), int(y2 - 0.05 * h) + 1, 2)
    U, V = np.meshgrid(us, vs)
    U, V = U.clip(0, w_img - 1), V.clip(0, h_img - 1)
    Z = d[V, U]
    ok = (Z > 0.17) & (Z < 1.5)  # < 0.17 m: the gripper fingers in view (2026-12-05)
    if ok.sum() >= 20:  # flying pixels between a finger edge and the object sit well in front of it
        ok &= Z > np.median(Z[ok]) - 0.09
    if ok.sum() < 20:
        return None
    P = np.stack([(U[ok] - K[2]) * Z[ok] / K[0], (V[ok] - K[5]) * Z[ok] / K[4], Z[ok], np.ones(ok.sum())])
    W = (T_base_opt @ P)[:3].T
    keep = W[:, 2] > 0.015  # drop the floor
    W, Zc = W[keep], Z[ok][keep]
    if len(W) < 20:
        return None
    front = W[Zc <= np.percentile(Zc, 30) + 0.02]  # the face toward the camera
    surf = np.median(front, axis=0)
    cam = T_base_opt[:3, 3]
    ray = surf[:2] - cam[:2]
    ray /= np.linalg.norm(ray)
    axis_xy = surf[:2] + ray * radius
    if lying:  # middle of the visible length along the view ray
        rel = W[:, :2] - cam[:2]
        side = np.array([-ray[1], ray[0]])
        along = rel @ ray
        mid = lying_mid(along, length, axis_cos(rel, ray), radius)
        axis_xy = cam[:2] + ray * mid + side * float(np.median(rel @ side))
    return axis_xy, float(np.percentile(W[:, 2], 95)), len(W)


def floor_level(d, K, T, boxes=(), step=8, seed=0):
    """Fit the floor in one depth image and return (T', tilt_deg, inliers) with T' = C @ T levelling that floor to z = 0,
    or None. T: frame (odom or base_footprint) <- optical. The camera pitch from arm FK is 3-6 deg off on pa3
    (2026-12-13, sag grows with arm extension), which put floor-ray positions 7-28 cm short; one frame's floor
    removes it whatever the error is. C rotates about the camera (no yaw) and shifts z."""
    h_img, w_img = d.shape[:2]
    V, U = np.mgrid[0:h_img:step, 0:w_img:step]
    keep = np.ones(U.shape, bool)
    for x1, y1, x2, y2 in boxes:  # objects are not floor
        keep &= ~((U >= x1) & (U <= x2) & (V >= y1) & (V <= y2))
    Z = d[V, U]
    ok = keep & (Z > 0.2) & (Z < 2.5)
    P = np.stack([(U[ok] - K[2]) * Z[ok] / K[0], (V[ok] - K[5]) * Z[ok] / K[4], Z[ok], np.ones(ok.sum())])
    W = (T @ P)[:3].T
    W = W[np.abs(W[:, 2]) < 0.15]  # floor is within 15 cm of z = 0 even 6 deg off at 1.4 m
    if len(W) < 200:
        return None
    rng = np.random.default_rng(seed)
    best, best_n = None, 0
    for _ in range(80):
        a, b, c = W[rng.choice(len(W), 3, replace=False)]
        n = np.cross(b - a, c - a)
        if np.linalg.norm(n) < 1e-9:
            continue
        n /= np.linalg.norm(n)
        if abs(n[2]) < math.cos(math.radians(15)):
            continue
        inl = np.abs((W - a) @ n) < 0.012
        if inl.sum() > best_n:
            best, best_n = inl, int(inl.sum())
    if best is None or best_n < 150:
        return None
    F = W[best]
    m = F.mean(axis=0)
    n = np.linalg.svd(F - m)[2][2]
    n = n if n[2] > 0 else -n
    z = np.array([0.0, 0.0, 1.0])
    ax = np.cross(n, z)
    s, cth = np.linalg.norm(ax), float(n @ z)
    if s < 1e-9:
        Rc = np.eye(3)
    else:
        kx = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]]) / s
        Rc = np.eye(3) + s * kx + (1 - cth) * kx @ kx
    cam = T[:3, 3]
    C = np.eye(4)
    C[:3, :3] = Rc
    C[:3, 3] = cam - Rc @ cam
    C[2, 3] -= (C[:3, :3] @ m + C[:3, 3])[2]  # floor point to z = 0
    return C @ T, math.degrees(math.acos(min(1.0, cth))), best_n


JOINTS = ("joint1", "joint2", "joint3", "joint4")


def gate_ok(P, q, margin=0.06):
    """inside THIS robot's URDF limits minus the Safety Gate margin (0.05) and a little more. act_runner's
    LIMITS are the model robot's and wider (joint3 -1.75 vs -0.94 here): a plan passing them was refused
    by the Gate (2026-12-05, lying PET, joint3 -0.906)."""
    for name, v in zip(JOINTS, q):
        j = P.robot.joints[name]
        if (j.lower is not None and v < j.lower + margin) or (j.upper is not None and v > j.upper - margin):
            return False
    return True


def _line(P, pre, grasp, pitch, q_pre, n):
    out, prev = [], np.asarray(q_pre)
    for k in range(1, n + 1):
        u = k / n
        q = P.ik(pre + (grasp - pre) * (1 - (1 - u) ** 2), pitch, prev)
        if q is None or not gate_ok(P, q):
            return None
        out.append(np.asarray(q))
        prev = out[-1]
    return out


def sane(axis_xy, top, npts, lying, min_x=0.17):
    """None if the measurement looks like a real object, else the reason (then do not move)."""
    # half the object behind a finger in view still gives ~390 good points (2026-12-05).
    # A lying carton (4 cm high) at 0.23 m gave only 209 points (2026-12-12 pa05) -> lower bar when lying
    if npts < (150 if lying else 300):
        return f"only {npts} depth points"
    # standing needs 3 cm more: a lying carton 0.169 m away read as standing (top 0.128) and the finish
    # ran the fingers into base_link (2026-12-12 pa05) -> call it too close so the mission backs off
    if axis_xy[0] < (min_x if lying else min_x + 0.03):
        return f"object {axis_xy[0]:.3f} m in front of the base: too close (fingers in view?)"
    if lying and not 0.035 <= top <= 0.095:
        return f"top {top:.3f} m does not look like a lying object"
    if not lying and not 0.09 <= top <= 0.25:
        return f"top {top:.3f} m does not look like a standing object"
    return None


def plan_grasp(P, axis_xy, top, near, grasp_height=0.07, top_margin=0.03, pitch_pref=30.0, pregrasp=0.07,
               lying=False, lying_pitch=60.0, tip_advance=0.0, floor_z=0.03, pulls=(0.0, 0.02, 0.04)):
    z = min(grasp_height, top - top_margin)
    if lying:
        z, pitch_pref = max(floor_z, 0.5 * top + 0.005), lying_pitch
        # tip_advance centres a standing can between the pads on a near-level approach. A lying object is taken
        # from above (45-80 deg), where 3 cm further out was out of reach: lying PET at 0.233 m had no grasp
        # with 0.03, but one at 55 deg with 0 (2026-12-12 pa05)
        tip_advance = 0.0
    yaw = math.atan2(axis_xy[1] - P.j1[1], axis_xy[0] - P.j1[0])
    # A lying object is reachable from above only 0.17-0.25 m out. The mission turns the robot to face along
    # the long axis, so a lying bottle points at the robot: if its centre is just out of reach, take it up to
    # 4 cm nearer along that axis (lying PET 0.188 m long, centre 0.256 m: no grasp, 2026-12-12 pa05)
    # pulls: a lying carton is flat and wide, pulled 2 cm the fingers closed on its near edge (empty, 2026-12-12)
    for pull in (pulls if lying else (0.0,)):
        pl = _plan_at(P, axis_xy - pull * np.array([math.cos(yaw), math.sin(yaw)]), z, yaw, near, pitch_pref,
                      pregrasp, lying, tip_advance)
        if pl is not None:
            pl["pull"] = pull
            return pl
    return None


def _plan_at(P, axis_xy, z, yaw, near, pitch_pref, pregrasp, lying, tip_advance):
    # lying: only steep approaches; a shallow one runs the fingers into the near half of the body
    for pd in sorted(range(45 if lying else 0, 81, 5), key=lambda p: abs(p - pitch_pref)):
        p = math.radians(pd)
        d = np.array([math.cos(p) * math.cos(yaw), math.cos(p) * math.sin(yaw), -math.sin(p)])
        # 12-11 pa3: 수평으로만 더 들어간다 (접근 방향 d 로 가면 30° 에서 2 cm 당 1 cm 내려가 바닥을 찍음).
        # IK 끝점(end_effector_link)은 손끝 끝이라 패드 가운데는 약 3 cm 뒤 → 캔 중심에 손끝을 두면 앞 가장자리를 집어 튕긴다
        grasp = np.array([axis_xy[0] + math.cos(yaw) * tip_advance, axis_xy[1] + math.sin(yaw) * tip_advance, z])
        pre = grasp - d * pregrasp
        qg = P.ik(grasp, p, near)
        qp = P.ik(pre, p, near) if qg is not None else None
        if (qg is not None and qp is not None and gate_ok(P, qg) and gate_ok(P, qp)
                and _line(P, pre, grasp, p, qp, 12) is not None):
            return dict(pitch=p, yaw=yaw, grasp=grasp, pre=pre, q_grasp=np.asarray(qg), q_pre=np.asarray(qp))
    return None


def _quintic(x0, x1, v1, T, ts):
    """rest at x0 (v = a = 0) -> x1 with velocity v1 and a = 0, over T; per joint."""
    M = np.array([[1, 1, 1], [3, 4, 5], [6, 12, 20]], float)
    u = np.asarray(ts) / T
    out = []
    for j in range(len(x0)):
        c3, c4, c5 = np.linalg.solve(M, [x1[j] - x0[j], v1[j] * T, 0.0])
        out.append(x0[j] + c3 * u ** 3 + c4 * u ** 4 + c5 * u ** 5)
    return np.array(out).T


def blend(P, pl, q0, vmax=0.9, approach_speed=0.08, clamp=None):
    """(points, times, info) or None. Straight in: enters at about approach_speed, eases out to rest."""
    pre, grasp = np.asarray(pl["pre"]), np.asarray(pl["grasp"])
    q0 = np.asarray(q0, float)
    dist = float(np.linalg.norm(grasp - pre))
    T2 = max(0.8, 2 * dist / approach_speed)
    n2 = max(3, int(math.ceil(T2 / 0.1)))
    line = _line(P, pre, grasp, pl["pitch"], pl["q_pre"], n2)
    if line is None:
        return None
    qp = np.asarray(pl["q_pre"])
    v_line = (line[0] - qp) / (T2 / n2)
    lo, hi = np.minimum(q0, qp) - 0.03, np.maximum(q0, qp) + 0.03
    for scale in (1.0, 0.6, 0.35, 0.15, 0.0):  # carry the line's entry speed through the pre-grasp if no overshoot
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
    pts = list(seg) + line
    times = t1 + [T1 + T2 * k / n2 for k in range(1, n2 + 1)]
    if any(not gate_ok(P, q) for q in pts):
        return None
    if clamp is not None and any(clamp(list(map(float, q)))[1] > 0 for q in pts):
        return None
    return pts, times, dict(T1=T1, T2=T2, peak=peak, carry=scale)


def _minjerk(u):
    u = np.clip(u, 0.0, 1.0)
    return u ** 3 * (10 - 15 * u + 6 * u ** 2)


def direct(P, pl, q0, vmax=0.9, approach_speed=0.08, clamp=None, lead=0.15, dt=0.1):
    """(points, times, info) or None. One curve from where the tip is now straight toward the object, bending
    into the approach line so the last centimetres still come in along the gripper axis (user, 2026-12-05:
    the joint-space blend swung off to the side before the straight in). Cubic Bezier p0 -> grasp whose last
    control point sits `lead` back on the approach line; min-jerk timing along its length; pitch reaches the
    grasp pitch by the pre-grasp. P needs ik(p, pitch, near) and tip(q) -> (xyz, pitch)."""
    q0 = np.asarray(q0, float)
    p0, ph0 = P.tip(q0)
    grasp, pre, pitch = np.asarray(pl["grasp"]), np.asarray(pl["pre"]), float(pl["pitch"])
    d = grasp - pre
    d /= np.linalg.norm(d)
    b2 = grasp - d * lead
    b1 = p0 + (b2 - p0) * 0.4
    u = np.linspace(0, 1, 400)[:, None]
    curve = (1 - u) ** 3 * p0 + 3 * (1 - u) ** 2 * u * b1 + 3 * (1 - u) * u ** 2 * b2 + u ** 3 * grasp
    seg = np.linalg.norm(np.diff(curve, axis=0), axis=1)
    s = np.concatenate([[0.0], np.cumsum(seg)])
    L = float(s[-1])
    # the last 6 cm must lie on the approach line (fingers around the object, not onto it)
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
            q = P.ik(p, ph, prev)
            if q is None or not gate_ok(P, q) or np.max(np.abs(np.asarray(q) - prev)) > 0.5:
                ok = False
                break
            pts.append(np.asarray(q))
            prev = pts[-1]
        if not ok:
            return None
        peak = float(np.max(np.abs(np.diff(np.vstack([q0, pts]), axis=0))) / (T / n))
        # last 4 cm no faster on average than approach_speed
        t_in = T * (1 - float(np.interp(1 - 0.04 / L, _minjerk(np.linspace(0, 1, 200)), np.linspace(0, 1, 200))))
        if peak <= vmax * 1.05 and 0.04 / max(t_in, 1e-6) <= approach_speed * 1.1:
            break
        T *= 1.15
    else:
        return None
    if clamp is not None and any(clamp(list(map(float, q)))[1] > 0 for q in pts):
        return None
    return pts, times, dict(T=T, L=L, peak=peak, mode="direct")

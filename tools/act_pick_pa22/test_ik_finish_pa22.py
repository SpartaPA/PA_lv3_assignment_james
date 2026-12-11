import math
import cv2
import numpy as np
import pytest

from ik_finish_pa22 import (
    DEFAULT_URDF,
    PA22_LIMITS,
    PA22_ZERO,
    PA22Planner,
    blend,
    decode_depth,
    direct,
    gate_ok,
    localize,
    pa22_to_urdf,
    plan_grasp,
    sane,
    urdf_to_pa22,
)

REST_PA22 = np.array([-2.36, -2.85, 0.73, 0.65])
CARRY_PA22 = np.array([-2.3676, -1.96, -0.25, 0.918])
PLACE_REF_PA22 = np.array([-2.75, -0.104, -0.799, 0.46])


@pytest.fixture(scope="module")
def planner():
    return PA22Planner(DEFAULT_URDF)


def test_zero_roundtrip():
    assert np.allclose(urdf_to_pa22(pa22_to_urdf(REST_PA22)), REST_PA22)
    assert np.allclose(pa22_to_urdf(PA22_ZERO), 0.0)


def test_fk_and_camera_frame(planner):
    xyz, pitch = planner.tip(PLACE_REF_PA22)
    assert 0.10 < xyz[0] < 0.25
    assert 0.04 < xyz[2] < 0.10
    assert -0.5 < pitch < 1.6

    T_cam = planner.camera_optical_pose(REST_PA22)
    # At REST, wrist camera looks forward (+x) and downward (-z)
    assert T_cam[0, 2] > 0.5
    assert T_cam[2, 2] < -0.3


def test_ik_roundtrip_and_limits(planner):
    target_xyz, target_pitch = planner.tip(PLACE_REF_PA22)
    q_sol = planner.ik(target_xyz, target_pitch, CARRY_PA22)
    assert q_sol is not None
    assert planner.gate_ok(q_sol)
    got_xyz, got_pitch = planner.tip(q_sol)
    assert np.linalg.norm(got_xyz - target_xyz) < 1e-3
    assert abs(got_pitch - target_pitch) < 1e-2

    # Unreachable point must return None
    assert planner.ik([0.85, 0.0, 0.10], 0.3, CARRY_PA22) is None


def test_gate_ok_enforces_pa22_limits():
    assert gate_ok(REST_PA22)
    assert gate_ok(CARRY_PA22)
    assert not gate_ok([0.0, -0.5, 0.0, 0.0])  # team j1=0 is outside pa22 joint1 limits
    assert not gate_ok([PA22_LIMITS["joint1"][0] + 0.01, -2.0, 0.0, 0.5])


def test_decode_and_localize_synthetic_cylinder(planner):
    # Render a synthetic standing PET bottle centered at (0.24, 0.01), height 0.18m, radius 0.033m
    T_base_opt = planner.camera_optical_pose(CARRY_PA22)
    T_opt_base = np.linalg.inv(T_base_opt)
    fx = fy = 600.0
    cx, cy = 320.0, 240.0
    K = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]

    true_xy = np.array([0.24, 0.01])
    radius = 0.033
    cam_xy = T_base_opt[:2, 3]
    ray = true_xy - cam_xy
    ray /= np.linalg.norm(ray)
    front_xy = true_xy - ray * radius
    side = np.array([-ray[1], ray[0]])

    depth_mm = np.zeros((480, 640), dtype=np.uint16)
    us_hit, vs_hit = [], []
    for z in np.linspace(0.02, 0.18, 60):
        for s in np.linspace(-0.025, 0.025, 25):
            pt_base = np.array([front_xy[0] + side[0] * s, front_xy[1] + side[1] * s, z, 1.0])
            pt_cam = T_opt_base @ pt_base
            if pt_cam[2] <= 0.17:
                continue
            u = int(round(fx * pt_cam[0] / pt_cam[2] + cx))
            v = int(round(fy * pt_cam[1] / pt_cam[2] + cy))
            if 0 <= u < 640 and 0 <= v < 480:
                depth_mm[v - 1:v + 2, u - 1:u + 2] = int(round(pt_cam[2] * 1000))
                us_hit.append(u)
                vs_hit.append(v)

    ok, enc = cv2.imencode(".png", depth_mm)
    assert ok
    raw = b"\x00\x00\x00\x00" + enc.tobytes()  # simulate compressedDepth header prefix
    decoded = decode_depth(raw)
    assert decoded is not None
    box = [min(us_hit) - 5, min(vs_hit) - 5, max(us_hit) + 5, max(vs_hit) + 5]
    loc = localize(decoded, K, T_base_opt, box, radius=radius, lying=False)
    assert loc is not None
    axis_xy, top_z, npts = loc
    assert sane(axis_xy, top_z, npts, lying=False) is None
    assert np.linalg.norm(axis_xy - true_xy) < 0.01
    assert abs(top_z - 0.18) < 0.015


@pytest.mark.parametrize("xy,top,lying", [
    ([0.23, 0.0], 0.18, False),
    ([0.21, -0.05], 0.14, False),
    ([0.20, 0.03], 0.065, True),
])
def test_plan_blend_and_direct_trajectories(planner, xy, top, lying):
    pl = plan_grasp(planner, xy, top, CARRY_PA22, lying=lying, floor_z=0.03)
    assert pl is not None
    assert planner.gate_ok(pl["q_pre"])
    assert planner.gate_ok(pl["q_grasp"])

    res_b = blend(planner, pl, CARRY_PA22, vmax=0.55, floor_z=0.03)
    assert res_b is not None
    pts_b, times_b, info_b = res_b
    assert len(pts_b) == len(times_b) and len(pts_b) >= 5
    assert all(planner.gate_ok(q) for q in pts_b)
    assert all(planner.tip(q)[0][2] >= 0.028 for q in pts_b)
    assert np.linalg.norm(planner.tip(pts_b[-1])[0] - pl["grasp"]) < 0.002

    # Direct Bezier from a mid-approach pose
    mid_q = pts_b[len(pts_b) // 3]
    res_d = direct(planner, pl, mid_q, vmax=0.55, floor_z=0.03)
    if res_d is not None:
        pts_d, times_d, info_d = res_d
        assert len(pts_d) == len(times_d)
        assert all(planner.gate_ok(q) for q in pts_d)
        assert all(planner.tip(q)[0][2] >= 0.028 for q in pts_d)
        assert np.linalg.norm(planner.tip(pts_d[-1])[0] - pl["grasp"]) < 0.002


def _make_synthetic_depth_and_box(planner, q_pa22, true_xy=(0.24, 0.0), height=0.18, radius=0.033):
    T_base_opt = planner.camera_optical_pose(q_pa22)
    T_opt_base = np.linalg.inv(T_base_opt)
    fx = fy = 600.0
    cx, cy = 320.0, 240.0
    K = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
    true_xy = np.asarray(true_xy, dtype=float)
    cam_xy = T_base_opt[:2, 3]
    ray = true_xy - cam_xy
    ray /= np.linalg.norm(ray)
    front_xy = true_xy - ray * radius
    side = np.array([-ray[1], ray[0]])
    depth_mm = np.zeros((480, 640), dtype=np.uint16)
    us_hit, vs_hit = [], []
    for z in np.linspace(0.02, height, 60):
        for s in np.linspace(-0.025, 0.025, 25):
            pt_base = np.array([front_xy[0] + side[0] * s, front_xy[1] + side[1] * s, z, 1.0])
            pt_cam = T_opt_base @ pt_base
            if pt_cam[2] <= 0.17:
                continue
            u = int(round(fx * pt_cam[0] / pt_cam[2] + cx))
            v = int(round(fy * pt_cam[1] / pt_cam[2] + cy))
            if 0 <= u < 640 and 0 <= v < 480:
                depth_mm[v - 1:v + 2, u - 1:u + 2] = int(round(pt_cam[2] * 1000))
                us_hit.append(u)
                vs_hit.append(v)
    ok, enc = cv2.imencode(".png", depth_mm)
    assert ok
    raw = b"\x00\x00\x00\x00" + enc.tobytes()
    box = [min(us_hit) - 5, min(vs_hit) - 5, max(us_hit) + 5, max(vs_hit) + 5]
    return raw, K, box


def test_act_runner_ik_finish_direct_and_missing_depth(monkeypatch, tmp_path, planner):
    import json
    import sys
    from io import BytesIO
    from types import SimpleNamespace
    from PIL import Image
    import act_runner as runner

    depth_raw, K, box = _make_synthetic_depth_and_box(planner, REST_PA22)
    buf = BytesIO()
    Image.new("RGB", (640, 480), (80, 80, 80)).save(buf, format="JPEG")
    jpg_bytes = buf.getvalue()
    mask_path = tmp_path / "mask.png"
    mask_img = np.zeros((480, 640), dtype=np.uint8)
    x1, y1, x2, y2 = [int(v) for v in box]
    mask_img[y1:y2, x1:x2] = 255
    Image.fromarray(mask_img).save(mask_path)

    def run_case(publish_depth):
        q_state = list(REST_PA22)
        grip_state = [0.03]  # closed_raw=0.03, open_sign=-1
        arm_cmds = []
        grip_cmds = []

        class FakePub:
            def __init__(self, kind):
                self.kind = kind

            def publish(self, msg):
                if self.kind == "arm":
                    arm_cmds.append(msg)
                    if msg.points:
                        q_state[:] = list(msg.points[-1].positions)
                else:
                    grip_cmds.append(msg)
                    if msg.points:
                        target = msg.points[-1].positions[0]
                        # Simulate holding an object on close (stop 0.012m before closed_raw=0.03)
                        if target >= 0.03:
                            grip_state[0] = 0.018
                        else:
                            grip_state[0] = target

        subs = {}
        clock = [100.0]

        class FakeNode:
            def __init__(self, name):
                self.name = name

            def create_subscription(self, _type, topic, cb, _qos):
                subs[topic] = cb
                return topic

            def destroy_subscription(self, topic):
                subs.pop(topic, None)

            def create_publisher(self, _type, topic, _qos):
                return FakePub("arm" if "arm" in topic else "grip")

            def destroy_node(self):
                pass

        def fake_spin_once(node, timeout_sec=0.0):
            clock[0] += max(0.05, timeout_sec)
            stamp = SimpleNamespace(sec=int(clock[0]), nanosec=int((clock[0] % 1) * 1e9))
            if node.name == "act_runner":
                if "/camera/color/camera_info" in subs:
                    subs["/camera/color/camera_info"](SimpleNamespace(k=K))
                if "/joint_states" in subs:
                    subs["/joint_states"](SimpleNamespace(
                        header=SimpleNamespace(stamp=stamp),
                        name=["joint1", "joint2", "joint3", "joint4", "gripper_left_joint"],
                        position=[*q_state, grip_state[0]],
                    ))
                if "/camera/color/image_raw/compressed" in subs:
                    subs["/camera/color/image_raw/compressed"](SimpleNamespace(
                        header=SimpleNamespace(stamp=stamp), data=jpg_bytes,
                    ))
                if publish_depth and "/camera/aligned_depth_to_color/image_raw/compressedDepth" in subs:
                    subs["/camera/aligned_depth_to_color/image_raw/compressedDepth"](SimpleNamespace(
                        header=SimpleNamespace(stamp=stamp), data=depth_raw,
                    ))

        fake_rclpy = SimpleNamespace(
            ok=lambda: True,
            init=lambda *a, **kw: None,
            try_shutdown=lambda: None,
            create_node=FakeNode,
            spin_once=fake_spin_once,
        )

        class FakeJointTrajectory:
            def __init__(self):
                self.header = SimpleNamespace(stamp=SimpleNamespace(sec=0, nanosec=0))
                self.joint_names = []
                self.points = []

        class FakePoint:
            def __init__(self):
                self.positions = []
                self.time_from_start = SimpleNamespace(sec=0, nanosec=0)

        monkeypatch.setitem(sys.modules, "rclpy", fake_rclpy)
        monkeypatch.setitem(sys.modules, "rclpy.qos", SimpleNamespace(qos_profile_sensor_data=object()))
        monkeypatch.setitem(sys.modules, "std_msgs.msg", SimpleNamespace(Empty=object))
        monkeypatch.setitem(sys.modules, "sensor_msgs.msg",
                            SimpleNamespace(CompressedImage=object, JointState=object, CameraInfo=object))
        monkeypatch.setitem(sys.modules, "trajectory_msgs.msg",
                            SimpleNamespace(JointTrajectory=FakeJointTrajectory, JointTrajectoryPoint=FakePoint))
        monkeypatch.setitem(sys.modules, "recycle_interfaces.msg",
                            SimpleNamespace(SafetyEvent=None, SafetyStatus=None))
        monkeypatch.setattr(runner, "RUNS_DIR", tmp_path / ("runs_ok" if publish_depth else "runs_nod"))
        monkeypatch.setattr(runner.time, "monotonic", lambda: clock[0])

        act_calls = []

        class FakeAct:
            alive = True

            def ask(self, req):
                act_calls.append(req)
                return {"chunk": []}

            def close(self):
                pass

        class FakeLens:
            alive = True

            def ask(self, req):
                return {
                    "decision": "found",
                    "boxes": [box],
                    "center": [(box[0] + box[2]) / 2, (box[1] + box[3]) / 2],
                    "mask_path": str(mask_path),
                    "mask_axis": [0.5, 0.6, 0.0, 0.5, 0.3],
                    "mask_px": 5000,
                    "verify_class": "pet",
                    "gen_s": 0.1,
                }

            def close(self):
                pass

        rc = runner.main([
            "--command", "페트병을 집어", "--ckpt", "fake", "--execute",
            "--gripper-mode", "model", "--gripper-closed", "0.03", "--gripper-open-sign", "-1",
            "--no-aim", "--no-sweep", "--retry-empty", "0", "--lens-tries", "1", "--lens-agree", "1",
            "--min-mask-cy", "0.0",
            "--ik-finish", "--max-cycles", "0", "--return-to", "none",
            "--record-dir", str(tmp_path / ("rec_ok" if publish_depth else "rec_nod")),
        ], servers={"act": FakeAct(), "lens": FakeLens(), "act_ckpt": "fake"})
        run_dir = sorted((tmp_path / ("runs_ok" if publish_depth else "runs_nod")).iterdir())[-1]
        events = [json.loads(l) for l in (run_dir / "log.jsonl").read_text().splitlines()]
        return rc, act_calls, arm_cmds, grip_cmds, events

    # Case 1: depth available -> lifts to CARRY height to clear LiDAR, then 1 smooth IK finish, 0 ACT queries
    rc, act_calls, arm_cmds, grip_cmds, events = run_case(publish_depth=True)
    assert rc == 0
    assert len(act_calls) == 0
    assert len(arm_cmds) == 2  # ik_clear_lidar + ik_finish
    assert any(e.get("event") == "ik_clear_lidar" for e in events)
    assert any(e.get("event") == "ik_measure" and e.get("used_mask") is True for e in events)
    assert arm_cmds[1].points[0].time_from_start.sec + arm_cmds[1].points[0].time_from_start.nanosec * 1e-9 >= 0.5
    assert len(grip_cmds) >= 2  # pre-open + firm close
    assert any(e.get("event") == "ik_finish" for e in events)
    assert events[-1]["status"] == "DONE(holding)"

    # Case 2: depth missing (enable_depth:=false) -> safe HOLD(measure), 0 arm motion
    rc2, act_calls2, arm_cmds2, _, events2 = run_case(publish_depth=False)
    assert rc2 == 4  # 12-11: HOLD(measure) → 4 (물체로 다시 접근)
    assert len(act_calls2) == 0
    assert len(arm_cmds2) == 0
    assert events2[-1]["status"] == "HOLD(measure)"


def test_localize_lying_mask_excludes_gripper_and_sparse_depth(planner):
    T_base_opt = planner.camera_optical_pose(REST_PA22)
    T_opt_base = np.linalg.inv(T_base_opt)
    fx = fy = 600.0
    cx, cy = 320.0, 240.0
    K = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]

    depth_m = np.zeros((480, 640), dtype=float)
    mask = np.zeros((480, 640), dtype=np.uint8)
    us_hit, vs_hit = [], []
    # Lying bottle centered at x=0.21, y=0.0, height 0.065m (length 0.16m along x)
    for x in np.linspace(0.14, 0.28, 35):
        for y in np.linspace(-0.025, 0.025, 11):
            z = 0.065 - 0.5 * (y / 0.03) ** 2 * 0.02
            pt_cam = T_opt_base @ np.array([x, y, z, 1.0])
            if pt_cam[2] <= 0.17:
                continue
            u = int(round(fx * pt_cam[0] / pt_cam[2] + cx))
            v = int(round(fy * pt_cam[1] / pt_cam[2] + cy))
            if 2 <= u < 638 and 2 <= v < 478:
                mask[v - 2:v + 3, u - 2:u + 3] = 255
                # Simulate sparse transparent bottle depth ONLY on the near half (x < 0.21)
                if x < 0.21 and (u + v) % 2 == 0:
                    depth_m[v, u] = pt_cam[2]
                us_hit.append(u)
                vs_hit.append(v)

    box = [min(us_hit) - 5, min(vs_hit) - 5, max(us_hit) + 15, max(vs_hit) + 15]
    # Contaminate bottom-right corner of the box (outside mask) with a close gripper finger (x=0.09, z=0.12)
    fg_cam = T_opt_base @ np.array([0.09, 0.02, 0.12, 1.0])
    gx1, gy1 = int((box[0] + box[2]) / 2), int((box[1] + box[3]) / 2)
    gx2, gy2 = min(639, box[2]), min(479, box[3])
    outside = mask[gy1:gy2, gx1:gx2] == 0
    depth_m[gy1:gy2, gx1:gx2][outside] = max(0.18, float(fg_cam[2]))

    # With mask: gripper pixels are ignored AND patchy one-sided depth does not shift axis_xy off center
    loc = localize(depth_m, K, T_base_opt, box, lying=True, length=0.182, mask=mask)
    assert loc is not None
    axis_xy, top_z, npts = loc
    assert npts >= 80
    assert sane(axis_xy, top_z, npts, lying=True) is None
    assert abs(axis_xy[0] - 0.21) < 0.025
    assert abs(axis_xy[1] - 0.0) < 0.015
    assert 0.045 <= top_z <= 0.080


def test_sane_radial_sweep_and_lying_grasp_z_cap(planner):
    # Swept +-30 deg target at r=0.23m has x=0.119m, y=-0.115m -> must pass radial check
    assert sane([0.119, -0.115], 0.035, 100, lying=True) is None
    # Finger right in front of gripper (x=0.09, y=0.02, r=0.171m) -> must still be rejected
    assert sane([0.09, 0.02], 0.035, 100, lying=True) is not None
    # Lying grasp_z capped at <= 0.055m even if depth outlier reports top=0.13m
    pl = plan_grasp(planner, [0.20, 0.0], 0.13, CARRY_PA22, lying=True, floor_z=0.03)
    assert pl is not None
    assert pl["grasp"][2] <= 0.055 + 1e-6


def test_localize_lying_transparent_zero_depth_uses_mask_ray(planner):
    T_base_opt = planner.camera_optical_pose(REST_PA22)
    K = [606.35, 0.0, 329.82, 0.0, 605.90, 257.69, 0.0, 0.0, 1.0]
    depth_m = np.zeros((480, 640), dtype=float)  # 100% transparent bottle -> 0 depth points
    mask = np.zeros((480, 640), dtype=np.uint8)
    mask[300:420, 180:260] = 255  # 9600 px verified mask
    loc = localize(depth_m, K, T_base_opt, [180, 300, 260, 420], lying=True, length=0.182, mask=mask)
    assert loc is not None
    axis_xy, top_z, npts = loc
    assert npts == 0
    assert top_z == pytest.approx(0.055)
    assert sane(axis_xy, top_z, npts, lying=True, used_mask=True) is None
    assert 0.12 <= axis_xy[0] <= 0.26


def test_lidar_keepout_blocks_low_pitch_near_lidar(planner):
    # Regression for 20261208_111759: x=0.163 with pitch_pref=20 picked 30 deg whose wrist came
    # within 4.5 cm of LiDAR. Guard must force a higher LiDAR-safe pitch (>= 9.5 cm clearance).
    near = np.array([-2.36, 0.18, -1.20, 0.76])
    pl = plan_grasp(planner, [0.163, -0.002], 0.138, near, grasp_height=0.06, pitch_pref=20.0, pregrasp=0.08, floor_z=0.03)
    assert pl is not None
    assert math.degrees(pl["pitch"]) >= 40.0
    tr = blend(planner, pl, CARRY_PA22, vmax=0.57, approach_speed=0.13, floor_z=0.03)
    assert tr is not None
    assert all(planner.lidar_ok(q) for q in tr[0])


def test_classify_lying_auto_standing_vs_lying_and_zero_depth(planner):
    from ik_finish_pa22 import classify_lying

    T_base_opt = planner.camera_optical_pose(REST_PA22)
    T_opt_base = np.linalg.inv(T_base_opt)
    K = [606.35, 0.0, 329.82, 0.0, 605.90, 257.69, 0.0, 0.0, 1.0]

    def make_depth_for_height(z_top):
        depth = np.zeros((480, 640), dtype=float)
        mask = np.zeros((480, 640), dtype=np.uint8)
        for z in np.linspace(0.02, z_top, 16):
            for dy in np.linspace(-0.025, 0.025, 11):
                pw = np.array([0.20, dy, z, 1.0])
                pc = T_opt_base @ pw
                if pc[2] <= 0.17:
                    continue
                u = int(round(K[0] * pc[0] / pc[2] + K[2]))
                v = int(round(K[4] * pc[1] / pc[2] + K[5]))
                if 2 <= u < 638 and 2 <= v < 478:
                    depth[v - 2:v + 3, u - 2:u + 3] = pc[2]
                    mask[v - 2:v + 3, u - 2:u + 3] = 255
        ys, xs = np.nonzero(mask)
        box = [int(xs.min()), int(ys.min()), int(xs.max()), int(ys.max())]
        return depth, mask, box

    d_stand, m_stand, b_stand = make_depth_for_height(0.15)
    is_lie_s, top_s, n_s = classify_lying(d_stand, K, T_base_opt, b_stand, mask=m_stand)
    assert is_lie_s is False
    assert top_s >= 0.11
    assert n_s >= 20

    d_lie, m_lie, b_lie = make_depth_for_height(0.055)
    is_lie_l, top_l, n_l = classify_lying(d_lie, K, T_base_opt, b_lie, mask=m_lie)
    assert is_lie_l is True
    assert 0.03 <= top_l < 0.092
    assert n_l >= 20

    # Zero-depth transparent lying bottle -> defaults to lying=True so mask-ray fallback runs
    is_lie_0, _, n_0 = classify_lying(np.zeros((480, 640)), K, T_base_opt, b_lie, mask=m_lie)
    assert is_lie_0 is True
    assert n_0 == 0


def test_closest_box_and_mask_box_in_jpeg():
    import io
    from PIL import Image
    import act_runner as runner
    from lens_server import select_closest_box_index

    assert select_closest_box_index([]) is None
    assert select_closest_box_index([[10, 50, 80, 120], [100, 200, 180, 410], [200, 80, 260, 180]]) == 1

    buf = io.BytesIO()
    Image.new("RGB", (100, 80), (255, 0, 0)).save(buf, format="JPEG")
    out = runner.mask_box_in_jpeg(buf.getvalue(), [10, 10, 40, 30], pad=2)
    assert out is not None
    arr = np.asarray(Image.open(io.BytesIO(out)))
    # Inside masked box should be close to neutral gray (128,128,128), outside remains red
    assert abs(int(arr[20, 25, 0]) - 128) < 15
    assert abs(int(arr[20, 25, 1]) - 128) < 15
    assert int(arr[60, 80, 0]) > 220 and int(arr[60, 80, 1]) < 40







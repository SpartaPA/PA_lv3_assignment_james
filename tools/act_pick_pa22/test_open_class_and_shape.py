"""Unit tests for open-class trash support (--any-class) and mask-axis grasp alignment."""
import math
import numpy as np
import pytest

import act_runner as runner
import ik_finish_pa22 as ikf
from run_recorder import RunRecorder


def _synthetic_camera():
    # Camera at (0.05, 0.0, 0.30) looking forward (+x) and downward (-z) at 45 deg.
    K = np.array([600.0, 0.0, 320.0, 0.0, 600.0, 240.0, 0.0, 0.0, 1.0], dtype=float)
    z_opt = np.array([0.70710678, 0.0, -0.70710678])
    x_opt = np.array([0.0, -1.0, 0.0])  # image right = -y in base_footprint
    y_opt = np.cross(z_opt, x_opt)
    T = np.eye(4, dtype=float)
    T[:3, 0] = x_opt
    T[:3, 1] = y_opt
    T[:3, 2] = z_opt
    T[:3, 3] = np.array([0.05, 0.0, 0.30])
    return K, T


def _render_rect_object(K, T_base_opt, cx, cy, lx, ly, z_top=0.055, zero_depth=False):
    """Project a world-space axis-aligned rectangle [cx+-lx/2, cy+-ly/2] at height z_top."""
    h, w = 480, 640
    depth = np.zeros((h, w), dtype=float)
    mask = np.zeros((h, w), dtype=bool)
    T_opt_base = np.linalg.inv(T_base_opt)
    xs = np.linspace(cx - lx / 2.0, cx + lx / 2.0, 60)
    ys = np.linspace(cy - ly / 2.0, cy + ly / 2.0, 60)
    XX, YY = np.meshgrid(xs, ys)
    pts_w = np.stack([XX.ravel(), YY.ravel(), np.full(XX.size, z_top), np.ones(XX.size)], axis=0)
    pts_c = T_opt_base @ pts_w
    z_c = pts_c[2]
    us = np.round(pts_c[0] * K[0] / z_c + K[2]).astype(int)
    vs = np.round(pts_c[1] * K[4] / z_c + K[5]).astype(int)
    ok = (z_c > 0.17) & (us >= 0) & (us < w) & (vs >= 0) & (vs < h)
    for u, v, z in zip(us[ok], vs[ok], z_c[ok]):
        for dv in (-1, 0, 1):
            for du in (-1, 0, 1):
                uu, vv = u + du, v + dv
                if 0 <= uu < w and 0 <= vv < h:
                    mask[vv, uu] = True
                    if not zero_depth:
                        depth[vv, uu] = z
    return depth, mask


def test_open_class_env_vectors_and_classify():
    assert runner.env_vector("any")[:3] == [0.0, 0.0, 0.0]
    v3d = runner.env3d_vector("any", [0.20, 0.02, 0.05], [-0.08, 0.0], True)
    assert len(v3d) == 9
    assert v3d[:3] == [0.0, 0.0, 0.0]
    assert v3d[-1] == 1.0

    det = {
        "decision": "found",
        "boxes": [[260.0, 220.0, 360.0, 360.0]],
        "verify_class": "other",
        "mask_px": 500,
        "mask_axis": [0.5, 0.6, 0.2, 0.0, 0.25],
    }
    reason, u = runner.classify_lens_try("any", det, 640, 480, verify=True, min_mask_cy=0.45)
    assert reason == "ok"
    assert u is not None


def test_run_recorder_accepts_any_class(tmp_path):
    rec = RunRecorder("종이컵을 집어", "any", closed_raw=0.0, open_sign=1, root=tmp_path)
    img = np.zeros((48, 64, 3), dtype=np.uint8)
    rec.sample(1.0, img, [-2.35, -1.5, -0.5, 0.5], 0.01)
    rec.sample(1.1, img, [-2.35, -1.4, -0.5, 0.5], 0.01)
    ep = rec.finish("DONE(holding)")
    assert ep.is_dir()
    assert ep.name.endswith("_any")
    env = np.load(ep / "data.npz")["env_state"]
    assert env.shape == (2, 7)
    assert np.all(env[:, :3] == 0.0)


def test_mask_grasp_alignment_parallel_bottle_is_ok():
    K, T = _synthetic_camera()
    # Bottle aligned with approach ray (+x): 16 cm long along x, 5 cm wide across jaws (y)
    depth, mask = _render_rect_object(K, T, cx=0.22, cy=0.0, lx=0.16, ly=0.05, z_top=0.045)
    info = ikf.analyze_mask_grasp(depth, K, T, mask, axis_xy=[0.22, 0.0], max_jaw_m=0.068)
    assert info is not None
    assert info["source"] == "depth"
    assert info["status"] == "ok"
    assert info["graspable_now"] is True
    assert info["jaw_span_m"] <= 0.068
    assert info["angle_off_deg"] < 15.0


def test_mask_grasp_alignment_broadside_bottle_recommends_orbit():
    K, T = _synthetic_camera()
    # Bottle perpendicular to approach ray: 5 cm along x, 16 cm wide across jaws (y)
    depth, mask = _render_rect_object(K, T, cx=0.22, cy=0.0, lx=0.05, ly=0.16, z_top=0.045)
    info = ikf.analyze_mask_grasp(depth, K, T, mask, axis_xy=[0.22, 0.0], max_jaw_m=0.068)
    assert info is not None
    assert info["source"] == "depth"
    assert info["status"] == "orbit_needed"
    assert info["graspable_now"] is False
    assert info["graspable_after_orbit"] is True
    assert info["jaw_span_m"] > 0.10
    assert abs(info["orbit_deg"]) >= 75.0


def test_mask_grasp_alignment_transparent_zero_depth_uses_mask_ray():
    K, T = _synthetic_camera()
    depth, mask = _render_rect_object(K, T, cx=0.22, cy=0.0, lx=0.05, ly=0.16, z_top=0.035, zero_depth=True)
    info = ikf.analyze_mask_grasp(depth, K, T, mask, axis_xy=[0.22, 0.0], z_plane=0.035, max_jaw_m=0.068)
    assert info is not None
    assert info["source"] == "mask_ray"
    assert info["status"] == "orbit_needed"
    assert info["graspable_after_orbit"] is True


def test_mask_grasp_alignment_oversized_object_is_too_wide():
    K, T = _synthetic_camera()
    # 11 cm x 11 cm box/large jug: too wide from every angle
    depth, mask = _render_rect_object(K, T, cx=0.22, cy=0.0, lx=0.11, ly=0.11, z_top=0.055)
    info = ikf.analyze_mask_grasp(depth, K, T, mask, axis_xy=[0.22, 0.0], max_jaw_m=0.068)
    assert info is not None
    assert info["status"] == "too_wide"
    assert info["graspable_now"] is False
    assert info["graspable_after_orbit"] is False

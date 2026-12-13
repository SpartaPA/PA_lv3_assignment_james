import math
import random
from types import SimpleNamespace

import numpy as np
import pytest

from act_runner import (
    AIM_J1_ZERO,
    FRONT_X,
    PLACE_REF,
    _default_urdf,
    exit_code,
    frame_pose,
    load_urdf,
    place_ik,
    load_place_avoid,
    place_plan,
    save_place_avoid,
    place_ref,
    sample_place_target,
)


AXIS_XY = np.array([-0.08, 0.0])


@pytest.fixture(scope="module")
def table():
    return load_urdf(_default_urdf())


def tool_xyz(table, joints):
    return frame_pose(table, joints, "end_effector_link")[:3, 3]


def test_sample_place_target():
    rng = random.Random(20261207)
    same_seed = random.Random(20261207)
    for _ in range(100):
        sample = sample_place_target(rng, 0.10, 0.15, 0.35)
        delta, d, r, xy = sample
        assert sample == sample_place_target(same_seed, 0.10, 0.15, 0.35)
        assert -0.35 <= delta <= 0.35
        assert 0.10 <= d <= 0.15
        assert xy[0] == pytest.approx(FRONT_X + d, abs=1e-9, rel=0)
        assert np.linalg.norm(xy - AXIS_XY) == pytest.approx(r)


def test_place_ik_reference(table):
    xyz = tool_xyz(table, PLACE_REF)
    delta = PLACE_REF[0] - AIM_J1_ZERO
    r = np.linalg.norm(xyz[:2] - AXIS_XY)
    pose = place_ik(table, delta, r, xyz[2])
    assert pose is not None
    assert np.linalg.norm(tool_xyz(table, pose) - xyz) <= 0.005


@pytest.mark.parametrize("j1_range", (0.35, 0.5))
def test_place_ik_grid(table, j1_range):
    z = tool_xyz(table, PLACE_REF)[2] + 0.015
    for d in (0.10, 0.125, 0.15):
        for delta in (-j1_range, 0.0, j1_range):
            r = (FRONT_X + d - AXIS_XY[0]) / math.cos(delta)
            pose = place_ik(table, delta, r, z)
            if pose is None:
                print(f"{d:.3f} {delta:+.2f} no - -")
                continue
            xy = AXIS_XY + r * np.array([math.cos(delta), math.sin(delta)])
            error = np.linalg.norm(tool_xyz(table, pose) - [*xy, z])
            joints = ", ".join(f"{q:.6f}" for q in pose[1:])
            print(f"{d:.3f} {delta:+.2f} yes {error * 1000:.6f} {joints}")
            assert error <= 0.005


def test_place_ik_unreachable(table):
    assert place_ik(table, 0.0, 0.6, tool_xyz(table, PLACE_REF)[2]) is None


def test_place_ref_uses_grasp_pose():
    grasp_q = [-2.747, -0.254, -0.894, 0.509]
    assert place_ref(grasp_q) == grasp_q


@pytest.mark.parametrize("grasp_q", (None, [0.0] * 3, [0.0] * 5,
                                     [0.0, 0.0, math.nan, 0.0], [0.0, 0.0, 0.0, math.inf]))
def test_place_ref_falls_back(grasp_q):
    assert place_ref(grasp_q) == PLACE_REF


def test_place_plan_uses_grasp_height(table):
    a = SimpleNamespace(place_seed=20261207, place_dist_min=0.10, place_dist_max=0.15,
                        place_j1_range=0.5, place_release=0.015, floor_z=0.0)
    ref = [PLACE_REF[0], -0.154, -0.749, 0.41]
    ref_z = tool_xyz(table, ref)[2]
    assert ref_z != pytest.approx(tool_xyz(table, PLACE_REF)[2])
    entries = []

    place_plan(table, a, lambda **entry: entries.append(entry), ref=ref)

    [event] = entries
    assert event["event"] == "place"
    assert event["ref"] == ref
    assert event["z"] == pytest.approx(ref_z + a.place_release)


def test_placed_exit_code():
    assert exit_code("DONE(placed)") == 0


def test_place_plan_avoids_other_objects(table, tmp_path):
    # 12-12 pa3: 페트를 앞서 내려놓은 캔 3 cm 옆에 내려놓다 막힘 → 다른 종류 자리 0.10 m 안은 고르지 않음
    a = SimpleNamespace(place_seed=1797059553301038845, place_dist_min=0.10, place_dist_max=0.15,
                        place_j1_range=0.5, place_release=0.015, floor_z=0.0, place_avoid_dist=0.10)
    path = tmp_path / "place.json"
    save_place_avoid(path, "can", (0.182, -0.080))
    save_place_avoid(path, "pet", (0.30, 0.10))
    avoid = load_place_avoid(path, "pet")
    assert avoid == [(0.182, -0.080)]                       # 자기 종류 자리는 피하지 않음
    entries = []
    pose, above, xy = place_plan(table, a, lambda **e: entries.append(e), avoid=avoid)
    assert math.dist(xy, avoid[0]) >= 0.10 and entries[-1]["avoid"] == avoid
    assert load_place_avoid(tmp_path / "none.json", "can") == []

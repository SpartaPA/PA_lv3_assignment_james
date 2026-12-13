import math
import sys
from pathlib import Path

import pytest

ACT_PICK_DIR = Path(__file__).resolve().parents[1]
if str(ACT_PICK_DIR) not in sys.path:
    sys.path.insert(0, str(ACT_PICK_DIR))

import act_pick_server as aps


def test_env_3d_vector_standing_and_lying():
    v_can = aps.env_3d_vector("can", [0.22, 0.0, 0.03], [-0.08, 0.0], True)
    assert len(v_can) == 9
    assert v_can[:3] == [1.0, 0.0, 0.0]
    assert v_can[3:6] == pytest.approx([0.22, 0.0, 0.03])
    assert v_can[6] == pytest.approx(0.30)
    assert v_can[7] == pytest.approx(0.0)
    assert v_can[8] == 1.0

    v_pet = aps.env_3d_vector("pet", [0.19, -0.06, 0.07], [-0.08, 0.0], False)
    assert v_pet[:3] == [0.0, 1.0, 0.0]
    assert v_pet[6] == pytest.approx(math.hypot(0.27, -0.06))
    assert v_pet[7] == pytest.approx(math.atan2(-0.06, 0.27))
    assert v_pet[8] == 0.0


def test_env_3d_vector_unknown_class_zero_onehot():
    v = aps.env_3d_vector("any", [0.20, 0.02, 0.03], [-0.08, 0.0], True)
    assert v[:3] == [0.0, 0.0, 0.0]
    assert len(v) == 9


def test_train_frame_point_pitch_fix():
    import numpy as np
    T = np.eye(4); T[:3, 3] = [0.1, 0.0, 0.3]          # 부모 (wrist_bracket) 위치
    t_j = [0.0325, 0.0, 0.0581]                        # camera_joint 원점
    p = [0.6, 0.05, 0.03]
    assert aps.train_frame_point(T, t_j, p, 0.0) == pytest.approx(p)
    q = aps.train_frame_point(T, t_j, p, -0.065)
    o = np.array([0.1325, 0.0, 0.3581])                 # base 에서 본 joint 원점: 거리 보존
    assert np.linalg.norm(np.array(q) - o) == pytest.approx(np.linalg.norm(np.array(p) - o))
    assert q != pytest.approx(p)
    assert aps.train_frame_point(T, t_j, q, 0.065) == pytest.approx(p)  # 되돌리면 원래 점

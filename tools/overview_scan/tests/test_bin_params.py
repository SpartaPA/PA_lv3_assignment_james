"""스캔 수거함 → mission 파라미터 (ROS 없이). python3 -m pytest tools/overview_scan/tests -q"""
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
import bin_params as bp  # noqa: E402

# 12-05 스캔 종이팩 수거함: 동쪽 벽, 입구가 서쪽(-3.093)
CARTON = {"xy": [-0.053, 0.014], "facing": -3.093, "approach": [-0.502, -0.008, 0.049]}


def test_robot_stands_front_m_out_facing_the_bin():
    e = bp.bin_entry(CARTON, 0.22)
    x, y, yaw = e["bin_pose"]
    # 로봇에서 앞으로 0.22 m 가 수거함 중심
    assert x + 0.22 * math.cos(yaw) == pytest.approx(-0.053, abs=2e-3)
    assert y + 0.22 * math.sin(yaw) == pytest.approx(0.014, abs=2e-3)
    assert yaw == pytest.approx(0.049, abs=1e-3)


def test_center_kept_for_aimed_place():
    assert bp.bin_entry(CARTON)["bin_center"] == [-0.053, 0.014, -3.093]


def test_approach_taken_from_scan():
    assert bp.bin_entry(CARTON)["bin_approach_pose"] == [-0.502, -0.008, 0.049]
    assert "bin_approach_pose" not in bp.bin_entry({"xy": [0, 0], "facing": 0.0})


def test_yaml_text():
    text = bp.to_yaml("s.json", {"carton": bp.bin_entry(CARTON)})
    assert "    carton:\n      bin_center: [-0.053, 0.014, -3.093]\n      bin_pose: [-0.273, 0.003, 0.049]\n" in text

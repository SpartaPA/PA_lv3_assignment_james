"""sim/make_mission_params.py --act (ACT 집기, 발제 경기장) 파라미터 검사. ROS·Isaac 없이.

  python3 -m pytest -q sim/tests
"""
import os
import subprocess
import sys

import pytest
import yaml

SIM = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def params(scenario, *args):
    out = subprocess.run([sys.executable, os.path.join(SIM, 'make_mission_params.py'),
                          os.path.join(SIM, 'scenarios', scenario + '.json'), *args],
                         capture_output=True, text=True, check=True).stdout
    return yaml.safe_load(out)


def test_act_sets_front_cell_and_tolerances():
    p = params('p3_round001', '--act')
    mm, cm = p['mission_master']['ros__parameters'], p['control_master']['ros__parameters']
    assert mm['check_grasp_ik'] is False
    for cls in ('can', 'pet', 'carton'):
        assert mm[cls]['grasp_cell'] == [0.181, 0.0]
    assert cm['position_tolerance_m'] == 0.01 and cm['final_tolerance_m'] == 0.01
    assert cm['arm_task_timeout_s'] > 300.0  # arm_task_server manual_grasp.timeout_s 300 s 보다 길게


def test_without_act_keeps_side_cells():
    p = params('p3_round001')
    mm, cm = p['mission_master']['ros__parameters'], p['control_master']['ros__parameters']
    assert 'check_grasp_ik' not in mm
    assert mm['pet']['grasp_cell'] == [-0.06, 0.27]
    assert not {'position_tolerance_m', 'final_tolerance_m', 'arm_task_timeout_s'} & set(cm)


def test_act_only_for_project3():
    with pytest.raises(subprocess.CalledProcessError):
        params('basic', '--act')

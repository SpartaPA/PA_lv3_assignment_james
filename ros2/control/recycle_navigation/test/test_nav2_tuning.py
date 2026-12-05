from pathlib import Path

from recycle_navigation.nav2_tuning import tune_driving
import yaml

CONFIG = Path(__file__).resolve().parents[1] / 'config/nav2_params.yaml'


def tuned(**kwargs):
    params = yaml.safe_load(CONFIG.read_text())
    tune_driving(params, **kwargs)
    return params


def test_planner_keeps_away_from_obstacles():
    params = tuned(speed=0.15, turn=0.4, clearance_weight=8.0, allow_unknown=False)
    planner = params['planner_server']['ros__parameters']['GridBased']
    assert planner['plugin'] == 'nav2_smac_planner::SmacPlanner2D'
    assert planner['cost_travel_multiplier'] == 8.0
    assert planner['allow_unknown'] is False


def test_exploration_may_plan_through_unknown_cells():
    params = tuned(speed=0.15, turn=0.4, clearance_weight=8.0, allow_unknown=True)
    assert params['planner_server']['ros__parameters']['GridBased']['allow_unknown'] is True


def test_speed_limits_reach_controller_smoother_and_spin():
    params = tuned(speed=0.1, turn=0.3, clearance_weight=8.0, allow_unknown=False)
    mppi = params['controller_server']['ros__parameters']['FollowPath']
    assert (mppi['vx_max'], mppi['wz_max']) == (0.1, 0.3)
    assert mppi['vx_std'] <= 0.1 * 0.7 and mppi['wz_std'] <= 0.3 * 0.75
    assert params['velocity_smoother']['ros__parameters']['max_velocity'] == [0.1, 0.0, 0.3]
    assert params['behavior_server']['ros__parameters']['max_rotational_vel'] == 0.3


def test_accel_reaches_controller_and_smoother():
    params = tuned(speed=0.26, turn=1.82, clearance_weight=1.0, allow_unknown=False, accel=1.5)
    mppi = params['controller_server']['ros__parameters']['FollowPath']
    assert (mppi['ax_max'], mppi['ax_min']) == (1.5, -1.5)
    smoother = params['velocity_smoother']['ros__parameters']
    assert smoother['max_accel'][0] == 1.5 and smoother['max_decel'][0] == -1.5
    assert smoother['max_accel'][2] == 3.5   # 회전 가속은 그대로


def test_accel_none_keeps_yaml():
    params = tuned(speed=0.26, turn=1.82, clearance_weight=1.0, allow_unknown=False)
    assert params['controller_server']['ros__parameters']['FollowPath']['ax_max'] == 3.0


def test_turn_accel_reaches_controller_smoother_and_spin():
    # Safety Gate 가 2.0 rad/s² 에서 자르므로 MPPI·smoother·spin 모두 같은 회전 가속으로 계획해야 한다
    params = tuned(speed=0.22, turn=1.0, clearance_weight=8.0, allow_unknown=False,
                   accel=1.5, turn_accel=1.0)
    assert params['controller_server']['ros__parameters']['FollowPath']['az_max'] == 1.0
    smoother = params['velocity_smoother']['ros__parameters']
    assert smoother['max_accel'] == [1.5, 0.0, 1.0]
    assert smoother['max_decel'] == [-1.5, 0.0, -1.0]
    assert params['behavior_server']['ros__parameters']['rotational_acc_lim'] == 1.0


def test_model_delay_reaches_mppi():
    params = tuned(speed=0.22, turn=1.0, clearance_weight=8.0, allow_unknown=False,
                   model_delay=0.1)
    mppi = params['controller_server']['ros__parameters']['FollowPath']
    assert (mppi['model_delay_vx'], mppi['model_delay_wz']) == (0.1, 0.1)
    assert mppi['model_delay_vy'] == 0.0   # 차동구동이라 옆 방향은 그대로


def test_turn_accel_and_delay_none_keep_yaml():
    params = tuned(speed=0.22, turn=1.0, clearance_weight=8.0, allow_unknown=False)
    mppi = params['controller_server']['ros__parameters']['FollowPath']
    assert (mppi['az_max'], mppi['model_delay_vx']) == (3.5, 0.0)
    assert params['behavior_server']['ros__parameters']['rotational_acc_lim'] == 3.2

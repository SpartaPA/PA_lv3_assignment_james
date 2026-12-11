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


def test_goal_tolerance_and_one_body_size():
    # 2026-12-09: 허용 오차 0.06 → 옆 10 cm 목표에서 속도 0. 몸통은 Nav2 와 control_master 가 같아야 한다
    import re
    from pathlib import Path
    root = Path(__file__).resolve().parents[2]
    p = yaml.safe_load((root / 'recycle_navigation/config/nav2_params.yaml').read_text())
    tol = p['controller_server']['ros__parameters']['general_goal_checker']['xy_goal_tolerance']
    # 12-11: DriveServer 는 전역 경로만 받아 직접 추종 (kNavMinM 제거) → Nav2 goal checker 는 0.10~0.15
    assert 0.10 <= tol <= 0.15
    h = (root / 'recycle_control_master/src/shared/footprint.hpp').read_text()
    front, rear, half = (float(re.search(k + r' = ([0-9.]+)', h).group(1))
                         for k in ('kFront', 'kRear', 'kHalf'))
    for name in ('local_costmap', 'global_costmap'):
        pts = yaml.safe_load(p[name][name]['ros__parameters']['footprint'])
        # 12-11 papimon: 계획용 footprint 는 실제 몸통보다 작게 (좁은 통로 통과, 충돌은 control_master 실제 몸통이 본다)
        got = (max(x for x, _ in pts), -min(x for x, _ in pts), max(y for _, y in pts))
        assert all(0.0 < g <= r for g, r in zip(got, (front, rear, half))), got


def test_wall_and_item_inflation_and_object_size():
    """벽·라이다 inflation 은 10 cm, 탐지 물체는 5 cm (12-11 papimon), 물체 반폭은 별도로 유지한다."""
    import yaml, pathlib, re
    p = pathlib.Path(__file__).resolve().parents[1] / "config" / "nav2_params.yaml"
    cfg = yaml.safe_load(p.read_text())
    for name in ("local_costmap", "global_costmap"):
        params = cfg[name][name]["ros__parameters"]
        for layer, want in (("inflation_layer", 0.10), ("items_inflation", 0.05)):
            infl = params[layer]
            assert infl.get("enabled", True) and infl["inflation_radius"] == want
    src = (pathlib.Path(__file__).resolve().parents[1] / "recycle_navigation" / "scan_items.py").read_text()
    assert float(re.search(r"item_radius_m., ([0-9.]+)", src).group(1)) <= 0.05

"""
실물 주행에서 검증한 Nav2 설정을 nav2_params.yaml 내용(dict)에 덮어쓴다.

navigation.launch.py(저장 지도 주행)와 auto_slam.launch.py(탐사)가 같이 쓴다.
두 곳에 따로 적어 두었더니 지도 주행에서 고친 내용이 탐사에는 빠져, 탐사 중 로봇이
칸막이 끝에 옆면을 6 mm까지 붙이고 멈췄다 (2026-12-02).
"""


def tune_driving(params, speed, turn, clearance_weight, allow_unknown, accel=None,
                 turn_accel=None, model_delay=None):
    """
    주행 관련 Nav2 설정을 params(dict)에 바로 고쳐 넣는다.

    speed: 최고 직진 속도 (m/s), turn: 최고 회전 속도 (rad/s),
    clearance_weight: 장애물 근처 경로 비용 배수, allow_unknown: 미탐색 칸을 지나는 경로 허용,
    accel: 직진 가감속 상한 (m/s², None 이면 yaml 그대로). Safety Gate 의 base.max_linear_accel 과 같게.
    turn_accel: 회전 가감속 상한 (rad/s², None 이면 yaml 그대로). drive_speed.yaml nav_angular_accel 과 같게.
    model_delay: 명령을 보낸 뒤 바퀴가 따라오기까지 걸리는 시간 (s, None 이면 yaml 그대로).
    """
    # 전역 costmap도 라이다 장애물을 봐야 새로 놓인 장애물을 돌아가는 경로가 나온다
    # (지도만 쓰게 했더니 같은 경로만 다시 내고 장애물 앞에서 멈췄다, 2026-12-02).
    # 방향 오차는 먼 점일수록 커서 벽 바깥에 흔적이 남으므로 1.5 m 안쪽만 장애물로 찍는다
    for costmap, layer in (('global_costmap', 'obstacle_layer'), ('local_costmap', 'voxel_layer')):
        scan = params[costmap][costmap]['ros__parameters'][layer]['scan']
        scan['obstacle_max_range'] = 1.5

    # 전역 경로: 장애물 근처를 비싸게 쳐서 멀리 도는 Smac 2D 계획기 (cost_travel_multiplier).
    # NavFn은 이 비용을 약하게 반영해 경로가 장애물에서 0.2 m(옆면 4 cm)까지 붙었고,
    # 대신 로봇 반경을 0.30으로 키우면 장애물 0.3 m 안에 들어간 로봇이 출발조차 못 해 abort됐다.
    # 장애물 넣은 지도 시험 (2026-12-02): Smac 2D 강도 8 → 통과 거리 0.313 m, 장애물 옆 출발도 성공
    params['planner_server']['ros__parameters']['GridBased'] = {
        'plugin': 'nav2_smac_planner::SmacPlanner2D',
        'cost_travel_multiplier': clearance_weight,
        'tolerance': 0.25,
        'allow_unknown': allow_unknown,
        'downsample_costmap': False,
        'max_iterations': 1000000,
        'max_on_approach_iterations': 1000,
        'max_planning_time': 2.0,
        'use_final_approach_orientation': False,
        'smoother': {'max_iterations': 1000, 'w_smooth': 0.3, 'w_data': 0.2, 'tolerance': 1.0e-10},
    }
    # local costmap이 5 Hz라 컨트롤러(20 Hz)가 매번 갱신을 기다려 8 Hz로 떨어졌다 → 라이다와 같은 10 Hz
    params['local_costmap']['local_costmap']['ros__parameters']['update_frequency'] = 10.0

    # collision_monitor: 스캔 시각의 odom TF를 찾다가 Wi-Fi로 50 ms 늦은 TF 때문에
    # 0.1~0.4 s씩 정지 명령을 냈다 → 시각 보정 끄고 허용 지연을 늘린다
    monitor = params['collision_monitor']['ros__parameters']
    monitor['base_shift_correction'] = False
    monitor['transform_tolerance'] = 0.5

    controller = params['controller_server']['ros__parameters']
    # 느린 속도에 맞춰 '진행 없음' 판정을 완화 (기본 10 s에 0.5 m)
    controller['progress_checker']['required_movement_radius'] = 0.2
    controller['progress_checker']['movement_time_allowance'] = 15.0

    # 속도 상한: 직진 speed, 회전 turn (라이다 10 Hz라 빨리 돌면 스캔이 휘어 위치·지도가 번진다)
    mppi = controller['FollowPath']
    mppi['vx_max'] = speed
    mppi['vx_min'] = -min(speed, 0.1)
    mppi['wz_max'] = turn
    # 속도 표본의 흩어짐이 상한보다 크면 표본 대부분이 상한에 잘려 명령이 들쭉날쭉하다
    mppi['vx_std'] = min(mppi['vx_std'], speed * 0.7)
    mppi['wz_std'] = min(mppi['wz_std'], turn * 0.75)
    # 복구 동작(spin)도 같은 회전 속도 상한을 쓴다
    behavior = params['behavior_server']['ros__parameters']
    behavior['max_rotational_vel'] = turn
    behavior['min_rotational_vel'] = min(behavior.get('min_rotational_vel', 0.4), turn)
    smoother = params['velocity_smoother']['ros__parameters']
    smoother['max_velocity'] = [speed, 0.0, turn]
    smoother['min_velocity'] = [-min(speed, 0.1), 0.0, -turn]
    # 직진 가속: MPPI 가 Gate 보다 크게 계획하면 Gate 가 잘라 계획과 실제가 어긋난다 (yaml 3.0 vs Gate 0.5).
    # 운반 중에는 mission_manager 가 FollowPath.ax_max/ax_min 을 drive_speed.carry_linear_accel 로 낮춘다
    if accel is not None:
        mppi['ax_max'] = accel
        mppi['ax_min'] = -accel
        smoother['max_accel'] = [accel] + list(smoother['max_accel'][1:])
        smoother['max_decel'] = [-accel] + list(smoother['max_decel'][1:])
    # 회전 가속: yaml 은 MPPI 3.5 · spin 3.2 rad/s² 인데 Safety Gate 는 2.0 에서 자른다.
    # MPPI 가 Gate 보다 빨리 돌기 시작하는 궤적을 고르면 실제 회전이 늦어 계획과 어긋난다
    if turn_accel is not None:
        mppi['az_max'] = turn_accel
        smoother['max_accel'] = list(smoother['max_accel'][:2]) + [turn_accel]
        smoother['max_decel'] = list(smoother['max_decel'][:2]) + [-turn_accel]
        behavior['rotational_acc_lim'] = turn_accel
    # 명령 지연: 0 명령 뒤 바퀴가 서기까지 약 0.11 s (실물 LIN·CAL 회차, real_robot_report_20261203.md §4).
    # MPPI 가 이 지연을 모르면 '지금 명령이 바로 먹힌다'고 보고 궤적을 고르다 회전·정지를 지나친다.
    # MPPI 는 지연을 model_dt (0.05 s) 단위로 반올림해 그만큼 이전 명령을 이어 쓴다고 보고 예측한다
    if model_delay is not None:
        mppi['model_delay_vx'] = model_delay
        mppi['model_delay_wz'] = model_delay

    # PC가 바쁘면 bt_navigator가 planner 서비스를 1 s(기본) 안에 못 찾아 bringup이 취소된다
    params['bt_navigator']['ros__parameters']['wait_for_service_timeout'] = 10000

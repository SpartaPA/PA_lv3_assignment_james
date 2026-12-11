"""
Nav2 실행: 저장한 지도(map)로 위치 추정(AMCL) + 경로 계획 + 주행.

실물
  Pi (로봇 드라이버: 라이다 /scan, 바퀴 /odom, IMU, TF, 안전 게이트):
    ros2 launch recycle_bringup robot.launch.py camera:=false
  노트북 (ROS_DOMAIN_ID = 로봇과 같은 값, 보통 30):
    ros2 launch recycle_navigation navigation.launch.py robot_ip:=<Pi IP> rviz:=true
    (지도 기본값 = 실물 SLAM 지도 config/real/map/arena_slam.yaml, 다른 지도는 map:=<지도.yaml>)

robot_ip를 주면 Wi-Fi 중계(wifi_relay.py)가 Pi와 통신하는 유일한 노드가 되고, Nav2·RViz는
노트북 안 도메인 local_domain(31)에서 돈다. Nav2 노드들이 Pi 토픽을 각자 Wi-Fi 너머로 받았더니
Pi 송신이 8.7 MB/s까지 늘어 Wi-Fi가 막혔다 (ping 600 ms, 센서 1 s 지연 → collision_monitor가
계속 정지, 2026-12-03). 중계를 쓰면 116 kB/s.
robot_ip 없이 띄우면 예전처럼 ROS_STATIC_PEERS=<Pi IP>로 노드마다 직접 통신한다.

로봇을 어디에 두든 auto_localize가 스캔을 지도에 맞춰 위치를 찾는다 (경기장이 대칭이라 후보가
둘이면 x/y/yaw 인자를 줬을 때 그쪽, 안 줬으면 지난번 위치에 가까운 쪽. 로봇을 손으로 옮겼으면
x/y/yaw 를 준다). RViz에서 스캔이 벽에 맞는지 보고,
틀리면 '2D Pose Estimate'로 알려 준다. 목표는 '2D Goal Pose'.
RViz를 따로 띄울 때도 QT_SCALE_FACTOR_ROUNDING_POLICY=Floor (이 노트북 글자 배율 1.5에서 깜박임)와
ROS_DOMAIN_ID(중계 쓰면 31)·ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST·
FASTDDS_DEFAULT_PROFILES_FILE(config/fastdds_slam.xml)을 Nav2와 같게 맞춘다.
"""
import os
from pathlib import Path
import tempfile

from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            SetEnvironmentVariable)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from recycle_navigation.auto_localize import launch_pose
from recycle_navigation.nav2_tuning import tune_driving
import yaml


# 실제 차체 (라이다 자기 부품 제거용). costmap·경로 계획은 nav2_params.yaml 의 더 좁은 footprint 를 쓴다 (12-11)
BODY_FOOTPRINT = '[[-0.19,-0.15],[0.15,-0.15],[0.15,0.15],[-0.19,0.15]]'


def navigation_params(source, speed, turn, x, y, yaw, clearance_weight, padding, accel=None,
                      turn_accel=None, model_delay=None):
    """
    nav2_params.yaml을 읽어 저장 지도 주행용으로 고친 임시 파일을 만든다.

    (임시 파일 경로, local costmap footprint 문자열)을 돌려준다.
    """
    params = yaml.safe_load(Path(source).read_text())

    amcl = params['amcl']['ros__parameters']
    # 라이다 바로 옆 자기 부품(접힌 팔)이 찍힌 /scan 대신 지운 /scan_nav로 위치를 맞춘다
    amcl['scan_topic'] = 'scan_nav'
    # 출발 위치를 바로 알려 준다 (SLAM 출발점 = 지도 (0, 0, 0))
    amcl['set_initial_pose'] = True
    amcl['initial_pose'] = {'x': x, 'y': y, 'z': 0.0, 'yaw': yaw}
    # 경기장이 2.25 × 1.87 m로 작고 천천히 달리므로 자주 갱신한다 (기본 25 cm / 0.2 rad)
    amcl['update_min_d'] = 0.05
    amcl['update_min_a'] = 0.1
    # 기본값(sigma_hit 0.2 m, z_rand 0.5)은 2 m 경기장에서 너무 느슨해 방향이 4° 틀어진 채로
    # 멈췄다 → 스캔 벽이 지도 벽 옆에 두 겹으로 찍혔다 (2026-12-02 실물). 벽에 더 붙게 맞춘다
    amcl['sigma_hit'] = 0.05
    amcl['laser_likelihood_max_dist'] = 0.5
    amcl['max_beams'] = 120
    # 지도에 없는 물체(미션 쓰레기·장애물)에 맞은 빔은 대부분의 위치 후보에서 지도와 안 맞는다 →
    # beam skip으로 그런 빔을 계산에서 뺀다. z_hit 0.9 / z_rand 0.1로 엄격하게만 두었더니
    # 경기장에 상자를 놓자 위치가 0.3 m 튀고 로봇이 상자에 붙어 멈췄다 (2026-12-02).
    # beam skip은 likelihood_field_prob 모델에서만 동작한다 (nav2_amcl laser.hpp)
    amcl['laser_model_type'] = 'likelihood_field_prob'
    amcl['do_beamskip'] = True
    amcl['beam_skip_distance'] = 0.15      # 지도 벽에서 이보다 먼 점 = 지도에 없는 물체 후보 (m)
    amcl['beam_skip_threshold'] = 0.3      # 위치 후보의 30% 이상에서 안 맞으면 그 빔을 뺀다
    amcl['beam_skip_error_threshold'] = 0.9  # 빔이 90% 넘게 빠지면 위치를 잃은 것 → 빼지 않는다
    amcl['z_hit'] = 0.7
    amcl['z_rand'] = 0.3

    # 경로 계획·장애물·속도 설정은 auto_slam과 같이 쓴다 (nav2_tuning.py)
    tune_driving(params, speed, turn, clearance_weight, allow_unknown=False, accel=accel,
                 turn_accel=turn_accel, model_delay=model_delay)

    # bond(노드 생존 확인) 신호가 늦어 활성화가 통째로 취소되는 일이 있었다 (auto_slam, 2026-12-02)
    params['lifecycle_manager_nav2'] = {'ros__parameters': {'bond_timeout': 0.0}}

    # footprint에 더하는 여유 (Nav2 기본 0.01 m). costmap의 하늘색(inscribed) 띠 폭 = 로봇 중심에서
    # 앞면까지 0.125 m + padding 이라 0 이 최소다 (2026-12-03 사용자 요청: 띠를 최소로).
    # 0 으로 달리니 AMCL 위치가 5 cm 어긋났을 때 벽에 붙어 갇혔다 → 기본 0.03 (2026-12-03)
    # collision_monitor도 이 padding이 들어간 footprint(published_footprint)로 판정한다
    for costmap in ('local_costmap', 'global_costmap'):
        params[costmap][costmap]['ros__parameters']['footprint_padding'] = padding

    out = Path(tempfile.gettempdir()) / f'navigation_nav2_{os.getpid()}.yaml'
    out.write_text(yaml.safe_dump(params))
    footprint = params['local_costmap']['local_costmap']['ros__parameters']['footprint']
    return str(out), footprint


def start(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    sim = arg('use_sim_time').lower() == 'true'
    # auto_slam과 같은 DDS 설정: UDP만, 상대 참여자 0~31 탐색, 노트북 안은 localhost로 찾기.
    # 기본 설정에서는 노드가 많을 때 Nav2 노드끼리 못 찾아 활성화가 실패했다 (2026-12-01~02)
    profile = Path(share('recycle_navigation')) / 'config/fastdds_slam.xml'
    actions = [
        SetEnvironmentVariable('FASTDDS_DEFAULT_PROFILES_FILE', str(profile)),
        SetEnvironmentVariable('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST'),
    ]
    robot_ip = arg('robot_ip').strip()
    if robot_ip:
        # Wi-Fi 중계: 중계만 로봇 도메인에서 Pi와 통신, 나머지(Nav2·RViz)는 노트북 안 도메인
        actions += [
            SetEnvironmentVariable('ROS_DOMAIN_ID', arg('local_domain')),
            SetEnvironmentVariable('ROS_STATIC_PEERS', ''),
            Node(package='recycle_navigation', executable='wifi_relay', output='screen',
                 arguments=[arg('robot_domain'), arg('local_domain')],
                 additional_env={'ROS_STATIC_PEERS': robot_ip}),
        ]
        if arg('mission_bridge').lower() == 'true':
            # 로봇 도메인의 mission_manager 가 Nav2 액션·map→odom(/tf_mission)·AMCL 갱신을
            # 쓰게 한다 (nav_bridge.py)
            actions.append(Node(
                package='recycle_navigation', executable='nav_bridge', output='screen',
                arguments=[arg('robot_domain'), arg('local_domain')],
                additional_env={'ROS_STATIC_PEERS': robot_ip}))

    padding = float(arg('footprint_padding'))
    pose, pose_given = launch_pose(arg('x'), arg('y'), arg('yaw'))   # 비우면 0 (안 준 것)
    params, footprint = navigation_params(
        arg('params_file'), float(arg('max_speed')), float(arg('max_turn')), *pose,
        float(arg('clearance_weight')), padding, accel=float(arg('max_accel')),
        turn_accel=float(arg('max_turn_accel')),
        model_delay=float(arg('model_delay') or ('0.0' if sim else '0.1')))
    # bringup_launch가 지도 서버·AMCL·Nav2를 한 컨테이너에 띄우고 활성화까지 한다
    # (자리표시자 KEEPOUT_ZONE_ENABLED 등도 여기서 채운다)
    actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(
        str(Path(share('nav2_bringup')) / 'launch/bringup_launch.py')),
        launch_arguments={'map': arg('map'), 'use_sim_time': arg('use_sim_time'),
                          'params_file': params, 'use_composition': 'True', 'autostart': 'True',
                          'use_keepout_zones': 'False', 'use_speed_zones': 'False'}.items()))

    # Nav2 costmap·collision_monitor·AMCL은 자기 부품을 지운 /scan_nav를 쓴다 (scan_filter.py)
    # 차체 footprint 안에 찍힌 자기 부품도 지운다 (pa05 뒤쪽 0.15~0.22 m, 2026-12-04)
    actions.append(Node(package='recycle_navigation', executable='scan_filter', output='screen',
                        parameters=[{'use_sim_time': sim, 'footprint': BODY_FOOTPRINT}]))  # 자기 부품 제거는 실제 차체 기준 (계획용 footprint 와 분리)

    # 브링업 때 스캔을 지도 전체에 맞춰 위치를 찾아 AMCL에 알린다 (auto_localize.py).
    # 경기장이 대칭이라 후보가 둘이면 x/y/yaw 를 줬을 때 그쪽, 안 줬으면 지도별로 저장한 마지막 위치에 가까운 쪽
    if arg('auto_localize').lower() == 'true':
        pose_file = (Path.home() / '.ros/recycle_navigation'
                     / f'last_pose_{Path(arg("map")).stem}{"_sim" if sim else ""}.yaml')
        actions.append(Node(package='recycle_navigation', executable='auto_localize',
                            output='screen',
                            parameters=[{'use_sim_time': sim, 'pose_file': str(pose_file),
                                         'x': pose[0], 'y': pose[1], 'yaw': pose[2],
                                         'prefer_launch_pose': pose_given}]))

    # 12-11: 정지 중 라이다-지도 일치도가 떨어지면 좁은 범위 스캔 매칭으로 AMCL 위치를 바로잡는다 (amcl_refine.py)
    if not sim:
        actions.append(Node(package='recycle_navigation', executable='amcl_refine',
                            output='screen', respawn=True, respawn_delay=2.0))

    # 전체 스캔에서 찾은 바닥 물품 → costmap scan_items_layer (/scan_items_cloud, scan_items.py). 라이다에 안 보이는 물품
    if not sim:
        actions.append(Node(package='recycle_navigation', executable='scan_items', output='screen'))

    # RViz용 로봇 크기·padding 표시 (/robot_footprint, footprint_marker.py)
    actions.append(Node(package='recycle_navigation', executable='footprint_marker',
                        output='screen',
                        parameters=[{'use_sim_time': sim, 'footprint': footprint,
                                     'footprint_padding': padding}]))

    if arg('rviz').lower() == 'true':
        # nav2_default_view.rviz에서 TF를 끄고 로봇 footprint 표시를 켜고 costmap을 연하게 한 설정
        # 이 노트북은 기본 GL이 Intel Mesa라 RViz가 깨진다 → NVIDIA로 돌린다
        # GNOME 글자 배율 1.5(Xft.dpi 144)면 Qt 배율이 소수(1.5)가 되어 3D 화면이 검게 깜박인다
        # (ros2/rviz#1052) → 배율을 내림해 정수로 쓴다
        actions.append(Node(
            package='rviz2', executable='rviz2', output='screen',
            arguments=['-d', str(Path(share('recycle_navigation')) / 'config/navigation.rviz')],
            parameters=[{'use_sim_time': sim}],
            additional_env={'__NV_PRIME_RENDER_OFFLOAD': '1',
                            '__GLX_VENDOR_LIBRARY_NAME': 'nvidia',
                            'QT_SCALE_FACTOR_ROUNDING_POLICY': 'Floor'}))
    return actions


def generate_launch_description():
    config = Path(share('recycle_navigation')) / 'config/nav2_params.yaml'
    real_map = Path(share('recycle_navigation')) / 'config/real/map/arena_slam.yaml'
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=str(real_map),
                              description='지도 yaml (기본: 실물 SLAM 지도 config/real/map)'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('params_file', default_value=str(config)),
        DeclareLaunchArgument('max_speed', default_value='0.22', description='최고 직진 속도 (m/s)'),
        DeclareLaunchArgument('max_accel', default_value='1.5',
                              description='직진 가감속 상한 (m/s²). drive_speed.yaml max_linear_accel '
                                          '(Safety Gate) 과 같게 (2026-12-03 0.5 → 1.5)'),
        DeclareLaunchArgument('max_turn', default_value='1.0',
                              description='최고 회전 속도 (rad/s). drive_speed.yaml max_angular '
                                          '(Safety Gate 상한) 과 같게. 1.82 로 두면 MPPI 는 1.82 를 '
                                          '계획하는데 Gate 가 1.0 에서 잘라 계획과 실제가 어긋났다 '
                                          '(2026-12-04 1.82 → 1.0)'),
        DeclareLaunchArgument('max_turn_accel', default_value='1.0',
                              description='회전 가감속 상한 (rad/s²). drive_speed.yaml '
                                          'nav_angular_accel 과 같게 (yaml 기본 MPPI 3.5 / spin 3.2 는 '
                                          'Gate 2.0 보다 커서 잘렸다)'),
        DeclareLaunchArgument('model_delay', default_value='',
                              description='명령 → 바퀴 지연 (s). MPPI 가 예측에 반영한다. 비우면 실물 0.1 '
                                          '(0 명령 뒤 약 0.11 s, real_robot_report_20261203.md §4), '
                                          'use_sim_time:=true 면 0'),
        # 비우면 0 0 0 이고, 대칭 후보는 저장된 마지막 위치로 가른다. 하나라도 주면 그 값으로 가른다
        DeclareLaunchArgument('x', default_value='', description='초기 위치 x (m, 지도 기준). 비우면 0'),
        DeclareLaunchArgument('y', default_value='', description='초기 위치 y (m). 비우면 0'),
        DeclareLaunchArgument('yaw', default_value='', description='초기 방향 (rad). 비우면 0'),
        DeclareLaunchArgument('clearance_weight', default_value='8.0',
                              description='장애물 근처 경로 비용 배수 (Smac 2D cost_travel_multiplier). '
                                          '클수록 장애물에서 멀리 돈다 (2 → 0.15 m, 4 → 0.30 m, 8 → 0.31 m)'),
        DeclareLaunchArgument('footprint_padding', default_value='0.01',
                              description='footprint 여유 (m). costmap 하늘색 띠 = 0.125 m + 이 값'),
        DeclareLaunchArgument('auto_localize', default_value='true',
                              description='브링업 때 라이다로 지도 위 위치 자동 찾기. 대칭 후보는 '
                                          'x/y/yaw 를 줬으면 그쪽, 안 줬으면 마지막 위치에 가까운 쪽'),
        DeclareLaunchArgument('robot_ip', default_value='',
                              description='Pi IP. 주면 Wi-Fi 중계를 띄우고 Nav2는 local_domain에서 돈다'),
        DeclareLaunchArgument('robot_domain', default_value=os.environ.get('ROS_DOMAIN_ID', '30'),
                              description='로봇(Pi) ROS_DOMAIN_ID'),
        DeclareLaunchArgument('local_domain', default_value='31',
                              description='중계를 쓸 때 노트북 안 Nav2·RViz 도메인'),
        DeclareLaunchArgument('mission_bridge', default_value='false',
                              description='robot_ip 를 줄 때 미션 중계(nav_bridge)도 띄움. '
                                          '미션은 mission.launch.py tf_topic:=/tf_mission 으로 '
                                          '로봇 도메인에서 띄운다'),
        DeclareLaunchArgument('rviz', default_value='false'),
        OpaqueFunction(function=start),
    ])

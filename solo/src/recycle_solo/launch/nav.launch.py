"""
Nav2: 미리 만든 지도에서 위치 추정(AMCL) + 경로 계획 + 주행. 노트북에서 띄운다.

  source ~/recycle_solo_ws/scripts/env.bash
  ros2 launch recycle_solo nav.launch.py x:=0 y:=0 yaw:=0 rviz:=true

Wi-Fi 중계(wifi_relay_node)만 로봇 도메인에서 Pi 와 통신하고, Nav2·RViz 는 노트북 안 도메인(local_domain)에서 돈다.
Nav2 노드들이 Pi 토픽을 각자 Wi-Fi 로 받으면 Wi-Fi 가 막힌다 (팀 실측 2026-12-03).
지도·Nav2 설정은 팀 recycle_navigation 의 실물 값(12-07 기준)을 복사해 둔 것 (config/nav).
출발 위치 x y yaw 는 지도 기준. 지도 원점 (0, 0, 0) = SLAM 을 시작한 자리.
"""
import os
from pathlib import Path
import tempfile

from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def start(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    nav = Path(share('recycle_solo')) / 'config/nav'
    # AMCL 출발 위치를 넣은 설정 파일을 임시로 만든다
    params = yaml.safe_load((nav / 'nav2_params.yaml').read_text())
    params['amcl']['ros__parameters']['initial_pose'] = {
        'x': float(arg('x')), 'y': float(arg('y')), 'z': 0.0, 'yaw': float(arg('yaw'))}
    # 12-11 bt_xml: Nav2 행동 트리 파일 이름 (nav2_bt_navigator/behavior_trees). 비우면 nav2_params 그대로 (복구 동작 있음).
    # 복구(회전·대기·후진) 없는 트리를 주면 경로가 없을 때 제자리에서 돌지 않고 바로 실패를 알린다
    bt = LaunchConfiguration('bt_xml').perform(context)
    if bt:
        bt_path = str(Path(share('nav2_bt_navigator')) / 'behavior_trees' / bt)
        params['bt_navigator']['ros__parameters']['default_nav_to_pose_bt_xml'] = bt_path
    params_file = Path(tempfile.gettempdir()) / f'solo_nav2_{os.getpid()}.yaml'
    params_file.write_text(yaml.safe_dump(params))

    robot_ip = os.environ.get('ROS_STATIC_PEERS', '')
    actions = [
        # UDP 만 쓰고 노트북 안은 localhost 로 찾는다 (SHM 에서 Nav2 노드끼리 못 찾는 일, 팀 2026-12-01~02)
        SetEnvironmentVariable('FASTDDS_DEFAULT_PROFILES_FILE', str(nav / 'fastdds_udp_only.xml')),
        SetEnvironmentVariable('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST'),
        SetEnvironmentVariable('ROS_DOMAIN_ID', arg('local_domain')),
        SetEnvironmentVariable('ROS_STATIC_PEERS', ''),
        Node(package='recycle_solo', executable='wifi_relay_node', output='screen',
             arguments=[arg('robot_domain'), arg('local_domain')],
             additional_env={'ROS_STATIC_PEERS': robot_ip}),
        Node(package='recycle_solo', executable='scan_filter_node', output='screen'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(Path(share('nav2_bringup')) / 'launch/bringup_launch.py')),
            launch_arguments={'map': str(nav / 'arena_slam.yaml'), 'use_sim_time': 'false',
                              'params_file': str(params_file), 'use_composition': 'True',
                              'autostart': 'True', 'use_keepout_zones': 'False',
                              'use_speed_zones': 'False'}.items()),
    ]
    if arg('rviz').lower() == 'true':
        # 이 노트북은 기본 GL 이 Intel Mesa 라 RViz 가 깨지고, 글자 배율 1.5 면 깜박인다 (팀 확인) → NVIDIA, 배율 내림
        actions.append(Node(
            package='rviz2', executable='rviz2', output='screen',
            arguments=['-d', str(nav / 'navigation.rviz')],
            additional_env={'__NV_PRIME_RENDER_OFFLOAD': '1', '__GLX_VENDOR_LIBRARY_NAME': 'nvidia',
                            'QT_SCALE_FACTOR_ROUNDING_POLICY': 'Floor'}))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('x', default_value='-0.37', description='출발 위치 x (m, 지도 기준). 기본 = 발제 설치도 출발 자리에 놓았을 때 벽 맞춤으로 잰 실제 자리 평균 (12-13 세 회차 (-0.35, 0.93)·(-0.42, 0.91)·(-0.34, 0.95))'),
        DeclareLaunchArgument('y', default_value='0.93'),
        DeclareLaunchArgument('yaw', default_value='3.23', description='출발 방향 (rad). 설치도 +X = 지도 -x (180° 돌린 지도)'),
        DeclareLaunchArgument('robot_domain', default_value=os.environ.get('ROS_DOMAIN_ID', '55')),
        DeclareLaunchArgument('local_domain', default_value='56',
                              description='노트북 안 Nav2·RViz 도메인 (22 는 다른 로봇이라 쓰지 않는다)'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('bt_xml', default_value='navigate_w_replanning_only_if_path_becomes_invalid.xml',  # lv3.sh 값: 복구 동작 없음
                              description='Nav2 행동 트리 파일 이름 (예: navigate_w_replanning_only_if_path_becomes_invalid.xml). 비우면 기본'),
        OpaqueFunction(function=start),
    ])

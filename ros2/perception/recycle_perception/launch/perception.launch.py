"""인식: object_localizer (C++) + 선택: 2D 탐지기, VLM 판단.

  # Pi: 깊이 원본을 Wi-Fi 로 보내지 않도록 localizer 는 Pi 에서
  ros2 launch recycle_perception perception.launch.py
  # 시뮬레이션: 색상 탐지 + VLM (Ollama) 기록만
  ros2 launch recycle_perception perception.launch.py detector:=sim_color vlm:=true vlm_enforce:=false use_sim_time:=true

VLM 영상 입력 (vlm_compressed): 기본 auto = 실물(use_sim_time false)이면 <image_topic>/compressed (JPEG),
시뮬레이션이면 raw. 실물은 Pi(realsense) → 노트북(VLM) Wi-Fi 라 raw 640x480x15 fps ≈ 14 MB/s 를 못 보낸다
(8.7 MB/s 에서 이미 막힘 — recycle_navigation navigation.launch.py 머리 주석). Isaac 은 /compressed 를 내지 않는다.
Pi 에 ros-lyrical-image-transport-plugins 가 있어야 realsense 가 /compressed 를 낸다.

영역 탐지 (detector:=region) 영역 파일 (region_params): 비우면(기본) 실물(use_sim_time false)은
recycle_bringup config/project3_arena_real.yaml (SLAM 지도 기준 경기장 바닥 전체 + 실측 높이 클래스),
시뮬레이션은 project3_arena.yaml (Isaac 에셋 좌표, sim/make_map.py 생성).

2D 탐지기(실물용)는 아직 정하지 않았다 (todo.md #3). detector:=none 이면 /recycle/detections_2d 를 다른 곳에서 받는다.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def default_region_params(use_sim_time):
    """region_params 를 비웠을 때의 영역 파일: 실물 = 실측 경기장, 시뮬레이션 = Isaac 경기장."""
    name = 'project3_arena.yaml' if use_sim_time else 'project3_arena_real.yaml'
    return os.path.join(get_package_share_directory('recycle_bringup'), 'config', name)


def _setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    params = arg('params_file')
    common = {'use_sim_time': arg('use_sim_time').lower() == 'true'}
    nodes = []
    if arg('localizer') == 'true':
        loc = {'target_frame': arg('target_frame')} if arg('target_frame') else {}
        nodes.append(Node(package='recycle_perception', executable='object_localizer', name='object_localizer',
                          output='screen', parameters=[params, common, loc]))
    if arg('detector') == 'region':  # 받침대·수거함 영역 위 물품 (깊이 + 지도, 발제 경기장)
        nodes.append(Node(package='recycle_perception', executable='region_item_detector',
                          name='region_item_detector', output='screen',
                          parameters=[arg('region_params') or default_region_params(common['use_sim_time']),
                                      common]))
    if arg('detector') == 'sim_color':
        nodes.append(Node(package='recycle_perception_py', executable='sim_color_detector',
                          name='sim_color_detector', output='screen', parameters=[params, common]))
    if arg('vlm') == 'true':
        compressed = arg('vlm_compressed')
        if compressed == 'auto':
            compressed = 'false' if common['use_sim_time'] else 'true'
        over = {'enforce': arg('vlm_enforce') == 'true', 'use_compressed': compressed == 'true'}
        if arg('vlm_model'):
            over['model'] = arg('vlm_model')
        if arg('ollama_url'):
            over['ollama_url'] = arg('ollama_url')
        if arg('vlm_log_dir'):
            over['log_dir'] = arg('vlm_log_dir')
        nodes.append(Node(package='recycle_perception_py', executable='vlm_verifier', name='vlm_verifier',
                          output='screen', parameters=[params, common, over]))
    return nodes


def generate_launch_description():
    default_params = os.path.join(get_package_share_directory('recycle_perception'), 'config', 'perception.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default_params),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('localizer', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('detector', default_value='none', choices=['none', 'sim_color', 'region'],
                              description='region = 받침대·수거함 위 물품 (깊이+지도), sim_color 는 시뮬레이션 전용'),
        DeclareLaunchArgument('region_params', default_value='',
                              description='영역 파일. 비면 실물 project3_arena_real.yaml · use_sim_time 이면 project3_arena.yaml'),
        DeclareLaunchArgument('target_frame', default_value=''),
        DeclareLaunchArgument('vlm', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('vlm_enforce', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('vlm_compressed', default_value='auto', choices=['auto', 'true', 'false'],
                              description='VLM 영상 <image_topic>/compressed 구독. auto = 실물 true · use_sim_time 이면 false'),
        DeclareLaunchArgument('vlm_model', default_value=''),
        DeclareLaunchArgument('ollama_url', default_value=''),
        DeclareLaunchArgument('vlm_log_dir', default_value='',
                              description='VLM 입력 영상·기록 폴더 (<폴더>/<회차 ID>/). 비면 $LV3_RUN_DIR 또는 ~/lv3_runs'),
        OpaqueFunction(function=_setup),
    ])

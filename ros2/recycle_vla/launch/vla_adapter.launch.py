"""VLA 어댑터 실행. Safety Gate 와 같은 검사 값을 쓰도록 Gate 설정 파일에서 arm.* / gripper.* / keepout.* 를 읽어 넘긴다.

  ros2 launch recycle_vla vla_adapter.launch.py instruction:=pick_and_place use_sim_time:=true
  ros2 service call /vla/enable recycle_interfaces/srv/VlaEnable \
    "{run_id: t1, instruction: pick_and_place, role: approach, has_pregrasp_target: true,
      pregrasp_target: {x: 0.25, y: 0.0, z: 0.12}, pos_tolerance_m: 0.015, timeout_s: 20.0, enable: true}"

VLA 실행기(upstream learning/ros_policy.py)는 --execute 없이 따로 띄운다 (sim/vla.sh 가 둘 다 띄움).
영상 저장 입력 (compressed): auto = 실물(use_sim_time false)이면 <image_topic>/compressed (Wi-Fi 대역, JPEG 그대로 저장),
시뮬레이션이면 raw (Isaac 은 /compressed 를 내지 않음, PPM 저장).
"""
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# Gate 파라미터 중 어댑터 검사에 쓰는 키 (safety_gate.yaml 과 같은 이름)
GATE_KEYS = ('joint_state_timeout', 'keepout.', 'arm.', 'gripper.')
SKIP = ('input_topic', 'downstream_action', 'stream_max_step')


def flatten(d, prefix=''):
    out = {}
    for k, v in d.items():
        if isinstance(v, dict):
            out.update(flatten(v, f'{prefix}{k}.'))
        else:
            out[f'{prefix}{k}'] = v
    return out


def gate_params(path):
    params = yaml.safe_load(Path(path).read_text())['safety_gate']['ros__parameters']
    flat = flatten(params)
    return {k: v for k, v in flat.items()
            if k.startswith(GATE_KEYS) and not k.endswith(SKIP)}


def start(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)
    compressed = arg('compressed')
    if compressed == 'auto':
        compressed = 'false' if arg('use_sim_time') == 'true' else 'true'
    overrides = {'use_sim_time': arg('use_sim_time') == 'true', 'policy_instruction': arg('instruction'),
                 'use_compressed': compressed == 'true'}
    if arg('log_dir'):
        overrides['log_dir'] = arg('log_dir')
    return [Node(package='recycle_vla', executable='vla_adapter', output='screen',
                 parameters=[gate_params(arg('safety_params')), arg('params'), overrides])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('instruction', default_value='pick_and_place',
                              description='기본 지시문 (/vla/enable 의 instruction 이 비면 이 값). ros_policy.py --instruction 과 같아야 함'),
        DeclareLaunchArgument('compressed', default_value='auto', choices=['auto', 'true', 'false'],
                              description='영상 <image_topic>/compressed 구독. auto = 실물 true · use_sim_time 이면 false'),
        DeclareLaunchArgument('log_dir', default_value='', description='기록 뿌리 폴더 (mission log_dir 과 같게, 비면 yaml 값 → $LV3_RUN_DIR → ~/lv3_runs)'),
        DeclareLaunchArgument('params', default_value=str(Path(share('recycle_vla')) / 'config/vla_adapter.yaml')),
        DeclareLaunchArgument('safety_params', default_value=str(
            Path(share('recycle_safety_gate')) / 'config/safety_gate.yaml'),
            description='Safety Gate 와 같은 파일 (robot.launch.py safety_params 와 맞출 것)'),
        OpaqueFunction(function=start),
    ])

"""Pi 에서 실행: waffle 하드웨어·컨트롤러 + Safety Gate + 팔 작업 서버.

저장소 안 recycle_description·recycle_hardware 와 이 패키지 config (팀 URDF 12-02, 손목 D435) 의 URDF·컨트롤러 설정·드라이버를
쓰되, 컨트롤러 입력 토픽을 Safety Gate 전용 이름으로 remap 해서 바퀴·팔 명령이 Gate 를 거치게 한다.

  ros2 launch recycle_bringup robot.launch.py                 # 실물 (hardware)
  ros2 launch recycle_bringup robot.launch.py mode:=mock      # 하드웨어 없이 (mock_components)
  ros2 launch recycle_bringup robot.launch.py mode:=isaac     # Isaac Sim (sim/run.sh 가 사용)
"""
import sys
from pathlib import Path

import xacro
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

sys.path.insert(0, str(Path(__file__).resolve().parent))
import drive_speed  # noqa: E402  (config/drive_speed.yaml)

# 컨트롤러가 실제로 구독하는 이름 (Gate 만 여기에 publish / 액션 요청)
INTERNAL = {
    'cmd_vel': '/safety/cmd_vel_out',
    'arm_topic': '/safety/internal/arm_joint_trajectory',
    'gripper_topic': '/safety/internal/gripper_joint_trajectory',
    'arm_action': '/safety/internal/arm_controller/follow_joint_trajectory',
    'gripper_action': '/safety/internal/gripper_controller/follow_joint_trajectory',
}


def start(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    mode = arg('mode')
    sim = mode == 'isaac'
    if mode == 'hardware' and arg('safety_stream') == 'true':
        # 스트림 모드는 첫 점 시간 하한을 낮춘다 → 실물에서는 시작 자체를 거부 (Gate 도 use_sim_time 없이는 거부)
        raise RuntimeError('safety_stream:=true 는 mode:=isaac/mock 에서만 쓸 수 있음 (실물 hardware 에서 거부)')
    clock = {'use_sim_time': sim}
    description = Path(share('recycle_description'))
    profile = arg('robot_profile')
    profiles = description / 'config/joint_limits'
    available = sorted(path.stem for path in profiles.glob('*.yaml') if path.is_file())
    if profile not in available:
        raise RuntimeError(f"Unknown robot_profile {profile!r}. Available profiles: {', '.join(available)}")
    model = xacro.process_file(str(description / 'urdf/recycle_bot.urdf.xacro'), mappings={
        'joint_limits': str(profiles / f'{profile}.yaml'),
        'use_sim': str(sim).lower(),
        'use_fake_hardware': str(mode == 'mock').lower(),
        'opencr_port': arg('opencr_port'),
        'camera_mount_xyz': arg('camera_mount_xyz'),
        'camera_mount_rpy': arg('camera_mount_rpy'),
        # 팀 수정 URDF (12-02): D435 는 손목 브라켓 (true, 기본). false 면 예전 차체 앞 카메라 (camera_mount_*)
        'wrist_d435': str(arg('wrist_d435').lower() in ('true', '1')).lower(),
    }).toxml()
    controller_config = str(Path(share('recycle_bringup')) / 'config/hardware_controller_manager.yaml')
    controllers = ['joint_state_broadcaster', 'diff_drive_controller', 'arm_controller', 'gripper_controller']
    remaps = [
        f"/diff_drive_controller/cmd_vel:={INTERNAL['cmd_vel']}",
        '/diff_drive_controller/odom:=/odom',
        '/imu_broadcaster/imu:=/imu',
        f"/arm_controller/joint_trajectory:={INTERNAL['arm_topic']}",
        f"/gripper_controller/joint_trajectory:={INTERNAL['gripper_topic']}",
    ]
    if arg('hide_controller_actions') == 'true':
        remaps += [f"/arm_controller/follow_joint_trajectory:={INTERNAL['arm_action']}",
                   f"/gripper_controller/follow_joint_trajectory:={INTERNAL['gripper_action']}"]
    hide = arg('hide_controller_actions') == 'true'

    speed = drive_speed.load(arg('drive_speed'), real=mode == 'hardware')
    nodes = [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[clock, {'robot_description': ParameterValue(model, value_type=str)}],
             remappings=[('joint_states', 'joint_states_full')]),
        # 그리퍼 크랭크·로드 각 (손가락 위치로 계산) → /joint_states_full (RSP 만 읽음, Gate·팔은 /joint_states 그대로)
        Node(package='recycle_description', executable='gripper_linkage_state',
             parameters=[clock], respawn=True),
        Node(package='controller_manager', executable='ros2_control_node', parameters=[clock, controller_config]),
        Node(package='recycle_safety_gate', executable='safety_gate', output='screen',
             parameters=[arg('safety_params'), clock, {
                 'require_heartbeat': arg('require_heartbeat') == 'true',
                 'stream.enabled': arg('safety_stream') == 'true',
                 # Gate 는 use_sim_time 이 아니면 스트림을 거부한다. mock 은 실제로 움직이지 않으므로 허용
                 'stream.allow_hardware': mode == 'mock',
                 # 바퀴 상한은 config/drive_speed.yaml (Nav2·mission 과 같은 파일)
                 'base.max_linear': speed['max_linear'], 'base.max_angular': speed['max_angular'],
                 'base.max_linear_accel': speed['max_linear_accel'],
                 'base.max_angular_accel': speed['max_angular_accel'],
                 'arm.downstream_action': INTERNAL['arm_action'] if hide else '/arm_controller/follow_joint_trajectory',
                 'gripper.downstream_action':
                     INTERNAL['gripper_action'] if hide else '/gripper_controller/follow_joint_trajectory',
             }]),
        Node(package='recycle_manipulation', executable='arm_task_server', output='screen',
             parameters=[arg('manipulation_params'), clock]),
    ]
    if mode == 'hardware':
        if arg('auto_home') == 'true':
            nodes.append(Node(package='recycle_bringup', executable='startup_home.py',
                              name='startup_home', output='screen', parameters=[arg('home_params')]))
        controllers.append('imu_broadcaster')
        nodes.append(Node(package='coin_d4_driver', executable='single_coin_d4_node',
                          parameters=[str(Path(share('coin_d4_driver')) / 'params/single_lidar_node.yaml'),
                                      {'port': arg('lidar_port'), 'frame_id': 'base_scan'}]))
        if arg('camera') == 'true':
            nodes.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(
                str(Path(share('realsense2_camera')) / 'launch/rs_launch.py')), launch_arguments={
                    'camera_namespace': '', 'camera_name': 'camera',
                    'align_depth.enable': 'true', 'enable_sync': 'true',
                    'enable_infra1': 'false', 'enable_infra2': 'false',
                    'depth_module.depth_profile': arg('camera_profile'),
                    'rgb_camera.color_profile': arg('camera_profile'),
                }.items()))
    nodes.append(Node(package='controller_manager', executable='spawner',
                      arguments=[*controllers, '--param-file', controller_config, '--activate-as-group',
                                 '--switch-timeout', '120', '--controller-ros-args',
                                 ' '.join(f'-r {r}' for r in remaps)]))
    return nodes


def generate_launch_description():
    bringup = Path(share('recycle_bringup')) / 'config'
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='hardware', choices=['hardware', 'mock', 'isaac']),
        DeclareLaunchArgument('robot_profile', default_value='team'),
        DeclareLaunchArgument('auto_home', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('home_params', default_value=str(bringup / 'startup_home_lens.yaml')),
        DeclareLaunchArgument('opencr_port', default_value='/dev/ttyACM0'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('camera', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('camera_profile', default_value='640,480,15',
                              description='D435 해상도·fps. Wi-Fi 대역폭 때문에 기본 15 fps'),
        DeclareLaunchArgument('camera_mount_xyz', default_value='0.1061547 0 0.065'),
        DeclareLaunchArgument('camera_mount_rpy', default_value='0 0 0'),
        DeclareLaunchArgument('wrist_d435', default_value='true',
                              description='D435 위치: true 손목 브라켓 (팀 URDF 12-02) / false 차체 앞 (camera_mount_*)'),
        DeclareLaunchArgument('require_heartbeat', default_value='false', choices=['true', 'false'],
                              description='true 면 /safety/heartbeat 가 끊길 때 정지 (mission 이 발행). 실물 평가 회차는 true 필수 '
                                          '(미션이 시작 거부). 텔레옵·측정처럼 미션 없이 쓸 때는 false'),
        DeclareLaunchArgument('drive_speed', default_value=drive_speed.default_path(),
                              description='주행 속도 파일 (Gate·Nav2·mission 공통)'),
        DeclareLaunchArgument('safety_stream', default_value='false', choices=['true', 'false'],
                              description='true 면 Safety Gate 연속 스트림 모드 (VLA 처럼 작은 한 걸음씩, 실험용). mode:=hardware 에서는 거부'),
        DeclareLaunchArgument('hide_controller_actions', default_value='true', choices=['true', 'false'],
                              description='컨트롤러 액션도 내부 이름으로 숨겨 Gate 우회를 막는다'),
        DeclareLaunchArgument('safety_params', default_value=str(
            Path(share('recycle_safety_gate')) / 'config/safety_gate.yaml')),
        DeclareLaunchArgument('manipulation_params', default_value=str(bringup / 'manipulation.yaml')),
        OpaqueFunction(function=start),
    ])

"""Pi 에서 실행: waffle 하드웨어·컨트롤러 + Safety Gate + 팔 작업 서버.

저장소 안 recycle_description·recycle_hardware 와 이 패키지 config (팀 URDF 12-02, 손목 D435) 의 URDF·컨트롤러 설정·드라이버를
쓰되, 컨트롤러 입력 토픽을 Safety Gate 전용 이름으로 remap 해서 바퀴·팔 명령이 Gate 를 거치게 한다.

  ros2 launch recycle_bringup robot.launch.py                 # 실물 (hardware)
  ros2 launch recycle_bringup robot.launch.py mode:=mock      # 하드웨어 없이 (mock_components)
  ros2 launch recycle_bringup robot.launch.py mode:=isaac     # Isaac Sim (sim/run.sh 가 사용)
  ros2 launch recycle_bringup robot.launch.py foxglove:=true  # + Foxglove 브리지 (ws://<로봇>:8765, 읽기 전용)
"""
import os
import sys
from pathlib import Path

import xacro
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter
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

# Foxglove 로 보내는 토픽 (정규식, 전체 일치). 원본 영상·깊이는 Wi-Fi 를 막으므로 빼고 솎은 영상만
FOXGLOVE_TOPICS = [
    '/tf', '/tf_static', '/robot_description', '/joint_states', '/odom', '/scan', '/imu',
    '/map', '/amcl_pose', '/plan', '/local_plan', '/global_costmap/costmap', '/local_costmap/costmap',
    '/cmd_vel', '/safety/cmd_vel_out', '/safety/status', '/safety/events', '/safety/estop',
    '/mission/.*', '/control/status', '/perception/status', '/recycle/.*', '/vla/.*', '/manipulation/holding',
    '/foxglove/camera/compressed', '/camera/color/camera_info', '/rosout',
]


def foxglove(arg, clock):
    """읽기 전용 Foxglove 브리지 + 영상 솎기. 브리지는 Foxglove 가 구독한 토픽만 받으므로 접속이 없으면 거의 0 부하."""
    nodes = [Node(package='foxglove_bridge', executable='foxglove_bridge', parameters=[clock, {
        'port': int(arg('foxglove_port')),
        'topic_whitelist': FOXGLOVE_TOPICS,
        # 발행·서비스·파라미터 변경을 막는다 (Foxglove 에서 /cmd_vel 등을 보내 Gate 를 건드리지 않게). 보기 + URDF 메시만
        'capabilities': ['connectionGraph', 'assets'],
        # Wi-Fi 가 밀리면 쌓지 말고 버린다 (기본 10 MB 는 영상이 몇 초씩 늦게 도착)
        'send_buffer_limit': 2_000_000,
    }])]
    hz = float(arg('foxglove_image_hz'))
    if hz > 0:
        nodes.append(Node(package='recycle_bringup', executable='image_throttle.py', name='image_throttle_foxglove',
                          parameters=[clock],
                          arguments=['/camera/color/image_raw/compressed', '/foxglove/camera/compressed', str(hz)]))
    return nodes


def start(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    mode = arg('mode')
    sim = mode == 'isaac'
    stream_hw = arg('safety_stream_hardware') == 'true'  # 실물 스트림: 사람이 명시할 때만 (act_pick --stream 시험)
    if mode == 'hardware' and arg('safety_stream') == 'true' and not stream_hw:
        # 스트림 모드는 첫 점 시간 하한을 낮춘다 → 실물에서는 시작 자체를 거부 (Gate 도 use_sim_time 없이는 거부)
        raise RuntimeError('safety_stream:=true 는 mode:=isaac/mock 에서만 쓸 수 있음 (실물 hardware 에서 거부)')
    clock = {'use_sim_time': sim}
    description = Path(share('recycle_description'))
    model = xacro.process_file(str(description / 'urdf/recycle_bot.urdf.xacro'), mappings={
        'use_sim': str(sim).lower(),
        'use_fake_hardware': str(mode == 'mock').lower(),
        'opencr_port': arg('opencr_port'),
        'right_wheel_reversed': str(arg('right_wheel_reversed').lower() in ('true', '1')).lower(),
        'arm_profile_acceleration': arg('arm_profile_acceleration'),
        'arm_profile_velocity': arg('arm_profile_velocity'),
        'camera_mount_xyz': arg('camera_mount_xyz'),
        'camera_mount_rpy': arg('camera_mount_rpy'),
        # 팀 수정 URDF (12-02): D435 는 손목 브라켓 (true, 기본). false 면 예전 차체 앞 카메라 (camera_mount_*)
        'wrist_d435': str(arg('wrist_d435').lower() in ('true', '1')).lower(),
        'scan_yaw': str(float(arg('scan_yaw'))),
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
                 'stream.enabled': arg('safety_stream') == 'true' or stream_hw,
                 # Gate 는 use_sim_time 이 아니면 스트림을 거부한다. mock 은 실제로 움직이지 않으므로 허용
                 'stream.allow_hardware': mode == 'mock' or stream_hw,
                 # 바퀴 상한은 config/drive_speed.yaml (Nav2·mission 과 같은 파일)
                 'base.max_linear': speed['max_linear'], 'base.max_angular': speed['max_angular'],
                 'base.max_linear_accel': speed['max_linear_accel'],
                 'base.max_angular_accel': speed['max_angular_accel'],
                 'arm.downstream_action': INTERNAL['arm_action'] if hide else '/arm_controller/follow_joint_trajectory',
                 'gripper.downstream_action':
                     INTERNAL['gripper_action'] if hide else '/gripper_controller/follow_joint_trajectory',
             }]),
        Node(package='recycle_manipulation', executable='arm_task_server', output='screen',
             parameters=[arg('manipulation_params'), clock,
                         {'gripper.reversed': arg('gripper_reversed').lower() in ('true', '1'),
                          'manual_grasp.enabled': arg('manual_grasp').lower() in ('true', '1')}]),
    ]
    if mode == 'hardware':
        controllers.append('imu_broadcaster')
        nodes.append(Node(package='coin_d4_driver', executable='single_coin_d4_node',
                          parameters=[str(Path(share('coin_d4_driver')) / 'params/single_lidar_node.yaml'),
                                      {'port': arg('lidar_port'), 'frame_id': 'base_scan'}]))
        if arg('camera') == 'true':
            # 압축 품질은 카메라 노드가 뜰 때 고정 (기본 95 는 Wi-Fi 를 막는다. 재시작해도 유지)
            nodes.append(GroupAction([
                SetParameter('camera.color.image_raw.compressed.jpeg_quality', int(arg('camera_jpeg_quality'))),
                IncludeLaunchDescription(PythonLaunchDescriptionSource(
                    str(Path(share('realsense2_camera')) / 'launch/rs_launch.py')), launch_arguments={
                        'camera_namespace': '', 'camera_name': 'camera',
                        'align_depth.enable': 'true', 'enable_sync': 'true',
                        'enable_infra1': 'false', 'enable_infra2': 'false',
                        'depth_module.depth_profile': arg('camera_profile'),
                        'rgb_camera.color_profile': arg('camera_profile'),
                        # true 면 켤 때 D435 를 하드웨어 리셋한 뒤 연다. 앞 실행이 USB 를 멈춘 채 남기면 노드는 뜨는데
                        # 영상이 0 장 (camera_info 발행자 0) 인 일이 있었다 (12-08·12-09·12-10 실물)
                        'initial_reset': arg('camera_initial_reset'),
                    }.items())]))
    nodes.append(Node(package='controller_manager', executable='spawner',
                      arguments=[*controllers, '--param-file', controller_config, '--activate-as-group',
                                 '--switch-timeout', '120', '--controller-ros-args',
                                 ' '.join(f'-r {r}' for r in remaps)]))
    if arg('foxglove') == 'true':
        nodes += foxglove(arg, clock)
    return nodes


def generate_launch_description():
    bringup = Path(share('recycle_bringup')) / 'config'
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='hardware', choices=['hardware', 'mock', 'isaac']),
        DeclareLaunchArgument('opencr_port', default_value='/dev/ttyACM0'),
        # 팔 모터 프로파일 (기본 7 ≈ 2.6 rad/s², 80 ≈ 1.9 rad/s). 올리면 궤적을 더 바짝 따라감, 0 = 제한 없음
        DeclareLaunchArgument('arm_profile_acceleration', default_value='7'),
        DeclareLaunchArgument('arm_profile_velocity', default_value='80'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('camera', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('camera_profile', default_value='640,480,15',
                              description='D435 해상도·fps. Wi-Fi 대역폭 때문에 기본 15 fps'),
        DeclareLaunchArgument('camera_jpeg_quality', default_value='60',
                              description='컬러 압축 영상 JPEG 품질 (Wi-Fi 대역폭)'),
        DeclareLaunchArgument('camera_initial_reset', default_value='false', choices=['true', 'false'],
                              description='true = 켤 때 D435 하드웨어 리셋 (영상 0 장으로 멈춘 USB 복구, 시작이 수 초 늦어짐)'),
        DeclareLaunchArgument('camera_mount_xyz', default_value='0.1061547 0 0.065'),
        DeclareLaunchArgument('camera_mount_rpy', default_value='0 0 0'),
        # 로봇마다 다른 하드웨어 값이라 Pi 의 ~/.bashrc 에 RECYCLE_SCAN_YAW 로 적어 두면 매번 안 줘도 된다
        DeclareLaunchArgument('scan_yaw', default_value=os.environ.get('RECYCLE_SCAN_YAW', '0.0'),
                              description='라이다 장착 방향 (rad, 스캔 0° 가 차체 앞에서 반시계로 돈 각). '
                                          '정면 물체가 스캔 θ° 에 잡히면 (360-θ)° = 1.5708 (pa05, 90°)'),
        # 그리퍼 방향도 로봇마다 다르다. Pi 의 ~/.bashrc 에 RECYCLE_GRIPPER_REVERSED=1 로 적어 두면 매번 안 줘도 된다
        DeclareLaunchArgument('right_wheel_reversed', default_value=os.environ.get('RECYCLE_RIGHT_WHEEL_REVERSED', 'false'),
                              description='오른쪽 바퀴 모터 방향이 반대로 달린 로봇 (12-11 pa3). 명령·엔코더 부호를 뒤집음'),
        DeclareLaunchArgument('gripper_reversed', default_value=os.environ.get('RECYCLE_GRIPPER_REVERSED', 'false'),
                              description='true: 그리퍼 값이 커질수록 닫힘 (pa05). arm_task_server 가 읽고 보낼 때 뒤집는다. '
                                          '확인: 열기 명령(-0.014) 에 끝까지 열리면 true'),
        DeclareLaunchArgument('manual_grasp', default_value='false', choices=['true', 'false'],
                              description='true: PICK 을 사람이 쥐여 줌 (팔을 운반 자세로 올리고 그리퍼를 연 뒤 '
                                          '/manipulation/handover_done 을 기다림). VLA 개발 중 실물 연습용'),
        DeclareLaunchArgument('wrist_d435', default_value='true',
                              description='D435 위치: true 손목 브라켓 (팀 URDF 12-02) / false 차체 앞 (camera_mount_*)'),
        DeclareLaunchArgument('require_heartbeat', default_value='false', choices=['true', 'false'],
                              description='true 면 /safety/heartbeat 가 끊길 때 정지 (mission 이 발행). 실물 평가 회차는 true 필수 '
                                          '(미션이 시작 거부). 텔레옵·측정처럼 미션 없이 쓸 때는 false'),
        DeclareLaunchArgument('drive_speed', default_value=drive_speed.default_path(),
                              description='주행 속도 파일 (Gate·Nav2·mission 공통)'),
        DeclareLaunchArgument('safety_stream_hardware', default_value='false', choices=['true', 'false'],
                              description='실물(hardware)에서 Gate 연속 스트림 모드 켜기. 사람이 명시할 때만 '
                                          '(tools/act_pick act_runner --stream, cfg/safety_gate_stream.yaml)'),
        DeclareLaunchArgument('safety_stream', default_value='false', choices=['true', 'false'],
                              description='true 면 Safety Gate 연속 스트림 모드 (VLA 처럼 작은 한 걸음씩, 실험용). mode:=hardware 에서는 거부'),
        DeclareLaunchArgument('hide_controller_actions', default_value='true', choices=['true', 'false'],
                              description='컨트롤러 액션도 내부 이름으로 숨겨 Gate 우회를 막는다'),
        DeclareLaunchArgument('safety_params', default_value=str(
            Path(share('recycle_safety_gate')) / 'config/safety_gate.yaml')),
        DeclareLaunchArgument('manipulation_params', default_value=str(bringup / 'manipulation.yaml')),
        DeclareLaunchArgument('foxglove', default_value='false', choices=['true', 'false'],
                              description='true 면 Foxglove 브리지 (읽기 전용, docs/foxglove.md)'),
        DeclareLaunchArgument('foxglove_port', default_value='8765'),
        DeclareLaunchArgument('foxglove_image_hz', default_value='5',
                              description='Foxglove 로 보낼 손목 영상 Hz (0 = 영상 안 보냄)'),
        OpaqueFunction(function=start),
    ])

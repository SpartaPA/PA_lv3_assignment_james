"""rosbag2 기록: 지시 → 모델 원출력(탐지·VLM·VLA) → 미션 판단·상태 전이 → Gate 판단 → 실제 명령을 같은 회차로 재현할 수 있게 남긴다.
(project3overview ⑪: 다른 팀원이 bag 을 재생해 대상 선택·보류, 행동 거부, 완료 판정을 다시 계산하고 원 회차와 대조)

  ros2 launch recycle_bringup record.launch.py                       # 기본: 압축 컬러 영상 5 Hz, 깊이 없음
  ros2 launch recycle_bringup record.launch.py depth:=true           # 정렬 깊이도 (3D 검출 재실행용, 디스크 많이 씀)
  ros2 launch recycle_bringup record.launch.py images:=false         # 영상 빼고 (연습·디스크 부족)
  ros2 launch recycle_bringup record.launch.py image_hz:=10          # 영상 솎기 주기 바꾸기 (0 = 솎지 않음)
  ros2 launch recycle_bringup record.launch.py run_id:=20261202-141503-eval-3   # 폴더 이름에 회차 ID

회차 ID 는 지시를 받을 때 mission_master 가 정한다 (/mission/instruction, /mission/status.run_id, /mission/run_log).
bag 하나에 여러 회차가 들어가도 run_id 로 나눌 수 있다. 평가 회차는 영상을 끄지 말 것 (원본 영상이 확인 자료).

영상 솎기: image_throttle.py 가 /camera/color/image_raw/compressed 를 image_hz 로 솎아
/camera/color/image_throttled/compressed 로 내고 그것을 기록한다.
재생할 때 원래 이름이 필요하면 --remap /camera/color/image_throttled/compressed:=/camera/color/image_raw/compressed.

디스크 사용 (추정, 640x480 기준 — 실측 전. 실제 값은 1 분 기록 후 du -sh <bag> 로 확인해 README 에 고칠 것):
  기본 (영상 5 Hz, 깊이 없음)  ≈ 25~45 MB/분
    - 컬러 JPEG 30~60 KB × 5 Hz           ≈ 9~18 MB/분
    - 디버그 영상 JPEG 30~60 KB × 5 Hz     ≈ 9~18 MB/분 (탐지기가 낼 때만)
    - 나머지 (tf·odom·scan·joint_states·상태·VLM 기록 등) ≈ 5~10 MB/분
  images:=false                             ≈ 5~10 MB/분
  depth:=true 를 더하면 compressedDepth PNG 150~300 KB × 15~30 Hz ≈ 130~540 MB/분 이 늘어난다
"""
import os
import time

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

TOPICS = [
    # 좌표·로봇 상태
    '/tf', '/tf_static', '/robot_description', '/joint_states', '/odom', '/scan', '/imu',
    # 지도·위치·경로 (Nav2)
    '/map', '/amcl_pose', '/plan',
    # 명령과 Safety Gate
    '/cmd_vel', '/safety/cmd_vel_out', '/safety/events', '/safety/status', '/safety/estop',
    # 인식 결과 (3D 결과 재생용) · VLM 원출력
    '/recycle/detections_2d', '/recycle/objects', '/recycle/bin_objects',
    '/recycle/vlm_log', '/recycle/vlm_select_image/compressed',  # VLM 대상 선택에 보낸 번호 상자 영상 (선택마다 1장)
    # 미션: 지시 · 상태 전이 · 회차 기록 (시작·사이클·개입·끝)
    '/mission/instruction', '/mission/status', '/mission/run_log',
    # control_master 상태 (생존 신호·인터록·E-stop·VLA 창·REJECT 사유) · heartbeat (control 만 발행, R5) ·
    # control 이 만든 회차 기록 줄 (VLA 접근 결과·창 뒤 멈춤 확인 — Pick 이 취소되거나 mission 이 죽어도 남게)
    '/control/status', '/perception/status', '/safety/heartbeat', '/control/run_log',
    # 조작 · 팔 명령 (Gate 입력 토픽 — 보류 뒤 팔 명령이 없었는지 bag 으로 재계산)
    '/manipulation/holding', '/arm_controller/joint_trajectory', '/gripper_controller/joint_trajectory',
    # VLA (아직 없으면 기록 안 됨. 생기면 그대로 들어간다)
    '/learning/predicted_action', '/vla/decision', '/vla/result',
    '/camera/color/camera_info',
    # 실물 디버깅 (12-05): 노드 로그 · 수동 집기 요청/확인 · 실물 Nav2 중계 TF (map→odom)
    '/rosout', '/manipulation/handover_request', '/manipulation/handover_done', '/tf_mission',
    # 하드웨어 상태값 (배터리 전압·IMU 등 state interface, 제어 루프마다 ≈25~50 Hz, 0.6 KB) — 12-07 papimon:
    # 팔이 움직일 때 OpenCR 응답이 끊김 → 그 순간 전압을 보려고. names 는 이름 목록, values 는 값만
    '/controller_manager/introspection_data/names', '/controller_manager/introspection_data/values',
]
# 액션은 목표·결과·피드백·상태를 모두 (ros2 bag record --actions)
# 보류 뒤 Nav 목표·팔 동작이 없었는지 (tools/metrics/replay_check.py) 는 이 액션들의 status·feedback 으로 재계산한다
# Master 간 action (3 Master): perception_master 의 SearchObject·ObserveCheck, control_master 의 Drive·Pick·Place·Recover
ACTIONS = ['/navigate_to_pose', '/arm_task', '/safety/arm/follow_joint_trajectory',
           '/safety/gripper/follow_joint_trajectory', '/perception/search_object', '/perception/observe_check',
           '/control/drive', '/control/pick', '/control/place', '/control/recover']
# (원본, 솎은 토픽)
IMAGES = [('/camera/color/image_raw/compressed', '/camera/color/image_throttled/compressed')]
DEPTH = ['/camera/aligned_depth_to_color/image_raw/compressedDepth', '/camera/aligned_depth_to_color/camera_info']


def start(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    name = 'recycle_' + (arg('run_id') or time.strftime('%Y%m%d_%H%M%S'))
    out = arg('output') or os.path.expanduser(os.path.join('~/recycle_bags', name))
    topics = list(TOPICS)
    actions = []
    if arg('images') == 'true':
        hz = float(arg('image_hz'))
        for src, dst in IMAGES:
            if hz > 0:
                actions.append(Node(package='recycle_bringup', executable='image_throttle.py',
                                    name='image_throttle_' + dst.strip('/').split('/')[1], output='screen',
                                    arguments=[src, dst, str(hz)]))
                topics.append(dst)
            else:
                topics.append(src)
    if arg('depth') == 'true':
        topics += DEPTH
    os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
    qos = os.path.join(get_package_share_directory('recycle_bringup'), 'config', 'record_qos.yaml')
    cmd = ['ros2', 'bag', 'record', '-o', out, '--qos-profile-overrides-path', qos, '--topics', *topics,
           '--actions', *ACTIONS]
    return actions + [ExecuteProcess(cmd=cmd, output='screen')]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('output', default_value='',
                              description='bag 폴더. 기본 ~/recycle_bags/recycle_<run_id 또는 시각>'),
        DeclareLaunchArgument('run_id', default_value='', description='폴더 이름에 넣을 회차 ID (선택)'),
        DeclareLaunchArgument('images', default_value='true', choices=['true', 'false'],
                              description='압축 컬러 영상 (평가 회차는 켤 것)'),
        DeclareLaunchArgument('image_hz', default_value='5.0',
                              description='기록할 영상 주기 [Hz]. 0 = 솎지 않고 원본 그대로'),
        DeclareLaunchArgument('depth', default_value='false', choices=['true', 'false'],
                              description='정렬 깊이 (compressedDepth) — 3D 검출 재실행용, 130~540 MB/분 추가'),
        OpaqueFunction(function=start),
    ])

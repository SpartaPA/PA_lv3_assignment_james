"""Pi 에서 한 줄로: 로봇 구동 + 깊이 인식 + 지도·위치 추정(Nav2) + 미션 세 Master (+ 선택: 녹화).

docs/team_guide.md 3절의 Pi 터미널들을 묶은 것이다. 기존 launch 를 고치지 않고 IncludeLaunchDescription 으로 그대로 부른다.

  robot.launch.py        (recycle_bringup)    require_heartbeat:=<require_heartbeat> mode:=<mode>
  perception.launch.py   (recycle_perception) detector:=region          (perception:=true)
  navigation.launch.py   (recycle_bringup)                               (navigation:=true)
  mission.launch.py      (recycle_mission)    params_file:=… masters:=…
  record.launch.py       (recycle_bringup)                               (record:=true)

  ros2 launch recycle_bringup pi_all.launch.py                                   # 실물 (heartbeat 필수, 녹화 없음)
  ros2 launch recycle_bringup pi_all.launch.py params_file:=$HOME/my_mission.yaml record:=true
  ros2 launch recycle_bringup pi_all.launch.py mode:=mock perception:=false navigation:=false require_heartbeat:=false

노트북 쪽 (VLM·VLA) 은 laptop_all.launch.py, 지시는 tools/real/collect.sh.

넘김 인자: 아래 '' 기본값 인자는 비워 두면 하위 launch 의 기본값을 그대로 쓴다 (여기서 기본값을 다시 적지 않음).
하위 launch 마다 scoped GroupAction (forwarding=False) 으로 감싼다 — 감싸지 않으면 이 launch 의 params_file(mission.yaml)·mode 가
perception·navigation launch 의 같은 이름 인자로 새어 들어간다.
"""
import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, LogInfo, OpaqueFunction,
                            SetEnvironmentVariable)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

# (pi_all 인자, 하위 launch 인자) — 비어 있지 않을 때만 넘긴다. 이름은 하위 launch 의 DeclareLaunchArgument 와 같다.
ROBOT_PASS = [('opencr_port', 'opencr_port'), ('lidar_port', 'lidar_port'), ('camera', 'camera'),
              ('camera_profile', 'camera_profile'), ('camera_mount_xyz', 'camera_mount_xyz'),
              ('camera_mount_rpy', 'camera_mount_rpy'), ('wrist_d435', 'wrist_d435'),
              ('drive_speed', 'drive_speed'), ('safety_params', 'safety_params'),
              ('manipulation_params', 'manipulation_params'),
              # ACT 집기 (tools/act_pick/act_handover.py): true 면 PICK 때 arm_task_server 가 운반 자세로 기다림
              ('manual_grasp', 'manual_grasp'), ('camera_initial_reset', 'camera_initial_reset'),
              ('camera_depth', 'camera_depth')]
PERCEPTION_PASS = [('detector', 'detector'), ('region_params', 'region_params'),
                   ('perception_params', 'params_file'), ('target_frame', 'target_frame')]
NAVIGATION_PASS = [('map', 'map'), ('initial_pose', 'initial_pose'), ('nav_params', 'params_file'),
                   ('amcl_set_initial_pose', 'amcl_set_initial_pose'), ('publish_initial_pose', 'publish_initial_pose'),
                   ('drive_speed', 'drive_speed')]
RECORD_PASS = [('record_images', 'images'), ('record_image_hz', 'image_hz'), ('record_depth', 'depth'),
               ('record_output', 'output'), ('record_run_id', 'run_id')]


def launch_file(package, name):
    try:
        share = get_package_share_directory(package)
    except PackageNotFoundError:
        raise RuntimeError(
            f"pi_all: 패키지 '{package}' 를 찾지 못함 — 빌드되지 않았거나 install/setup.bash 를 source 하지 않음. "
            f"colcon build --packages-up-to recycle_bringup 뒤 source $WAFFLE_WS/tools/robot_env.bash")
    return f'{share}/launch/{name}'


def include(package, name, args):
    """하위 launch 를 자기 구역 (scoped, 이 launch 의 인자를 넘겨받지 않음) 안에서 부른다."""
    # forwarding=False 는 환경도 launch 시작 때 값으로 되돌린다 (ResetEnvironment) → domain_id 를 안쪽에서 다시 건다.
    # 이 함수는 _setup (OpaqueFunction) 안에서 불려, 위쪽 SetEnvironmentVariable 이 이미 os.environ 에 반영돼 있다
    env = [SetEnvironmentVariable(k, os.environ[k]) for k in ('ROS_DOMAIN_ID', 'ROS_AUTOMATIC_DISCOVERY_RANGE')
           if k in os.environ]
    return GroupAction(scoped=True, forwarding=False, actions=env + [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(launch_file(package, name)), launch_arguments=list(args.items()))])


def _setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    def passed(table):
        return {child: arg(mine) for mine, child in table if arg(mine) != ''}

    mode = arg('mode')
    on = {k: arg(k) == 'true' for k in ('perception', 'navigation', 'record')}
    actions = [LogInfo(msg=(
        f"[pi_all] mode={mode} require_heartbeat={arg('require_heartbeat')} masters={arg('masters')} "
        f"perception={on['perception']} navigation={on['navigation']} record={on['record']} "
        f"params_file={arg('params_file')}"))]
    if mode == 'hardware' and not (on['perception'] and on['navigation']):
        actions.append(LogInfo(msg='[pi_all] 경고: 실물에서 perception 또는 navigation 을 껐음 — region 탐지·map TF 가 없으면 '
                                   'Search 가 물품을 찾지 못하거나 보류(vlm_error·arena_map_mismatch)된다'))
    if mode == 'hardware' and arg('require_heartbeat') != 'true':
        actions.append(LogInfo(msg='[pi_all] 경고: require_heartbeat:=false — 실물 평가 회차는 미션이 시작을 거부한다'))

    actions.append(include('recycle_bringup', 'robot.launch.py', {
        'mode': mode, 'require_heartbeat': arg('require_heartbeat'), **passed(ROBOT_PASS)}))
    if on['perception']:
        actions.append(include('recycle_perception', 'perception.launch.py', {
            'detector': 'region', **passed(PERCEPTION_PASS)}))
    if on['navigation']:
        actions.append(include('recycle_bringup', 'navigation.launch.py', passed(NAVIGATION_PASS)))
    actions.append(include('recycle_mission', 'mission.launch.py', {
        'params_file': arg('params_file'), 'masters': arg('masters')}))
    if on['record']:
        actions.append(include('recycle_bringup', 'record.launch.py', passed(RECORD_PASS)))
    return actions


def _default_mission_params():
    try:
        return f"{get_package_share_directory('recycle_mission')}/config/mission.yaml"
    except PackageNotFoundError:
        return ''  # _setup 에서 recycle_mission 을 찾을 때 안내와 함께 멈춘다



FALLBACK_DOMAIN_ID = '11'  # 이 터미널에 ROS_DOMAIN_ID 가 없을 때만 (tools/robot_env.bash 기본과 같음)
SHELL_DOMAIN_ID = os.environ.get('ROS_DOMAIN_ID', '').strip()  # launch 를 실행한 터미널의 값 (SetEnvironmentVariable 전에 저장)


def _domain_check(context):
    """쓸 ROS_DOMAIN_ID 를 정하고 알린다. 기본은 이 launch 를 실행한 터미널의 값 (ROS 2 와 같은 규칙), 없으면 11.
    domain_id:= 를 주면 그 값. Pi·노트북·지시 터미널은 각자 ~/.bashrc 에 같은 번호를 두면 된다."""
    dom = LaunchConfiguration('domain_id').perform(context).strip()
    if dom:
        why = 'domain_id:= 로 지정'
    elif SHELL_DOMAIN_ID:
        dom, why = SHELL_DOMAIN_ID, '이 터미널 값'
    else:
        dom, why = FALLBACK_DOMAIN_ID, '터미널에 ROS_DOMAIN_ID 가 없어 기본'
    if not dom.isdigit() or not 0 <= int(dom) <= 101:
        raise RuntimeError(f'ROS_DOMAIN_ID 는 0~101 정수여야 함 (받은 값: {dom!r}, {why})')
    os.environ['ROS_DOMAIN_ID'] = dom  # 아래 하위 launch 를 감쌀 때 이 값을 다시 건다 (_include)
    out = [SetEnvironmentVariable('ROS_DOMAIN_ID', dom),
           LogInfo(msg=f'[domain] ROS_DOMAIN_ID={dom} ({why}). Pi·노트북·지시하는 터미널이 모두 같은 번호여야 서로 보임')]
    if SHELL_DOMAIN_ID and SHELL_DOMAIN_ID != dom:
        out.append(LogInfo(msg=f'[domain] 주의: 이 터미널의 ROS_DOMAIN_ID={SHELL_DOMAIN_ID} ≠ {dom}. 이 터미널에서 치는 ros2 명령은 '
                               f'이 노드들을 못 봄'))
    return out


def _domain_actions():
    return [SetEnvironmentVariable('ROS_AUTOMATIC_DISCOVERY_RANGE',
                                   os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE', 'SUBNET')),
            OpaqueFunction(function=_domain_check)]


def generate_launch_description():
    args = [
        DeclareLaunchArgument('domain_id', default_value='',
                              description='ROS_DOMAIN_ID. 비우면 이 launch 를 실행한 터미널의 값, 터미널에도 없으면 11. '
                                          '그 자리에서 바꿀 때만 (예: domain_id:=<번호>)'),
        DeclareLaunchArgument('mode', default_value='hardware', choices=['hardware', 'mock'],
                              description='hardware = 실물 / mock = 하드웨어 없이 (mock_components)'),
        DeclareLaunchArgument('require_heartbeat', default_value='true', choices=['true', 'false'],
                              description='Safety Gate heartbeat 감시. 실물 평가 회차는 true 필수 (robot.launch.py require_heartbeat)'),
        DeclareLaunchArgument('params_file', default_value=_default_mission_params(),
                              description='미션 파라미터 yaml (mission.launch.py params_file). '
                                          '기본 = 설치된 recycle_mission config/mission.yaml'),
        DeclareLaunchArgument('masters', default_value='container', choices=['container', 'process'],
                              description='mission.launch.py masters: container (한 프로세스) | process (노드마다)'),
        DeclareLaunchArgument('perception', default_value='true', choices=['true', 'false'],
                              description='perception.launch.py detector:=region (깊이 인식). mock 에서는 false'),
        DeclareLaunchArgument('navigation', default_value='true', choices=['true', 'false'],
                              description='recycle_bringup navigation.launch.py (지도·AMCL·Nav2, map TF). mock 에서는 false'),
        DeclareLaunchArgument('record', default_value='false', choices=['true', 'false'],
                              description='record.launch.py (rosbag2). 평가 회차는 true'),
    ]
    # 넘김 인자 (비우면 하위 launch 기본값)
    for name, where in [
            ('opencr_port', 'robot'), ('lidar_port', 'robot'), ('camera', 'robot (true|false)'),
            ('camera_profile', 'robot'), ('camera_mount_xyz', 'robot'), ('camera_mount_rpy', 'robot'),
            ('wrist_d435', 'robot'), ('drive_speed', 'robot·navigation'), ('safety_params', 'robot'),
            ('manipulation_params', 'robot'), ('manual_grasp', 'robot (true = ACT 집기 기다림)'),
            ('camera_initial_reset', 'robot (true = 켤 때 D435 하드웨어 리셋)'),
            ('camera_depth', 'robot (false = 깊이·정렬 끔, 컬러만)'),
            ('detector', 'perception (기본 region)'), ('region_params', 'perception'),
            ('perception_params', 'perception params_file'), ('target_frame', 'perception'),
            ('map', 'navigation'), ('initial_pose', 'navigation (x y yaw)'), ('nav_params', 'navigation params_file'),
            ('amcl_set_initial_pose', 'navigation (true = 켤 때 initial_pose 를 AMCL 이 바로 씀)'),
            ('publish_initial_pose', 'navigation (false = /initialpose 스크립트 끔)'),
            ('record_images', 'record images'), ('record_image_hz', 'record image_hz'),
            ('record_depth', 'record depth'), ('record_output', 'record output'), ('record_run_id', 'record run_id')]:
        args.append(DeclareLaunchArgument(name, default_value='',
                                          description=f'{where} 로 넘김. 비우면 그 launch 의 기본값'))
    return LaunchDescription(args + _domain_actions() + [OpaqueFunction(function=_setup)])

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
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

# (pi_all 인자, 하위 launch 인자) — 비어 있지 않을 때만 넘긴다. 이름은 하위 launch 의 DeclareLaunchArgument 와 같다.
ROBOT_PASS = [('opencr_port', 'opencr_port'), ('lidar_port', 'lidar_port'), ('camera', 'camera'),
              ('camera_profile', 'camera_profile'), ('camera_mount_xyz', 'camera_mount_xyz'),
              ('camera_mount_rpy', 'camera_mount_rpy'), ('wrist_d435', 'wrist_d435'),
              ('drive_speed', 'drive_speed'), ('safety_params', 'safety_params'),
              ('manipulation_params', 'manipulation_params')]
PERCEPTION_PASS = [('detector', 'detector'), ('region_params', 'region_params'),
                   ('perception_params', 'params_file'), ('target_frame', 'target_frame')]
NAVIGATION_PASS = [('map', 'map'), ('initial_pose', 'initial_pose'), ('nav_params', 'params_file'),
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
    return GroupAction(scoped=True, forwarding=False, actions=[IncludeLaunchDescription(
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


def generate_launch_description():
    args = [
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
            ('manipulation_params', 'robot'),
            ('detector', 'perception (기본 region)'), ('region_params', 'perception'),
            ('perception_params', 'perception params_file'), ('target_frame', 'perception'),
            ('map', 'navigation'), ('initial_pose', 'navigation (x y yaw)'), ('nav_params', 'navigation params_file'),
            ('record_images', 'record images'), ('record_image_hz', 'record image_hz'),
            ('record_depth', 'record depth'), ('record_output', 'record output'), ('record_run_id', 'record run_id')]:
        args.append(DeclareLaunchArgument(name, default_value='',
                                          description=f'{where} 로 넘김. 비우면 그 launch 의 기본값'))
    return LaunchDescription(args + [OpaqueFunction(function=_setup)])

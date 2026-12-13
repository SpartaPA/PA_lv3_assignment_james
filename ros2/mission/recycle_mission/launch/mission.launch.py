"""미션 Master 노드 실행: mission_master + perception_master + control_master (3 Master, 팀 설계 문서 5절).
robot_description 은 /robot_description 토픽(transient_local)에서 받는다.

  ros2 launch recycle_mission mission.launch.py                      # masters:=container (기본, 한 프로세스)
  ros2 launch recycle_mission mission.launch.py masters:=process     # 노드마다 프로세스
  ros2 launch recycle_mission mission.launch.py params_file:=/path/my_mission.yaml

세 노드 (docs/architecture.md "3 Master 구조", 패키지: mission_master = recycle_mission,
perception_master = recycle_perception_master, control_master = recycle_control_master, 공통 = recycle_mission_core):
  mission_master     Mission (IDLE·RUN·COMPLETE·ERROR) + Task (Search·Drive·Pick·Place·Fail·Retry) 상태기계,
                     원인별 재시도 (retry_policy), 회차 기록. /mission/* 서비스, /mission/status (1 Hz = 하위 Master lease)
  perception_master  action 서버 /perception/search_object · /perception/observe_check (관측 병합·VLM 선택·확인)
  control_master     action 서버 /control/drive · /control/pick · /control/place · /control/recover.
                     미션 쪽 바퀴 명령 (/cmd_vel, + control 이 보낸 Nav2 goal 의 collision_monitor 출력), /safety/heartbeat, 팔·Nav2·VLA 창, 안전 R1~R11, /control/status · /control/run_log

masters:=container  세 노드를 컴포넌트 컨테이너 하나 (component_container, 단일 스레드 executor) 에 — 같이 뜨고 같이 죽는다.
                    프로세스 사이 통신이 없어 가볍다 (기본). 한 노드가 죽으면 셋 다 죽고 바퀴 명령도 끊긴다
                    (Safety Gate 의 heartbeat 감시가 멈춘다).
masters:=process    노드마다 실행 파일 — mission_master 가 죽으면 control_master 는 lease (mission_lease_s) 로
                    모든 goal 을 abort 하고 바퀴 0·heartbeat 중단 (R5), perception goal 도 lease 로 끝난다.
                    노드별로 다시 띄우거나 로그를 나눠 볼 때.
params_file 하나를 세 노드에 준다 (노드 이름 구역 mission_master: · perception_master: · control_master:).
주행 속도 (drive_speed.yaml) 는 바퀴를 움직이는 control_master 에만.
"""
import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode


def speed_params(real):
    """주행 속도는 recycle_bringup/config/drive_speed.yaml (Safety Gate·Nav2 와 같은 파일). 실물은 drive_speed.real 로 덮어씀."""
    sys.path.insert(0, os.path.join(get_package_share_directory("recycle_bringup"), "launch"))
    import drive_speed
    s = drive_speed.load(real=real)
    return {"max_linear_mps": s["precise_linear"], "max_angular_rps": s["precise_angular"],
            "carry_speed_scale": s["carry_scale"], "carry_angular_accel_rps2": s["carry_angular_accel"],
            "nav_angular_accel_rps2": s["nav_angular_accel"],
            "carry_linear_accel_mps2": s["carry_linear_accel"], "nav_linear_accel_mps2": s["max_linear_accel"]}


OLD_NODE_SECTION = "mission_manager"
NEW_NODE_SECTIONS = ("mission_master", "perception_master", "control_master")


def check_params_file(path):
    """나누기 전 파라미터 파일 (노드 구역 mission_manager:) 이면 시작 전에 멈춘다.
    그대로 띄우면 세 Master 가 그 구역 값을 하나도 받지 못하고 조용히 기본값으로 돈다."""
    import yaml
    try:
        with open(path) as f:
            data = yaml.safe_load(f) or {}
    except OSError as e:
        raise RuntimeError(f"params_file 을 읽을 수 없음: {path} ({e})")
    if isinstance(data, dict) and OLD_NODE_SECTION in data:
        raise RuntimeError(
            f"params_file {path} 에 옛 노드 구역 '{OLD_NODE_SECTION}:' 가 있음 — 3 Master 로 나뉜 뒤에는 쓰이지 않는다. "
            f"키 이름은 그대로 두고 새 구역 {' · '.join(s + ':' for s in NEW_NODE_SECTIONS)} 로 옮길 것 "
            f"(어느 키가 어느 구역인지는 recycle_mission/config/mission.yaml 참고)")


def bin_tags_node(params_file, sim_time, remaps):
    """mission_master.bin_source 가 live 면 수거함 AprilTag 관측 노드 (recycle_perception_py bin_tags) 를 같이 띄운다.

    수거함 위치는 이 노드가 낸 /recycle/bins 로만 정해지므로 미션과 늘 같이 떠야 한다 (따로 켜는 것을 잊으면
    수거함이 하나도 없음). 경기장 다각형 (벽 쪽 태그의 입구 방향) 은 perception_master vlm_select.arena.polygon 을 쓴다.
    params_file 의 bin_tags: 구역이 있으면 그 값이 우선이다.
    """
    import yaml
    try:
        with open(params_file) as f:
            data = yaml.safe_load(f) or {}
    except OSError:
        return []

    def section(name):
        sec = data.get(name) or {}
        return sec.get("ros__parameters") or {}

    if section("mission_master").get("bin_source", "yaml") != "live":
        return []
    arena = ((section("perception_master").get("vlm_select") or {}).get("arena") or {}).get("polygon") or []
    params = [{"arena_polygon": [float(v) for v in arena] or [0.0]}, sim_time]
    if "bin_tags" in data:
        params.insert(1, params_file)
    print(f"[mission.launch] bin_source live → bin_tags (수거함 AprilTag 관측) 같이 띄움, 경기장 다각형 {len(arena) // 2} 점")
    return [Node(package="recycle_perception_py", executable="bin_tags", name="bin_tags", output="screen",
                 parameters=params, remappings=remaps)]


def _setup(context):
    real = LaunchConfiguration("use_sim_time").perform(context).lower() != "true"
    masters = LaunchConfiguration("masters").perform(context)
    if masters not in ("container", "process"):
        raise RuntimeError(f"masters:={masters} — container 또는 process")
    params_file = LaunchConfiguration("params_file").perform(context)
    check_params_file(params_file)
    sim_time = {"use_sim_time": LaunchConfiguration("use_sim_time").perform(context).lower() == "true"}
    mission_params = [params_file, sim_time]
    perception_params = [params_file, sim_time]
    control_params = [params_file, speed_params(real), sim_time]
    # 실물: Nav2 가 노트북 도메인에 있으면 map→odom 은 nav_bridge 가 /tf_mission 으로 넘겨 준다 (recycle_navigation)
    tf_topic = LaunchConfiguration("tf_topic").perform(context)
    remaps = [("/tf", tf_topic)] if tf_topic != "/tf" else []
    if remaps and masters == "container":
        # 컨테이너에서는 ComposableNode 의 remap 이 그 노드에만 걸리고, tf2 TransformListener 가 따로 만드는
        # transform_listener_impl 노드에는 안 걸린다 → 미션이 /tf 만 듣고 map→odom(/tf_mission) 을 못 받음
        # (12-07 papimon: 물체 지도 "map→odom 없음" 으로 전부 버림, 후보 0). 프로세스 방식은 전역 remap 이라 걸린다
        print(f"[mission.launch] tf_topic:={tf_topic} → masters:=process 로 띄움 (컨테이너는 TF remap 이 안 걸림)")
        masters = "process"
    extra = bin_tags_node(params_file, sim_time, remaps)
    if masters == "process":
        return extra + [
            Node(package="recycle_control_master", executable="control_master", name="control_master",
                 output="screen", parameters=control_params, remappings=remaps),
            Node(package="recycle_perception_master", executable="perception_master", name="perception_master",
                 output="screen", parameters=perception_params, remappings=remaps),
            Node(package="recycle_mission", executable="mission_master", name="mission_master",
                 output="screen", parameters=mission_params, remappings=remaps),
        ]
    # 컴포넌트는 --params-file 을 받지 못한다 → 회차 기록 설정 지문(파일 sha256·git commit) 용 경로를 따로 넘김
    mission_params = mission_params + [{"params_files": [params_file]}]
    return extra + [ComposableNodeContainer(
        name="mission_masters", namespace="", package="rclcpp_components", executable="component_container",
        output="screen",
        composable_node_descriptions=[
            ComposableNode(package="recycle_control_master", plugin="recycle_mission::ControlMaster",
                           name="control_master", parameters=control_params, remappings=remaps),
            ComposableNode(package="recycle_perception_master", plugin="recycle_mission::PerceptionMaster",
                           name="perception_master", parameters=perception_params, remappings=remaps),
            ComposableNode(package="recycle_mission", plugin="recycle_mission::MissionMaster",
                           name="mission_master", parameters=mission_params, remappings=remaps),
        ])]


def generate_launch_description():
    default = os.path.join(get_package_share_directory("recycle_mission"), "config", "mission.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("params_file", default_value=default, description="mission 파라미터 yaml"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("tf_topic", default_value="/tf",
                              description="TF 토픽. 실물 Nav2 중계는 /tf_mission (recycle_navigation nav_bridge)"),
        DeclareLaunchArgument("masters", default_value="container",
                              description="container (한 프로세스, 같이 죽음) | process (노드마다 프로세스)"),
        OpaqueFunction(function=_setup),
    ])

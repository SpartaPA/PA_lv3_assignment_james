"""미션 Master 노드 실행: mission_manager + perception_master (3 Master 분리 1단계, control_master 는 2단계).
robot_description 은 /robot_description 토픽(transient_local)에서 받는다.

  ros2 launch recycle_mission mission.launch.py                      # masters:=container (기본, 한 프로세스)
  ros2 launch recycle_mission mission.launch.py masters:=process     # 노드마다 프로세스
  ros2 launch recycle_mission mission.launch.py params_file:=/path/my_mission.yaml

masters:=container  두 노드를 컴포넌트 컨테이너 하나 (component_container, 단일 스레드) 에 — 같이 죽는다.
masters:=process    노드마다 실행 파일 — 하나가 죽으면 다른 쪽 goal 은 lease (master_lease_s) 로 끝난다.
params_file 하나를 두 노드에 준다 (노드 이름 구역 mission_manager: · perception_master:).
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


def _setup(context):
    real = LaunchConfiguration("use_sim_time").perform(context).lower() != "true"
    masters = LaunchConfiguration("masters").perform(context)
    if masters not in ("container", "process"):
        raise RuntimeError(f"masters:={masters} — container 또는 process")
    params_file = LaunchConfiguration("params_file").perform(context)
    sim_time = {"use_sim_time": LaunchConfiguration("use_sim_time").perform(context).lower() == "true"}
    mission_params = [params_file, speed_params(real), sim_time]
    perception_params = [params_file, sim_time]
    if masters == "process":
        return [
            Node(package="recycle_mission", executable="mission_manager", name="mission_manager",
                 output="screen", parameters=mission_params),
            Node(package="recycle_mission", executable="perception_master", name="perception_master",
                 output="screen", parameters=perception_params),
        ]
    # 컴포넌트는 --params-file 을 받지 못한다 → 회차 기록 설정 지문(파일 sha256·git commit) 용 경로를 따로 넘김
    mission_params = mission_params + [{"params_files": [params_file]}]
    return [ComposableNodeContainer(
        name="mission_masters", namespace="", package="rclcpp_components", executable="component_container",
        output="screen",
        composable_node_descriptions=[
            ComposableNode(package="recycle_mission", plugin="recycle_mission::MissionManager",
                           name="mission_manager", parameters=mission_params),
            ComposableNode(package="recycle_mission", plugin="recycle_mission::PerceptionMaster",
                           name="perception_master", parameters=perception_params),
        ])]


def generate_launch_description():
    default = os.path.join(get_package_share_directory("recycle_mission"), "config", "mission.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("params_file", default_value=default, description="mission 파라미터 yaml"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("masters", default_value="container",
                              description="container (한 프로세스, 같이 죽음) | process (노드마다 프로세스)"),
        OpaqueFunction(function=_setup),
    ])

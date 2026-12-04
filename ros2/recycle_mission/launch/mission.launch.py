"""mission_manager 실행. robot_description 은 /robot_description 토픽(transient_local)에서 받는다.

  ros2 launch recycle_mission mission.launch.py
  ros2 launch recycle_mission mission.launch.py params_file:=/path/my_mission.yaml
"""
import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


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
    return [Node(
        package="recycle_mission",
        executable="mission_manager",
        name="mission_manager",
        output="screen",
        parameters=[LaunchConfiguration("params_file"), speed_params(real),
                    {"use_sim_time": LaunchConfiguration("use_sim_time")}],
    )]


def generate_launch_description():
    default = os.path.join(get_package_share_directory("recycle_mission"), "config", "mission.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("params_file", default_value=default, description="mission 파라미터 yaml"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        OpaqueFunction(function=_setup),
    ])

"""Nav2 (upstream nav2.yaml: AMCL + MPPI + collision_monitor) + 발제 경기장 지도.

  ros2 launch recycle_bringup navigation.launch.py                         # 실물
  ros2 launch recycle_bringup navigation.launch.py use_sim_time:=true      # Isaac (sim/run.sh 가 사용)

collision_monitor 출력 /cmd_vel 은 Safety Gate 가 받는다 (recycle_bringup/robot.launch.py).
지도 (map 인자를 비우면):
  실물   — 실물 SLAM 지도 (recycle_navigation config/real/map/arena_slam.yaml, 발제: SLAM 으로 만든 지도만 인정).
           초기 자세 0 0 0 = SLAM 지도 원점. 다른 곳에 두면 initial_pose 인자나 RViz '2D Pose Estimate'
           (recycle_navigation navigation.launch.py 는 auto_localize 로 스캔을 지도에 맞춰 찾는다)
  Isaac  — maps/project3.yaml (sim/make_map.py 가 발제 에셋 좌표로 생성, map 원점 = 경기장 원점), 초기 자세 0.55 0.55 0
"""
import sys
from pathlib import Path

from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from nav2_common.launch import RewrittenYaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
import drive_speed  # noqa: E402  (config/drive_speed.yaml)


def start(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    # 주행 속도는 config/drive_speed.yaml (인자로 따로 주면 그 값)
    speed = drive_speed.load(arg('drive_speed'), real=arg('use_sim_time').lower() != 'true')

    def lim(name, key):
        v = arg(name)
        return v if v else str(speed[key])

    vx_max, wz_max, ax_max, az_max = (lim('vx_max', 'max_linear'), lim('wz_max', 'max_angular'),
                                      lim('ax_max', 'max_linear_accel'), lim('az_max', 'nav_angular_accel'))
    sim = arg('use_sim_time').lower() == 'true'
    # 명령 → 바퀴 지연: 실물은 0 명령 뒤 약 0.11 s (docs/real_robot_report_20261203.md §4).
    # MPPI 가 모르면 '명령이 바로 먹힌다'고 보고 회전·정지를 지나친다. 시뮬레이션은 0 (지연 미측정)
    model_delay = arg('model_delay') or ('0.0' if sim else '0.1')
    map_yaml = arg('map') or (str(Path(share('recycle_bringup')) / 'maps/project3.yaml') if sim else
                              str(Path(share('recycle_navigation')) / 'config/real/map/arena_slam.yaml'))
    x, y, yaw = (float(v) for v in (arg('initial_pose') or ('0.55 0.55 0.0' if sim else '0.0 0.0 0.0')).split())
    import math
    qz, qw = math.sin(yaw / 2), math.cos(yaw / 2)
    pose = ('{header: {frame_id: map}, pose: {pose: {position: {x: %f, y: %f}, orientation: {z: %f, w: %f}}, '
            'covariance: [0.04,0,0,0,0,0, 0,0.04,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0.03]}}'
            % (x, y, qz, qw))
    # upstream nav2.yaml 의 footprint 는 팔을 접은 상태 기준 (좌우 ±0.16). 물체를 옆(왼쪽)에 들고 운반하면
    # 왼쪽으로 약 0.2 m 까지 나와 벽 모서리에 걸렸다 (Isaac) → 왼쪽을 넓힌 footprint 로 덮어쓴다.
    # AMCL 갱신 기준: upstream 0.25 m / 0.2 rad 는 받침대 옆 짧은 직진·제자리 회전에서 거의 갱신되지 않아
    # 위치가 20 cm 넘게 어긋난 채 남았다 (Isaac) → 더 자주 갱신.
    # MPPI·복구 동작 속도·가속 한계는 config/drive_speed.yaml (Safety Gate 상한과 같은 파일) 에서.
    # upstream 은 1.9 rad/s, 3.5 rad/s² 를 계획해 Gate 가 잘라내며 덜컹였고, 옆에 든 물품이 회전 중 빠졌다 (Isaac).
    # amcl_set_initial_pose:=true — AMCL 이 active 되는 순간 initial_pose 를 스스로 쓴다 (스크립트·CLI 없이). 시작 자리가 고정인
    # 로봇용. /initialpose 스크립트는 ros2 CLI 로 AMCL 상태를 묻다 실물 Wi-Fi 에서 60 s 넘게 응답을 못 받아 초기 자세를 못 보냈고
    # Nav2 시작이 실패했다 (12-09 15:31 실물)
    amcl_init = {}
    if arg('amcl_set_initial_pose').lower() == 'true':
        amcl_init = {'set_initial_pose': 'true', 'x': str(x), 'y': str(y), 'yaw': str(yaw)}
    params = RewrittenYaml(source_file=arg('params_file'), param_rewrites={**amcl_init,
        'footprint': arg('footprint'), 'update_min_d': arg('amcl_update_min_d'),
        'update_min_a': arg('amcl_update_min_a'), 'vx_max': vx_max, 'wz_max': wz_max,
        'ax_max': ax_max, 'ax_min': '-' + ax_max, 'az_max': az_max,
        # 후진도 같은 한계로 (upstream vx_min -0.20 은 Gate 0.15 를 넘어 잘림)
        'vx_min': '-' + vx_max,
        # 진행 판정: upstream "10 s 안에 0.5 m" 는 물품을 든 동안 절반 속도(0.075 m/s, mission carry_speed_scale)에서
        # 제자리 회전이 끼면 지킬 수 없어 수거함 가는 길에 계속 실패했다 (Isaac) → 시간을 늘린다
        'movement_time_allowance': arg('movement_time_allowance'),
        # 복구 동작(spin) 도 같은 한계로 (upstream 1.0 rad/s, 3.2 rad/s²)
        'max_rotational_vel': wz_max, 'rotational_acc_lim': az_max,
        'model_delay_vx': model_delay, 'model_delay_wz': model_delay}, convert_types=True)
    out = [
        # 라이다에 찍히는 로봇 자기 부품 (라이다 옆 4~9 cm, 차체 footprint 안) 을 지운 /scan_nav. Nav2 (AMCL·costmap·
        # collision_monitor) 는 이것을 쓴다 (config/nav2.yaml). /scan 그대로면 collision_monitor 가 차체 안 점을 장애물로 보고
        # 속도를 0 으로 묶어 Nav2 목표를 줘도 출발하지 않았다 (12-09 12:24 실물: 75 s 동안 /cmd_vel 0, "Failed to make progress").
        # recycle_navigation 의 Wi-Fi 중계 launch 와 같은 노드 (scan_filter.py)
        Node(package='recycle_navigation', executable='scan_filter', output='screen',
             parameters=[{'use_sim_time': sim, 'footprint': arg('footprint')}]),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            str(Path(share('nav2_bringup')) / 'launch/bringup_launch.py')), launch_arguments={
                'map': map_yaml, 'use_sim_time': arg('use_sim_time'), 'params_file': params,
                'autostart': 'true', 'use_keepout_zones': 'false', 'use_speed_zones': 'false',
            }.items()),
        # 초기 자세는 AMCL 이 active 가 된 뒤 보내고, /amcl_pose 가 나올 때까지 (최대 3 번) 다시 보낸다.
        # 정해진 시각에 한 번만 보내면 바쁜 Pi 에서 AMCL 활성화가 늦을 때 버려진다 (12-08 20:36 실물:
        # 8 s 에 보냈는데 AMCL active 는 그 16 s 뒤 → "Please set the initial pose" 만 반복, map TF 없음)
    ]
    # publish_initial_pose:=false — 위치를 다른 노드 (recycle_navigation auto_localize) 가 찾아 알릴 때. 켜 두면 이 스크립트가
    # AMCL 활성 뒤 (0,0,0) 을 보내 auto_localize 가 맞춘 위치를 덮어썼다 (12-09 09:40 실물: 정확한 위치 (−0.89, 0.84) → (0,0)
    # → Nav2 "Failed to create plan", 관측 지점 주행 실패)
    if arg('publish_initial_pose').lower() == 'true':
        out.append(TimerAction(period=float(arg('initial_pose_delay')), actions=[ExecuteProcess(
            cmd=['bash', '-c', INITIAL_POSE_SH], additional_env={'INITIAL_POSE': pose}, output='screen')]))
    return out


INITIAL_POSE_SH = r"""
# AMCL active 기다리기: 서비스로 직접 묻는다. ros2 lifecycle get 은 ros2 daemon 노드 목록이 낡으면 떠 있는 AMCL 도
# "Node not found" 라 120 s 를 다 기다리고 초기 자세를 늦게 보내 Nav2 시작이 실패했다 (12-09 컨테이너 재현)
for i in $(seq 40); do timeout 15 ros2 service call /amcl/get_state lifecycle_msgs/srv/GetState 2>/dev/null | grep -q "label=.active" && break; sleep 1; done
# 이미 위치가 있으면 (다른 노드가 알림) 보내지 않는다. /amcl_pose 는 transient_local 이라 그 QoS 로 받아야 마지막 값이 온다
if timeout 5 ros2 topic echo --once --qos-durability transient_local --qos-reliability reliable /amcl_pose geometry_msgs/msg/PoseWithCovarianceStamped > /dev/null 2>&1; then
  echo "[initial_pose] AMCL 에 이미 위치가 있음 — 보내지 않음"; exit 0
fi
for k in 1 2 3; do
  timeout 10 ros2 topic pub --once -w 1 /initialpose geometry_msgs/msg/PoseWithCovarianceStamped "$INITIAL_POSE" > /dev/null
  if timeout 5 ros2 topic echo --once --qos-durability transient_local --qos-reliability reliable /amcl_pose geometry_msgs/msg/PoseWithCovarianceStamped > /dev/null 2>&1; then echo "[initial_pose] AMCL 초기 자세 적용됨 ($k 번째)"; exit 0; fi
done
echo "[initial_pose] AMCL 이 /amcl_pose 를 내지 않음 — RViz 2D Pose Estimate 로 직접 지정"
"""


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value='',
                              description='지도 yaml. 비우면 실물 = SLAM 지도, use_sim_time:=true = 에셋 지도 maps/project3.yaml'),
        DeclareLaunchArgument('params_file', default_value=str(
            Path(share('recycle_bringup')) / 'config/nav2.yaml')),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('initial_pose', default_value='',
                              description='x y yaw(rad), map 기준. 비우면 실물 0 0 0 (SLAM 원점), Isaac 0.55 0.55 0'),
        DeclareLaunchArgument('footprint', default_value='[[-0.205,-0.16],[0.125,-0.16],[0.125,0.22],[-0.205,0.22]]',
                              description='base_link 기준 [m]. 왼쪽 0.22 = 옆 운반 자세의 팔·물체'),
        DeclareLaunchArgument('model_delay', default_value='',
                              description='MPPI 명령 지연 [s]. 비우면 실물 0.1, use_sim_time:=true 면 0'),
        DeclareLaunchArgument('amcl_update_min_d', default_value='0.1', description='AMCL 갱신 이동 거리 [m]'),
        DeclareLaunchArgument('amcl_update_min_a', default_value='0.1', description='AMCL 갱신 회전 [rad]'),
        DeclareLaunchArgument('movement_time_allowance', default_value='30.0',
                              description='Nav2 진행 판정: 이 시간 안에 0.5 m 못 가면 실패 [s] (upstream 10)'),
        DeclareLaunchArgument('drive_speed', default_value=drive_speed.default_path(),
                              description='주행 속도 파일 (Gate·Nav2·mission 공통)'),
        DeclareLaunchArgument('vx_max', default_value='', description='MPPI 최대 전진 [m/s] (비우면 drive_speed.max_linear)'),
        DeclareLaunchArgument('wz_max', default_value='', description='MPPI 최대 회전 [rad/s] (비우면 drive_speed.max_angular)'),
        DeclareLaunchArgument('ax_max', default_value='', description='MPPI 최대 가속·감속 [m/s²] (비우면 drive_speed.max_linear_accel)'),
        DeclareLaunchArgument('az_max', default_value='', description='MPPI 최대 각가속 [rad/s²] (비우면 drive_speed.nav_angular_accel)'),
        DeclareLaunchArgument('initial_pose_delay', default_value='8.0'),
        DeclareLaunchArgument('amcl_set_initial_pose', default_value='false', choices=['true', 'false'],
                              description='true 면 AMCL 파라미터(set_initial_pose)로 initial_pose 를 켤 때 바로 씀 (고정 시작 자리)'),
        DeclareLaunchArgument('publish_initial_pose', default_value='true', choices=['true', 'false'],
                              description='false 면 초기 자세를 보내지 않음 (auto_localize 등이 따로 알릴 때)'),
        OpaqueFunction(function=start),
    ])

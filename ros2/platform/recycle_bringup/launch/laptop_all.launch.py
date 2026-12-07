"""노트북(GPU)에서 한 줄로: VLM (vlm_verifier) + VLA 실행기 (learning/ros_policy.py) + VLA 어댑터.

docs/team_guide.md 3절의 노트북 터미널들을 묶은 것이다. 기존 launch 는 고치지 않고 그대로 부른다.

  perception.launch.py   (recycle_perception) localizer:=false vlm:=true   (노트북이 raw 깊이를 구독하지 않게)
  learning/ros_policy.py --policy … --instruction … --hz … --trace …          (vla:=true, --execute 없이, 명령 토픽 /vla/blocked/*)
  vla_adapter.launch.py  (recycle_vla)        instruction:=<instruction>    (vla:=true)

  ros2 launch recycle_bringup laptop_all.launch.py                                  # VLM + VLA (repo = $WAFFLE_WS)
  ros2 launch recycle_bringup laptop_all.launch.py vla_python:=$HOME/isaaclab/.venv/bin/python
  ros2 launch recycle_bringup laptop_all.launch.py vla:=false                       # VLM 만

ros_policy.py 는 rclpy 와 torch·transformers 를 한 파이썬에서 쓴다 (vla_python). 그 프로세스가 죽거나 시작하지 못해도
(torch 없음 등) launch 는 끝나지 않고 vlm_verifier·vla_adapter 는 계속 돈다 — 로그의 [laptop_all] 줄을 볼 것.
VLA 가 없으면 control_master 의 VLA 창이 열리지 않아 평가 회차는 시작이 거부된다 (vla_adapter 는 있어도 원출력이 없음).

repo: 저장소 경로 (learning/ 이 있는 곳). 기본 $WAFFLE_WS. README "설치" 처럼 $WAFFLE_WS 가 작업 공간이고 저장소가 그 안
한 단계 아래 폴더면 거기서 learning/ros_policy.py 를 찾는다.
"""
import os
import re
import shutil
from pathlib import Path

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, GroupAction, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration

# ros_policy 의 명령 토픽을 아무도 받지 않는 이름으로 돌린다 (docs/team_guide.md 3절 5), recycle_vla/README.md).
# remap 이 없으면 어댑터가 창 열기를 거부한다 (vla_adapter.yaml: 명령 토픽에 control_master·collision_monitor 외 발행자).
BLOCKED_REMAPS = ['-r', 'cmd_vel:=/vla/blocked/cmd_vel',
                  '-r', 'arm_controller/joint_trajectory:=/vla/blocked/arm',
                  '-r', 'gripper_controller/joint_trajectory:=/vla/blocked/gripper']
DEFAULT_POLICY = 'checkpoints/waffle-hf-vla.pt'   # learning/ 기준

PERCEPTION_PASS = [('vlm_model', 'vlm_model'), ('ollama_url', 'ollama_url'), ('vlm_log_dir', 'vlm_log_dir'),
                   ('vlm_enforce', 'vlm_enforce'), ('vlm_compressed', 'vlm_compressed'),
                   ('perception_params', 'params_file')]
ADAPTER_PASS = [('vla_log_dir', 'log_dir'), ('safety_params', 'safety_params'), ('vla_params', 'params')]


def launch_file(package, name):
    try:
        share = get_package_share_directory(package)
    except PackageNotFoundError:
        raise RuntimeError(
            f"laptop_all: 패키지 '{package}' 를 찾지 못함 — 빌드되지 않았거나 install/setup.bash 를 source 하지 않음. "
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


def find_learning(repo):
    """repo/learning/ros_policy.py, 없으면 repo/*/learning/ros_policy.py (작업 공간 안 저장소) 하나."""
    root = Path(os.path.expanduser(repo))
    if (root / 'learning/ros_policy.py').is_file():
        return root / 'learning'
    found = sorted(root.glob('*/learning/ros_policy.py'))
    if len(found) == 1:
        return found[0].parent
    raise RuntimeError(
        f"laptop_all: {root} 에서 learning/ros_policy.py 를 찾지 못함"
        + (f" (후보가 여럿: {', '.join(str(f) for f in found)})" if found else '')
        + " — repo:=<저장소 경로> 를 주거나 vla:=false")


def vla_actions(arg):
    repo = arg('repo')
    if not repo:
        raise RuntimeError('laptop_all: repo 가 비어 있음 — export WAFFLE_WS=<저장소 경로> (tools/robot_env.bash 안내) 또는 '
                           'repo:=<저장소 경로>. VLA 없이 VLM 만 띄우려면 vla:=false')
    learning = find_learning(repo)
    instruction = arg('instruction')
    if not re.fullmatch(r'[A-Za-z0-9_ .,-]+', instruction):
        raise RuntimeError(f'laptop_all: instruction:={instruction!r} — 영문·숫자·공백·_.,- 만 (ros_policy --instruction)')
    hz = arg('vla_hz')
    try:
        if float(hz) <= 0:
            raise ValueError
    except ValueError:
        raise RuntimeError(f'laptop_all: vla_hz:={hz} — 양수')
    policy = Path(os.path.expanduser(arg('vla_policy') or DEFAULT_POLICY))
    if not policy.is_absolute():
        policy = learning / policy
    out = [include('recycle_vla', 'vla_adapter.launch.py', {
        'instruction': instruction,
        **{child: arg(mine) for mine, child in ADAPTER_PASS if arg(mine) != ''}})]

    python = arg('vla_python')
    if not shutil.which(os.path.expanduser(python)):
        # 실행기만 빼고 나머지는 계속 (어댑터·VLM 은 떠 있음)
        return out + [LogInfo(msg=f'[laptop_all] VLA 실행기를 띄우지 않음: vla_python:={python} 을 찾지 못함. '
                                  'torch·transformers·rclpy 가 같이 되는 파이썬 경로를 줄 것')]
    if not policy.is_file():
        return out + [LogInfo(msg=f'[laptop_all] VLA 실행기를 띄우지 않음: 체크포인트 {policy} 없음 (vla_policy:=…)')]

    cmd = [os.path.expanduser(python), str(learning / 'ros_policy.py'), '--policy', str(policy),
           '--instruction', instruction, '--hz', hz]
    if arg('vla_trace'):
        cmd += ['--trace', os.path.expanduser(arg('vla_trace'))]
    if arg('vla_device'):
        cmd += ['--device', arg('vla_device')]
    cmd += ['--ros-args', *BLOCKED_REMAPS]
    if any(c.startswith('--exec') for c in cmd):  # 원출력만 (어댑터가 검사해 Gate 로). 직접 실행은 시뮬레이션 전용 (sim/vla.sh --direct)
        raise RuntimeError('laptop_all: ros_policy.py 를 --execute 로 띄우지 않음 (실물은 어댑터·Gate 경유만)')
    policy_proc = ExecuteProcess(cmd=cmd, cwd=str(learning), name='ros_policy', output='screen')
    # 죽어도 launch 를 끝내지 않는다 (ExecuteProcess 기본 on_exit 없음) — 알림만
    notice = RegisterEventHandler(OnProcessExit(target_action=policy_proc, on_exit=lambda event, _ctx: LogInfo(
        msg=f'[laptop_all] VLA 실행기 ros_policy.py 종료 (코드 {event.returncode}). vlm_verifier·vla_adapter 는 계속 돈다. '
            f'torch 없음·GPU 메모리 부족이면 vla_python·vla_device 를 확인하고 이 launch 를 다시 띄울 것')))
    return out + [LogInfo(msg='[laptop_all] VLA 실행기: ' + ' '.join(cmd)), notice, policy_proc]


def _setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    actions = [include('recycle_perception', 'perception.launch.py', {
        'localizer': 'false', 'vlm': 'true',
        **{child: arg(mine) for mine, child in PERCEPTION_PASS if arg(mine) != ''}})]
    if arg('vla') == 'true':
        actions += vla_actions(arg)
    else:
        actions.append(LogInfo(msg='[laptop_all] vla:=false — VLA 실행기·어댑터 없음 (평가 회차는 시작 거부)'))
    return actions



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
        DeclareLaunchArgument('vla', default_value='true', choices=['true', 'false'],
                              description='VLA 실행기 (ros_policy.py) + 어댑터. false 면 VLM 만'),
        DeclareLaunchArgument('repo', default_value=EnvironmentVariable('WAFFLE_WS', default_value=''),
                              description='저장소 경로 (learning/ 이 있는 곳). 기본 $WAFFLE_WS'),
        DeclareLaunchArgument('vla_python', default_value='python3',
                              description='ros_policy.py 를 돌릴 파이썬 (rclpy + torch + transformers)'),
        DeclareLaunchArgument('vla_policy', default_value=DEFAULT_POLICY,
                              description='체크포인트. 상대 경로면 <repo>/learning 기준'),
        DeclareLaunchArgument('instruction', default_value='pick_and_place',
                              description='VLA 지시문 — ros_policy --instruction 과 vla_adapter instruction 에 같은 값'),
        DeclareLaunchArgument('vla_hz', default_value='5', description='ros_policy --hz'),
        DeclareLaunchArgument('vla_trace', default_value='/tmp/vla_trace.jsonl',
                              description='ros_policy --trace (비우면 안 남김)'),
        DeclareLaunchArgument('vla_device', default_value='', description='ros_policy --device (비우면 그 기본 cuda)'),
    ]
    for name, where in [('vlm_model', 'perception'), ('ollama_url', 'perception'), ('vlm_log_dir', 'perception'),
                        ('vlm_enforce', 'perception'), ('vlm_compressed', 'perception'),
                        ('perception_params', 'perception params_file'), ('vla_log_dir', 'vla_adapter log_dir'),
                        ('safety_params', 'vla_adapter (Pi robot.launch.py 와 같은 파일)'),
                        ('vla_params', 'vla_adapter params')]:
        args.append(DeclareLaunchArgument(name, default_value='',
                                          description=f'{where} 로 넘김. 비우면 그 launch 의 기본값'))
    return LaunchDescription(args + _domain_actions() + [OpaqueFunction(function=_setup)])

"""러너 멈춤 검사 — 가짜 Nav2 액션 서버 (ROS 2 필요, 로봇·Nav2·시뮬레이션 없이). ROS 가 없으면 건너뛴다.

  source /opt/ros/lyrical/setup.bash && source <ws>/install/setup.bash
  python3 -m pytest -q tools/nav_test/test_runner_ros.py

가짜 노드: controller_server (FollowPath.vx_max=0.15), safety_gate (base.max_linear=0.15), /amcl_pose,
navigate_to_pose 액션 서버 (취소 요청이 올 때까지 실행 중). 러너를 subprocess 로 띄워 목표가 들어오면
SIGINT · SIGTERM · E-stop 이벤트를 주고, 서버가 취소 요청을 받았는지·run.yaml 이 aborted 인지 본다.
다른 DOMAIN·LOCALHOST 로 띄워 같은 망의 로봇과 섞이지 않는다.
"""
import os
import signal
import subprocess
import sys
import threading
import time

import pytest
import yaml

try:   # 모듈 단위 importorskip 은 ROS pytest 플러그인(launch_testing)과 함께 쓰면 다른 파일 수집까지 멈춘다
    import rclpy
    import nav2_msgs.action  # noqa: F401
    HAVE_ROS = True
except ImportError:
    HAVE_ROS = False
pytestmark = pytest.mark.skipif(not HAVE_ROS, reason='ROS 2 (rclpy, nav2_msgs) 없음')

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from test_judge import cfg as filled_cfg  # noqa: E402

DOMAIN = '83'


@pytest.fixture
def fake_nav(monkeypatch):
    monkeypatch.setenv('ROS_DOMAIN_ID', DOMAIN)
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from nav2_msgs.action import NavigateToPose
    from rclpy.action import ActionServer, CancelResponse, GoalResponse
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

    ctx = rclpy.Context()
    rclpy.init(context=ctx)
    st = {'goal': threading.Event(), 'cancel': threading.Event()}
    ctrl = Node('controller_server', context=ctx)
    ctrl.declare_parameter('FollowPath.vx_max', 0.15)
    gate = Node('safety_gate', context=ctx)
    gate.declare_parameter('base.max_linear', 0.15)
    nav = Node('fake_bt_navigator', context=ctx)
    cbg = ReentrantCallbackGroup()

    def execute(gh):
        st['goal'].set()
        while not gh.is_cancel_requested:
            time.sleep(0.05)
        gh.canceled()
        return NavigateToPose.Result()

    def on_cancel(_req):
        st['cancel'].set()
        return CancelResponse.ACCEPT

    server = ActionServer(nav, NavigateToPose, 'navigate_to_pose', execute_callback=execute,
                          goal_callback=lambda _g: GoalResponse.ACCEPT, cancel_callback=on_cancel,
                          callback_group=cbg)
    amcl_pub = nav.create_publisher(PoseWithCovarianceStamped, '/amcl_pose', QoSProfile(
        depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    m = PoseWithCovarianceStamped()
    m.header.frame_id = 'map'
    m.header.stamp = nav.get_clock().now().to_msg()
    m.pose.pose.orientation.w = 1.0
    m.pose.covariance[0] = m.pose.covariance[7] = 0.0025
    m.pose.covariance[35] = 0.0025
    amcl_pub.publish(m)
    ex = MultiThreadedExecutor(num_threads=4, context=ctx)
    for n in (ctrl, gate, nav):
        ex.add_node(n)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    st['gate'] = gate
    yield st
    ex.shutdown(timeout_sec=2.0)
    th.join(5.0)
    server.destroy()
    for n in (ctrl, gate, nav):
        n.destroy_node()
    rclpy.shutdown(context=ctx)


def start_runner(tmp_path):
    c = filled_cfg('detour')
    w, h = 20, 20
    (tmp_path / 'arena.pgm').write_bytes(b'P5\n%d %d\n255\n' % (w, h) + bytes([254] * (w * h)))
    (tmp_path / 'arena.yaml').write_text('image: arena.pgm\nresolution: 0.25\norigin: [-1, -2, 0]\n')
    c['map'] = {'yaml_path': str(tmp_path / 'arena.yaml'), 'source': 'slam'}
    cfg_path = tmp_path / 'cfg.yaml'
    cfg_path.write_text(yaml.safe_dump(c, allow_unicode=True))
    logs = tmp_path / 'runs'
    p = subprocess.Popen([sys.executable, os.path.join(HERE, 'run_nav_obstacle.py'), '--config', str(cfg_path),
                          '--run-kind', 'practice', '--no-bag', '--log-dir', str(logs), '--operator', 'test'],
                         stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    p.stdin.write('\n')            # detour: 장애물 놓음 → 목표 전송
    p.stdin.flush()
    return p, logs


def finish(p, logs):
    try:
        out, _ = p.communicate(timeout=60)
    except subprocess.TimeoutExpired:
        p.kill()
        out, _ = p.communicate()
        pytest.fail('러너가 끝나지 않음\n' + out)
    runs = os.listdir(logs)
    assert len(runs) == 1, out
    with open(logs / runs[0] / 'run.yaml', encoding='utf-8') as f:
        return yaml.safe_load(f), out


@pytest.mark.parametrize('sig, reason', [(signal.SIGINT, 'ctrl_c'), (signal.SIGTERM, 'sigterm')])
def test_signal_cancels_goal(fake_nav, tmp_path, sig, reason):
    p, logs = start_runner(tmp_path)
    assert fake_nav['goal'].wait(40), '목표가 서버에 오지 않음'
    time.sleep(0.5)
    p.send_signal(sig)
    run, out = finish(p, logs)
    assert fake_nav['cancel'].is_set(), out
    assert run['run_end_reason'] == reason and run['outcome'] == 'aborted', out
    assert run['checks']['cancel_confirmed'] is True
    assert run['checks']['nav2_vx_max'] == 0.15 and run['checks']['gate_max_linear'] == 0.15
    assert p.returncode == 3


def test_estop_event_cancels_goal(fake_nav, tmp_path):
    SafetyEvent = pytest.importorskip('recycle_interfaces.msg').SafetyEvent
    pub = fake_nav['gate'].create_publisher(SafetyEvent, '/safety/events', 50)
    p, logs = start_runner(tmp_path)
    assert fake_nav['goal'].wait(40), '목표가 서버에 오지 않음'
    end = time.time() + 15
    while not fake_nav['cancel'].is_set() and time.time() < end:
        pub.publish(SafetyEvent(channel='estop', verdict='stop', reason='E-stop latch (/safety/estop)'))
        time.sleep(0.2)
    run, out = finish(p, logs)
    assert fake_nav['cancel'].is_set(), out
    assert run['run_end_reason'] == 'estop' and run['outcome'] == 'aborted', out

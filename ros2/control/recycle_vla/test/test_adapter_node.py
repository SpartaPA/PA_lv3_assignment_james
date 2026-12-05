"""VLA 어댑터 노드 수준 테스트: 실제 vla_adapter + 실제 safety_gate (스트림 모드 꺼짐, 실물 설정) + 가짜 컨트롤러.

판정 로직은 test_decision.cpp 가 본다. 여기서는 배선을 본다 (기준: docs/mission_spec_v1.md §8):
창 밖 원출력은 보내지 않음, 범위 안 목표는 0.5 s 한 걸음으로 Gate 를 지나 컨트롤러에 도착, 바퀴·그리퍼 닫기 성분은
보내지 않음, 범위 밖 목표는 연속 거부로 창이 닫힘, pre-grasp 도달(FK) → reached, 창을 열 때 그리퍼 열기,
이전 걸음이 남아 있으면 창 열기 거부, 실물 역할 제한, E-stop, 시계 어긋남, 명령 토픽의 VLA 실행기 발행자 → 거부,
출력 액션이 /safety/ 가 아니면 시작 거부.

CMake 가 ADAPTER_EXE, TEST_URDF 를 준다. Gate 는 설치된 recycle_safety_gate 의 실행 파일.
ROS_DOMAIN_ID 는 ament_add_ros_isolated_pytest 가 격리.
"""
import json
import os
import subprocess
import tempfile
import threading
import time

import pytest
from ament_index_python.packages import get_package_prefix
import rclpy
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from recycle_interfaces.msg import MissionStatus, VlaResult
from recycle_interfaces.srv import VlaEnable
from sensor_msgs.msg import CompressedImage, JointState
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory
from builtin_interfaces.msg import Time

ARM = ['joint1', 'joint2', 'joint3', 'joint4']
HOME = [0.0, -1.0, 0.7, 0.3]
NAMES = ['linear_m_s', 'yaw_rad_s', *ARM, 'gripper_left_joint']
FAR = (5.0, 0.0, -1.0)  # 닿지 않는 pre-grasp 목표 (z 가 낮아 overshoot 도 아님)


def wait_for(pred, timeout=5.0, step=0.02):
    end = time.time() + timeout
    while time.time() < end:
        if pred():
            return True
        time.sleep(step)
    return pred()


class Harness(Node):
    def __init__(self):
        super().__init__('vla_test_harness')
        cb = ReentrantCallbackGroup()
        self.goals = []
        self.gripper_pos = 0.015      # 열림
        self.hold = threading.Event()  # set 이면 가짜 goal 이 release 될 때까지 끝나지 않음
        self.release = threading.Event()
        self.ignore_cancel = False
        self.servers = [
            ActionServer(self, FollowJointTrajectory, f'/{c}_controller/follow_joint_trajectory', self._execute,
                         goal_callback=lambda g: GoalResponse.ACCEPT,
                         cancel_callback=self._cancel, callback_group=cb)
            for c in ('arm', 'gripper')]
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        with open(os.environ['TEST_URDF']) as f:
            self.create_publisher(String, '/robot_description', latched).publish(String(data=f.read()))
        self.js_pub = self.create_publisher(JointState, '/joint_states', 10)
        self.create_timer(0.05, self._joints, callback_group=cb)
        self.action_pub = self.create_publisher(JointState, '/learning/predicted_action', 10)
        self.image_pub = self.create_publisher(CompressedImage, '/camera/color/image_raw/compressed', 10)
        self.estop_pub = self.create_publisher(Bool, '/safety/estop', 10)
        self.decisions, self.results = [], []
        self.create_subscription(String, '/vla/decision', lambda m: self.decisions.append(json.loads(m.data)), 50,
                                 callback_group=cb)
        self.create_subscription(VlaResult, '/vla/result', self.results.append, 10, callback_group=cb)
        self.enable_cli = self.create_client(VlaEnable, '/vla/enable', callback_group=cb)
        self.reset_cli = self.create_client(Trigger, '/safety/reset', callback_group=cb)

    def _joints(self):
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = ARM + ['gripper_left_joint']
        js.position = HOME + [self.gripper_pos]
        self.js_pub.publish(js)

    def _cancel(self, handle):
        return CancelResponse.REJECT if self.ignore_cancel else CancelResponse.ACCEPT

    def _execute(self, handle):
        self.goals.append(handle.request.trajectory)
        if self.hold.is_set():
            while not self.release.is_set():
                time.sleep(0.01)
        else:
            time.sleep(0.1)  # 짧게 움직인 셈 치고 성공
            if handle.is_cancel_requested:
                handle.canceled()
                return FollowJointTrajectory.Result()
        handle.succeed()
        return FollowJointTrajectory.Result()

    def call(self, cli, req, timeout=10.0):
        assert cli.wait_for_service(timeout_sec=timeout), cli.srv_name
        fut = cli.call_async(req)
        assert wait_for(fut.done, timeout)
        return fut.result()

    def enable(self, role='approach', run_id='t', instruction='pick_and_place', on=True, target=FAR,
               tolerance=0.015, timeout=20.0):
        req = VlaEnable.Request(run_id=run_id, instruction=instruction, role=role, enable=on,
                                pos_tolerance_m=tolerance, timeout_s=timeout)
        if target is not None:
            req.has_pregrasp_target = True
            req.pregrasp_target.x, req.pregrasp_target.y, req.pregrasp_target.z = map(float, target)
        return self.call(self.enable_cli, req)

    def predict(self, joints, gripper=0.015, base=(0.0, 0.0), offset=0.0, stamp=None):
        msg = JointState()
        t = self.get_clock().now().nanoseconds + int(offset * 1e9)
        msg.header.stamp = stamp or Time(sec=t // 10**9, nanosec=t % 10**9)
        msg.name = NAMES
        msg.position = [float(base[0]), float(base[1]), *map(float, joints), float(gripper)]
        self.action_pub.publish(msg)
        return msg.header.stamp

    def step_of(self, stamp):
        rows = [d for d in self.decisions if d['type'] == 'step' and d.get('image_stamp_sec') == stamp.sec
                and d.get('image_stamp_nanosec') == stamp.nanosec]
        return rows[-1] if rows else None


def read_log(log_dir, run_dir, window_run_id):
    """<log_dir>/<run_dir>/vla.jsonl 에서 한 창의 줄만."""
    with open(os.path.join(log_dir, run_dir, 'vla.jsonl')) as f:
        rows = [json.loads(line) for line in f]
    return [r for r in rows if r.get('run_id') == window_run_id]


def start(args):
    return subprocess.Popen(args)


def stop(p):
    p.terminate()
    try:
        p.wait(timeout=5)
    except subprocess.TimeoutExpired:
        p.kill()


def test_output_must_be_safety_action():
    """출력 액션이 /safety/ 로 시작하지 않으면 (컨트롤러 직접) 노드가 시작하지 않는다."""
    p = start([os.environ['ADAPTER_EXE'], '--ros-args', '-p',
               'arm_action:=/arm_controller/follow_joint_trajectory'])
    try:
        code = p.wait(timeout=15)
    finally:
        if p.poll() is None:
            p.kill()
    assert code != 0


@pytest.fixture(autouse=True)
def close_after(request):
    """테스트가 중간에 실패해도 열린 창을 다음 테스트로 넘기지 않는다."""
    yield
    if 'env' in request.fixturenames:
        h, _ = request.getfixturevalue('env')
        h.enable(on=False)


@pytest.fixture(scope='module')
def env():
    rclpy.init()
    h = Harness()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(h)
    threading.Thread(target=ex.spin, daemon=True).start()
    log_dir = tempfile.mkdtemp(prefix='vla_test_')
    # Gate: 실물 기본값 (스트림 모드 꺼짐) — 어댑터 걸음이 스트림 없이 통과해야 한다
    gate_exe = os.path.join(get_package_prefix('recycle_safety_gate'), 'lib/recycle_safety_gate/safety_gate')
    gate = start([gate_exe, '--ros-args', '-p', 'stream.enabled:=false'])
    adapter = start([os.environ['ADAPTER_EXE'], '--ros-args', '-p', f'log_dir:={log_dir}',
                     '-p', 'max_consecutive_rejects:=3',
                     '-p', 'save_images:=true', '-p', 'use_compressed:=true'])  # 실물 기본 (compressed:=auto)
    try:
        assert h.enable_cli.wait_for_service(timeout_sec=15.0)
        # Gate 가 robot_description·joint_states 를 받을 때까지 창 열기가 거부될 수 있다
        last = []
        assert wait_for(lambda: last.append(h.enable(run_id='warmup')) or last[-1].success, 20.0, 0.5), \
            f'창을 열 수 없음: {last[-1].message}'
        h.enable(on=False)
        h.results.clear()
        yield h, log_dir
    finally:
        h.release.set()
        stop(adapter)
        stop(gate)
        ex.shutdown()
        h.destroy_node()
        rclpy.try_shutdown()


def test_window_closed_never_sends(env):
    h, _ = env
    h.goals.clear()
    stamp = h.predict([0.3, -1.0, 0.7, 0.3])
    assert wait_for(lambda: h.step_of(stamp) is not None)
    d = h.step_of(stamp)
    assert d['verdict'] == 'window_closed' and d['sent'] is False
    time.sleep(0.5)
    assert h.goals == []


def test_in_range_step_goes_through_gate(env):
    h, log_dir = env
    h.goals.clear()
    r = h.enable(run_id='accept_run')
    assert r.success, r.message
    stamp = h.predict([0.3, -1.0, 0.7, 0.3], base=(5.0, 3.0))
    assert wait_for(lambda: len(h.goals) == 1, 5.0), '컨트롤러에 걸음이 오지 않음'
    traj = h.goals[0]
    assert list(traj.joint_names) == ARM
    p = traj.points[0]
    assert abs(p.positions[0] - 0.07) < 1e-9  # 절대 목표 0.3 → 한 걸음 0.07
    assert abs(p.time_from_start.sec + p.time_from_start.nanosec * 1e-9 - 0.5) < 1e-6
    assert wait_for(lambda: any(d['type'] == 'gate' and d['gate_verdict'] == 'done' for d in h.decisions), 5.0)
    step = h.step_of(stamp)
    assert step['verdict'] == 'accept' and step['sent'] is True
    # 성분별: 바퀴는 거부로 기록(보내지 않음), 팔은 수락
    assert step['components']['base']['verdict'] == 'rejected'
    assert step['components']['base']['reason'] == 'base_not_allowed_in_approach'
    assert step['components']['arm']['verdict'] == 'accepted'
    assert step['run_id'] == 'accept_run'
    assert 0.0 <= step['latency_s'] < 0.5
    # 바로 다음 원출력은 직전 걸음 간격(0.5 s) 안이면 busy (보내지 않음)
    h.predict([0.3, -1.0, 0.7, 0.3])
    time.sleep(0.3)
    assert len(h.goals) == 1
    assert h.enable(on=False).success
    assert wait_for(lambda: h.results and h.results[-1].outcome == 'stopped', 5.0)
    rows = read_log(log_dir, 'no_run', 'accept_run')  # 미션 회차가 없으면 no_run/vla.jsonl
    assert rows[0]['type'] == 'window_open' and rows[-1]['type'] == 'result'
    sent = [r for r in rows if r['type'] == 'step' and r['verdict'] == 'accept' and r['sent']]
    assert sent
    # Gate 이벤트를 source_stamp (= 보낸 header.stamp = 영상 stamp) 로 보낸 걸음과 맞췄는가
    matched = [r for r in rows if r['type'] == 'gate_event' and r.get('match') == 'source_stamp']
    assert any(m['seq'] == sent[0]['seq'] and m['verdict'] == 'accept' and m['source'] == 'action'
               and m['source_stamp_sec'] == sent[0]['image_stamp_sec']
               and m['source_stamp_nanosec'] == sent[0]['image_stamp_nanosec'] for m in matched), matched


def test_compressed_image_saved_as_jpeg(env):
    """실물 기본 use_compressed: 첫 걸음과 같은 stamp 의 /compressed 영상을 받은 JPEG 바이트 그대로 저장한다."""
    h, _ = env
    h.goals.clear()
    r = h.enable(run_id='image_run')
    assert r.success, r.message
    t = h.get_clock().now().nanoseconds
    stamp = Time(sec=t // 10**9, nanosec=t % 10**9)
    jpeg = b'\xff\xd8\xff\xe0' + bytes(range(256)) * 4 + b'\xff\xd9'   # 내용은 보지 않고 그대로 쓴다
    img = CompressedImage(format='rgb8; jpeg compressed bgr8', data=jpeg)
    img.header.stamp = stamp
    h.image_pub.publish(img)
    time.sleep(0.3)
    h.predict([0.3, -1.0, 0.7, 0.3], stamp=stamp)
    assert wait_for(lambda: h.step_of(stamp) is not None, 5.0)
    step = h.step_of(stamp)
    assert step['verdict'] == 'accept', step
    assert step.get('image', '').endswith('/vla_images/image_run/seq%d.jpg' % step['seq']), step
    with open(step['image'], 'rb') as f:
        assert f.read() == jpeg
    assert wait_for(lambda: any(d['type'] == 'gate' and d.get('run_id') == 'image_run'
                                and d['gate_verdict'] == 'done' for d in h.decisions), 5.0)
    assert h.enable(on=False).success


def run_recompute(lines, tmp_name):
    path = os.path.join(tempfile.mkdtemp(prefix='vla_recompute_'), tmp_name)
    with open(path, 'w') as f:
        for d in lines:
            f.write(json.dumps(d, ensure_ascii=False) + '\n')
    p = subprocess.run([os.environ['RECOMPUTE_EXE'], path, '--urdf', os.environ['TEST_URDF'], '--json'],
                       capture_output=True, text=True, timeout=60)
    assert p.returncode in (0, 1), p.stderr
    return p.returncode, json.loads(p.stdout)


def test_log_recomputes_fully(env):
    """어댑터가 남긴 step 줄(joint_state·joint_state_age_s·now_sec/nanosec)과 window_open 만으로
    vla_recompute 가 모든 판정을 **완전 재계산** (부분 재계산 없음) 하고 기록과 일치하는가.
    window_open 은 /vla/decision 에도 나와서 bag 만으로도 된다."""
    if not os.environ.get('RECOMPUTE_EXE'):
        pytest.skip('vla_recompute 가 빌드되지 않음 (nlohmann_json·yaml-cpp 없음)')
    h, log_dir = env
    h.goals.clear()
    r = h.enable(run_id='recompute_run')
    assert r.success, r.message
    gate_done = lambda: sum(1 for d in h.decisions if d['type'] == 'gate' and d.get('run_id') == 'recompute_run'
                            and d.get('gate_verdict') == 'done')
    h.predict([0.3, -1.0, 0.7, 0.3])                 # 범위 안 → accept·전송
    assert wait_for(lambda: gate_done() == 1, 5.0)
    time.sleep(0.6)
    nan = float('nan')
    h.predict([nan, -1.0, 0.7, 0.3])                 # NaN → 형식 거부
    time.sleep(0.6)
    h.predict([0.3, -1.0, 0.7, 0.3], gripper=0.0)    # 그리퍼 닫기 성분 (approach 에서 보내지 않음)
    time.sleep(1.0)
    assert h.enable(on=False).success
    assert wait_for(lambda: h.results and h.results[-1].outcome == 'stopped', 5.0)

    # bag 에 해당: /vla/decision 만으로 (window_open 이 여기에도 나왔는가)
    bag = [d for d in h.decisions if d.get('run_id') == 'recompute_run' and d['type'] in ('window_open', 'step')]
    assert bag and bag[0]['type'] == 'window_open', [d['type'] for d in bag]
    assert bag[0]['role_joints'] and 'tip_floor_clearance' in bag[0]
    steps = [d for d in bag if d['type'] == 'step']
    assert len(steps) >= 3
    for d in steps:
        assert isinstance(d['joint_state'], dict) and set(ARM) <= set(d['joint_state'])
        assert isinstance(d['joint_state_age_s'], float | int)
        assert isinstance(d['now_sec'], int) and 0 <= d['now_nanosec'] < 10**9
    rc, out = run_recompute(bag, 'bag_vla_decision.jsonl')
    assert rc == 0, out
    assert 'partial' not in out['counts'] and 'mismatch' not in out['counts'], out
    assert out['counts'].get('match', 0) >= 3, out
    verdicts = {s['recomputed_verdict'] for s in out['steps'] if s['status'] == 'match'}
    assert {'accept', 'reject'} <= verdicts, out

    # 회차 폴더 기록 (파일) 도 같은 결과
    rows = [d for d in read_log(log_dir, 'no_run', 'recompute_run') if d['type'] in ('window_open', 'step')]
    rc, out = run_recompute(rows, 'vla.jsonl')
    assert rc == 0 and 'partial' not in out['counts'] and out['counts'].get('match', 0) >= 3, out


def test_log_goes_to_mission_run_dir(env):
    """미션 회차가 진행 중이면 기록은 <뿌리>/<회차 run_id>/vla.jsonl (mission.jsonl 옆)."""
    h, log_dir = env
    pub = h.create_publisher(MissionStatus, '/mission/status', 10)
    stop_pub = threading.Event()

    def spam():
        while not stop_pub.is_set():
            pub.publish(MissionStatus(run_id='20261202T120000-test-001', run_active=True))
            time.sleep(0.05)
    th = threading.Thread(target=spam, daemon=True)
    th.start()
    try:
        time.sleep(0.5)
        r = h.enable(run_id='mission_window')
        assert r.success, r.message
        assert '20261202T120000-test-001/vla.jsonl' in r.message, r.message
        h.enable(on=False)
    finally:
        stop_pub.set()
        th.join()
        pub.publish(MissionStatus(run_id='20261202T120000-test-001', run_active=False))
        time.sleep(0.3)
    rows = read_log(log_dir, '20261202T120000-test-001', 'mission_window')
    assert rows[0]['type'] == 'window_open' and rows[0]['mission_run_id'] == '20261202T120000-test-001'
    assert rows[-1]['type'] == 'result'


def test_gripper_close_not_sent_in_approach(env):
    h, _ = env
    h.goals.clear()
    assert h.enable(run_id='grip_close').success
    stamp = h.predict([0.3, -1.0, 0.7, 0.3], gripper=-0.009)
    assert wait_for(lambda: len(h.goals) == 1, 5.0)
    time.sleep(0.3)
    assert [list(g.joint_names) for g in h.goals] == [ARM]  # 그리퍼 명령은 없다
    step = h.step_of(stamp)
    assert step['components']['gripper']['verdict'] == 'rejected'
    assert 'gripper_close_not_allowed_in_approach' in step['components']['gripper']['reason']
    h.enable(on=False)


def test_out_of_range_rejected_and_window_closes(env):
    h, _ = env
    time.sleep(0.6)
    h.goals.clear()
    h.results.clear()
    assert h.enable(run_id='reject_run').success
    for _ in range(3):  # max_consecutive_rejects:=3
        h.predict([2.8, -1.0, 0.7, 0.3])  # joint1 한계(2.777) 밖 — 자르지 않고 거부
        time.sleep(0.2)
    assert wait_for(lambda: h.results and h.results[-1].outcome == 'rejected', 5.0)
    assert h.results[-1].rejected == 3 and h.results[-1].sent == 0
    assert h.goals == []
    rej = [d for d in h.decisions if d['type'] == 'step' and d['run_id'] == 'reject_run']
    assert rej and all(d['verdict'] == 'reject' and d['check'] == 'target' and d['sent'] is False
                       and d['sent_target'] is None for d in rej)


def test_reached_via_fk(env):
    h, _ = env
    h.results.clear()
    # 손끝이 이미 목표 오차 안 (허용 오차를 크게) → FK 로 reached
    assert h.enable(run_id='reach_run', target=(0.2, 0.0, 0.2), tolerance=5.0).success
    assert wait_for(lambda: h.results and h.results[-1].run_id == 'reach_run', 5.0)
    r = h.results[-1]
    assert r.outcome == 'reached', r.reason
    assert 0.0 <= r.final_ee_error_m <= 5.0


def test_gripper_opened_when_window_opens(env):
    h, _ = env
    h.gripper_pos = 0.0  # 닫혀 있음
    time.sleep(0.3)      # 어댑터가 닫힌 joint_states 를 받을 때까지
    h.goals.clear()
    try:
        r = h.enable(run_id='open_run')
        assert r.success, r.message
        assert '그리퍼' in r.message, r.message
        assert wait_for(lambda: len(h.goals) == 1, 5.0), '그리퍼 열기 명령이 오지 않음'
        g = h.goals[0]
        assert list(g.joint_names) == ['gripper_left_joint']
        assert abs(g.points[0].positions[0] - 0.015) < 1e-9
    finally:
        h.enable(on=False)
        h.gripper_pos = 0.015
    time.sleep(0.5)


def test_refuse_while_previous_step_in_flight(env):
    h, _ = env
    h.goals.clear()
    h.hold.set()
    h.release.clear()
    h.ignore_cancel = True  # 컨트롤러가 취소를 받지 않아 걸음이 남는다
    try:
        assert h.enable(run_id='inflight_run').success
        h.predict([0.3, -1.0, 0.7, 0.3])
        assert wait_for(lambda: len(h.goals) == 1, 5.0)
        h.enable(on=False)
        r = h.enable(run_id='inflight_again')
        assert not r.success and '이전 창' in r.message, r.message
    finally:
        h.release.set()
        h.hold.clear()
        h.ignore_cancel = False
    assert wait_for(lambda: h.enable(run_id='after_release').success, 5.0)
    h.enable(on=False)
    time.sleep(0.6)


def test_real_robot_allows_only_approach(env):
    h, _ = env
    r = h.enable(run_id='grasp_real', role='grasp')  # 테스트 노드는 use_sim_time=false (실물)
    assert not r.success and '실물' in r.message, r.message
    r = h.enable(run_id='no_target', target=None)
    assert not r.success and 'pre-grasp' in r.message, r.message


def test_estop_closes_window(env):
    h, _ = env
    h.results.clear()
    assert h.enable(run_id='estop_run').success
    h.estop_pub.publish(Bool(data=True))
    assert wait_for(lambda: h.results and h.results[-1].outcome == 'stopped', 5.0)
    # latch 중에는 창을 열 수 없다 (/safety/status 가 오기 전에도)
    r = h.enable(run_id='estop_again')
    assert not r.success and 'E-stop' in r.message, r.message
    h.call(h.reset_cli, Trigger.Request())
    h.enable(on=False)
    time.sleep(1.6)  # estop 직후 창 열기 금지 시간


def test_clock_skew_closes_window(env):
    h, _ = env
    h.results.clear()
    assert wait_for(lambda: h.enable(run_id='skew_run').success, 5.0, 0.5)
    for _ in range(3):  # 영상 stamp 가 받은 시각보다 0.3 s 앞섬 → 시계가 맞지 않음
        h.predict([0.3, -1.0, 0.7, 0.3], offset=0.3)
        time.sleep(0.1)
    assert wait_for(lambda: h.results and h.results[-1].run_id == 'skew_run', 5.0)
    assert h.results[-1].outcome == 'stopped' and 'chrony' in h.results[-1].reason


def test_instruction(env):
    h, _ = env
    r = h.enable(run_id='bad', instruction='something_else')
    assert not r.success and '지시문' in r.message
    assert not h.enable(run_id='bad', role='dance').success
    r = h.enable(run_id='default_instr', instruction='')  # 비면 기본 지시문
    assert r.success, r.message
    h.enable(on=False)


def test_refuse_when_policy_publishes_commands(env):
    """ros_policy 가 --execute (또는 remap 없이) 로 떠서 명령 토픽에 발행자로 있으면 창을 열지 않는다."""
    h, _ = env
    topic = '/arm_controller/joint_trajectory'
    policy = Node('waffle_learning')
    policy.create_publisher(JointTrajectory, topic, 1)
    try:
        # 그래프 탐색은 비동기: 발행자는 먼저 보이고 노드 이름은 늦게 올 수 있다 (_NODE_NAME_UNKNOWN_).
        # 고정 대기 대신 기한까지 하네스 쪽 그래프에 이름이 보일 때까지 기다린다
        assert wait_for(lambda: any(i.node_name == 'waffle_learning'
                                    for i in h.get_publishers_info_by_topic(topic)), 10.0, 0.1), \
            '하네스 그래프에 waffle_learning 발행자가 보이지 않음'
        # 어댑터 그래프도 따로 늦을 수 있다. 이름 미확정 동안은 거부(이름 미확정 사유)여야 하고, 확정되면 이름으로 거부.
        # 탐색이 아예 늦어 창이 열리면 닫고 다시 (최종 판정은 이름이 담긴 거부)
        last = []

        def refused_by_name():
            r = h.enable(run_id='policy_on')
            last.append(r)
            if r.success:
                h.enable(on=False)
                return False
            return 'waffle_learning' in r.message

        assert wait_for(refused_by_name, 10.0, 0.3), last[-1].message
        for r in last:
            assert r.success or '허용되지 않은 발행자' in r.message, r.message
    finally:
        policy.destroy_node()
        h.enable(on=False)

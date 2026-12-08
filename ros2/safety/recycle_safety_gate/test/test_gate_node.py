"""Safety Gate 노드 수준 테스트 (실제 safety_gate 실행 파일 + 가짜 컨트롤러 액션 서버).

checks.cpp 의 순수 로직은 test_checks.cpp 가 본다. 여기서는 노드 배선·상태를 본다:
바퀴 제한·끊김 정지, E-stop latch·reset, 팔 액션 통과·거부, 토픽 요청마다 seq·source_stamp 가 붙은 accept/reject 이벤트, 실행 중 중복 거부, heartbeat 끊김 시 실행 중 궤적 취소,
실물에서 스트림 모드 거부 시 파라미터 표시, 실행 중 파라미터 변경 거부.

CMake 가 GATE_EXE (safety_gate 실행 파일), TEST_URDF 환경변수를 준다. ROS_DOMAIN_ID 는 ament_add_ros_isolated_pytest 가 격리.
"""
import os
import subprocess
import threading
import time

import pytest
import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import TwistStamped
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from recycle_interfaces.msg import SafetyEvent, SafetyStatus
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Empty, String
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

ARM = ['joint1', 'joint2', 'joint3', 'joint4']
HOME = [0.0, -1.0, 0.7, 0.3]  # manipulation.yaml carry_pose (한계·충돌 안쪽)


def wait_for(pred, timeout=5.0, step=0.02):
    end = time.time() + timeout
    while time.time() < end:
        if pred():
            return True
        time.sleep(step)
    return pred()


class Harness(Node):
    """가짜 컨트롤러(팔·그리퍼 FollowJT 서버) + joint_states·robot_description 발행 + 시험 클라이언트."""

    def __init__(self):
        super().__init__('gate_test_harness')
        cb = ReentrantCallbackGroup()
        self.goals, self.cancels = [], []
        self.release = threading.Event()  # set 되면 실행 중인 가짜 goal 이 성공으로 끝남
        self.closing = threading.Event()  # 테스트 끝: 실행 중인 가짜 goal 을 모두 끝냄 (executor 종료가 막히지 않게)
        self.servers = [
            ActionServer(self, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory', self._execute,
                         goal_callback=lambda g: GoalResponse.ACCEPT, cancel_callback=self._cancel,
                         callback_group=cb),
            ActionServer(self, FollowJointTrajectory, '/gripper_controller/follow_joint_trajectory', self._execute,
                         goal_callback=lambda g: GoalResponse.ACCEPT, cancel_callback=self._cancel,
                         callback_group=cb),
        ]
        self.arm = ActionClient(self, FollowJointTrajectory, '/safety/arm/follow_joint_trajectory', callback_group=cb)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        with open(os.environ['TEST_URDF']) as f:
            self.create_publisher(String, '/robot_description', latched).publish(String(data=f.read()))
        self.js_pub = self.create_publisher(JointState, '/joint_states', 10)
        self.publish_joints = True
        self.create_timer(0.05, self._joints, callback_group=cb)
        self.cmd_pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.estop_pub = self.create_publisher(Bool, '/safety/estop', 10)
        self.hb_pub = self.create_publisher(Empty, '/safety/heartbeat', 10)
        self.heartbeat = False
        self.create_timer(0.1, lambda: self.heartbeat and self.hb_pub.publish(Empty()), callback_group=cb)
        self.out, self.status = [], None
        self.create_subscription(TwistStamped, '/safety/cmd_vel_out', lambda m: self.out.append(m.twist), 50,
                                 callback_group=cb)
        self.status_count = 0
        self.create_subscription(SafetyStatus, '/safety/status', self._on_status, 10, callback_group=cb)
        self.events = []
        self.create_subscription(SafetyEvent, '/safety/events', self.events.append, 100, callback_group=cb)
        self.traj_pub = self.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)
        self.grip_pub = self.create_publisher(JointTrajectory, '/gripper_controller/joint_trajectory', 10)
        self.reset_cli = self.create_client(Trigger, '/safety/reset', callback_group=cb)
        self.get_cli = self.create_client(GetParameters, '/safety_gate/get_parameters', callback_group=cb)
        self.set_cli = self.create_client(SetParameters, '/safety_gate/set_parameters', callback_group=cb)

    def _joints(self):
        if self.publish_joints:
            js = JointState()
            js.header.stamp = self.get_clock().now().to_msg()
            js.name = ARM + ['gripper_left_joint']
            js.position = HOME + [0.0]
            self.js_pub.publish(js)

    def _on_status(self, m):
        self.status = m
        self.status_count += 1

    def fresh_status(self, pred, timeout=5.0):
        """지금 이후 새로 받은 /safety/status (0.5 s 주기) 가 pred 를 만족할 때까지. 오래된 값으로 넘어가지 않게."""
        n0 = self.status_count
        return wait_for(lambda: self.status_count > n0 and pred(self.status), timeout)

    def _cancel(self, handle):
        self.cancels.append(time.time())
        return CancelResponse.ACCEPT

    def _execute(self, handle):
        self.goals.append(handle.request.trajectory)
        while not self.release.is_set():
            if self.closing.is_set():
                handle.abort()
                return FollowJointTrajectory.Result()
            if handle.is_cancel_requested:
                handle.canceled()
                return FollowJointTrajectory.Result()
            time.sleep(0.01)
        handle.succeed()
        return FollowJointTrajectory.Result()

    # ---------------- 시험 도구
    def call(self, cli, req, timeout=5.0):
        assert cli.wait_for_service(timeout_sec=timeout), cli.srv_name
        fut = cli.call_async(req)
        assert wait_for(fut.done, timeout)
        return fut.result()

    def send_arm(self, positions, seconds=2.0, timeout=5.0):
        """(수락 여부, goal handle). timeout: goal 응답(Gate 검사 포함)을 기다리는 시간."""
        assert self.arm.wait_for_server(timeout_sec=5.0)
        g = FollowJointTrajectory.Goal()
        g.trajectory = JointTrajectory(joint_names=ARM, points=[JointTrajectoryPoint(
            positions=list(positions), time_from_start=Duration(sec=int(seconds), nanosec=int(seconds % 1 * 1e9)))])
        fut = self.arm.send_goal_async(g)
        assert wait_for(fut.done, timeout)
        h = fut.result()
        return h.accepted, h


@pytest.fixture(scope='module')
def ros():
    rclpy.init()
    h = Harness()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(h)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    yield h
    h.closing.set()
    time.sleep(0.2)
    ex.shutdown()
    h.destroy_node()
    rclpy.try_shutdown()


def start_gate(params):
    args = [os.environ['GATE_EXE'], '--ros-args']
    for k, v in params.items():
        args += ['-p', f'{k}:={v}']
    return subprocess.Popen(args)


def stop_gate(p):
    p.terminate()
    try:
        p.wait(timeout=5)
    except subprocess.TimeoutExpired:
        p.kill()


def ready(h):
    """Gate 가 떴고 robot_description·joint_states 를 받아 팔 goal 을 검사할 수 있을 때까지.
    앞 클래스 Gate 의 상태가 남아 있을 수 있어 새로 받은 상태로 판단한다."""
    assert h.arm.wait_for_server(timeout_sec=10.0)
    assert h.fresh_status(lambda st: st.joint_state_ok, 10.0), 'Gate 상태가 오지 않음'
    time.sleep(0.5)  # robot_description 처리


def reset_state(h, gate_running=True):
    h.release.set()
    if gate_running:
        assert h.fresh_status(lambda st: not st.arm_busy, 5.0), 'Gate 가 busy 에서 안 풀림'
    else:
        time.sleep(0.2)  # Gate 를 끈 뒤: 남은 가짜 goal 만 끝낸다
    h.release.clear()
    h.goals.clear()
    h.cancels.clear()


# ====================================================================== 기본 설정 (실물 가정: use_sim_time false)
@pytest.fixture(scope='class')
def gate_default(ros):
    # stream.enabled 를 요청하지만 실물(use_sim_time=false)이라 Gate 가 거부해야 한다
    p = start_gate({'stream.enabled': 'true', 'base.max_linear': '0.15'})
    try:  # ready 가 실패해도 Gate 프로세스를 남기지 않는다
        ready(ros)
        yield ros
    finally:
        stop_gate(p)
        reset_state(ros, gate_running=False)


@pytest.mark.usefixtures('gate_default')
class TestDefault:
    def test_base_clamped_and_stops(self, ros):
        ros.out.clear()
        end = time.time() + 1.5
        while time.time() < end:
            m = TwistStamped()
            m.twist.linear.x = 1.0
            ros.cmd_pub.publish(m)
            time.sleep(0.05)
        assert ros.out, '/safety/cmd_vel_out 이 오지 않음'
        vmax = max(t.linear.x for t in ros.out)
        assert 0.14 <= vmax <= 0.15 + 1e-6, vmax
        # 명령이 끊기면 timeout(0.3 s) 뒤 감속해 0 (0.15 / 0.5 m/s² = 0.3 s)
        assert wait_for(lambda: ros.out and abs(ros.out[-1].linear.x) < 1e-6, 2.0)

    def test_arm_accept_and_reject(self, ros):
        reset_state(ros)
        ok, _ = ros.send_arm([0.1] + HOME[1:])
        assert ok
        assert wait_for(lambda: len(ros.goals) == 1, 3.0), '하위 컨트롤러로 전달 안 됨'
        # 실행 중에는 새 goal 거부 (먼저 취소)
        ok2, _ = ros.send_arm([0.2] + HOME[1:])
        assert not ok2
        reset_state(ros)
        # 관절 한계 밖 (joint2 3.0 rad) → 거부, 하위로 안 감
        ok3, _ = ros.send_arm([0.0, 3.0, 0.7, 0.3])
        assert not ok3
        time.sleep(0.3)
        assert ros.goals == []

    def test_topic_requests_traced_with_seq(self, ros):
        """토픽 경로: 요청마다 accept/reject 이벤트 하나, seq 증가, source_stamp = 요청 header.stamp."""
        reset_state(ros)
        ros.events.clear()

        def publish(positions, sec, nsec):
            m = JointTrajectory(joint_names=ARM, points=[JointTrajectoryPoint(
                positions=list(positions), time_from_start=Duration(sec=2))])
            m.header.stamp.sec, m.header.stamp.nanosec = sec, nsec
            ros.traj_pub.publish(m)

        def arm_events(sec):
            return [e for e in list(ros.events) if e.channel == 'arm' and e.source_stamp.sec == sec]

        publish([0.1] + HOME[1:], 1001, 7)
        assert wait_for(lambda: arm_events(1001), 3.0), '토픽 accept 이벤트 없음'
        acc = arm_events(1001)
        assert [e.verdict for e in acc] == ['accept'], [(e.verdict, e.reason) for e in acc]
        a = acc[0]
        assert a.seq > 0 and a.source == 'topic' and a.source_stamp.nanosec == 7
        assert list(a.joint_names) == ARM and abs(a.positions[0] - 0.1) < 1e-9
        assert wait_for(lambda: len(ros.goals) == 1, 3.0)
        reset_state(ros)
        # 관절 한계 밖 → reject 이벤트, 다음 seq
        publish([0.0, 3.0, 0.7, 0.3], 1002, 9)
        assert wait_for(lambda: arm_events(1002), 3.0), '토픽 reject 이벤트 없음'
        rej = arm_events(1002)
        assert [e.verdict for e in rej] == ['reject'], [(e.verdict, e.reason) for e in rej]
        assert rej[0].seq > a.seq and rej[0].source_stamp.nanosec == 9 and abs(rej[0].positions[1] - 3.0) < 1e-9
        # 액션 경로도 seq 가 붙는다
        ok, _ = ros.send_arm([0.1] + HOME[1:])
        assert ok
        assert wait_for(lambda: any(e.source == 'action' and e.verdict == 'accept' and e.seq > rej[0].seq
                                    for e in list(ros.events)), 3.0)
        reset_state(ros)

    def test_estop_latch_and_reset(self, ros):
        reset_state(ros)
        ok, _ = ros.send_arm([0.1] + HOME[1:])
        assert ok and wait_for(lambda: len(ros.goals) == 1, 3.0)
        ros.estop_pub.publish(Bool(data=True))
        assert wait_for(lambda: ros.status.estop_latched, 2.0)
        assert wait_for(lambda: len(ros.cancels) >= 1, 2.0), 'E-stop 때 실행 중 궤적 취소 안 됨'
        ok2, _ = ros.send_arm([0.1] + HOME[1:])
        assert not ok2, 'E-stop 중 팔 goal 이 수락됨'
        assert ros.call(ros.reset_cli, Trigger.Request()).success
        assert wait_for(lambda: not ros.status.estop_latched, 2.0)
        reset_state(ros)
        ok3, _ = ros.send_arm([0.1] + HOME[1:])
        assert ok3

    def test_stale_joint_states_rejects(self, ros):
        reset_state(ros)
        ros.publish_joints = False
        try:
            assert wait_for(lambda: not ros.status.joint_state_ok, 3.0)
            ok, _ = ros.send_arm([0.1] + HOME[1:])
            assert not ok
        finally:
            ros.publish_joints = True
            wait_for(lambda: ros.status.joint_state_ok, 3.0)

    def test_stream_param_reports_rejected(self, ros):
        r = ros.call(ros.get_cli, GetParameters.Request(names=['stream.enabled']))
        assert r.values[0].bool_value is False, '실물에서 거부된 스트림 모드가 true 로 보임 (vla.sh 오판)'

    def test_runtime_param_change_rejected(self, ros):
        p = Parameter(name='base.max_linear',
                      value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=1.0))
        r = ros.call(ros.set_cli, SetParameters.Request(parameters=[p]))
        assert not r.results[0].successful
        g = ros.call(ros.get_cli, GetParameters.Request(names=['base.max_linear']))
        assert abs(g.values[0].double_value - 0.15) < 1e-9


# ====================================================================== heartbeat 필수
@pytest.fixture(scope='class')
def gate_heartbeat(ros):
    ros.heartbeat = True
    p = start_gate({'require_heartbeat': 'true', 'heartbeat_timeout': '0.5'})
    try:
        ready(ros)
        yield ros
    finally:
        stop_gate(p)
        ros.heartbeat = False
        reset_state(ros, gate_running=False)


@pytest.mark.usefixtures('gate_heartbeat')
class TestHeartbeat:
    def test_lost_heartbeat_cancels_running_goal(self, ros):
        reset_state(ros)
        ros.heartbeat = True
        assert ros.fresh_status(lambda st: st.heartbeat_ok, 3.0)
        ok, _ = ros.send_arm([0.1] + HOME[1:], seconds=10.0)
        assert ok and wait_for(lambda: len(ros.goals) == 1, 3.0)
        t0 = time.time()
        ros.heartbeat = False
        assert wait_for(lambda: len(ros.cancels) >= 1, 2.0), 'heartbeat 끊김에도 실행 중 궤적이 취소 안 됨'
        assert ros.cancels[0] - t0 < 1.5
        ok2, _ = ros.send_arm([0.1] + HOME[1:])
        assert not ok2, 'heartbeat 끊긴 동안 goal 수락'
        ros.heartbeat = True
        assert ros.fresh_status(lambda st: st.heartbeat_ok, 3.0)
        reset_state(ros)
        ok3, _ = ros.send_arm([0.1] + HOME[1:])
        assert ok3, 'heartbeat 복구 뒤에도 거부 (latch 하면 안 됨)'


# ====================================================================== 느린 궤적 검사 중 heartbeat (2026-12-08 실물)
# 바쁜 Pi 에서 긴 궤적 검사(validate)가 수 초 걸리는 동안 heartbeat 를 못 받아, 검사가 끝나자마자 "heartbeat 끊김" 으로
# 방금 통과시킨 궤적을 스스로 취소했다. arm.sample_step 을 아주 작게 해 검사를 일부러 느리게 만들어 재현한다.
@pytest.fixture(scope='class')
def gate_slow_check(ros):
    ros.heartbeat = True
    p = start_gate({'require_heartbeat': 'true', 'heartbeat_timeout': '0.5', 'arm.sample_step': '0.0002'})
    try:
        ready(ros)
        yield ros
    finally:
        stop_gate(p)
        ros.heartbeat = False
        reset_state(ros, gate_running=False)


@pytest.mark.usefixtures('gate_slow_check')
class TestSlowCheck:
    def test_heartbeat_kept_during_slow_validation(self, ros):
        reset_state(ros)
        assert ros.fresh_status(lambda st: st.heartbeat_ok, 3.0)
        n_events = len(ros.events)
        t0 = time.time()
        ok, _ = ros.send_arm([1.2] + HOME[1:], seconds=6.0, timeout=60.0)  # joint1 1.2 rad → 보간 샘플 약 6 천 개
        took = time.time() - t0
        assert took > 0.8, f'검사가 {took:.2f} s 로 빨라 재현이 안 됨 (sample_step 을 더 작게)'
        assert ok, '느린 검사 뒤 goal 거부'
        assert wait_for(lambda: len(ros.goals) == 1, 3.0)
        time.sleep(1.0)
        hb_stops = [e for e in ros.events[n_events:] if e.channel == 'heartbeat' and e.verdict == 'stop']
        assert not hb_stops, f'heartbeat 가 오는데 검사 중 끊김 판정 ({took:.2f} s 검사)'
        assert not ros.cancels, '느린 검사 뒤 통과시킨 궤적을 스스로 취소'
        reset_state(ros)

    def test_gripper_after_slow_arm_check(self, ros):
        """12-08 20:02 실물: 큰 팔 궤적(토픽) 검사 바로 뒤 그리퍼 토픽 요청이 "joint_states 가 오래됨" 으로 거부됐다."""
        reset_state(ros)
        assert ros.fresh_status(lambda st: st.heartbeat_ok and st.joint_state_ok, 3.0)
        n_events = len(ros.events)
        arm = JointTrajectory(joint_names=ARM, points=[JointTrajectoryPoint(
            positions=[1.2] + HOME[1:], time_from_start=Duration(sec=6))])
        grip = JointTrajectory(joint_names=['gripper_left_joint'], points=[JointTrajectoryPoint(
            positions=[0.0], time_from_start=Duration(sec=1))])
        ros.traj_pub.publish(arm)
        time.sleep(0.05)
        ros.grip_pub.publish(grip)

        def grip_event():
            return [e for e in ros.events[n_events:] if e.channel == 'gripper' and e.verdict in ('accept', 'reject')]
        assert wait_for(lambda: grip_event(), 60.0), '그리퍼 요청 판정이 없음'
        e = grip_event()[0]
        assert e.verdict == 'accept', f'느린 팔 검사 뒤 그리퍼 거부: {e.reason}'
        arm_ev = [x for x in ros.events[n_events:] if x.channel == 'arm' and x.verdict == 'accept']
        assert arm_ev, '팔 요청이 통과하지 않음'
        reset_state(ros)

"""
미션 중계: 로봇 도메인에서 도는 mission_manager 가 노트북 Nav2 도메인의 기능을 쓰게 한다.

navigation.launch.py robot_ip:=... 로 띄우면 Nav2·AMCL 은 노트북 안 도메인(31)에 있고,
팔·ACT 집기·Safety Gate 는 로봇 도메인(55)에 있다. mission_manager 는 둘 다 필요하다.
wifi_relay 는 센서 토픽만 옮기므로, 미션을 로봇 도메인에 두고 Nav2 쪽 세 가지만 이 노드가 넘긴다.

  1. NavigateToPose 액션  (로봇 도메인 navigate_to_pose → Nav2 도메인 navigate_to_pose, 취소 포함)
  2. TF                  (Nav2 도메인 /tf 전체 → 로봇 도메인 /tf_mission)
     AMCL 의 map→odom 이 Nav2 도메인 /tf 에만 있다. 로봇 도메인 /tf 에 넣으면 wifi_relay 가 그것을
     다시 Nav2 도메인으로 옮겨 map→odom 이 두 번 들어간다. 그래서 다른 토픽에 내고
     mission.launch.py tf_topic:=/tf_mission 으로 미션만 이 토픽을 /tf 로 읽는다.
     (Pi 에는 /tf_mission 구독자가 없어 Wi-Fi 로 나가지 않는다)
  3. /request_nomotion_update 서비스 (AMCL 강제 갱신, 미션의 relocalize)

  ROS_STATIC_PEERS=<Pi IP> ros2 run recycle_navigation nav_bridge <로봇 도메인> <Nav2 도메인>
"""
import os
import sys
import threading

from nav2_msgs.action import ComputePathToPose, NavigateToPose
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.context import Context
from rclpy.executors import (ExternalShutdownException, MultiThreadedExecutor,
                             SingleThreadedExecutor)
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.utilities import remove_ros_args
from std_srvs.srv import Empty, Trigger
from tf2_msgs.msg import TFMessage

SERVER_WAIT_S = 5.0     # Nav2 액션 서버가 없을 때 기다리는 시간
SERVICE_WAIT_S = 2.0    # AMCL 강제 갱신 응답 대기


def wait_future(future, timeout=None):
    """다른 스레드의 executor 가 끝내 줄 future 를 기다린다. 시간 안에 끝나면 True."""
    done = threading.Event()
    future.add_done_callback(lambda _: done.set())
    return done.wait(timeout)


class NavBridge:

    def __init__(self, robot_domain, nav_domain):
        self.ctx_r, self.ctx_n = Context(), Context()
        # 로봇 도메인 쪽은 노트북의 다른 로봇 도메인 노드(미션·탐지)와 같은 SUBNET 탐색으로 연다.
        # navigation.launch 가 Nav2 용으로 LOCALHOST 를 걸어 두는데, 그대로 쓰면 SUBNET 으로 뜬 미션이
        # /tf_mission 을 하나도 못 받는다 (12-07 papimon: 미션 TF 에 map·odom 없음). 탐색 범위는 init 때 읽힌다
        local_range = os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE')
        os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'SUBNET'
        rclpy.init(context=self.ctx_r, domain_id=robot_domain)
        if local_range is None:
            os.environ.pop('ROS_AUTOMATIC_DISCOVERY_RANGE')
        else:
            os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = local_range
        rclpy.init(context=self.ctx_n, domain_id=nav_domain)
        self.nr = Node('nav_bridge_robot', context=self.ctx_r)
        self.nn = Node('nav_bridge_nav', context=self.ctx_n)
        self.log = self.nr.get_logger()
        cg = ReentrantCallbackGroup()

        # 1. NavigateToPose
        self.nav = ActionClient(self.nn, NavigateToPose, 'navigate_to_pose')
        self.server = ActionServer(
            self.nr, NavigateToPose, 'navigate_to_pose', self.execute,
            cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=cg)

        # 1b. ComputePathToPose (12-11 글로벌 경로 주행: 미션이 경로만 받아 직접 따라간다)
        self.pathc = ActionClient(self.nn, ComputePathToPose, 'compute_path_to_pose')
        self.paths = ActionServer(
            self.nr, ComputePathToPose, 'compute_path_to_pose', self.execute_path,
            cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=cg)

        # 2. TF: Nav2 도메인 /tf → 로봇 도메인 /tf_mission (그대로, 역직렬화 없이)
        q = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=100,
                       reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.VOLATILE)
        tf_pub = self.nr.create_publisher(TFMessage, '/tf_mission', q)
        self.nn.create_subscription(TFMessage, '/tf', tf_pub.publish, q, raw=True)

        # 3. AMCL 강제 갱신
        self.reloc = self.nn.create_client(Empty, '/request_nomotion_update')
        self.refine = self.nn.create_client(Trigger, '/amcl_refine/force')  # 12-11: 관측 직전 스캔 매칭 보정
        self.nr.create_service(Empty, '/request_nomotion_update', self.relocalize,
                               callback_group=cg)

    def execute_path(self, gh):
        """경로 계산 요청을 Nav2 도메인 planner 로 보내고 경로를 그대로 돌려준다."""
        result = ComputePathToPose.Result()
        if not self.pathc.wait_for_server(timeout_sec=SERVER_WAIT_S):
            self.log.error('Nav2 도메인에 compute_path_to_pose 서버 없음')
            gh.abort()
            return result
        sent = self.pathc.send_goal_async(gh.request)
        wait_future(sent, SERVER_WAIT_S)
        remote = sent.result() if sent.done() else None
        if remote is None or not remote.accepted:
            self.log.warning('경로 계산 요청 거부')
            gh.abort()
            return result
        done = remote.get_result_async()
        if not wait_future(done, 10.0) or done.result() is None:
            gh.abort()
            return result
        r = done.result()
        if r.status == 4:
            gh.succeed()
        else:
            self.log.warning(f'경로 계산 실패 (status {r.status}, error {r.result.error_code})')
            gh.abort()
        return r.result

    def execute(self, gh):
        """로봇 도메인 목표를 Nav2 도메인으로 보내고 결과를 그대로 돌려준다."""
        result = NavigateToPose.Result()
        if not self.nav.wait_for_server(timeout_sec=SERVER_WAIT_S):
            self.log.error('Nav2 도메인에 navigate_to_pose 서버 없음')
            gh.abort()
            return result
        p = gh.request.pose.pose.position
        self.log.info(f'Nav2 목표 ({p.x:.2f}, {p.y:.2f}) [{gh.request.pose.header.frame_id}]')
        sent = self.nav.send_goal_async(gh.request)
        wait_future(sent, SERVER_WAIT_S)
        remote = sent.result() if sent.done() else None
        if remote is None or not remote.accepted:
            self.log.warning('Nav2 가 목표를 거부')
            gh.abort()
            return result
        done = remote.get_result_async()
        while not wait_future(done, 0.1):
            # Ctrl+C 로 rclpy 가 꺼졌으면 Nav2 결과가 영영 안 온다: 기다리지 말고 끝낸다
            # (12-05: 목표 진행 중 Ctrl+C 에 이 루프가 안 끝나 프로세스가 남음)
            if not (self.ctx_r.ok() and self.ctx_n.ok()):
                return result
            if gh.is_cancel_requested:
                self.log.info('목표 취소 → Nav2 에도 취소')
                remote.cancel_goal_async()
                wait_future(done, SERVER_WAIT_S)
                gh.canceled()
                return result
        r = done.result()
        if r is None:
            gh.abort()
            return result
        if r.status == 4:      # GoalStatus.STATUS_SUCCEEDED
            gh.succeed()
        elif r.status == 5 and gh.is_cancel_requested:   # STATUS_CANCELED
            gh.canceled()
        else:
            self.log.warning(f'Nav2 실패 (status {r.status}, error {r.result.error_code})')
            gh.abort()
        return r.result

    def relocalize(self, req, res):
        if self.reloc.service_is_ready():
            wait_future(self.reloc.call_async(req), SERVICE_WAIT_S)
        if self.refine.service_is_ready():
            f = self.refine.call_async(Trigger.Request())
            if wait_future(f, SERVICE_WAIT_S) and f.result() is not None:
                self.log.info('관측 직전 위치 보정: %s' % f.result().message)
        return res

    def spin(self):
        ex_n = SingleThreadedExecutor(context=self.ctx_n)
        ex_n.add_node(self.nn)
        ex_r = MultiThreadedExecutor(context=self.ctx_r)
        ex_r.add_node(self.nr)
        threading.Thread(target=ex_n.spin, daemon=True).start()
        self.log.info('미션 중계 시작: navigate_to_pose · compute_path_to_pose · /tf → /tf_mission · /request_nomotion_update')
        try:
            ex_r.spin()
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            # rclpy 를 먼저 끄면 기다리던 콜백이 깨어난다. executor 는 오래 기다리지 않는다
            rclpy.try_shutdown(context=self.ctx_r)
            rclpy.try_shutdown(context=self.ctx_n)
            ex_r.shutdown(timeout_sec=1.0)
            ex_n.shutdown(timeout_sec=1.0)


def main():
    args = remove_ros_args(sys.argv)
    robot_domain = int(args[1]) if len(args) > 1 else 30
    nav_domain = int(args[2]) if len(args) > 2 else 31
    NavBridge(robot_domain, nav_domain).spin()
    # 남은 콜백 스레드가 파이썬 종료를 붙잡지 않게 바로 끝낸다 (저장할 상태 없음)
    sys.stdout.flush()
    os._exit(0)


if __name__ == '__main__':
    main()

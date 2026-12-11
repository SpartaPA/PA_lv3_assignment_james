"""
AMCL 위치 보정 (스캔-지도 매칭).

12-11 bag 분석: 주행 중 라이다-지도 벽 일치가 99% 에서 79% 로 떨어지는데 필요한 보정은
yaw 4°·xy 6 cm 이내였고 AMCL 이 정지 중에는 따라잡지 못했다. 일치도가 떨어지면 (또는 관측
직전 요청이 오면) 지금 위치 둘레의 좁은 범위만 찾아 /initialpose 로 AMCL 에 다시 알린다.
범위가 좁아서 경기장 대칭으로 반대편에 붙을 일이 없다.
"""
import collections
import math

from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from scipy.spatial import cKDTree
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Trigger
import tf2_ros

FIT = 0.05  # 벽 5 cm 안이면 '맞는 점'
STAGES = ((1.0, None, 0.03, None), (0.25, 1.0, 0.01, 0.03), (0.1, 0.3, 0.005, 0.01))


def to_world(px, py, x, y, yaw):
    """로봇 기준 점들을 map 으로."""
    c, s = math.cos(yaw), math.sin(yaw)
    return x + px * c - py * s, y + px * s + py * c


def score(tree, px, py, x, y, yaw):
    """벽 5 cm 안에 든 점의 비율 (일치도)."""
    wx, wy = to_world(px, py, x, y, yaw)
    d, _ = tree.query(np.c_[wx, wy])
    return float(np.mean(d < FIT))


def cost(tree, px, py, x, y, yaw, cap=0.10):
    """
    벽까지 거리 평균 (cap 에서 자름).

    일치도는 5 cm 안을 다 같게 쳐서 cm 단위를 못 가린다.
    """
    wx, wy = to_world(px, py, x, y, yaw)
    d, _ = tree.query(np.c_[wx, wy])
    return float(np.mean(np.minimum(d, cap)))


def refine(tree, px, py, pose, max_yaw_deg=10.0, max_xy=0.18):
    """
    Pose (x, y, yaw) 둘레를 거칠게→곱게 찾는다.

    반환: (일치도 전, 일치도 후, 보정한 pose, (dx, dy, dyaw)).
    """
    x0, y0, yaw0 = pose
    best = (cost(tree, px, py, x0, y0, yaw0), 0.0, 0.0, 0.0)
    for step_q, span_q, step_xy, span_xy in STAGES:
        span_q = max_yaw_deg if span_q is None else span_q
        span_xy = max_xy if span_xy is None else span_xy
        _, bx, by, bq = best
        for dyaw in np.radians(np.arange(-span_q, span_q + 1e-6, step_q)):
            for dx in np.arange(-span_xy, span_xy + 1e-6, step_xy):
                for dy in np.arange(-span_xy, span_xy + 1e-6, step_xy):
                    c = cost(tree, px, py, x0 + bx + dx, y0 + by + dy, yaw0 + bq + dyaw)
                    if c < best[0]:
                        best = (c, bx + dx, by + dy, bq + dyaw)
    _, dx, dy, dq = best
    newp = (x0 + dx, y0 + dy, yaw0 + dq)
    return score(tree, px, py, *pose), score(tree, px, py, *newp), newp, (dx, dy, dq)


def subsample(r, a, rmin=0.15, rmax=3.5, n=150):
    """유효한 거리만 골라 n 점으로 줄인다."""
    ok = np.isfinite(r) & (r > rmin) & (r < rmax)
    r, a = r[ok], a[ok]
    if len(r) > n:
        idx = np.linspace(0, len(r) - 1, n).astype(int)
        r, a = r[idx], a[idx]
    return r, a


def yaw_of(q):
    """Quaternion 의 yaw."""
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class AmclRefine(Node):
    """정지 중·관측 직전 AMCL 위치를 스캔 매칭으로 바로잡는다."""

    def __init__(self):
        super().__init__('amcl_refine')
        p = self.declare_parameter
        self.trigger = p('trigger_score', 0.94).value  # 이 아래로 떨어지면 보정 시도
        self.min_gain = p('min_gain', 0.02).value  # 점수가 이만큼은 올라야 적용
        self.min_result = p('min_result', 0.93).value  # 보정 뒤 점수 하한
        self.cooldown = p('cooldown_s', 6.0).value
        # 12-11 22:10: 주행 중엔 보정을 안 해 지도가 틀어진 채 달렸다 → 주행 중에도 일치도가 이 아래면 보정
        self.moving_trigger = p('moving_trigger_score', 0.85).value
        self.moving_cooldown = p('moving_cooldown_s', 3.0).value
        self.base = p('base_frame', 'base_footprint').value
        scan_topic = p('scan_topic', '/scan_nav').value
        self.tree = None
        self.scan = None
        self.hist = collections.deque(maxlen=40)
        self.last_pub = 0.0
        self.buf = tf2_ros.Buffer()
        tf2_ros.TransformListener(self.buf, self)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, latched)
        self.create_subscription(LaserScan, scan_topic, self.on_scan, qos_profile_sensor_data)
        self.pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.create_timer(1.0, self.tick)
        # 관측 직전 강제 보정 (nav_bridge 가 미션의 /request_nomotion_update 를 중계할 때)
        self.create_service(Trigger, '/amcl_refine/force', self.on_force)
        self.get_logger().info(
            'AMCL 위치 보정 시작: 일치도 %.0f%% 아래 + 정지 중, 또는 관측 직전에 '
            '지금 위치 둘레 (yaw ±10°, xy ±18 cm) 를 찾아 /initialpose' % (100 * self.trigger))

    def on_scan(self, m):
        self.scan = m

    def on_map(self, m):
        try:
            self._on_map(m)
        except Exception as e:
            self.get_logger().error('지도 처리 오류: %r' % e)

    def _on_map(self, m):
        g = np.array(m.data, dtype=np.int8).reshape(m.info.height, m.info.width)
        oy, ox = np.nonzero(g > 50)
        r = m.info.resolution
        o = m.info.origin.position
        self.tree = cKDTree(np.c_[ox * r + r / 2 + o.x, oy * r + r / 2 + o.y])

    def on_force(self, req, res):
        try:
            res.success, res.message = self.correct(force=True)
        except Exception as e:
            self.get_logger().error('강제 보정 오류: %r' % e)
            res.success, res.message = False, 'error: %r' % e
        return res

    def tick(self):
        try:
            self._tick()
        except Exception as e:  # 한 번 실패로 노드가 죽지 않게 (12-11 기동 4 초 뒤 죽음)
            self.get_logger().error('tick 오류: %r' % e, throttle_duration_sec=10.0)

    def _tick(self):
        if self.tree is None or self.scan is None:
            return
        now = self.get_clock().now().nanoseconds / 1e9
        try:
            t = self.buf.lookup_transform('map', self.base, rclpy.time.Time()).transform
        except Exception:
            return
        pose = (t.translation.x, t.translation.y, yaw_of(t.rotation))
        self.hist.append((now, pose))
        old = [h for h in self.hist if now - h[0] >= 0.9]
        if not old:
            return
        p0 = old[-1][1]
        dyaw = math.atan2(math.sin(pose[2] - p0[2]), math.cos(pose[2] - p0[2]))
        if math.hypot(pose[0] - p0[0], pose[1] - p0[1]) > 0.01 or abs(dyaw) > 0.02:
            if now - self.last_pub >= self.moving_cooldown:
                self.correct(force=False, moving=True)
            return
        if now - self.last_pub < self.cooldown:
            return
        self.correct(force=False)

    def correct(self, force, moving=False):
        """force: 일치도 기준 없이, 개선되면 적용 (관측 직전). moving: 주행 중 (스캔 시각 위치로, 좁게만). 반환 (적용 여부, 설명)."""
        if self.tree is None or self.scan is None:
            return False, '지도·스캔 없음'
        s = self.scan
        stamp = rclpy.time.Time.from_msg(s.header.stamp) if moving else rclpy.time.Time()
        try:
            t = self.buf.lookup_transform('map', self.base, stamp).transform
        except Exception as e:
            return False, 'TF 없음: %s' % e
        pose = (t.translation.x, t.translation.y, yaw_of(t.rotation))
        now = self.get_clock().now().nanoseconds / 1e9
        try:
            lt = self.buf.lookup_transform(
                self.base, s.header.frame_id, rclpy.time.Time()).transform
        except Exception:
            return False, '라이다 TF 없음'
        angles = s.angle_min + np.arange(len(s.ranges)) * s.angle_increment
        r, a = subsample(np.array(s.ranges), angles)
        if len(r) < 40:
            return False, '스캔 점 부족'
        lyaw = yaw_of(lt.rotation)
        px = lt.translation.x + r * np.cos(a + lyaw)
        py = lt.translation.y + r * np.sin(a + lyaw)
        if not force and score(self.tree, px, py, *pose) >= (self.moving_trigger if moving else self.trigger):
            return False, '일치도 충분'
        s0, s1, newp, (dx, dy, dq) = refine(self.tree, px, py, pose)
        if s1 < max(self.min_result, s0 + self.min_gain) and not moving:
            # 12-11 21:41: 일치도 81% 에서 좁은 범위 (±10°, ±18 cm) 로는 못 고쳐 지도가 틀어진 채 남았다
            # → 넓게 (±25°, ±35 cm) 한 번 더. 넓어도 경기장 반대편 (수 m·180°) 까지는 안 간다
            s0, s1, newp, (dx, dy, dq) = refine(self.tree, px, py, pose, max_yaw_deg=25.0, max_xy=0.35)
        if s1 < max(self.min_result, s0 + self.min_gain):
            self.get_logger().warning(
                '위치 보정 안 함: 일치도 %.0f%% → 최선 %.0f%% (기준 %.0f%%·+%.0f%%p 못 미침)'
                % (100 * s0, 100 * s1, 100 * self.min_result, 100 * self.min_gain),
                throttle_duration_sec=10.0)
            return False, '개선 부족 %.0f%%→%.0f%%' % (100 * s0, 100 * s1)
        m = PoseWithCovarianceStamped()
        m.header.frame_id = 'map'
        # 주행 중: 스캔 시각으로 찍으면 AMCL 이 그 뒤 odom 이동을 더해 지금 위치로 옮긴다
        m.header.stamp = s.header.stamp if moving else self.get_clock().now().to_msg()
        m.pose.pose.position.x, m.pose.pose.position.y = newp[0], newp[1]
        m.pose.pose.orientation.z = math.sin(newp[2] / 2)
        m.pose.pose.orientation.w = math.cos(newp[2] / 2)
        m.pose.covariance[0] = m.pose.covariance[7] = 0.0025
        m.pose.covariance[35] = 0.0015
        self.pub.publish(m)
        self.last_pub = now
        msg = ('위치 보정%s: 일치도 %.0f%% → %.0f%% '
               '(yaw %+.1f° x %+.0f cm y %+.0f cm)') % (
            '(관측 직전)' if force else ('(주행 중)' if moving else ''), 100 * s0, 100 * s1, math.degrees(dq),
            100 * dx, 100 * dy)
        self.get_logger().info(msg)
        return True, msg


def main():
    rclpy.init()
    node = AmclRefine()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

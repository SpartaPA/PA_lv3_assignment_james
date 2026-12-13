"""
브링업 때 라이다 스캔을 지도 전체에 맞춰 로봇 위치를 찾아 AMCL에 알려 준다 (/initialpose).

AMCL은 처음 위치를 대략 알아야 따라갈 수 있다. 지금까지는 SLAM 출발점 (0, 0, 0)에 로봇을
두거나 RViz '2D Pose Estimate'로 찍어야 했다. 출발점이 아닌 곳에서 켜면 스캔이 지도와
어긋난 채로 시작한다 (2026-12-03 실물: 벽까지 중앙값 30 cm).

방식
1. 지도의 빈 칸마다, 방향 3°마다 스캔 점을 올려 놓고 점에서 가장 가까운 벽까지 거리의 평균
   (0.5 m에서 자름)을 점수로 쓴다. 좋은 후보 몇 개를 1 cm / 0.5° 까지 다듬는다.
2. 경기장이 앞뒤 대칭이라 점수가 거의 같은 후보가 두 곳 나온다 (2026-12-03: 4.5 cm / 4.7 cm).
   라이다로는 구분이 안 되므로 '사전 위치'에 가까운 쪽을 고른다.
   사전 위치 = launch 인자 x/y/yaw 를 직접 줬으면 그것, 아니면 마지막으로 저장한 AMCL 위치
   (지도마다 파일 하나), 그것도 없으면 0 0 0. 직접 준 값을 먼저 쓰는 까닭: Nav2 를 끈 동안 로봇을
   손으로 옮기면 저장된 위치가 낡아 반대편 후보를 골랐다 (2026-12-04 실물, 1 m 반대로 주행).
3. 맞는 점 비율(벽 5 cm 안)이 min_fit보다 낮으면 위치를 못 찾은 것으로 보고 알리지 않는다.
4. 그 뒤로 /amcl_pose를 파일에 저장해 다음 브링업의 사전 위치로 쓴다.
"""
import math
import os
from pathlib import Path

from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
import yaml

CAP = 0.5           # 점수에서 벽까지 거리 상한 (m)
FIT_DIST = 0.05     # '맞는 점' 기준: 벽까지 이 거리 안 (m)


def distance_field(grid, resolution, cap=CAP):
    """
    칸마다 가장 가까운 벽(점유 칸)까지 거리 (m, cap에서 자름). 모르는 칸은 cap.

    grid: (H, W) int 배열, OccupancyGrid 값 (-1 모름, 0 빈칸, 100 벽).
    """
    from scipy.ndimage import distance_transform_edt
    dist = distance_transform_edt(grid < 50) * resolution
    dist = np.minimum(dist, cap)
    dist[grid < 0] = cap
    return dist


def scan_points(ranges, angle_min, angle_increment, range_min, range_max,
                laser_x=0.0, laser_y=0.0, laser_yaw=0.0, max_points=180):
    """스캔을 로봇(base_footprint) 기준 점 (x, y) 배열로. 점이 많으면 고르게 줄인다."""
    r = np.asarray(ranges, dtype=float)
    a = angle_min + np.arange(len(r)) * angle_increment + laser_yaw
    ok = np.isfinite(r) & (r > range_min) & (r < range_max)
    r, a = r[ok], a[ok]
    if len(r) > max_points:
        keep = np.linspace(0, len(r) - 1, max_points).astype(int)
        r, a = r[keep], a[keep]
    return np.stack([laser_x + r * np.cos(a), laser_y + r * np.sin(a)], axis=1)


class MapScorer:
    """지도 위 로봇 자세(x, y, yaw)에 스캔 점을 올렸을 때의 점수 계산."""

    def __init__(self, dist, origin_x, origin_y, resolution):
        self.dist = dist
        self.ox, self.oy, self.res = origin_x, origin_y, resolution
        self.h, self.w = dist.shape

    def lookup(self, wx, wy):
        i = np.floor((wx - self.ox) / self.res).astype(int)
        j = np.floor((wy - self.oy) / self.res).astype(int)
        inside = (i >= 0) & (i < self.w) & (j >= 0) & (j < self.h)
        d = np.full(wx.shape, CAP)
        d[inside] = self.dist[j[inside], i[inside]]
        return d

    def scores(self, points, xs, ys, yaw):
        """같은 방향 yaw, 여러 위치(xs, ys)의 평균 거리 (m)."""
        c, s = math.cos(yaw), math.sin(yaw)
        px = c * points[:, 0] - s * points[:, 1]
        py = s * points[:, 0] + c * points[:, 1]
        return self.lookup(xs[:, None] + px[None, :], ys[:, None] + py[None, :]).mean(axis=1)

    def score(self, points, x, y, yaw):
        """(평균 거리 m, 맞는 점 비율)."""
        c, s = math.cos(yaw), math.sin(yaw)
        d = self.lookup(x + c * points[:, 0] - s * points[:, 1],
                        y + s * points[:, 0] + c * points[:, 1])
        return float(d.mean()), float(np.mean(d < FIT_DIST))

    def refine(self, points, x, y, yaw):
        """주변을 조금씩 옮겨 보며 점수가 더 좋은 쪽으로 (3 cm/2° → 1 cm/0.5°)."""
        best = self.score(points, x, y, yaw)[0]
        for step, astep in ((0.03, math.radians(2.0)), (0.01, math.radians(0.5))):
            for _ in range(40):
                moved = False
                for dx in (-step, 0.0, step):
                    for dy in (-step, 0.0, step):
                        for da in (-astep, 0.0, astep):
                            if dx == dy == da == 0.0:
                                continue
                            sc = self.score(points, x + dx, y + dy, yaw + da)[0]
                            if sc < best - 1e-6:
                                best, x, y, yaw, moved = sc, x + dx, y + dy, yaw + da, True
                if not moved:
                    break
        return x, y, wrap(yaw)


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def global_search(scorer, free_xy, points, yaw_step_deg=3.0, per_yaw=10, top=8):
    """
    지도 전체 탐색. 다듬은 후보를 점수 순으로 돌려준다 [(평균 거리, 맞는 비율, x, y, yaw)].

    free_xy: (M, 2) 후보 위치 (지도의 빈 칸 중심).
    대략 탐색 결과를 자리별로 하나씩 남긴 뒤 상위 top곳을 다듬는다 — 한 자리 주변 후보가
    상위를 다 차지해 대칭인 다른 자리가 빠지지 않게.
    """
    rough = []
    xs, ys = free_xy[:, 0], free_xy[:, 1]
    for deg in np.arange(0.0, 360.0, yaw_step_deg):
        yaw = math.radians(deg)
        sc = scorer.scores(points, xs, ys, yaw)
        for k in np.argsort(sc)[:per_yaw]:
            rough.append((float(sc[k]), None, float(xs[k]), float(ys[k]), wrap(yaw)))
    rough.sort(key=lambda c: c[0])
    out = []
    for _, _, x, y, yaw in dedupe(rough)[:top]:
        x, y, yaw = scorer.refine(points, x, y, yaw)
        mean, fit = scorer.score(points, x, y, yaw)
        out.append((mean, fit, x, y, yaw))
    out.sort()
    return dedupe(out)


def dedupe(cands, xy_gap=0.2, yaw_gap=math.radians(20)):
    """같은 자리로 모인 후보는 가장 좋은 것 하나만 남긴다 (cands는 점수 순)."""
    kept = []
    for c in cands:
        if all(math.hypot(c[2] - k[2], c[3] - k[3]) > xy_gap or abs(wrap(c[4] - k[4])) > yaw_gap
               for k in kept):
            kept.append(c)
    return kept


def pick(cands, prior, margin=0.01, yaw_weight=0.3):
    """
    가장 좋은 후보와 점수 차가 margin(m) 안인 후보들 중 사전 위치(x, y, yaw)에 가장 가까운 것.

    (고른 후보, 비슷한 후보 수)를 돌려준다. 거리 = 위치 차(m) + yaw_weight × 방향 차(rad).
    """
    close = [c for c in cands if c[0] <= cands[0][0] + margin]
    if prior is None:
        return close[0], len(close)
    px, py, pyaw = prior
    best = min(close, key=lambda c: math.hypot(c[2] - px, c[3] - py)
               + yaw_weight * abs(wrap(c[4] - pyaw)))
    return best, len(close)


def launch_pose(x, y, yaw):
    """
    Launch 인자 x/y/yaw (문자열, 비우면 안 준 것) → ((x, y, yaw), 직접 줬는지).

    하나라도 주면 직접 준 것으로 본다. 안 준 값은 0.
    """
    texts = [str(v).strip() for v in (x, y, yaw)]
    pose = tuple(float(t) if t else 0.0 for t in texts)
    given = any(texts)
    return pose, given


def choose_prior(arg_pose, last_pose, prefer_arg):
    """
    대칭 후보를 가를 사전 위치와 출처 이름.

    직접 준 launch x/y/yaw (prefer_arg) > 저장된 마지막 위치 (last_pose) > x/y/yaw 기본값.
    """
    if prefer_arg or last_pose is None:
        return arg_pose, 'launch x/y/yaw'
    return last_pose, '저장된 마지막 위치'


def load_pose(path):
    try:
        d = yaml.safe_load(Path(path).read_text())
        return float(d['x']), float(d['y']), float(d['yaw'])
    except (OSError, TypeError, KeyError, ValueError, yaml.YAMLError):
        return None


def save_pose(path, x, y, yaw):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix('.tmp')
    tmp.write_text(yaml.safe_dump({'x': round(x, 4), 'y': round(y, 4), 'yaw': round(yaw, 4)}))
    os.replace(tmp, path)


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class AutoLocalize(Node):

    def __init__(self):
        super().__init__('auto_localize')
        p = self.declare_parameter
        self.prior_arg = (p('x', 0.0).value, p('y', 0.0).value, p('yaw', 0.0).value)
        self.pose_file = os.path.expanduser(p('pose_file', '').value)
        self.use_last = p('use_last_pose', True).value
        self.prefer_arg = p('prefer_launch_pose', False).value   # x/y/yaw 를 직접 줬으면 True
        self.min_fit = p('min_fit', 0.6).value
        self.base_frame = p('base_frame', 'base_footprint').value
        self.map = None
        self.scan = None
        self.sent = None
        self.sent_count = 0
        self.done = False
        self.last_saved = None

        from tf2_ros import Buffer, TransformListener
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, 'map', self.on_map, latched)
        self.create_subscription(LaserScan, 'scan_nav', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped, 'amcl_pose', self.on_amcl, latched)
        self.pub = self.create_publisher(PoseWithCovarianceStamped, 'initialpose', 10)
        self.timer = self.create_timer(0.5, self.step)
        self.start = self.get_clock().now()

    def on_map(self, msg):
        self.map = msg

    def on_scan(self, msg):
        self.scan = msg

    def prior(self):
        last = load_pose(self.pose_file) if (self.use_last and self.pose_file) else None
        return choose_prior(self.prior_arg, last, self.prefer_arg)

    def laser_offset(self):
        t = self.tf.lookup_transform(self.base_frame, self.scan.header.frame_id, Time())
        r = t.transform.rotation
        return t.transform.translation.x, t.transform.translation.y, yaw_of(r)

    def step(self):
        if self.done:              # 찾았거나 포기했으면 다시 하지 않는다
            self.timer.cancel()
            return
        if self.sent is not None:
            self.resend()
            return
        if self.map is None or self.scan is None:
            if (self.get_clock().now() - self.start) > Duration(seconds=30):
                self.get_logger().warning('지도나 /scan_nav가 30 s째 없다 — 위치 자동 찾기 대기 중',
                                          throttle_duration_sec=30.0)
            return
        try:
            lx, ly, lyaw = self.laser_offset()
        except Exception:  # TF 아직 없음
            return
        self.timer.cancel()
        self.locate(lx, ly, lyaw)
        self.timer = self.create_timer(0.5, self.step)

    def locate(self, lx, ly, lyaw):
        m, s = self.map, self.scan
        info = m.info
        grid = np.array(m.data, dtype=np.int16).reshape(info.height, info.width)
        dist = distance_field(grid, info.resolution)
        scorer = MapScorer(dist, info.origin.position.x, info.origin.position.y, info.resolution)
        pts = scan_points(s.ranges, s.angle_min, s.angle_increment, s.range_min,
                          min(s.range_max, 6.0), lx, ly, lyaw)
        # 벽에서 10 cm 이상 떨어진 빈 칸, 2칸(4 cm)마다
        jj, ii = np.nonzero((grid == 0) & (dist >= 0.10))
        sel = ((jj % 2) == 0) & ((ii % 2) == 0)
        free = np.stack([info.origin.position.x + (ii[sel] + 0.5) * info.resolution,
                         info.origin.position.y + (jj[sel] + 0.5) * info.resolution], axis=1)
        if len(pts) < 30 or len(free) == 0:
            self.get_logger().error(f'스캔 점 {len(pts)}개 / 빈 칸 {len(free)}개 — 위치 찾기 포기')
            self.done = True
            return
        t0 = self.get_clock().now()
        cands = global_search(scorer, free, pts)
        prior, src = self.prior()
        best, n_close = pick(cands, prior)
        took = (self.get_clock().now() - t0).nanoseconds / 1e9
        for c in cands[:3]:
            self.get_logger().info(
                f'  후보 x={c[2]:+.3f} y={c[3]:+.3f} yaw={math.degrees(c[4]):+.1f}° '
                f'평균 {c[0] * 100:.1f} cm, 맞는 점 {c[1] * 100:.0f}%')
        mean, fit, x, y, yaw = best
        if fit < self.min_fit:
            self.get_logger().error(f'맞는 점 {fit * 100:.0f}% < {self.min_fit * 100:.0f}% — '
                                    '위치를 못 찾음. RViz 2D Pose Estimate로 알려 주세요')
            self.done = True
            return
        why = f', 비슷한 후보 {n_close}곳 중 {src}에 가까운 쪽' if n_close > 1 else ''
        self.get_logger().info(f'위치 찾음 ({took:.1f} s): x={x:+.3f} y={y:+.3f} '
                               f'yaw={math.degrees(yaw):+.1f}°, 맞는 점 {fit * 100:.0f}%{why}')
        if n_close > 1 and src == 'launch x/y/yaw' and not self.prefer_arg:
            self.get_logger().warning('저장된 위치가 없어 대칭 후보 중 x/y/yaw 인자에 가까운 쪽을 골랐다 — '
                                      'RViz에서 스캔이 벽에 맞는지 확인하고, 틀리면 2D Pose Estimate로 고쳐 주세요')
        self.sent = (x, y, yaw)
        self.resend()

    def resend(self):
        """AMCL이 받아들일 때까지 (amcl_pose가 보낸 자리 근처가 될 때까지) 몇 번 더 보낸다."""
        if self.done:
            return
        x, y, yaw = self.sent
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        msg.pose.pose.orientation.z = math.sin(yaw / 2)
        msg.pose.pose.orientation.w = math.cos(yaw / 2)
        cov = [0.0] * 36
        cov[0] = cov[7] = 0.05 ** 2
        cov[35] = math.radians(3.0) ** 2
        msg.pose.covariance = cov
        self.pub.publish(msg)
        self.sent_count += 1
        if self.sent_count > 40:
            self.get_logger().warning('AMCL이 /initialpose를 20 s째 반영하지 않음')
            self.done = True

    def on_amcl(self, msg):
        p = msg.pose.pose
        x, y, yaw = p.position.x, p.position.y, yaw_of(p.orientation)
        if self.sent is not None and not self.done:
            sx, sy, syaw = self.sent
            if math.hypot(x - sx, y - sy) < 0.1 and abs(wrap(yaw - syaw)) < math.radians(5):
                self.get_logger().info('AMCL이 위치를 반영함')
                self.done = True
        # 자동 찾기가 끝난 뒤의 AMCL 위치만 저장한다 (시작 전 (0,0,0)으로 덮어쓰지 않게)
        if self.done and self.pose_file:
            last = self.last_saved
            if last is None or math.hypot(x - last[0], y - last[1]) > 0.02 \
                    or abs(wrap(yaw - last[2])) > math.radians(2):
                try:
                    save_pose(self.pose_file, x, y, yaw)
                    self.last_saved = (x, y, yaw)
                except OSError as e:
                    self.get_logger().warning(f'위치 저장 실패: {e}', throttle_duration_sec=60.0)


def main():
    try:
        with rclpy.init():
            rclpy.spin(AutoLocalize())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass

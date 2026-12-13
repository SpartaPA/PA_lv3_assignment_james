"""
RViz에 로봇 크기(footprint)와 padding을 넣은 판정 크기를 그린다.

Nav2는 padding을 더한 footprint만 odom 기준으로 2 Hz 발행해서(local_costmap/published_footprint)
로봇이 움직이면 뒤늦게 따라온다. 이 노드는 base_link 기준 MarkerArray를 내므로 RViz가
TF로 로봇과 같이 움직인다 (frame_locked).

  /robot_footprint (visualization_msgs/MarkerArray)
    0 로봇 외곽선 (초록)   1 로봇 면 (반투명 초록)   2 padding 외곽선 (주황, padding 0이면 지움)
    3 앞 방향 화살표        4 크기·padding 글자
"""
import ast
import math

from geometry_msgs.msg import Point
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from visualization_msgs.msg import Marker, MarkerArray


def parse_footprint(text):
    """'[[x, y], ...]' 문자열을 [(x, y), ...]로 바꾼다. 점이 3개 미만이면 ValueError."""
    points = [(float(x), float(y)) for x, y in ast.literal_eval(text)]
    if len(points) < 3:
        raise ValueError(f'footprint 점이 3개 미만: {text}')
    return points


def pad_footprint(points, padding):
    """Nav2 padFootprint와 같은 방식: 각 점을 x·y 부호 방향으로 padding만큼 민다."""
    def sign(v):
        return (v > 0) - (v < 0)
    return [(x + sign(x) * padding, y + sign(y) * padding) for x, y in points]


def circumradius(points):
    """원점에서 가장 먼 점까지 거리."""
    return max(math.hypot(x, y) for x, y in points)


def circle_points(radius, n=48):
    """닫힌 원 (LINE_STRIP)."""
    return [Point(x=radius * math.cos(2 * math.pi * k / n), y=radius * math.sin(2 * math.pi * k / n), z=0.0)
            for k in range(n + 1)]


def closed_loop(points):
    """LINE_STRIP이 닫히도록 첫 점을 끝에 한 번 더 붙인 Point 목록."""
    return [Point(x=x, y=y, z=0.0) for x, y in points + points[:1]]


def triangles(points):
    """볼록 다각형을 첫 점 기준 부채꼴 삼각형으로 나눈다 (TRIANGLE_LIST용)."""
    out = []
    for a, b in zip(points[1:-1], points[2:]):
        out += [Point(x=x, y=y, z=0.0) for x, y in (points[0], a, b)]
    return out


class FootprintMarker(Node):

    def __init__(self):
        super().__init__('footprint_marker')
        self.declare_parameter(
            'footprint', '[[-0.205,-0.16],[0.125,-0.16],[0.125,0.16],[-0.205,0.16]]')
        self.declare_parameter('footprint_padding', 0.0)
        self.declare_parameter('frame_id', 'base_link')
        footprint = parse_footprint(self.get_parameter('footprint').value)
        padding = float(self.get_parameter('footprint_padding').value)
        frame = self.get_parameter('frame_id').value
        self.markers = self.build(footprint, padding, frame)
        # RViz를 나중에 켜도 받도록 transient local, 그리고 1 s마다 다시 보낸다
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(MarkerArray, 'robot_footprint', qos)
        self.create_timer(1.0, self.publish)
        self.publish()

    def publish(self):
        self.pub.publish(self.markers)

    def marker(self, frame, mid, kind, rgba, z):
        m = Marker()
        m.header.frame_id = frame  # stamp 0 = RViz가 최신 TF를 쓴다
        m.ns = 'robot_footprint'
        m.id = mid
        m.type = kind
        m.action = Marker.ADD
        m.frame_locked = True
        m.pose.position.z = z  # costmap 위에 보이도록 살짝 띄운다
        m.pose.orientation.w = 1.0
        m.color.r, m.color.g, m.color.b, m.color.a = rgba
        return m

    def build(self, footprint, padding, frame):
        xs = [x for x, _ in footprint]
        ys = [y for _, y in footprint]
        length = max(xs) - min(xs)
        width = max(ys) - min(ys)
        markers = []

        # 회전 중심 (base_footprint) 에서 padding 포함 가장 먼 모서리 = 회전 반경. 원 하나로 그린다
        radius = circumradius(pad_footprint(footprint, padding))
        ring = self.marker(frame, 0, Marker.LINE_STRIP, (0.1, 1.0, 0.1, 1.0), 0.03)
        ring.scale.x = 0.01
        ring.points = circle_points(radius)
        markers.append(ring)

        disk = self.marker(frame, 1, Marker.TRIANGLE_LIST, (0.1, 1.0, 0.1, 0.2), 0.02)
        disk.scale.x = disk.scale.y = disk.scale.z = 1.0
        disk.points = [q for a, b in zip(ring.points[:-1], ring.points[1:])
                       for q in (Point(x=0.0, y=0.0, z=0.0), a, b)]
        markers.append(disk)

        for mid in (2,):  # 이전 실행의 주황 선을 지운다
            old = self.marker(frame, mid, Marker.LINE_STRIP, (0.0, 0.0, 0.0, 0.0), 0.0)
            old.action = Marker.DELETE
            markers.append(old)

        # 앞 방향: 회전 중심에서 원 끝까지
        arrow = self.marker(frame, 3, Marker.ARROW, (0.2, 0.4, 1.0, 1.0), 0.04)
        arrow.scale.x, arrow.scale.y, arrow.scale.z = 0.012, 0.03, 0.03
        arrow.points = [Point(x=0.0, y=0.0, z=0.0), Point(x=radius, y=0.0, z=0.0)]
        markers.append(arrow)

        # RViz 글꼴은 한글이 깨져 영어로 쓴다. 공백은 RViz 2에서 수십 cm 너비로 그려져
        # 단어가 화면에 흩어졌다 (2026-12-03 실물 화면) → 공백 없이 쓴다
        text = self.marker(frame, 4, Marker.TEXT_VIEW_FACING, (1.0, 1.0, 1.0, 1.0), 0.15)
        text.scale.z = 0.05
        text.pose.position.x = -radius - 0.08
        text.text = f'r{radius:.2f}m'
        markers.append(text)
        return MarkerArray(markers=markers)


def main():
    rclpy.init()
    node = FootprintMarker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

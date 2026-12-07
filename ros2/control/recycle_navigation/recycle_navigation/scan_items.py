#!/usr/bin/env python3
"""전체 스캔에서 찾은 바닥 물품을 Nav2 costmap 에 장애물로 올린다 (2026-12-07).

바닥 물품은 라이다(차체 위 높이)에 안 보여 Nav2 가 모른다 → 경로가 물품 위로 지나가 밀어 버렸다 (12-07 실물: 두 번째
자리로 가다 종이팩을 밂). 이 노드는 Nav2 와 같은 도메인에서 돈다.

  - scans_dir (기본 ~/lv3_runs/scans) 아래에서 이 노드가 뜬 뒤 만들어진 가장 새 summary.json 을 읽는다
    (어제 스캔의 물품이 장애물로 남지 않게. 두 번째 자리를 찍고 다시 분석하면 같은 파일이 갱신된다)
  - items 의 xy (map) 마다 반지름 item_radius_m 원 둘레 점들을 PointCloud2 (map) 로 1 Hz 발행 → /scan_items_cloud
    nav2_params.yaml 의 scan_items_layer (ObstacleLayer, marking 만, clearing 없음) 가 받는다.
    라이다가 지나가며 지우지 않게 라이다 층과 따로 둔다.
  - 물품 목록이 바뀌면 global·local costmap 을 비우고 (clear_entirely) 새 목록으로 다시 표시한다 (옛 표시가 남지 않게)

한계: 미션이 주워 간 물품도 다음 스캔 전까지 장애물로 남는다.
"""
import glob
import json
import math
import os
import struct
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField

CLEAR_SERVICES = ['/global_costmap/clear_entirely_global_costmap', '/local_costmap/clear_entirely_local_costmap']


class ScanItems(Node):
    def __init__(self):
        super().__init__('scan_items')
        self.scans_dir = os.path.expanduser(self.declare_parameter('scans_dir', '~/lv3_runs/scans').value)
        self.radius = float(self.declare_parameter('item_radius_m', 0.08).value)  # 물품 반 크기 (종이팩 약 0.2 × 0.25 m)
        self.frame = self.declare_parameter('frame', 'map').value
        self.started = time.time()  # 이 노드가 뜬 시각 (이보다 새 summary.json 만 씀)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(PointCloud2, '/scan_items_cloud', qos)
        from nav2_msgs.srv import ClearEntireCostmap
        self.clear_srv = ClearEntireCostmap
        self.clients = [self.create_client(ClearEntireCostmap, s) for s in CLEAR_SERVICES]
        self.path = None
        self.mtime = 0.0
        self.items = []
        self.create_timer(1.0, self.tick)
        self.get_logger().info(f'바닥 물품 → Nav2: {self.scans_dir} 의 새 스캔을 기다림 (반지름 {self.radius:.2f} m)')

    def newest_summary(self):
        """이 노드가 뜬 뒤 갱신된 summary.json 중 가장 새것 (없으면 None)."""
        files = [f for f in glob.glob(os.path.join(self.scans_dir, '*', 'summary.json'))
                 if os.path.getmtime(f) > self.started]
        return max(files, key=os.path.getmtime) if files else None

    def tick(self):
        path = self.newest_summary()
        if path and (path != self.path or os.path.getmtime(path) != self.mtime):
            try:
                with open(path) as f:
                    items = [it['xy'] for it in json.load(f).get('items', [])]
            except (OSError, ValueError, KeyError) as e:
                self.get_logger().warn(f'{path} 읽기 실패: {e}')
                return
            self.path, self.mtime, self.items = path, os.path.getmtime(path), items
            self.get_logger().info(f'바닥 물품 {len(items)} 개를 Nav2 장애물로 ({path})')
            for c in self.clients:  # 옛 표시 지우기 (다음 발행으로 새 목록이 다시 표시됨)
                if c.service_is_ready():
                    c.call_async(self.clear_srv.Request())
        if self.items:
            self.pub.publish(self.cloud())

    def cloud(self):
        """물품마다 원 둘레 점 (5 cm 간격) + 가운데 점, z = 0.05 m."""
        pts = []
        n = max(8, int(2 * math.pi * self.radius / 0.05))
        for x, y in self.items:
            pts.append((x, y, 0.05))
            for k in range(n):  # 원 둘레를 n 등분한 점
                a = 2 * math.pi * k / n
                pts.append((x + self.radius * math.cos(a), y + self.radius * math.sin(a), 0.05))
        msg = PointCloud2()
        msg.header.frame_id = self.frame
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.height, msg.width = 1, len(pts)
        msg.fields = [PointField(name=c, offset=4 * i, datatype=PointField.FLOAT32, count=1) for i, c in enumerate('xyz')]
        msg.is_bigendian, msg.point_step, msg.is_dense = False, 12, True
        msg.row_step = 12 * len(pts)
        msg.data = b''.join(struct.pack('<fff', *p) for p in pts)
        return msg


def main():
    rclpy.init()
    node = ScanItems()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

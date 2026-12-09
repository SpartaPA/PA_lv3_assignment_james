#!/usr/bin/env python3
"""라이다가 지도와 어긋나면 주변에서 맞는 자세를 찾아 /initialpose 로 바로잡는다 (미션은 멈추지 않는다)."""
import math, time, numpy as np, rclpy, tf2_ros
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import PoseWithCovarianceStamped

LIDAR_X = -0.024  # base → 라이다


def field(m):
    """칸마다 '벽 10 cm 안' 여부."""
    res = m.info.resolution
    g = np.array(m.data).reshape(m.info.height, m.info.width)
    wy, wx = np.nonzero(g > 50)
    W = np.c_[wx, wy].astype(np.float32)
    cy, cx = np.mgrid[0:g.shape[0], 0:g.shape[1]]
    C = np.c_[cx.ravel(), cy.ravel()].astype(np.float32)
    near = np.concatenate([(((C[i:i + 500, None] - W[None]) ** 2).sum(2).min(1) < (0.10 / res) ** 2)
                           for i in range(0, len(C), 500)])
    return near.reshape(g.shape), res, m.info.origin.position.x, m.info.origin.position.y


def search(f, pts, pose, dxy, step, dyaw, ystep):
    """pose = 라이다 (x, y, yaw). 가장 잘 맞는 자세와 일치율. 같은 점수면 지금 자세에 가까운 것."""
    near, res, x0, y0 = f
    h, w = near.shape
    off = np.arange(-dxy, dxy + 1e-9, step)
    DX, DY = [v.ravel() for v in np.meshgrid(off, off)]
    best = (-9.0, 0.0, pose)
    for da in np.arange(-dyaw, dyaw + 1e-9, ystep):
        a = pose[2] + da
        c, s = math.cos(a), math.sin(a)
        x = pose[0] + c * pts[:, 0] - s * pts[:, 1]
        y = pose[1] + s * pts[:, 0] + c * pts[:, 1]
        ix = np.floor((x[None] + DX[:, None] - x0) / res).astype(int)
        iy = np.floor((y[None] + DY[:, None] - y0) / res).astype(int)
        inside = (ix >= 0) & (ix < w) & (iy >= 0) & (iy < h)
        score = (near[iy.clip(0, h - 1), ix.clip(0, w - 1)] & inside).mean(1)
        rank = score - 0.02 * np.hypot(DX, DY) - 0.01 * abs(da)
        k = int(rank.argmax())
        if rank[k] > best[0]:
            best = (rank[k], score[k], (pose[0] + DX[k], pose[1] + DY[k], a))
    return best[1], best[2]


def main():
    rclpy.init()
    n = rclpy.create_node("relocalize")
    got = {}
    n.create_subscription(OccupancyGrid, "/map", lambda m: got.__setitem__("map", m),
                          QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    n.create_subscription(LaserScan, "/scan", lambda m: got.__setitem__("scan", m), qos_profile_sensor_data)
    pub = n.create_publisher(PoseWithCovarianceStamped, "/initialpose", 1)
    buf = tf2_ros.Buffer()
    tf2_ros.TransformListener(buf, n)
    f, low, nxt = None, 0, time.time() + 3
    while rclpy.ok():
        rclpy.spin_once(n, timeout_sec=0.1)
        if time.time() < nxt or "map" not in got or "scan" not in got:
            continue
        nxt = time.time() + 2
        f = f or field(got["map"])
        s = got["scan"]
        try:
            t = buf.lookup_transform("map", s.header.frame_id, rclpy.time.Time.from_msg(s.header.stamp)).transform
        except Exception:  # TF 가 아직 없으면 다음 번에
            continue
        q = t.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
        pose = (t.translation.x, t.translation.y, yaw)
        r = np.array(s.ranges)
        a = s.angle_min + np.arange(len(r)) * s.angle_increment
        ok = np.isfinite(r) & (r > 0.15) & (r < 3.5)
        pts = np.c_[r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])]
        now = search(f, pts, pose, 0.0, 1.0, 0.0, 1.0)[0]
        low = low + 1 if now < 0.80 else 0
        if low < 2:
            continue
        for dxy, dyaw in ((0.5, math.radians(40)), (1.2, math.pi)):
            score, p = search(f, pts[::3], pose, dxy, 0.05, dyaw, math.radians(4))
            score, p = search(f, pts, p, 0.05, 0.0125, math.radians(4), math.radians(1))
            if score >= 0.90:
                break
        if score < 0.90 or score < now + 0.10:
            print(time.strftime("%H:%M:%S"), f"일치 {now:.0%}, 맞는 자세 못 찾음 (최고 {score:.0%})", flush=True)
            low = 0
            continue
        m = PoseWithCovarianceStamped()
        m.header.frame_id = "map"
        m.header.stamp = s.header.stamp
        m.pose.pose.position.x = p[0] - LIDAR_X * math.cos(p[2])
        m.pose.pose.position.y = p[1] - LIDAR_X * math.sin(p[2])
        m.pose.pose.orientation.z = math.sin(p[2] / 2)
        m.pose.pose.orientation.w = math.cos(p[2] / 2)
        m.pose.covariance[0] = m.pose.covariance[7] = 0.01
        m.pose.covariance[35] = 0.02
        pub.publish(m)
        print(time.strftime("%H:%M:%S"), f"보정: 일치 {now:.0%} → {score:.0%}, 이동 "
              f"{math.hypot(p[0] - pose[0], p[1] - pose[1]):.2f} m, 회전 {math.degrees(p[2] - pose[2]):+.0f}°", flush=True)
        low, nxt = 0, time.time() + 5


if __name__ == "__main__":
    main()

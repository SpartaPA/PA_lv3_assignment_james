#!/usr/bin/env python3
"""스캔하는 동안 팀 ACT 서버(act_pick_server)의 Lens-0 탐지(/recycle/objects)를 모아 종류별로 묶는다 (12-11, VLM 대상 판단).

mission_node 가 스캔 직전에 띄우고 스캔이 끝나면 Ctrl+C(SIGINT) 로 끈다 → 결과 JSON 을 쓴다.
  scripts/vlm_watch.py <결과 JSON>
- /mission/status 로 'Search 중' 을 알려 서버가 한 장마다 세 종류를 다 묻게 한다 (안 알리면 한 장에 한 종류씩 돌아가며 물음)
- 탐지 위치(odom) 를 종류별로 merge_m 안이면 한 물체로 묶는다. min_seen 번 이상 본 것만 (1)
결과: {"objects": [{"class", "x", "y", "seen"}...] (odom), "frames": 받은 메시지 수, "raw": 탐지 원본 (재계산용)}
"""
import json
import math
import signal
import sys
import time

import rclpy
from recycle_interfaces.msg import DetectedObjectArray, MissionStatus

MERGE_M = 0.15
MIN_SEEN = 1  # 12-11 pa3: 각도마다 사진 한 장 정도라 같은 물체를 두 번 보기 어려움. 경기장 밖은 mission_node 가 지도로 거름


def main():
    if len(sys.argv) != 2:
        print("사용: vlm_watch.py <결과 JSON>", file=sys.stderr)
        return 2
    out = sys.argv[1]
    rclpy.init()
    node = rclpy.create_node("solo_vlm_watch")
    clusters, raw, frames = [], [], [0]

    def on_objects(m):
        frames[0] += 1
        for o in m.objects:
            raw.append({"t": time.time(), "class": o.class_name, "x": round(o.position.x, 3), "y": round(o.position.y, 3),
                        "score": round(float(o.score), 3), "frame": m.header.frame_id})
            for c in clusters:
                if c["class"] == o.class_name and math.hypot(c["x"] - o.position.x, c["y"] - o.position.y) < MERGE_M:
                    n = c["seen"]
                    c["x"] = (c["x"] * n + o.position.x) / (n + 1)
                    c["y"] = (c["y"] * n + o.position.y) / (n + 1)
                    c["seen"] = n + 1
                    break
            else:
                clusters.append({"class": o.class_name, "x": o.position.x, "y": o.position.y, "seen": 1})

    node.create_subscription(DetectedObjectArray, "/recycle/objects", on_objects, 10)
    status_pub = node.create_publisher(MissionStatus, "/mission/status", 10)

    def tell_searching():
        s = MissionStatus()
        s.state = "RUN"
        s.task = "Search"
        s.run_active = True
        status_pub.publish(s)

    node.create_timer(0.5, tell_searching)
    stop = [False]
    signal.signal(signal.SIGINT, lambda *_: stop.__setitem__(0, True))
    signal.signal(signal.SIGTERM, lambda *_: stop.__setitem__(0, True))
    while rclpy.ok() and not stop[0]:
        rclpy.spin_once(node, timeout_sec=0.1)
    s = MissionStatus()  # 서버를 평소 상태(한 장에 한 종류)로 돌려 둔다
    status_pub.publish(s)
    objects = [{"class": c["class"], "x": round(c["x"], 3), "y": round(c["y"], 3), "seen": c["seen"]}
               for c in clusters if c["seen"] >= MIN_SEEN]
    with open(out, "w", encoding="utf-8") as f:
        json.dump({"objects": objects, "frames": frames[0], "frame_id": "odom", "raw": raw}, f, ensure_ascii=False)
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())

#!/usr/bin/env python3
"""VLA 집기·VLM 선택처럼 오래 걸리는 단계에서 3 초마다 짧은 로딩음 (2 초 넘게 이어질 때만)."""
import time

import rclpy
from recycle_interfaces.msg import MissionStatus
from std_msgs.msg import UInt8

SOUND = 0  # OpenCR 내림음. 관측·성공음(1), 오류음(3) 과 다르다
LONG = {("Pick", "MOVE_ARM_TO_PREGRASP"), ("Pick", "APPROACH_OBJECT"), ("Pick", "CLOSE_GRIPPER"),
        ("Pick", "LIFT_OBJECT"), ("Pick", "VERIFY_GRASP"), ("Search", "SELECT_TARGET")}


def main():
    rclpy.init()
    n = rclpy.create_node("loading_beep")
    pub = n.create_publisher(UInt8, "/recycle/buzzer", 10)
    st = {"since": None, "last": 0.0}

    def on(m):
        if (m.task, m.action) not in LONG:
            st["since"] = None
            return
        st["since"] = st["since"] or time.monotonic()

    def tick():
        now = time.monotonic()
        if st["since"] and now - st["since"] > 2.0 and now - st["last"] >= 3.0:
            st["last"] = now
            pub.publish(UInt8(data=SOUND))

    n.create_subscription(MissionStatus, "/mission/status", on, 10)
    n.create_timer(0.5, tick)
    rclpy.spin(n)


if __name__ == "__main__":
    main()

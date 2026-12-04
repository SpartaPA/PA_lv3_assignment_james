#!/usr/bin/env python3
"""Live wrist camera window (compressed jpeg topic). q or Esc = quit. (2026-12-04)"""
import time

import cv2
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage

TOPIC = "/camera/color/image_raw/compressed"


def main():
    rclpy.init()
    node = rclpy.create_node("view_cam")
    st = {"img": None, "n": 0, "t0": time.monotonic()}

    def cb(m):
        st["img"] = cv2.imdecode(np.frombuffer(bytes(m.data), np.uint8), cv2.IMREAD_COLOR)
        st["n"] += 1

    node.create_subscription(CompressedImage, TOPIC, cb, qos_profile_sensor_data)
    cv2.namedWindow("wrist D435", cv2.WINDOW_NORMAL)
    try:
        while True:
            rclpy.spin_once(node, timeout_sec=0.02)
            if st["img"] is not None:
                img = st["img"].copy()
                hz = st["n"] / max(1e-3, time.monotonic() - st["t0"])
                cv2.putText(img, f"{hz:.1f} Hz", (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
                cv2.imshow("wrist D435", img)
            if cv2.waitKey(1) & 0xFF in (ord("q"), 27):
                break
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""Sim wrist camera raw -> JPEG CompressedImage, so act_runner.py (which reads the real robot's compressed
stream) runs unchanged against the Isaac sim. Needs no image_transport plugins.
  ROS_DOMAIN_ID=99 python3 sim/act_data/compress_relay.py"""
import cv2
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image


def main():
    rclpy.init()
    node = rclpy.create_node("sim_compress_relay")
    pub = node.create_publisher(CompressedImage, "/camera/color/image_raw/compressed", qos_profile_sensor_data)

    def on_img(m):
        img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, -1)[..., :3]
        if m.encoding.lower().startswith("rgb"):
            img = img[..., ::-1]
        ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 90])
        if ok:
            out = CompressedImage(header=m.header, format="jpeg", data=buf.tobytes())
            pub.publish(out)

    node.create_subscription(Image, "/camera/color/image_raw", on_img, qos_profile_sensor_data)
    rclpy.spin(node)


if __name__ == "__main__":
    main()

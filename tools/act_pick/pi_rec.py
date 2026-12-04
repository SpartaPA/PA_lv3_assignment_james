#!/usr/bin/env python3
"""Record one demo bag on the Pi, but only while /joint_states is flowing. (2026-12-03)

  python3 ~/recycle_cfg/pi_rec.py pet 세움        -> ~/recycle_bags/<HHMMSS>_pet_세움
  Ctrl+C = stop.

- Refuses to start if /joint_states is not arriving (bringup not ready / OpenCR lost / torque-off done too early).
- While recording, prints a loud warning every 2 s if /joint_states stops (the bag would be useless).
"""
import os
import signal
import subprocess
import sys
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState

TOPICS = ["/joint_states", "/safety/status", "/safety/events",
          "/camera/color/image_raw/compressed", "/camera/color/camera_info"]


def main():
    if len(sys.argv) < 3:
        print("usage: pi_rec.py <can|pet|carton> <세움|눕힘|찌그러짐>")
        return 2
    name = f"{time.strftime('%H%M%S')}_{sys.argv[1]}_{sys.argv[2]}"
    out = os.path.expanduser(f"~/recycle_bags/{name}")
    qos = os.path.expanduser("~/recycle_bags/qos.yaml")

    rclpy.init()
    node = rclpy.create_node("pi_rec_watch")
    last = [0.0]
    count = [0]

    def cb(_):
        last[0] = time.monotonic()
        count[0] += 1

    node.create_subscription(JointState, "/joint_states", cb, qos_profile_sensor_data)
    t0 = time.monotonic()
    while time.monotonic() - t0 < 3.0:
        rclpy.spin_once(node, timeout_sec=0.05)
    rate = count[0] / 3.0
    if rate < 5:
        print(f"\n*** /joint_states {rate:.1f} Hz -> 녹화 안 함 ***")
        print("bringup 로그에 'Configured and activated all' 이 뜬 뒤 토크를 끄세요. 안 되면 bringup 재시작.")
        return 1
    print(f"/joint_states {rate:.0f} Hz OK")
    try:
        input("팔을 시작 자세에 두고 Enter = 녹화 시작 (취소: Ctrl+C) ")
    except KeyboardInterrupt:
        print("\n취소 (녹화 안 함)")
        return 0
    if time.monotonic() - last[0] > 1.0:
        # stdin blocked spinning; refresh before trusting the stream
        t1 = time.monotonic()
        while time.monotonic() - t1 < 1.5 and time.monotonic() - last[0] > 1.0:
            rclpy.spin_once(node, timeout_sec=0.05)
        if time.monotonic() - last[0] > 1.0:
            print("*** /joint_states 끊김 -> 녹화 안 함. bringup 확인 ***")
            return 1

    cmd = ["ros2", "bag", "record", "-o", out]
    if os.path.exists(qos):
        cmd += ["--qos-profile-overrides-path", qos]
    cmd += ["--topics", *TOPICS]
    log = open(out + ".log", "w")
    rec = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    # make sure the recorder really started (2026-12-03 bug: it died at once and we still said "saved")
    t1 = time.monotonic()
    while time.monotonic() - t1 < 15:
        if rec.poll() is not None:
            print(f"*** 녹화 프로그램이 바로 종료됨 (코드 {rec.returncode}). 로그: {out}.log ***")
            return 1
        if "All requested topics are subscribed" in open(out + ".log").read():
            break
        time.sleep(0.3)
    print(f"녹화 중: {out}  (끝내려면 Enter 또는 Ctrl+C)", flush=True)
    warned = 0.0
    import select
    try:
        while rec.poll() is None:
            rclpy.spin_once(node, timeout_sec=0.1)
            if select.select([sys.stdin], [], [], 0)[0]:
                sys.stdin.readline()
                break  # Enter = stop
            if time.monotonic() - last[0] > 1.0 and time.monotonic() - warned > 2.0:
                print("\a*** 경고: /joint_states 끊김! 이 녹화는 쓸 수 없음. Ctrl+C 후 bringup 확인 ***", flush=True)
                warned = time.monotonic()
    except KeyboardInterrupt:
        pass
    finally:
        if rec.poll() is None:
            os.killpg(rec.pid, signal.SIGINT)
            try:
                rec.wait(timeout=15)
            except subprocess.TimeoutExpired:
                os.killpg(rec.pid, signal.SIGTERM)
        node.destroy_node()
        rclpy.try_shutdown()
    ok = os.path.exists(os.path.join(out, "metadata.yaml"))
    print(f"저장: {out}" if ok else f"*** 저장 실패 (metadata.yaml 없음). 로그: {out}.log ***")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())

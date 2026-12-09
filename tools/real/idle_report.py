#!/usr/bin/env python3
"""미션 bag 에서 '아무것도 안 하는' 시간을 단계별로 잰다 (12-09).

움직임 = 바퀴 (/odom |v| > 0.01 m/s 또는 |w| > 0.05 rad/s) 또는 팔 (/joint_states 관절 속도·위치 변화 > 0.02 rad/s).
멈춤 구간 = 둘 다 없는 시간이 MIN_IDLE 초 이상. 미션 단계 (/mission/status task/action) 별로 전체·멈춤 시간과
긴 멈춤 구간 (그때 상태 메시지) 을 출력한다. 관측·VLM·ACT 추론처럼 '멈춰서 생각하는' 시간도 멈춤으로 잡힌다:
단계 이름을 보고 필요한 대기인지 낭비인지 판단한다.

  python3 tools/real/idle_report.py ~/lv3_runs/run_bags/<폴더> [--min-idle 3]
"""
import argparse
import bisect
import math
import collections

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def read(uri):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=uri, storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
    types = {t.name: get_message(t.type) for t in r.get_all_topics_and_types()}
    want = {"/mission/status", "/odom", "/joint_states"}
    while r.has_next():
        topic, data, t = r.read_next()
        if topic in want and topic in types:
            yield topic, deserialize_message(data, types[topic]), t * 1e-9


def moving_times(msgs, win=0.5):
    """움직인 시각 목록 (정렬). 모터가 보고하는 속도값은 서 있어도 잡음이 있어 쓰지 않는다:
    바퀴 = /odom 위치가 win 초 동안 1 cm 또는 2° 넘게 변함, 팔 = 관절 위치가 win 초 동안 0.01 rad 넘게 변함."""
    mv, odom, arm = [], [], []
    for topic, m, t in msgs:
        if topic == "/odom":
            p = m.pose.pose
            odom.append((t, p.position.x, p.position.y, 2.0 * math.atan2(p.orientation.z, p.orientation.w)))
        elif topic == "/joint_states":
            q = [v for n, v in zip(m.name, m.position) if n.startswith("joint")]
            if q:
                arm.append((t, q))
    k = 0
    for t, x, y, yaw in odom:
        while odom[k][0] < t - win:
            k += 1
        t0, x0, y0, yaw0 = odom[k]
        dyaw = abs(math.atan2(math.sin(yaw - yaw0), math.cos(yaw - yaw0)))
        if math.hypot(x - x0, y - y0) > 0.01 or dyaw > math.radians(2):
            mv.append(t)
    k = 0
    for t, q in arm:
        while arm[k][0] < t - win:
            k += 1
        q0 = arm[k][1]
        if len(q0) == len(q) and max(abs(a - b) for a, b in zip(q, q0)) > 0.01:
            mv.append(t)
    return sorted(mv)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bag")
    ap.add_argument("--min-idle", type=float, default=3.0)
    a = ap.parse_args()
    msgs = list(read(a.bag))
    if not msgs:
        raise SystemExit("bag 에 /mission/status·/odom·/joint_states 가 없음")
    mv = moving_times(msgs)
    states = [(t, f"{m.task}/{m.action}" if m.task else m.state, m.message) for topic, m, t in msgs
              if topic == "/mission/status"]
    t0, t1 = msgs[0][2], msgs[-1][2]
    if not states:
        states = [(t0, "?", "")]
    # 상태 구간 (같은 단계가 이어지면 합침)
    segs = []
    for (t, s, msg), nxt in zip(states, states[1:] + [(t1, None, None)]):
        if segs and segs[-1][2] == s:
            segs[-1][1] = nxt[0]
        else:
            segs.append([t, nxt[0], s, msg])

    def idle_spans(a0, a1):
        out, cur = [], a0
        i = bisect.bisect_left(mv, a0)
        while i < len(mv) and mv[i] <= a1:
            if mv[i] - cur >= a.min_idle:
                out.append((cur, mv[i]))
            cur = mv[i]
            i += 1
        if a1 - cur >= a.min_idle:
            out.append((cur, a1))
        return out

    total = collections.defaultdict(float)
    idle = collections.defaultdict(float)
    longest = []
    for s0, s1, s, msg in segs:
        total[s] += s1 - s0
        for i0, i1 in idle_spans(s0, s1):
            idle[s] += i1 - i0
            longest.append((i1 - i0, i0 - t0, s, msg))
    dur = t1 - t0
    all_idle = sum(idle.values())
    print(f"회차 {dur:.0f} s, 멈춤 ({a.min_idle:.0f} s 이상) {all_idle:.0f} s ({100 * all_idle / max(dur, 1e-6):.0f}%)\n")
    print(f"{'단계':<38}{'전체 s':>8}{'멈춤 s':>8}{'멈춤%':>7}")
    for s in sorted(total, key=lambda k: -idle[k]):
        print(f"{s:<38}{total[s]:>8.1f}{idle[s]:>8.1f}{100 * idle[s] / max(total[s], 1e-6):>6.0f}%")
    print("\n긴 멈춤 구간 (시작 = 회차 시작부터 s)")
    for d, at, s, msg in sorted(longest, reverse=True)[:12]:
        print(f"  {at:7.1f} s부터 {d:5.1f} s  {s:<34} {msg[:70]}")


if __name__ == "__main__":
    main()

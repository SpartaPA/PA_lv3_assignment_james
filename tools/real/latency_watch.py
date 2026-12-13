#!/usr/bin/env python3
"""실물 지연 감시 (2026-12-07). 노트북에서 로봇 도메인으로 띄운다.

토픽마다 2 s 간격으로 아래를 표로 찍고 CSV 로 남긴다 (~/lv3_runs/latency/<시각>.csv):
  Hz           받은 속도
  나이 avg/p95/max   받은 시각 − 메시지 header.stamp (Pi 가 찍은 것은 Pi−PC 시계 차이를 빼서 고침)
  최대 틈      연속 두 메시지 사이 가장 긴 간격 (끊김). 마지막 메시지 뒤 지금까지도 포함
그리고 Wi-Fi 왕복 (ping) 도 같이 찍는다.

  python3 tools/real/latency_watch.py --pi papimon              # 시계 차이를 ssh 로 재고 시작
  python3 tools/real/latency_watch.py --offset-ms 16            # 시계 차이를 직접 (Pi − PC, ms)
  python3 tools/real/latency_watch.py --pi papimon --camera     # 압축 컬러 영상도 (Wi-Fi 에 영상 한 벌이 더 실림, 주의)

읽는 법
  - /odom 나이가 늘거나 최대 틈이 0.5 s 를 넘으면 미션이 멈춘다 (control_master odom_timeout_s 0.5, 노트북에서 돎)
  - /odom·/joint_states·/scan·/tf 가 같이 늦으면 Wi-Fi 막힘, 하나만 늦으면 그 발행 노드 문제
  - /recycle/objects 나이 = 촬영 → 탐지 결과 도착까지 (영상 전송 + Lens-0 처리). 길면 그 사이 움직인 만큼 위치가 틀림
    (act_pick_server 는 로봇·팔이 멈춰 있던 사진만 쓴다)
  - ping 이 수십 ms 이상으로 튀면 Wi-Fi 자체 문제 (다른 기기·거리)
"""
import argparse
import csv
import math
import os
import re
import subprocess
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data

# (토픽, 형식 모듈, 형식 이름, 찍은 곳 pi|pc, QoS sensor|reliable, 경고 나이 ms)
TOPICS = [
    ('/odom', 'nav_msgs.msg', 'Odometry', 'pi', 'sensor', 100),
    ('/joint_states', 'sensor_msgs.msg', 'JointState', 'pi', 'sensor', 100),
    ('/scan', 'sensor_msgs.msg', 'LaserScan', 'pi', 'sensor', 150),
    ('/tf', 'tf2_msgs.msg', 'TFMessage', 'pi', 'sensor', 100),
    ('/safety/status', 'recycle_interfaces.msg', 'SafetyStatus', 'pi', 'reliable', 300),
    ('/recycle/objects', 'recycle_interfaces.msg', 'DetectedObjectArray', 'pi', 'reliable', 1500),
    ('/control/status', 'recycle_interfaces.msg', 'ControlStatus', 'pc', 'reliable', 300),
    ('/mission/status', 'recycle_interfaces.msg', 'MissionStatus', 'pc', 'reliable', 1500),
]
CAMERA = ('/camera/color/image_raw/compressed', 'sensor_msgs.msg', 'CompressedImage', 'pi', 'sensor', 200)
FAST = ('/odom', '/joint_states', '/scan', '/tf')


def measure_offset(host, n=15):
    """Pi − PC 시계 차이 [s]: ssh 한 번 열어 두고 왕복이 가장 짧은 5 번의 가운데 값. (값, 최소 왕복)"""
    p = subprocess.Popen(['ssh', host, 'python3 -u -c "import sys,time\nfor l in sys.stdin: print(time.time(),flush=True)"'],
                         stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, bufsize=1)
    res = []
    for _ in range(n):
        t0 = time.time()
        p.stdin.write('x\n')
        p.stdin.flush()
        pi = float(p.stdout.readline())
        t1 = time.time()
        res.append((t1 - t0, pi - (t0 + t1) / 2))
        time.sleep(0.05)
    p.stdin.close()
    p.wait()
    res.sort()
    best = sorted(o for _, o in res[:5])
    return best[len(best) // 2], res[0][0]


class Pinger(threading.Thread):
    def __init__(self, host):
        super().__init__(daemon=True)
        self.host, self.rtts, self.lost, self.lock = host, [], 0, threading.Lock()

    def run(self):
        p = subprocess.Popen(['ping', '-i', '0.5', '-W', '1', '-O', self.host], stdout=subprocess.PIPE, text=True)
        for line in p.stdout:
            m = re.search(r'time=([\d.]+) ms', line)
            with self.lock:
                if m:
                    self.rtts.append(float(m.group(1)))
                elif 'no answer' in line:
                    self.lost += 1

    def take(self):
        with self.lock:
            r, lost, self.rtts, self.lost = self.rtts, self.lost, [], 0
        return r, lost


def pct(xs, q):
    if not xs:
        return float('nan')
    s = sorted(xs)
    return s[min(len(s) - 1, int(q * len(s)))]


class Watch(Node):
    def __init__(self, topics, offset, period, csv_path, pinger):
        super().__init__('latency_watch')
        self.offset, self.period, self.pinger = offset, period, pinger
        self.stats = {}
        self.lock = threading.Lock()
        for topic, mod, name, origin, q, warn in topics:
            typ = getattr(__import__(mod, fromlist=[name]), name)
            qos = qos_profile_sensor_data if q == 'sensor' else QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
            self.stats[topic] = {'origin': origin, 'warn': warn, 'ages': [], 'last': None, 'gap': 0.0, 'n': 0}
            self.create_subscription(typ, topic, lambda m, t=topic: self.on_msg(t, m), qos)
        os.makedirs(os.path.dirname(csv_path), exist_ok=True)
        self.csv_f = open(csv_path, 'w', newline='')
        self.csv = csv.writer(self.csv_f)
        self.csv.writerow(['wall_time', 'topic', 'hz', 'age_avg_ms', 'age_p95_ms', 'age_max_ms', 'max_gap_ms', 'n',
                           'ping_avg_ms', 'ping_max_ms', 'ping_lost', 'clock_offset_ms'])
        self.create_timer(period, self.report)

    @staticmethod
    def stamp_of(m):
        h = getattr(m, 'header', None)
        if h is None and getattr(m, 'transforms', None):
            h = m.transforms[0].header
        return h.stamp.sec + h.stamp.nanosec * 1e-9 if h is not None else None

    def on_msg(self, topic, m):
        now = time.time()
        st = self.stamp_of(m)
        with self.lock:
            s = self.stats[topic]
            if st and st > 0:
                shift = self.offset if s['origin'] == 'pi' else 0.0
                s['ages'].append((now - (st - shift)) * 1000.0)
            if s['last'] is not None:
                s['gap'] = max(s['gap'], now - s['last'])
            s['last'] = now
            s['n'] += 1

    def report(self):
        now = time.time()
        rtts, lost = self.pinger.take() if self.pinger else ([], 0)
        p_avg = sum(rtts) / len(rtts) if rtts else float('nan')
        p_max = max(rtts) if rtts else float('nan')
        lines = [f'── {time.strftime("%H:%M:%S")}  ping avg {p_avg:.0f} ms max {p_max:.0f} ms 손실 {lost}'
                 f'  (시계 Pi−PC {self.offset * 1000:+.0f} ms)',
                 f'{"토픽":<36}{"Hz":>6}{"나이avg":>9}{"p95":>8}{"max":>8}{"최대틈":>9}  경고']
        with self.lock:
            for topic, s in self.stats.items():
                ages, n = s['ages'], s['n']
                gap = max(s['gap'], now - s['last']) if s['last'] else float('inf')
                hz = n / self.period
                avg = sum(ages) / len(ages) if ages else float('nan')
                p95, mx = pct(ages, 0.95), (max(ages) if ages else float('nan'))
                warn = []
                if n == 0:
                    warn.append('안 옴')
                if ages and p95 > s['warn']:
                    warn.append(f'늦음>{s["warn"]}ms')
                if s['last'] and gap > 0.5 and topic in FAST:
                    warn.append('끊김>0.5s')
                gap_ms = gap * 1000 if math.isfinite(gap) else float('nan')
                lines.append(f'{topic:<36}{hz:>6.1f}{avg:>9.0f}{p95:>8.0f}{mx:>8.0f}{gap_ms:>9.0f}  {" ".join(warn)}')
                self.csv.writerow([f'{now:.3f}', topic, f'{hz:.2f}', f'{avg:.1f}', f'{p95:.1f}', f'{mx:.1f}',
                                   f'{gap_ms:.1f}', n, f'{p_avg:.1f}', f'{p_max:.1f}', lost, f'{self.offset * 1000:.1f}'])
                s['ages'], s['gap'], s['n'] = [], 0.0, 0
        self.csv_f.flush()
        print('\n'.join(lines), flush=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--pi', default='', help='ssh 이름 (시계 차이 측정 + ping). 예: papimon')
    ap.add_argument('--offset-ms', type=float, default=None, help='Pi − PC 시계 차이 (ms). 주면 측정 안 함')
    ap.add_argument('--camera', action='store_true', help='압축 컬러 영상도 (Wi-Fi 부하 늘어남)')
    ap.add_argument('--period', type=float, default=2.0)
    ap.add_argument('--csv', default=os.path.expanduser(time.strftime('~/lv3_runs/latency/%Y%m%d-%H%M%S.csv')))
    a = ap.parse_args()
    if a.offset_ms is not None:
        offset = a.offset_ms / 1000.0
    elif a.pi:
        offset, rtt = measure_offset(a.pi)
        print(f'시계 차이 Pi−PC {offset * 1000:+.1f} ms (ssh 왕복 최소 {rtt * 1000:.1f} ms)', flush=True)
    else:
        offset = 0.0
        print('주의: 시계 차이 0 으로 봄 (--pi 나 --offset-ms 를 주면 고침)', flush=True)
    pinger = None
    if a.pi:
        cfg = subprocess.run(['ssh', '-G', a.pi], capture_output=True, text=True).stdout
        m = re.search(r'^hostname (\S+)', cfg, re.M)
        pinger = Pinger(m.group(1) if m else a.pi)
        pinger.start()
    rclpy.init()
    node = Watch(TOPICS + ([CAMERA] if a.camera else []), offset, a.period, a.csv, pinger)
    print(f'기록: {a.csv}  (도메인 {os.environ.get("ROS_DOMAIN_ID", "0")}, RMW {os.environ.get("RMW_IMPLEMENTATION", "기본")})',
          flush=True)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.csv_f.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

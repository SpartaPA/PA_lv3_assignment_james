#!/usr/bin/env python3
"""테스트 준비 완료 필수 점검 (up 끝에서 자동 실행, 하나라도 ✗ 면 go 하지 말 것).
  python3 ~/lv3_runs/preflight.py"""
import glob
import os
import re
import subprocess
import sys
from pathlib import Path

H = Path.home()
R = H / 'PA_lv3_assignment_james'
bad = []


def check(ok, what, detail=''):
    print(f'  {"✓" if ok else "✗"} {what}{"  " + detail if detail else ""}')
    if not ok:
        bad.append(what)


def cmdlines():
    out = []
    for p in Path('/proc').iterdir():
        if p.name.isdecimal():
            try:
                out.append((int(p.name), (p / 'cmdline').read_bytes().replace(b'\0', b' ').decode()))
            except OSError:
                pass
    return out


def count(sub):
    return [pid for pid, c in cmdlines() if sub in c.split(' --ros-args')[0] and 'preflight' not in c]


print('▶ 준비 점검 (필수)')
# 1. 프로세스: 각 1 개, 잔존 없음
for name, sub, need in (('scan_items', 'recycle_navigation/scan_items', 1), ('wifi_relay', 'recycle_navigation/wifi_relay', 1),
                        ('nav_bridge', 'recycle_navigation/nav_bridge', 1), ('집기 응답기', 'act_pick_pa22/pick_handover.py', 1),
                        ('pickd', 'act_pick_pa22/pickd.py', 1), ('감시', 'tools/real/mission_watch.py', 1)):
    pids = count(sub)
    check(len(pids) == need, f'{name} 프로세스 {need} 개', f'(지금 {len(pids)}: {pids})')
# 2. 빌드가 소스보다 최신
so = H / 'lv3_ws/install/recycle_control_master/lib/libcontrol_master_component.so'
srcs = [p for p in (R / 'ros2/control/recycle_control_master').rglob('*') if p.suffix in ('.cpp', '.hpp') and 'test' not in p.parts]
newest = max(srcs, key=lambda p: p.stat().st_mtime)
check(so.exists() and so.stat().st_mtime >= newest.stat().st_mtime, 'control_master 빌드가 소스보다 최신', f'(가장 새 소스 {newest.name})')
for f in (R / 'ros2/control/recycle_navigation/recycle_navigation/scan_items.py', R / 'tools/real/mission_watch.py',
          R / 'tools/act_pick_pa22/act_runner.py'):
    r = subprocess.run([sys.executable, '-m', 'py_compile', str(f)], capture_output=True)
    check(r.returncode == 0, f'{f.name} 컴파일')
# 3. 시험 설정값 (눈으로 확인할 것)
pr = (R / 'tools/act_pick_pa22/pick_robot.sh').read_text()
m = re.search(r'--ik-switch\s+(\S+)(?:\s+--stream-arrive-tol\s+(\S+))?(?:\s+--stream-resume\s+(\S+))?', pr)
check(bool(m and m.group(2)) and '--gate-topic-ok' in pr, '집기 설정 (팔 차단 해제 --gate-topic-ok 포함)', f'ik-switch {m.group(1) if m else "?"} arrive-tol {m.group(2) if m else "?"} resume {m.group(3) if m else "?"}')
# 4. Nav2 가 실제로 읽은 값 (yaml 만 고치고 안 반영된 채 시험하는 것을 막는다)
env = ("source /opt/ros/lyrical/setup.bash; source ~/lv3_ws/install/setup.bash; export RMW_IMPLEMENTATION=rmw_fastrtps_cpp "
       "ROS_DOMAIN_ID=31 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST FASTDDS_DEFAULT_PROFILES_FILE=" + str(R / "ros2/control/recycle_navigation/config/fastdds_slam.xml"))
for node, key, want in (("/global_costmap/global_costmap", "inflation_layer.inflation_radius", "0.10"),
                        ("/global_costmap/global_costmap", "items_inflation.inflation_radius", "0.05"),
                        ("/local_costmap/local_costmap", "inflation_layer.inflation_radius", "0.10"),
                        ("/local_costmap/local_costmap", "footprint", "[[-0.12,-0.07],[0.11,-0.07],[0.11,0.07],[-0.12,0.07]]")):
    r = subprocess.run(["bash", "-c", f"{env}; timeout 15 ros2 param get {node} {key}"], capture_output=True, text=True)
    got = r.stdout.strip().split()[-1] if r.stdout.strip() else "?"
    def same(a, b):
        try:
            return abs(float(a) - float(b)) < 1e-9
        except (TypeError, ValueError):
            return a == b
    check(same(got, want), f"Nav2 {node.split('/')[1]} {key}", f"(읽은 값 {got}, 기대 {want})")
# 5. papimon (Pi): 디스크·Wi-Fi
ip = (H / '.papimon_ip').read_text().strip()
r = subprocess.run(['ssh', '-o', 'ConnectTimeout=4', '-o', 'BatchMode=yes', 'papimon',
                    "df -m / | awk 'NR==2{print $4}'; iw dev wlan0 link | awk '/SSID/{print $2}'"], capture_output=True, text=True)
lines = r.stdout.split()
free = int(lines[0]) if lines and lines[0].isdigit() else -1
gate = subprocess.run(['ssh', '-o', 'ConnectTimeout=4', '-o', 'BatchMode=yes', 'papimon',
                       "ps -eo args | grep '[l]ib/recycle_safety_gate/safety_gate' | head -1; grep -o 'require_heartbeat:=[a-z]*' ~/bringup_bg.sh"],
                      capture_output=True, text=True).stdout
check('safety_gate_off.yaml' in gate and 'require_heartbeat:=false' in gate, 'Pi Safety Gate: 팔·그리퍼 검사 끔 + heartbeat 해제',
      '(safety_gate_off.yaml 로 뜸)' if 'safety_gate_off.yaml' in gate else '(옛 설정으로 떠 있음 → up 다시)')
check(free >= 300, 'papimon 디스크 여유 300MB 이상', f'({free} MB)')
check('KANT_PA1_15F' in lines, 'papimon Wi-Fi KANT_PA1_15F', f'({lines[1:] })')
check(ip.startswith('10.2.170.'), 'papimon IP 파일', ip)
free_pc = os.statvfs(H).f_bavail * os.statvfs(H).f_frsize / 2**30
check(free_pc >= 10, 'PA27 디스크 여유 10GB 이상', f'({free_pc:.0f} GB)')
print('▶ 준비 점검 ' + ('통과' if not bad else f'실패 {len(bad)} 건: ' + ', '.join(bad)))
sys.exit(1 if bad else 0)

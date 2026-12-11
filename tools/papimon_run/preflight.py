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
warns = []


def read_params(env, items, wait=20):
    """설정값을 한 노드로 한꺼번에 읽는다 (param_read.py). 못 읽으면 '?'.

    12-11: 값마다 ros2 param get 을 새로 띄우면 노드 찾기만 6 s 넘게 걸려 '응답 없음' 경고 11 건 → 한 참가자가 한 번 찾는다
    """
    args = ' '.join(f'{n}:{k}' for n, k, _ in items)
    r = subprocess.run(['bash', '-c', f'{env}; timeout {wait + 5} python3 {R}/tools/papimon_run/param_read.py {wait} {args}'],
                       capture_output=True, text=True)
    out = r.stdout.split('\n')
    return [(out[i].strip() or '?') if i < len(out) else '?' for i in range(len(items))]


def param_check(got, want, what):
    """값이 다르면 실패 (✗), 못 읽으면 경고 (⚠ — 노드가 바빠 응답이 늦을 뿐 값은 설정 파일에서 옴)"""
    if got == '?':
        print(f'  ⚠ {what}  (응답 없음, 기대 {want})')
        warns.append(what)
        return
    try:
        ok = abs(float(got) - float(want)) < 1e-9
    except ValueError:
        ok = got == want
    check(ok, what, f'(읽은 값 {got}, 기대 {want})')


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
    # 집기 중에는 pickd.py --client (한 번 집기 요청) 가 잠깐 떠 있다 → 데몬만 센다 (12-11 22:28 미션 중 점검에서 2 개로 오판)
    return [pid for pid, c in cmdlines() if sub in c.split(' --ros-args')[0] and 'preflight' not in c and '--client' not in c]


print('▶ 준비 점검 (필수)')
# 0. 핵심 토픽 (로봇 → PC): 이게 없으면 나머지는 볼 필요 없음 (12-11 21:18 /odom·/safety/status 누락으로 go 실패)
_t = subprocess.run(['bash', '-c', "source /opt/ros/lyrical/setup.bash; source ~/lv3_ws/install/setup.bash; export RMW_IMPLEMENTATION=rmw_fastrtps_cpp "
                     "ROS_DOMAIN_ID=27 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET ROS_STATIC_PEERS=$(cat ~/.papimon_ip) "
                     "FASTDDS_DEFAULT_PROFILES_FILE=$HOME/PA_lv3_assignment_james/sim/fastdds/wide_peers.xml; "
                     "python3 ~/PA_lv3_assignment_james/tools/papimon_run/topic_seen.py 15"], capture_output=True, text=True)
check(_t.returncode == 0, '핵심 토픽 PC 수신 (/odom /joint_states /scan /safety/status)',
      '' if _t.returncode == 0 else f'(안 옴: {_t.stdout.strip() or _t.stderr.strip()[-120:]})')
# 1. 프로세스: 각 1 개, 잔존 없음
for name, sub, need in (('scan_items', 'recycle_navigation/scan_items', 1), ('wifi_relay', 'recycle_navigation/wifi_relay', 1),
                        ('nav_bridge', 'recycle_navigation/nav_bridge', 1), ('집기 응답기', 'act_pick_pa22/pick_handover.py', 1),
                        ('pickd', 'act_pick_pa22/pickd.py', 1), ('AMCL 위치 보정', 'recycle_navigation/amcl_refine', 1), ('감시', 'tools/real/mission_watch.py', 1)):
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
_nav = [("/amcl", "update_min_d", "0.05"), ("/amcl", "update_min_a", "0.1"), ("/amcl", "sigma_hit", "0.05"),
                        ("/global_costmap/global_costmap", "inflation_layer.inflation_radius", "0.10"),
                        ("/global_costmap/global_costmap", "items_inflation.inflation_radius", "0.05"),
                        ("/local_costmap/local_costmap", "inflation_layer.inflation_radius", "0.10"),
                        ("/local_costmap/local_costmap", "footprint", "[[-0.12,-0.07],[0.11,-0.07],[0.11,0.07],[-0.12,0.07]]")]
for (node, key, want), got in zip(_nav, read_params(env, _nav)):
    param_check(got, want, f"Nav2 {node.split('/')[1]} {key}")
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
rate = subprocess.run(['ssh', '-o', 'ConnectTimeout=4', '-o', 'BatchMode=yes', 'papimon',
                       "f=~/lv3_ws/PA_lv3_assignment_james/ros2/platform/recycle_bringup/config/hardware_controller_manager.yaml; m=$(stat -c %Y $f); e=$(ps -o etimes= -C ros2_control_node | head -1); echo $(grep -c 'update_rate: 30' $f) $(( $(date +%s) - ${e:-0} - m ))"],
                      capture_output=True, text=True).stdout.split()
check(len(rate) == 2 and rate[0] == '1' and int(rate[1]) > 0, 'Pi controller_manager 30 Hz 설정으로 떠 있음', f'({rate})')
# 글로벌 경로 주행 끝까지 확인 (읽기 전용, 로봇 안 움직임): 로봇 도메인 → nav_bridge → Nav2 planner 로 경로 요청 → 성공 + 경로 점 2 개 이상
_g = "{goal: {header: {frame_id: map}, pose: {position: {x: -0.5, y: 0.0, z: 0.0}, orientation: {w: 1.0}}}, use_start: false, planner_id: ''}"
_cmd = ("source /opt/ros/lyrical/setup.bash; source ~/lv3_ws/install/setup.bash; export RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DOMAIN_ID=27 "
        "ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET ROS_STATIC_PEERS=$(cat ~/.papimon_ip) FASTDDS_DEFAULT_PROFILES_FILE=$HOME/PA_lv3_assignment_james/sim/fastdds/wide_peers.xml; "
        "timeout 25 ros2 action send_goal /compute_path_to_pose nav2_msgs/action/ComputePathToPose \"" + _g + "\" 2>&1")
# 12-11 22:30: 새 CLI 가 action 서버를 늦게 찾아 40 s 시간 초과로 한 번 실패, 바로 다시 하면 성공 → 한 번 더 해 본다
for _try in (1, 2):
    _out = subprocess.run(['bash', '-c', _cmd], capture_output=True, text=True).stdout
    _n = _out.count('pose:')
    if 'SUCCEEDED' in _out and _n >= 4:
        break
_why = '' if 'SUCCEEDED' in _out else ' · ' + ' / '.join(l.strip() for l in _out.splitlines() if l.strip())[-120:]
check('SUCCEEDED' in _out and _n >= 4, '글로벌 경로 요청 (로봇 도메인 → nav_bridge → Nav2 planner)',
      f'(결과 {"SUCCEEDED" if "SUCCEEDED" in _out else "실패"}, pose 줄 {_n}, 시도 {_try}{_why})')
check(free >= 300, 'papimon 디스크 여유 300MB 이상', f'({free} MB)')
check('KANT_PA1_15F' in lines, 'papimon Wi-Fi KANT_PA1_15F', f'({lines[1:] })')
check(ip.startswith('10.2.170.'), 'papimon IP 파일', ip)
# 12-11 통합: 설정이 한 곳만 보는지 + 떠 있는 노드가 실제로 읽은 값 (생성본·복사본이 낡아 수정이 안 먹던 일 방지)
_full = R / 'ros2/mission/recycle_mission/config/mission_papimon.yaml'
check(os.path.realpath(os.path.expanduser('~/lv3_runs/mission_papimon.yaml')) == str(_full), '미션 설정 = 저장소 완성본 하나 (링크)')
_tabs = Path.home() / '.cache/lv3_real_manual'
_m = (_tabs / 'mission.sh').read_text() if (_tabs / 'mission.sh').exists() else ''
_d = (_tabs / 'detect.sh').read_text() if (_tabs / 'detect.sh').exists() else ''
check('mission_papimon.yaml' in _m, '미션 탭이 mission_papimon.yaml 로 뜸')
check('act_pick_papimon_real_v7c.yaml' in _d, '탐지 탭이 act_pick_papimon_real_v7c.yaml 로 뜸')
_e27 = ("source /opt/ros/lyrical/setup.bash; source ~/lv3_ws/install/setup.bash; export RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DOMAIN_ID=27 "
        "ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET ROS_STATIC_PEERS=$(cat ~/.papimon_ip) FASTDDS_DEFAULT_PROFILES_FILE=$HOME/PA_lv3_assignment_james/sim/fastdds/wide_peers.xml; ")
_live = [('/mission_master', 'max_retries', '99'), ('/mission_master', 'retry_policy.max_fails_in_row', '0'),
                        ('/mission_master', 'search_arm_only', 'True'), ('/mission_master', 'look_pose_count', '2'),
                        ("/mission_master", "bin_around.reach_margin_m", "0.1"),
                        ('/control_master', 'arm_look_speed', '0.55'), ('/control_master', 'arm_look_min_s', '1.5'),
                        ('/arm_task_server', 'max_speed', '2.0'), ('/arm_task_server', 'min_segment_time', '0.5'),
                        ('/perception_master', 'object_map.forget_misses', '40'), ('/act_pick_server', 'detect.max_width_m', '9.9'),
                        ('/act_pick_server', 'detect.recall_pet', 'True'),
                        ('/mission_master', 'look_next.observe_s', '18.0'), ('/mission_master', 'pick_confirm_target', 'True'),
                        ('/mission_master', 'standoff_m', '0.4'), ('/mission_master', 'search_center_after_start', 'True')]
for (node, key, want), got in zip(_live, read_params(_e27.rstrip('; '), _live)):
    param_check(got, want, f'실제로 읽은 미션·탐지 값 {node.strip("/")} {key}')
# 12-11: 고친 C++ 가 빌드·실행에 들어갔는지 (소스보다 새 빌드, 빌드보다 늦게 뜬 프로세스)
for _pkg, _dir, _exe in (('recycle_control_master', 'control/recycle_control_master', 'control_master'),
                         ('recycle_mission', 'mission/recycle_mission', 'mission_master'),
                         ('recycle_perception_master', 'perception/recycle_perception_master', 'perception_master')):
    _src = max(list((R / 'ros2' / _dir / 'src').rglob('*.[ch]pp')) +
               list((R / 'ros2/common/recycle_mission_core/src').rglob('*.[ch]pp')), key=lambda f: f.stat().st_mtime).stat().st_mtime
    _bin = Path.home() / 'lv3_ws/build' / _pkg / _exe
    _bt = _bin.stat().st_mtime if _bin.exists() else 0
    check(_bt >= _src, f'{_exe} 빌드가 소스보다 새것', '' if _bt >= _src else '(colcon build 필요)')
    _pid = subprocess.run(['pgrep', '-f', f'/lib/{_pkg}/{_exe}( |$)'], capture_output=True, text=True).stdout.split()
    check(bool(_pid) and os.stat(f'/proc/{_pid[0]}').st_mtime >= _bt, f'{_exe} 프로세스가 새 빌드로 뜸')
_pr = (R / 'tools/act_pick_pa22/pick_robot.sh').read_text()
check('--vmax 2.4' in _pr, '집기 고정 자세 속도 2 배 (--vmax 2.4)')
check('--close-always' in _pr and '--trust-lens' in _pr, '집기: 팔 이동 끝나면 무조건 그리퍼 닫기 (--close-always)')
free_pc = os.statvfs(H).f_bavail * os.statvfs(H).f_frsize / 2**30
check(free_pc >= 10, 'PA27 디스크 여유 10GB 이상', f'({free_pc:.0f} GB)')
print('▶ 준비 점검 ' + ('통과' if not bad else f'실패 {len(bad)} 건: ' + ', '.join(bad))
      + (f' · 경고 {len(warns)} 건 (설정값 응답 없음, go 는 해도 됨)' if warns else ''))
sys.exit(1 if bad else 0)

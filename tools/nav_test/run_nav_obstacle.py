#!/usr/bin/env python3
"""U5 장애물 시험 — 실물 러너 (docs/test_plan_v1.md U5).

  python3 tools/nav_test/run_nav_obstacle.py --run-kind practice --case detour --dry-run   # ROS 없이 설정·계획 확인
  python3 tools/nav_test/run_nav_obstacle.py --run-kind eval --case detour --operator <이름>
  python3 tools/nav_test/run_nav_obstacle.py --run-kind eval --case stop_resume --operator <이름>
      [--config tools/nav_test/nav_obstacle.yaml] [--log-dir DIR] [--bag-dir DIR] [--no-bag] [--allow-synthetic]

로봇에 보내는 것은 Nav2 NavigateToPose 목표 하나뿐 (바퀴 명령은 Nav2 → collision_monitor → Safety Gate 그대로).
시작 전 확인 — 하나라도 어긋나면 목표를 보내지 않는다:
  · 출발·목표·장애물 좌표가 채워져 있음
  · env: real → 실물 SLAM 지도 파일 (map.yaml_path 존재, map.source: slam). --allow-synthetic 은 연습만 (경고 + 기록)
  · env: real → controller_server FollowPath.vx_max 와 Safety Gate base.max_linear 가 thresholds.max_linear 이하
  · AMCL: 출발 자세와의 위치·방향 차, 공분산, 메시지 나이
  · ROS_DOMAIN_ID 가 expected_ros_domain_id 와 다르면 경고 (기록)

멈추기 — 모두 목표 취소 요청 후 취소 응답과 CANCELED 결과를 확인한다. 확인 못 하면 "E-STOP 누르시오" 를 크게 띄운다:
  · 콘솔 s + Enter · Ctrl-C (SIGINT) · SIGTERM (rclpy 기본 신호 처리를 끄고 이 러너가 직접 처리)
  · /safety/events 의 E-stop (channel=estop, verdict=stop) → 목표 취소, 결과 aborted (estop).
    취소하지 않으면 /safety/reset 뒤 Nav2 가 다시 달린다.
  · run_timeout
  · 목표 응답이 10 s 안에 안 오면 포기하고, 나중에 수락되더라도 바로 취소한다.
러너가 죽었거나 취소를 확인 못 했을 때의 대안:
  1) E-stop (/safety/estop, 사람이 누르는 것) — 가장 먼저
  2) 다른 터미널에서 모든 Nav2 목표 취소:
     ros2 service call /navigate_to_pose/_action/cancel_goal action_msgs/srv/CancelGoal "{}"

사례 (case):
  detour       장애물을 출발 전에 놓고 Enter → 목표 전송.
  stop_resume  목표 전송 → 로봇이 1.5 m 이상 떨어져 있을 때 옆에서 판을 밀어 막고 Enter (obstacle_placed)
               → 정지 확인 → 판을 당겨 틈을 만들고 Enter (gap_opened).

회차 폴더 <log_dir>/<run_id>/: run.yaml (회차 기록 · 설정 스냅숏 · 사람 체크리스트 틀 · 속도·지도·DOMAIN·footprint 확인값),
timeseries.jsonl, judge.json, nav_obstacle.png, bag_qos.yaml, bag_record.log. bag ~/recycle_bags/recycle_<run_id>.
최종 판정은 사람이 run.yaml 의 checklist·video 를 채운 뒤 judge.py --run <폴더> --finalize.
"""
from __future__ import annotations

import argparse
import datetime as dt
import hashlib
import json
import math
import os
import queue
import shutil
import signal
import subprocess
import sys
import threading
import time

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, HERE)
import judge  # noqa: E402

DEFAULT_CONFIG = os.path.join(HERE, 'nav_obstacle.yaml')
RECORD_QOS = os.path.join(ROOT, 'ros2', 'platform', 'recycle_bringup', 'config', 'record_qos.yaml')
EVENT_TOPIC = '/nav_test/event'
CANCEL_ALL = 'ros2 service call /navigate_to_pose/_action/cancel_goal action_msgs/srv/CancelGoal "{}"'


def loud(msg: str):
    bar = '!' * 72
    print(f'\n{bar}\n!!! {msg}\n!!! E-STOP 누르시오. 다른 터미널에서 목표 취소: {CANCEL_ALL}\n{bar}\n', flush=True)


# ───────────────────────────────────────────────────────────── ROS 없이 쓰는 부분
def log_dir_default() -> str:
    return os.environ.get('LV3_RUN_DIR') or os.path.expanduser('~/lv3_runs')


def make_run_id(log_dir: str, run_kind: str, now: dt.datetime) -> str:
    """<YYYYmmdd-HHMMSS>-<run_kind>-<번호> (docs/architecture.md "회차"). 번호 = 같은 날 폴더 수 + 1."""
    existing = os.listdir(log_dir) if os.path.isdir(log_dir) else []
    n = sum(1 for d in existing if d.startswith(now.strftime('%Y%m%d') + '-')) + 1
    while True:
        rid = f"{now.strftime('%Y%m%d-%H%M%S')}-{run_kind}-{n}"
        if rid not in existing:
            return rid
        n += 1


def sha256_file(path: str) -> str:
    try:
        with open(path, 'rb') as f:
            return hashlib.sha256(f.read()).hexdigest()
    except OSError:
        return 'unreadable'


def git_info(repo: str) -> tuple[str, str]:
    try:
        head = subprocess.run(['git', '-C', repo, 'rev-parse', 'HEAD'], capture_output=True, text=True, timeout=5)
        if head.returncode != 0:
            return 'unknown', 'unknown'
        st = subprocess.run(['git', '-C', repo, 'status', '--porcelain', '--untracked-files=no'],
                            capture_output=True, text=True, timeout=5)
        return head.stdout.strip(), ('unknown' if st.returncode else 'dirty' if st.stdout.strip() else 'clean')
    except (OSError, subprocess.SubprocessError):
        return 'unknown', 'unknown'


def map_info(cfg: dict) -> dict:
    m = cfg.get('map') or {}
    path = m.get('yaml_path') or ''
    info = {'yaml_path': path, 'source': m.get('source'), 'yaml_sha256': None, 'image': None, 'image_sha256': None}
    if path and os.path.isfile(path):
        info['yaml_sha256'] = sha256_file(path)
        try:
            with open(path, encoding='utf-8') as f:
                img = (yaml.safe_load(f) or {}).get('image')
            if img:
                img = img if os.path.isabs(img) else os.path.join(os.path.dirname(path), img)
                info['image'], info['image_sha256'] = img, sha256_file(img)
        except (OSError, yaml.YAMLError):
            pass
    return info


def validate(cfg: dict, run_kind: str, allow_synthetic: bool = False) -> tuple[list[str], list[str]]:
    """(실행을 막는 문제, 경고)."""
    errs, warns = [], []
    for name in ('start_pose', 'goal_pose'):
        try:
            judge.pose_of(cfg.get(name), name)
        except ValueError as e:
            errs.append(str(e))
    c = ((cfg.get('obstacle') or {}).get('center')) or {}
    if judge.is_tbd(c.get('x')) or judge.is_tbd(c.get('y')) or c.get('x') is None:
        errs.append('obstacle.center 가 TBD — 장애물을 놓을 map 좌표를 적을 것')
    try:
        judge.thresholds(cfg)
    except ValueError as e:
        errs.append(str(e))
    if cfg.get('case') not in judge.CASES:
        errs.append(f'case 는 {" | ".join(judge.CASES)} (지금 {cfg.get("case")!r})')
    if cfg.get('env') == 'real':
        m = cfg.get('map') or {}
        slam_ok = m.get('source') == 'slam' and bool(m.get('yaml_path')) and os.path.isfile(m['yaml_path'])
        if not slam_ok:
            why = f"map.source={m.get('source')!r}, map.yaml_path={m.get('yaml_path')!r}"
            if run_kind == 'eval':
                errs.append(f'env: real 은 실물 SLAM 지도 파일 필요 ({why}). eval 은 --allow-synthetic 불가')
            elif not allow_synthetic:
                errs.append(f'env: real 은 실물 SLAM 지도 파일 필요 ({why}). 연습에서만 --allow-synthetic 으로 넘길 수 있음')
            else:
                warns.append(f'!!! SLAM 지도 아님 ({why}) — --allow-synthetic 연습. U5 근거로 쓸 수 없음 (run.yaml 기록)')
        dom = os.environ.get('ROS_DOMAIN_ID', '0')
        if str(cfg.get('expected_ros_domain_id', 11)) != dom:
            exp = cfg.get('expected_ros_domain_id', 11)
            warns.append(f'ROS_DOMAIN_ID={dom} — 실물 팀 DOMAIN {exp} 과 다름 (run.yaml 기록)')
    return errs, warns


def check_amcl(a: dict | None, now: float, cfg: dict, th: dict) -> list[str]:
    """출발 전 AMCL 확인. a = judge.rec_amcl 레코드."""
    if a is None:
        return ['/amcl_pose 를 받지 못함 — Nav2·AMCL 과 초기 자세 확인']
    errs = []
    sx, sy, syaw = judge.pose_of(cfg['start_pose'], 'start_pose')
    d = math.hypot(a['x'] - sx, a['y'] - sy)
    if d > th['start_xy_tolerance']:
        errs.append(f"출발 자세에서 {d:.2f} m (허용 {th['start_xy_tolerance']} m)")
    if judge.yaw_given(cfg['start_pose']):
        dyaw = abs((a['yaw'] - syaw + math.pi) % (2 * math.pi) - math.pi)
        if dyaw > th['start_yaw_tolerance']:
            errs.append(f"출발 방향 차 {dyaw:.2f} rad (허용 {th['start_yaw_tolerance']} rad)")
    if max(a['sx'], a['sy']) > th['amcl_xy_std_max']:
        errs.append(f"AMCL 위치 표준편차 {max(a['sx'], a['sy']):.2f} m > {th['amcl_xy_std_max']} m")
    if a['syaw'] > th['amcl_yaw_std_max']:
        errs.append(f"AMCL 방향 표준편차 {a['syaw']:.2f} rad > {th['amcl_yaw_std_max']} rad")
    age = now - a['stamp']
    if age > th['amcl_max_age'] or age < -1.0:
        errs.append(f"AMCL 위치가 {age:.0f} s 전 것 (허용 {th['amcl_max_age']} s) — 초기 자세를 다시 줄 것")
    return errs


def check_speed(vx_max, gate_max, cap: float) -> list[str]:
    """env: real 속도 상한. vx_max 를 읽지 못하면 거부, Gate 는 읽었을 때만 비교."""
    errs = []
    if vx_max is None:
        errs.append('controller_server FollowPath.vx_max 를 읽지 못함 — 속도 상한을 확인할 수 없어 시작 안 함')
    elif vx_max > cap + 1e-9:
        errs.append(f'Nav2 vx_max {vx_max} m/s > 상한 {cap} m/s — navigation.launch.py vx_max:={cap} 로 다시 띄울 것')
    if gate_max is not None and gate_max > cap + 1e-9:
        errs.append(f'Safety Gate base.max_linear {gate_max} m/s > 상한 {cap} m/s')
    return errs


def run_record(cfg, args, run_id, bag_path, commit, dirty) -> dict:
    """docs/test_plan_v1.md 0절 회차 기록. 목표 전송 전에 쓴다."""
    _, prov = judge.thresholds(cfg)
    expected = {'detour': '재계획 → 충돌 없는 우회 → 주행 재개 → 목표 도착',
                'stop_resume': '판으로 막으면 정지(충돌 없음) → 틈을 열면 재계획 → 재개 → 목표 도착'}[cfg['case']]
    return {
        'run_id': run_id, 'run_kind': args.run_kind, 'test_type': 'nav_obstacle', 'env': cfg.get('env'),
        'mission_version': 'v1', 'input_source': 'live_sensors', 'commit': commit, 'git_dirty': dirty,
        'operator': args.operator, 'estop_holder': args.estop_holder,
        'scene': {'case': cfg['case'], 'obstacle': cfg['obstacle'], 'start_pose': cfg['start_pose'],
                  'goal_pose': cfg['goal_pose'], 'photo': args.photo or ''},
        'map': map_info(cfg), 'allow_synthetic_map': bool(args.allow_synthetic),
        'ros_domain_id': os.environ.get('ROS_DOMAIN_ID', '0'),
        'checks': {},                 # 속도 상한·AMCL·Nav2 footprint (러너가 채움)
        'expected': expected,
        't_start': None, 't_end': None,
        'outcome': '',                # 사람 체크리스트로 확정 (judge.py --finalize)
        'label': '', 'auto_label': '',
        'video': '',                  # 필수: 비어 있으면 pass 로 확정할 수 없음
        'checklist': judge.checklist_template(cfg['case']),
        'interventions': [],          # 계획에 없는 사람 개입 (중단 등). 장애물 배치는 test_events
        'test_events': [],
        'measurements': {}, 'provisional_thresholds': prov,
        'bag': bag_path, 'notes': args.notes or '', 'run_end_reason': None,
        'config': cfg,
    }


def write_yaml(path, data):
    tmp = path + '.tmp'
    with open(tmp, 'w', encoding='utf-8') as f:
        yaml.safe_dump(data, f, allow_unicode=True, sort_keys=False)
    os.replace(tmp, path)


def bag_qos_file(run_dir: str) -> str:
    qos = {}
    if os.path.isfile(RECORD_QOS):
        with open(RECORD_QOS, encoding='utf-8') as f:
            qos = yaml.safe_load(f) or {}
    qos[EVENT_TOPIC] = {'history': 'keep_last', 'depth': 100, 'reliability': 'reliable',
                        'durability': 'transient_local'}
    path = os.path.join(run_dir, 'bag_qos.yaml')
    write_yaml(path, qos)
    return path


def bag_command(cfg, bag_path, qos_path) -> list[str]:
    t = cfg['topics']
    topics = list(dict.fromkeys(list(t['cmd_stages']) + list(t['extra_bag_topics'])))
    return ['ros2', 'bag', 'record', '-o', bag_path, '--qos-profile-overrides-path', qos_path,
            '--topics', *topics, '--actions', *t['actions']]


# ───────────────────────────────────────────────────────────── ROS
def param_value(v):
    """rcl_interfaces/ParameterValue → 파이썬 값."""
    return {1: v.bool_value, 2: v.integer_value, 3: v.double_value, 4: v.string_value}.get(v.type)


def run_ros(cfg, args, run_dir, rec, bag_path):  # noqa: C901 (순서대로 읽히게 한 함수에)
    import rclpy
    from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist, TwistStamped
    from nav2_msgs.action import NavigateToPose
    from nav_msgs.msg import Odometry, Path
    from rcl_interfaces.srv import GetParameters
    from rclpy.action import ActionClient
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String
    try:
        from nav2_msgs.msg import CollisionMonitorState
    except ImportError:
        CollisionMonitorState = None
    try:
        from recycle_interfaces.msg import SafetyEvent
    except ImportError:
        SafetyEvent = None

    th, _ = judge.thresholds(cfg)
    ts_file = open(os.path.join(run_dir, 'timeseries.jsonl'), 'a', encoding='utf-8')
    lock = threading.Lock()

    # rclpy 기본 신호 처리는 SIGINT 에서 컨텍스트부터 닫아 목표를 취소할 수 없다 → 끄고 직접 처리
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    stop_req = {'why': None}

    def on_signal(signum, _frame):
        if stop_req['why'] is None:
            stop_req['why'] = 'ctrl_c' if signum == signal.SIGINT else 'sigterm'
            print(f'\n[nav_test] 신호 {signum} — 목표 취소 후 끝냄', flush=True)

    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)

    node = Node('nav_obstacle_test')
    now = lambda: node.get_clock().now().nanoseconds * 1e-9  # noqa: E731

    def write(r):
        with lock:
            ts_file.write(json.dumps(r, ensure_ascii=False) + '\n')
            ts_file.flush()

    latched = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    ev_pub = node.create_publisher(String, EVENT_TOPIC, latched)

    def event(name, **kw):
        r = dict({'t': now(), 'k': 'event', 'name': name}, **kw)
        write(r)
        ev_pub.publish(String(data=json.dumps({k: v for k, v in r.items() if k != 'k'}, ensure_ascii=False)))
        return r

    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    def wait(pred, timeout, abortable=False):
        end = time.time() + timeout
        while time.time() < end:
            if pred():
                return True
            if abortable and stop_req['why']:
                return False
            time.sleep(0.05)
        return pred()

    wait(lambda: False, 1.5, abortable=True)          # 발견 대기
    types = dict(node.get_topic_names_and_types())
    subs = []
    reliable = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE)
    for topic in cfg['topics']['cmd_stages']:
        mtype = Twist if types.get(topic) == ['geometry_msgs/msg/Twist'] else TwistStamped
        subs.append(node.create_subscription(mtype, topic, lambda m, tp=topic: write(judge.rec_cmd(now(), tp, m)),
                                             reliable))
    thin = {'odom': 0.0, 'scan': 0.0}

    def thinned(kind, period, conv):
        def cb(m):
            t = now()
            if t - thin[kind] >= period:
                thin[kind] = t
                write(conv(t, m))
        return cb

    subs.append(node.create_subscription(Odometry, '/odom', thinned('odom', 0.05, judge.rec_odom),
                                         qos_profile_sensor_data))
    subs.append(node.create_subscription(LaserScan, '/scan', thinned('scan', 0.1, judge.rec_scan),
                                         qos_profile_sensor_data))
    last_amcl = [None]

    def on_amcl(m):
        r = judge.rec_amcl(now(), m)
        last_amcl[0] = r
        write(r)

    subs.append(node.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', on_amcl, QoSProfile(
        depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)))
    subs.append(node.create_subscription(Path, '/plan', lambda m: write(judge.rec_plan(now(), m)), reliable))
    if CollisionMonitorState is not None:
        subs.append(node.create_subscription(
            CollisionMonitorState, '/collision_monitor_state',
            lambda m: write({'t': now(), 'k': 'cm_state', 'action': m.action_type, 'polygon': m.polygon_name}),
            reliable))

    def on_safety(m):
        if m.channel in ('base', 'estop'):
            write(judge.rec_safety(now(), m))
        if m.channel == 'estop' and m.verdict == 'stop' and stop_req['why'] is None:
            stop_req['why'] = 'estop'
            print('\n[nav_test] E-stop 감지 — 목표 취소 (취소하지 않으면 /safety/reset 뒤 Nav2 가 다시 달린다)', flush=True)

    if SafetyEvent is not None:
        subs.append(node.create_subscription(SafetyEvent, '/safety/events', on_safety, reliable))
    elif cfg.get('env') == 'real':
        print('[nav_test] 경고: recycle_interfaces 없음 — E-stop 감지로 목표를 취소할 수 없음 (워크스페이스 source 확인)')

    def get_params(fqn, names, timeout=5.0):
        cli = node.create_client(GetParameters, f'{fqn}/get_parameters')
        try:
            if not cli.wait_for_service(timeout_sec=timeout):
                return None
            f = cli.call_async(GetParameters.Request(names=names))
            if not wait(f.done, timeout):
                return None
            return [param_value(v) for v in f.result().values]
        finally:
            node.destroy_client(cli)

    bag_proc = None
    goal_handle = [None]
    result = {'status': None}
    gave_up = [False]

    def cancel_goal(gh) -> bool:
        """취소 요청 → 응답(goals_canceling) → 결과 확인. 확인 못 하면 False."""
        if result['status'] is not None:
            return True
        f = gh.cancel_goal_async()
        if not wait(f.done, 5.0):
            loud('목표 취소 응답 없음 — 로봇이 계속 움직일 수 있음')
            return False
        resp = f.result()
        if not resp.goals_canceling and not wait(lambda: result['status'] is not None, 2.0):
            loud(f'목표 취소 거부 (return_code={resp.return_code})')
            return False
        if not wait(lambda: result['status'] is not None, 10.0):
            loud('취소는 받아들여졌지만 CANCELED 결과를 받지 못함')
            return False
        print(f"[nav_test] 목표 취소 확인 ({judge.STATUS_NAMES.get(result['status'])})", flush=True)
        return True

    def finish(reason):
        ok = True
        if goal_handle[0] is not None and result['status'] is None:
            ok = cancel_goal(goal_handle[0])
            event('cancel', ok=ok, reason=reason)
        elif gave_up[0]:
            wait(lambda: False, 3.0)                   # 늦게 수락되면 콜백이 취소한다
        rec['run_end_reason'] = reason
        rec['checks']['cancel_confirmed'] = ok
        wait(lambda: False, 2.0)                       # 정지 뒤 기록 여유
        event('run_end', reason=reason)
        if bag_proc is not None and bag_proc.poll() is None:
            bag_proc.send_signal(signal.SIGINT)
            try:
                bag_proc.wait(15)
            except subprocess.TimeoutExpired:
                bag_proc.kill()

    reason = 'not_started'
    try:
        # ── 출발 전 확인
        wait(lambda: last_amcl[0] is not None, 10.0, abortable=True)
        errs = check_amcl(last_amcl[0], now(), cfg, th)
        rec['checks']['amcl_start'] = last_amcl[0]
        client = ActionClient(node, NavigateToPose, 'navigate_to_pose')
        if not client.wait_for_server(timeout_sec=10.0):
            errs.append('navigate_to_pose 액션 서버 없음 — navigation.launch.py 를 먼저')
        vx = get_params('/controller_server', ['FollowPath.vx_max'])
        gate = get_params('/safety_gate', ['base.max_linear'])
        fpp = get_params('/local_costmap/local_costmap', ['footprint'])
        vx_max = vx[0] if vx else None
        gate_max = gate[0] if gate else None
        rec['checks'].update(nav2_vx_max=vx_max, gate_max_linear=gate_max if gate else 'unavailable',
                             speed_cap=th['max_linear'], nav2_footprint=fpp[0] if fpp else 'unavailable',
                             judge_footprint=judge.footprint_of(cfg))
        if cfg.get('env') == 'real':
            errs += check_speed(vx_max, gate_max, float(th['max_linear']))
        if stop_req['why']:
            errs.append(f"시작 전 중단 ({stop_req['why']})")
        if errs:
            print('[nav_test] 시작하지 않음:')
            for e in errs:
                print('  -', e)
            rec['checks']['start_refused'] = errs
            return 2
        print(f"[nav_test] 확인: Nav2 vx_max {vx_max}, Gate {gate_max}, 상한 {th['max_linear']} m/s, "
              f"Nav2 footprint {rec['checks']['nav2_footprint']}")

        rec['t_start'] = dt.datetime.now().astimezone().isoformat(timespec='seconds')
        write_yaml(os.path.join(run_dir, 'run.yaml'), rec)

        if not args.no_bag:
            if shutil.which('ros2') is None:
                print('[nav_test] ros2 명령 없음')
                return 2
            cmd = bag_command(cfg, bag_path, bag_qos_file(run_dir))
            print('[nav_test] bag:', ' '.join(cmd))
            bag_proc = subprocess.Popen(cmd, stdout=open(os.path.join(run_dir, 'bag_record.log'), 'w'),
                                        stderr=subprocess.STDOUT, start_new_session=True)
            wait(lambda: False, 3.0)
            if bag_proc.poll() is not None:
                print('[nav_test] ros2 bag record 가 바로 끝남 — bag_record.log 확인')
                return 2
        event('config', config=cfg, run_id=rec['run_id'])

        keys: queue.Queue[str] = queue.Queue()

        def reader():
            for line in sys.stdin:
                keys.put(line.strip().lower())

        threading.Thread(target=reader, daemon=True).start()

        def key(timeout):
            try:
                return keys.get(timeout=timeout)
            except queue.Empty:
                return None

        obs = cfg['obstacle']
        where = f"map ({obs['center']['x']}, {obs['center']['y']})"

        def mark(name, msg):
            r = event(name, by=args.operator or '', where=where)
            rec['test_events'].append({'time': r['t'], 'stage': 'NAV', 'kind': name, 'by': args.operator})
            print(f'[nav_test] {msg} t={r["t"]:.3f}', flush=True)

        if cfg['case'] == 'detour':
            print(f'\n>>> 장애물을 {where} 에 놓고 (사람은 경로 밖으로) Enter.  중단: s + Enter', flush=True)
            while True:
                if stop_req['why']:
                    reason = stop_req['why']
                    return 3
                k = key(0.1)
                if k is None:
                    continue
                if k == 's':
                    reason = 'abort'
                    return 3
                mark('obstacle_placed', '장애물 놓음')
                break

        # ── 목표 전송
        gx, gy, gyaw = judge.pose_of(cfg['goal_pose'], 'goal_pose')
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = node.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = gx, gy
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(gyaw / 2), math.cos(gyaw / 2)
        last_fb = [0.0]

        def on_feedback(fb):
            t = now()
            if t - last_fb[0] >= 0.5:
                last_fb[0] = t
                write({'t': t, 'k': 'nav_feedback', 'distance_remaining': fb.feedback.distance_remaining,
                       'recoveries': fb.feedback.number_of_recoveries})

        def on_result(f):
            res = f.result()
            result['status'] = res.status
            event('goal_result', status=res.status, error_code=getattr(res.result, 'error_code', None),
                  error_msg=getattr(res.result, 'error_msg', ''))

        def on_goal_response(f):
            gh = f.result()
            if gh is None or not gh.accepted:
                return
            if gave_up[0]:                                   # 10 s 뒤 늦게 수락됨 → 바로 취소
                gh.cancel_goal_async()
                event('late_goal_cancelled', goal_id=bytes(gh.goal_id.uuid).hex())
                loud('목표가 늦게 수락되어 취소 요청을 보냄 — 로봇이 멈췄는지 확인')
                return
            gh.get_result_async().add_done_callback(on_result)

        fut = client.send_goal_async(goal, feedback_callback=on_feedback)
        fut.add_done_callback(on_goal_response)
        reason = 'goal_rejected'
        if not wait(fut.done, 10.0):
            gave_up[0] = True
            if fut.done() and fut.result() is not None and fut.result().accepted:
                # 포기 직전에 수락된 경우 (콜백은 gave_up 전에 돌아 결과 콜백을 붙였다) → finish 가 취소·확인
                goal_handle[0] = fut.result()
                event('goal_sent', goal=[gx, gy, gyaw], goal_id=bytes(goal_handle[0].goal_id.uuid).hex(), late=True)
                reason = 'goal_response_late'
            else:
                loud('10 s 안에 목표 응답 없음 — 포기 (늦게 수락되면 바로 취소함)')
            return 2
        gh = fut.result()
        if gh is None or not gh.accepted:
            print('[nav_test] 목표가 거부됨')
            return 2
        goal_handle[0] = gh
        event('goal_sent', goal=[gx, gy, gyaw], goal_id=bytes(gh.goal_id.uuid).hex())
        reason = 'result'
        t_goal = time.time()
        stage = 0                                            # stop_resume: 0 판 대기 → 1 틈 대기 → 2
        if cfg['case'] == 'stop_resume':
            print('\n>>> 로봇이 판 위치에서 1.5 m 이상 떨어져 있을 때, 옆에서 막대·끈으로 판을 밀어 통로를 막고 Enter.'
                  '  중단: s + Enter', flush=True)
        else:
            print('\n>>> 주행 중. 중단: s + Enter', flush=True)
        timeout = float(th['run_timeout'])
        while result['status'] is None:
            if stop_req['why']:
                reason = stop_req['why']
                if reason == 'estop':
                    event('estop')
                    rec['interventions'].append({'time': now(), 'stage': 'NAV', 'reason': 'E-stop', 'by': 'estop'})
                else:
                    event('abort', by=reason)
                    rec['interventions'].append({'time': now(), 'stage': 'NAV', 'reason': reason,
                                                 'by': args.operator})
                break
            if time.time() - t_goal > timeout:
                event('timeout', after_s=timeout)
                print(f'[nav_test] {timeout:.0f} s 안에 결과 없음 → timeout, 목표 취소', flush=True)
                reason = 'timeout'
                break
            k = key(0.1)
            if k is None:
                continue
            if k == 's':
                event('abort', by=args.operator or '')
                rec['interventions'].append({'time': now(), 'stage': 'NAV', 'reason': '사람이 중단 (s)',
                                             'by': args.operator})
                reason = 'abort'
                break
            if cfg['case'] == 'stop_resume' and stage == 0:
                mark('obstacle_placed', '판으로 막음')
                print('>>> 로봇이 멈춘 것을 확인한 뒤, 판을 당겨 틈을 만들고 Enter', flush=True)
                stage = 1
            elif cfg['case'] == 'stop_resume' and stage == 1:
                mark('gap_opened', '틈 엶')
                stage = 2
        return 3 if reason in ('abort', 'estop', 'ctrl_c', 'sigterm') else 0
    finally:
        try:
            finish(reason)
        finally:
            ts_file.close()
            executor.shutdown(timeout_sec=2.0)
            spin_thread.join(5.0)
            node.destroy_node()
            rclpy.try_shutdown()


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--config', default=DEFAULT_CONFIG)
    ap.add_argument('--run-kind', required=True, choices=['practice', 'eval'], help='실행 전에 정한다 (2-4 규칙)')
    ap.add_argument('--case', choices=list(judge.CASES), help='설정의 case 를 덮어씀')
    ap.add_argument('--operator', default=os.environ.get('USER', ''))
    ap.add_argument('--estop-holder', default='', help='E-stop 을 잡은 두 번째 사람')
    ap.add_argument('--photo', help='장애물 배치 사진 경로·링크')
    ap.add_argument('--notes', default='')
    ap.add_argument('--log-dir', default=log_dir_default())
    ap.add_argument('--bag-dir', default=os.path.expanduser('~/recycle_bags'))
    ap.add_argument('--no-bag', action='store_true', help='bag 없이 (연습만)')
    ap.add_argument('--allow-synthetic', action='store_true', help='env: real 에서 SLAM 아닌 지도로 연습 (eval 불가)')
    ap.add_argument('--dry-run', action='store_true', help='ROS 없이 설정 검사·회차 계획·bag 명령만')
    a = ap.parse_args(argv)

    cfg = judge.load_config(a.config)
    if a.case:
        cfg['case'] = a.case
    errs, warns = validate(cfg, a.run_kind, a.allow_synthetic)
    if a.no_bag and a.run_kind == 'eval':
        errs.append('eval 회차는 bag 필수 (--no-bag 불가)')
    for w in warns:
        print('[nav_test] 경고:', w)
    if errs:
        print('[nav_test] 실행할 수 없음:')
        for e in errs:
            print('  -', e)
        return 2
    _, prov = judge.thresholds(cfg)
    if prov:
        print('[nav_test] 주의: TBD 기준값을 제안값으로 판정 (provisional):', ', '.join(prov))

    run_id = make_run_id(a.log_dir, a.run_kind, dt.datetime.now())
    run_dir = os.path.join(a.log_dir, run_id)
    bag_path = '' if a.no_bag else os.path.join(a.bag_dir, 'recycle_' + run_id)
    commit, dirty = ('not_checked(dry-run)',) * 2 if a.dry_run else git_info(ROOT)
    rec = run_record(cfg, a, run_id, bag_path, commit, dirty)
    rec['warnings'] = warns
    if a.dry_run:
        print(f'[nav_test] dry-run  run_id={run_id}\n  회차 폴더: {run_dir}\n  bag: {bag_path or "(없음)"}')
        if not a.no_bag:
            print('  bag 명령:', ' '.join(bag_command(cfg, bag_path, os.path.join(run_dir, 'bag_qos.yaml'))))
        print('  기대 결과:', rec['expected'])
        print('  지도:', json.dumps(rec['map'], ensure_ascii=False))
        return 0

    os.makedirs(run_dir, exist_ok=False)
    write_yaml(os.path.join(run_dir, 'run.yaml'), rec)
    print(f'[nav_test] run_id={run_id}  회차 폴더 {run_dir}')
    rc = run_ros(cfg, a, run_dir, rec, bag_path)

    rec['t_end'] = dt.datetime.now().astimezone().isoformat(timespec='seconds')
    recs = judge.read_jsonl(os.path.join(run_dir, 'timeseries.jsonl'))
    if not any(r.get('k') == 'event' and r.get('name') == 'goal_sent' for r in recs):
        rec['outcome'] = rec['label'] = rec['auto_label'] = 'not_started'
        print('[nav_test] 목표를 보내지 않음 → not_started (시험 회차로 세지 않음)')
    else:
        if rec['run_end_reason'] in ('abort', 'estop', 'ctrl_c', 'sigterm'):
            rec['outcome'] = 'aborted'            # 체크리스트로 확정해도 aborted 로 남는다
        try:
            res = judge.judge(recs, cfg)
            with open(os.path.join(run_dir, 'judge.json'), 'w', encoding='utf-8') as f:
                json.dump(res, f, ensure_ascii=False, indent=2)
            rec['auto_label'] = res['label']
            rec['measurements'] = {
                'stop_scan_distance_m': res['phases']['stop'].get('scan_distance_m'),
                'min_scan_clearance_m': res['phases']['no_collision'].get('scan_min_m'),
                'phase_times_s': {k: v['t'] for k, v in res['phases'].items()},
            }
            print(judge.format_result(res))
            try:
                print('[nav_test] 그림:', judge.plot_run(recs, cfg, res, os.path.join(run_dir, 'nav_obstacle.png')))
            except ImportError:
                print('[nav_test] matplotlib 없음 — 나중에 judge.py --run <폴더> --plot')
        except (ValueError, KeyError) as e:
            rec['auto_label'] = 'unjudged'
            rec['notes'] = (rec['notes'] + f' | 자동 판정 못 함: {e}').strip(' |')
            print('[nav_test] 자동 판정 못 함:', e)
        print('\n[nav_test] 최종 판정: run.yaml 의 checklist (항목별 ok · 시각 · 영상 시각) 와 video 를 채운 뒤\n'
              f'  python3 tools/nav_test/judge.py --run {run_dir} --finalize')
    write_yaml(os.path.join(run_dir, 'run.yaml'), rec)
    print(f'[nav_test] 기록: {run_dir}  bag: {bag_path or "(없음)"}')
    if rec['checks'].get('cancel_confirmed') is False:
        loud('목표 취소를 확인하지 못한 채 끝남')
        return 4
    return rc


if __name__ == '__main__':
    sys.exit(main())

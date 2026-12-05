"""run_nav_obstacle.py 의 ROS 없는 부분 검사 (설정·지도·DOMAIN·AMCL·속도 상한·회차 ID·bag 명령).

  python3 -m pytest -q tools/nav_test
"""
import datetime as dt
import math
import os
import sys

import pytest
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import judge  # noqa: E402
import run_nav_obstacle as rn  # noqa: E402
from test_judge import cfg as filled_cfg  # noqa: E402


def raw_cfg():
    with open(os.path.join(HERE, 'nav_obstacle.yaml'), encoding='utf-8') as f:
        return yaml.safe_load(f)


def slam_map(tmp_path):
    m = tmp_path / 'arena.yaml'
    m.write_text('image: arena.pgm\nresolution: 0.05\norigin: [0, 0, 0]\n')
    return {'yaml_path': str(m), 'source': 'slam'}


@pytest.fixture(autouse=True)
def domain_11(monkeypatch):
    monkeypatch.setenv('ROS_DOMAIN_ID', '11')


def test_shipped_config_refuses_until_filled():
    errs, _ = rn.validate(raw_cfg(), 'practice')
    assert any('start_pose' in e for e in errs) and any('goal_pose' in e for e in errs)
    assert any('obstacle.center' in e for e in errs)
    # 실물 SLAM 지도는 저장소에 있음 (ros2/control/recycle_navigation/config/real/map, 2026-12-02) → 지도 오류는 없어야 함
    assert not any('SLAM' in e for e in errs)


def test_real_requires_slam_map_even_for_practice(tmp_path):
    c = filled_cfg()
    assert c['env'] == 'real'
    c['map'] = {'yaml_path': '', 'source': 'TBD'}  # 지도를 안 적은 경우
    errs, _ = rn.validate(c, 'practice')
    assert any('SLAM' in e for e in errs)
    errs, warns = rn.validate(c, 'practice', allow_synthetic=True)          # 연습만 넘길 수 있음 (경고)
    assert errs == [] and any('SLAM 지도 아님' in w for w in warns)
    errs, _ = rn.validate(c, 'eval', allow_synthetic=True)
    assert any('eval' in e for e in errs)
    c['map'] = slam_map(tmp_path)
    assert rn.validate(c, 'eval') == ([], [])


def test_domain_warning(tmp_path, monkeypatch):
    c = filled_cfg()
    c['map'] = slam_map(tmp_path)
    monkeypatch.setenv('ROS_DOMAIN_ID', '99')
    errs, warns = rn.validate(c, 'practice')
    assert errs == [] and any('ROS_DOMAIN_ID=99' in w for w in warns)


def amcl(x=0.0, y=0.0, yaw=0.0, s=0.05, syaw=0.05, stamp=100.0):
    return {'x': x, 'y': y, 'yaw': yaw, 'sx': s, 'sy': s, 'syaw': syaw, 'stamp': stamp}


def test_amcl_precondition():
    c = filled_cfg()
    th, _ = judge.thresholds(c)
    assert rn.check_amcl(amcl(), 101.0, c, th) == []
    assert rn.check_amcl(None, 101.0, c, th)
    assert any('출발 자세' in e for e in rn.check_amcl(amcl(x=0.5), 101.0, c, th))
    assert any('방향 차' in e for e in rn.check_amcl(amcl(yaw=1.0), 101.0, c, th))
    assert any('위치 표준편차' in e for e in rn.check_amcl(amcl(s=0.4), 101.0, c, th))
    assert any('방향 표준편차' in e for e in rn.check_amcl(amcl(syaw=0.5), 101.0, c, th))
    assert any('s 전' in e for e in rn.check_amcl(amcl(stamp=0.0), 500.0, c, th))
    c['start_pose']['yaw'] = 'TBD'                                   # yaw TBD 면 방향은 검사 안 함
    assert rn.check_amcl(amcl(yaw=math.pi), 101.0, c, th) == []


def test_speed_cap():
    assert rn.check_speed(0.15, 0.15, 0.15) == []
    assert rn.check_speed(0.15, None, 0.15) == []                     # Gate 를 못 읽으면 기록만
    assert any('vx_max' in e for e in rn.check_speed(0.26, 0.15, 0.15))
    assert any('Gate' in e for e in rn.check_speed(0.10, 0.20, 0.15))
    assert any('읽지 못함' in e for e in rn.check_speed(None, 0.15, 0.15))


def test_run_id_follows_architecture_format(tmp_path):
    now = dt.datetime(2026, 12, 5, 14, 15, 3)
    rid = rn.make_run_id(str(tmp_path), 'eval', now)
    assert rid == '20261205-141503-eval-1'
    (tmp_path / rid).mkdir()
    assert rn.make_run_id(str(tmp_path), 'eval', now) == '20261205-141503-eval-2'


def test_bag_command_records_every_stage(tmp_path):
    cmd = rn.bag_command(filled_cfg(), '/b', str(tmp_path / 'q.yaml'))
    for t in ['/cmd_vel_nav', '/cmd_vel_smoothed', '/cmd_vel', '/safety/cmd_vel_out', '/plan', '/local_costmap/costmap',
              '/scan', '/amcl_pose', '/odom', '/safety/events', '/collision_monitor_state', '/nav_test/event']:
        assert t in cmd
    assert cmd[cmd.index('--actions') + 1] == '/navigate_to_pose'
    q = yaml.safe_load(open(rn.bag_qos_file(str(tmp_path))))
    assert q['/nav_test/event']['durability'] == 'transient_local'


def test_run_record_has_checklist_and_video_slot():
    class A:
        run_kind, operator, estop_holder, photo, notes, allow_synthetic = 'eval', 'a', 'b', '', '', False
    rec = rn.run_record(filled_cfg('stop_resume'), A, 'id', '/bag', 'c', 'clean')
    assert rec['video'] == '' and rec['outcome'] == ''
    assert rec['checklist']['stop']['required'] and not rec['checklist']['detour']['required']

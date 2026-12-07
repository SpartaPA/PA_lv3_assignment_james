#!/usr/bin/env python3
"""시나리오(JSON) → 3 Master (mission_master · control_master · perception_master) 시뮬레이션용 파라미터 yaml.

수거함 중심 b 와 로봇 방향 θ 가 주어지면, 로봇 왼쪽 drop_offset 에 수거함이 오도록
로봇 위치 = b − drop_offset·(−sinθ, cosθ) 를 bin_pose 로 쓴다 (manipulation.yaml place.drop 이 왼쪽 옆).

  python3 sim/make_mission_params.py sim/scenarios/basic.json > mission_sim.yaml
"""
import json
import math
import os
import sys


def bin_pose(xy, yaw, offset):
    return [xy[0] + offset * math.sin(yaw), xy[1] - offset * math.cos(yaw), yaw]


# 수거함 놓기 (manipulation.yaml place.bin = 로봇 왼쪽 0.30 m, 수평). 동쪽 벽 앞 수거함 → 로봇은 남쪽을 보고 서서
# 왼쪽(동쪽)에 수거함. 0.30 이면 운반 footprint 왼쪽 끝(0.22)이 수거함 서쪽 면(bx−0.098) 과 겹쳐 BIN_SIDE 만큼 더 뺀다
# (놓는 점은 수거함 중심에서 서쪽 BIN_SIDE−0.30 = 6 cm, 안쪽 반 깊이 0.095 안).
BIN_SIDE = 0.36
# Nav2 목표 (bin_approach_pose): 놓기 자세에서 진행 방향 뒤로 BIN_APPROACH_BACK. Nav2 도착 허용 오차가 0.25 m 라
# 마지막은 AMCL 재보정 → odom 직선 (bin_path_method nav2_approach). 종이팩 수거함 (y 1.5) 뒤 북벽(1.955) 까지
# 차체 뒤 0.205 m 가 들어가야 해 0.20 m 로 둔다.
BIN_APPROACH_BACK = 0.20


def speed_lines():
    """주행 속도: ros2/platform/recycle_bringup/config/drive_speed.yaml (Gate·Nav2 와 같은 파일) → control_master 파라미터."""
    root = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'ros2', 'platform', 'recycle_bringup')
    sys.path.insert(0, os.path.join(root, 'launch'))
    import drive_speed
    s = drive_speed.load(os.path.join(root, 'config', 'drive_speed.yaml'))
    return ['    max_linear_mps: %.3f   # drive_speed.precise_linear' % s['precise_linear'],
            '    max_angular_rps: %.3f  # drive_speed.precise_angular' % s['precise_angular'],
            '    carry_speed_scale: %.3f  # drive_speed.carry_scale' % s['carry_scale'],
            '    carry_angular_accel_rps2: %.3f  # drive_speed.carry_angular_accel' % s['carry_angular_accel'],
            '    nav_angular_accel_rps2: %.3f  # drive_speed.nav_angular_accel (운반 뒤 Nav2 az_max 복원)' % s['nav_angular_accel'],
            '    carry_linear_accel_mps2: %.3f  # drive_speed.carry_linear_accel' % s['carry_linear_accel'],
            '    nav_linear_accel_mps2: %.3f  # drive_speed.max_linear_accel (운반 뒤 Nav2 ax_max 복원)' % s['max_linear_accel']]


def project3(sc, use_vlm, path):
    """발제 경기장 (12-03 닫힌 미로, 바닥 물품): search 모드 (스캔 → VLM 대상 선택 → 집기 → 수거함).
    클래스 파지 설정은 회차 JSON 의 그 종류 자세 (세움·누움) 로 고른다 — 미션은 자세를 인식하지 않으므로
    (클래스당 설정 하나) 시뮬레이션 설정 단계에서 맞춘다. 한 회차에 같은 종류가 두 자세로 있으면 누움을 쓴다."""
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import p3_assets
    a = p3_assets.arena()
    x0, y0, x1, y1 = a['inner']  # 외벽 선 (반사 필터 경기장 다각형)
    poses = {}
    if sc.get('round'):
        for it in p3_assets.round_items(sc['round']):
            if poses.get(it['class']) != 'lying':
                poses[it['class']] = it['pose']
    lines = ['# sim/make_mission_params.py 가 생성 (%s, 발제 에셋 좌표). 직접 고치지 말 것.' % path,
             'mission_master:', '  ros__parameters:', '    map_frame: map',
             '    bin_frame: map', '    max_cycles: 9',
             '    bin_path_method: nav2_approach   # Nav2 (허용 오차 0.25 m) 로 수거함 앞 → AMCL 재보정 → odom 직선']
    for b in a['bins']:
        cls = b['class']
        pose = poses.get(cls, 'lying')
        g = p3_assets.floor_grasp(cls, pose)
        bx, by = b['xy']
        if bx > a['size'][0] / 2:  # 동쪽 벽 앞: 남쪽을 보고 수거함이 왼쪽
            yaw, place, approach = -math.pi / 2, (bx - BIN_SIDE, by), (bx - BIN_SIDE, by + BIN_APPROACH_BACK)
        else:  # 서쪽 벽 앞: 북쪽을 보고 수거함이 왼쪽
            yaw, place, approach = math.pi / 2, (bx + BIN_SIDE, by), (bx + BIN_SIDE, by - BIN_APPROACH_BACK)
        lines += ['    %s:   # 회차 자세: %s' % (cls, pose),
                  '      bin_pose: [%.4f, %.4f, %.4f]   # 수거함 %s 을 로봇 왼쪽에 (place.bin)' % (*place, yaw, b['name']),
                  '      bin_approach_pose: [%.4f, %.4f, %.4f]   # Nav2 목표 (마지막은 odom 직선)' % (*approach, yaw),
                  '      place_pose: bin',
                  '      grasp_cell: [%.3f, %.3f]' % g['grasp_cell'],
                  '      grasp_height_m: %.4f' % g['grasp_height_m'],
                  '      approach_pitch_deg: %.1f' % g['approach_pitch_deg'],
                  '      grasp_width_m: %.4f' % g['grasp_width_m'],
                  '      grasp_inward_m: %.3f' % g['grasp_inward_m'],
                  '      object_length_m: %.3f' % g['object_length_m']]
    # control_master 구역 (주행·Nav2·속도, 3 Master 분리 뒤 mission_manager 에서 옮김)
    lines += ['control_master:', '  ros__parameters:', '    use_nav2: true', '    map_frame: map',
              # Isaac: 팔이 바닥 물품으로 내려갈 때 반작용으로 차체가 흔들려 odom 각속도가 0.021 rad/s 까지 나와
              # 인터록(0.02) 으로 Pick 이 실패했다 (12-07, 바퀴 명령 0). 시뮬레이션만 여유를 둔다 (실물은 mission.yaml 0.02)
              '    interlock_angular_rps: 0.05   # Isaac 팔 반작용 흔들림 (실물 0.02)',
              '    interlock_linear_mps: 0.02    # (실물 0.01)'] + speed_lines()
    # perception_master 구역 (관측·VLM 키, 3 Master 분리 뒤 mission_manager 에서 옮김)
    lines += ['perception_master:', '  ros__parameters:', '    map_frame: map',
              '    use_vlm: %s' % ('true' if use_vlm else 'false'),
              # VLM 대상 선택 (Nav 전). VLM 노드 없이 (--no-vlm) 켜면 매번 보류(vlm_error) 로 끝난다.
              # 반사 필터 다각형: mission.yaml 은 실물 SLAM 지도 기준이라 Isaac 은 에셋 경기장 외벽 선으로 덮어쓴다.
              '    vlm_select:', '      enabled: %s' % ('true' if use_vlm else 'false'),
              '      arena:', '        polygon: [%.3f, %.3f, %.3f, %.3f, %.3f, %.3f, %.3f, %.3f]   # 외벽 선 %.3f × %.3f m'
              % (x0, y0, x1, y0, x1, y1, x0, y1, x1 - x0, y1 - y0)]
    print('\n'.join(lines))


def main(path, use_vlm=True):
    sc = json.load(open(path))
    if sc.get('world') == 'project3':
        return project3(sc, use_vlm, path)
    sx, sy, syaw = sc['robot_start']
    if abs(sx) > 1e-9 or abs(sy) > 1e-9 or abs(syaw) > 1e-9:
        sys.exit('robot_start 는 (0,0,0) 이어야 한다 (odom = world 가정)')
    offset = sc.get('drop_offset_m', 0.26)
    lines = ['# sim/make_mission_params.py 가 생성 (%s). 직접 고치지 말 것.' % path,
             'mission_master:', '  ros__parameters:',
             '    max_cycles: %d' % (len(sc['objects']) * 3)]
    for b in sc['bins']:
        p = bin_pose(b['xy'], b['robot_yaw'], offset)
        lines += ['    %s:' % b['class'], '      bin_pose: [%.4f, %.4f, %.4f]' % tuple(p)]
    lines += ['control_master:', '  ros__parameters:'] + speed_lines()
    lines += ['perception_master:', '  ros__parameters:',
              '    use_vlm: %s' % ('true' if use_vlm else 'false'),
              # 단순 도형 시나리오: VLM 이 캔·페트·종이팩으로 알아보지 못하고 map 도 없다 → VLM 대상 선택·반사 필터 끔
              # (평가 회차 run_kind=eval 이면 mission 이 그래도 켠다)
              '    vlm_select:', '      enabled: false', '      arena:', '        enabled: false']
    print('\n'.join(lines))


if __name__ == '__main__':
    main(sys.argv[1], use_vlm='--no-vlm' not in sys.argv[2:])

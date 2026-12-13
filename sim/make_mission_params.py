#!/usr/bin/env python3
"""시나리오(JSON) → 3 Master (mission_master · control_master · perception_master) 시뮬레이션용 파라미터 yaml.

수거함 중심 b 와 로봇 방향 θ 가 주어지면, 로봇 왼쪽 drop_offset 에 수거함이 오도록
로봇 위치 = b − drop_offset·(−sinθ, cosθ) 를 bin_pose 로 쓴다 (manipulation.yaml place.drop 이 왼쪽 옆).

  python3 sim/make_mission_params.py sim/scenarios/basic.json > mission_sim.yaml
  python3 sim/make_mission_params.py sim/scenarios/p3_round001.json --act   # sim/run.sh --act (ACT 집기, 발제 경기장만)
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

# --act (ACT 집기, Isaac 전용 값): 물체 중심을 차체 정면 joint1 축에서 ACT_R 에 세운다.
# 12-07 Isaac 실측 (sim/act_data/collect.py 거리 시험, sim/act_data/README.md "거리 기준"): 앞면 → 물체 중심 8 cm 미만은
# 시작 자세 손목 카메라에 안 보이고, 8~11 cm 에서 시연 성공 60~75 %, 누운 물체는 10~11 cm 에만 배치됨 → 10.5 cm.
# 앞면 = joint1 앞 0.169 m (실측) → r = 0.169 + 0.105 ≈ 0.275 m. joint1 은 base_footprint x -0.094 (TF 실측, URDF -0.092)
ACT_R = 0.275
ACT_JOINT1_X = -0.094
ACT_CELL = (round(ACT_JOINT1_X + ACT_R, 3), 0.0)   # (0.181, 0.0)
ACT_ALIGN_TOL = 0.01  # m. ACT 시연 거리 폭 ±1 cm (collect.py --r-range 0.265,0.285)
# s. 방향마다 머무는 시간. 실물 mission_real_papimon.yaml 10.0. Isaac Lens-0 탐지는 1 장 약 2.5 s × 종류 3 = 종류마다 7.6 s 에
# 한 번 (12-08 실측) → 종류마다 2 장 (object_map confirm_observations 2) 이 한 방향에서 모이게 16 s
ACT_SEARCH_DWELL = 16.0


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


def project3(sc, use_vlm, path, act=False):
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
    lines = ['# sim/make_mission_params.py 가 생성 (%s, 발제 에셋 좌표%s). 직접 고치지 말 것.' % (path, ', --act' if act else ''),
             'mission_master:', '  ros__parameters:', '    map_frame: map',
             '    bin_frame: map', '    max_cycles: 9',
             '    bin_path_method: nav2_approach   # Nav2 (허용 오차 0.25 m) 로 수거함 앞 → AMCL 재보정 → odom 직선']
    if act:
        # ACT 가 집으므로 팔 IK 로 집는 자리 검사는 끈다 (실물 ACT·수동 집기와 같음, mission_real_manual.yaml).
        # 정면 cell 은 위에서 집는 IK 로는 닿지 않는다 (수직은 joint1 에서 0.22 m 까지, demo_core.py)
        lines += ['    check_grasp_ik: false   # --act: ACT 가 집음 (mission_real_manual.yaml 과 같음)']
        # 탐지가 Lens-0 (act_pick_server detect, 종류 셋을 번갈아) 라 느리다 → 실물 ACT 값 (mission_real_papimon.yaml)
        lines += ['    search_dwell_s: %.1f   # --act: Lens-0 탐지 종류마다 2 장 (Isaac 실측, 실물 papimon 10.0)'
                  % ACT_SEARCH_DWELL,
                  '    search_arm_only: true   # --act: 탐색 중 차체 이동 없이 손목 카메라로 관측',
                  '    local_search:',
                  '      enabled: false   # --act: 물체 앞에서 ACT 집기가 Lens-0 로 다시 찾는다 (mission_real_papimon.yaml)']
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
                  ('      grasp_cell: [%.3f, %.3f]   # --act: Isaac 전용, 정면 joint1 에서 %.3f m (ACT 시연 거리)'
                   % (*ACT_CELL, ACT_R) if act else '      grasp_cell: [%.3f, %.3f]' % g['grasp_cell']),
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
    if act:
        lines += [
            # 차체 정렬: ALIGN_BASE 는 position_tolerance_m 안에 오면 멈추고, 물체-cell 오차가 final_tolerance_m 를 넘으면
            # 실패 (pick_server.cpp). 둘 다 ACT 시연 거리 폭으로 (mission.yaml 0.02 · 0.03)
            '    position_tolerance_m: %.3f   # --act: ACT 시연 거리 ±1 cm (mission.yaml 0.02)' % ACT_ALIGN_TOL,
            '    final_tolerance_m: %.3f      # --act: (mission.yaml 0.03)' % ACT_ALIGN_TOL,
            # arm_task_server 가 쥐여 주기(ACT)를 manual_grasp.timeout_s(300 s) 까지 기다린다 → 그보다 길게
            # (mission_real_manual.yaml 과 같은 값. 시뮬레이션은 Lens-0 를 집을 때 띄워 실물보다 오래 걸림)
            '    arm_task_timeout_s: 330.0   # --act: manual_grasp.timeout_s 300 s 보다 길게']
    # perception_master 구역 (관측·VLM 키, 3 Master 분리 뒤 mission_manager 에서 옮김)
    lines += ['perception_master:', '  ros__parameters:', '    map_frame: map']
    if act:
        # 실물 ACT 경로 (mission_real_manual.yaml + mission_real_papimon.yaml) 의 인식 값: VLM 은 Lens-0 뿐이라 Ollama VLM
        # 확인·선택 끔 (선택은 규칙), Lens-0 탐지 (1 장 수 초) 에 맞춘 관측 장 수·시간·물체 지도 확정 값
        use_vlm = False
        lines += ['    # --act: 실물 ACT 경로 값 (mission_real_manual.yaml · mission_real_papimon.yaml). Isaac 전용 생성',
                  '    min_observations: 1',
                  '    reobserve_frames: 3',
                  # 실물 papimon 10.0 (대상 종류만 탐지하는 develop 탐지기 기준). 이 브랜치 탐지기는 세 종류를 번갈아 대상 종류가
                  # 약 7.6 s 마다 → Isaac 에서 10 s (시뮬레이션 시간) 로는 6 번 중 5 번 2/3 장에서 끊김 (12-08) → 30
                  '    reobserve_timeout_s: 30.0   # Isaac Lens-0 대상 종류 3 장 (실물 papimon 10.0)',
                  '    max_position_std_m: 0.03',
                  '    verify_frames: 3',
                  '    verify_timeout_s: 20.0',
                  '    object_map:',
                  '      confirm_std_m: 0.05        # Lens-0 상자 아래 + 바닥 투영이라 깊이보다 흔들림 (papimon)',
                  '      confirm_observations: 2',
                  '      remove_radius_m: 0.15']
    lines += ['    use_vlm: %s' % ('true' if use_vlm else 'false'),
              # VLM 대상 선택 (Nav 전). VLM 노드 없이 (--no-vlm) 켜면 매번 보류(vlm_error) 로 끝난다.
              # 반사 필터 다각형: mission.yaml 은 실물 SLAM 지도 기준이라 Isaac 은 에셋 경기장 외벽 선으로 덮어쓴다.
              '    vlm_select:', '      enabled: %s' % ('true' if use_vlm else 'false'),
              '      arena:', '        polygon: [%.3f, %.3f, %.3f, %.3f, %.3f, %.3f, %.3f, %.3f]   # 외벽 선 %.3f × %.3f m'
              % (x0, y0, x1, y0, x1, y1, x0, y1, x1 - x0, y1 - y0)]
    print('\n'.join(lines))


def main(path, use_vlm=True, act=False):
    sc = json.load(open(path))
    if sc.get('world') == 'project3':
        return project3(sc, use_vlm, path, act)
    if act:
        sys.exit('--act 는 발제 경기장 시나리오 (world project3) 만')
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
    main(sys.argv[1], use_vlm='--no-vlm' not in sys.argv[2:], act='--act' in sys.argv[2:])

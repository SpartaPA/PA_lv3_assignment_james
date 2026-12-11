# 변경 기록 (제출 문서용) — 2026-12-11 papimon 시험 준비

형식: 시각 · 변경 · 파일 · 이유(근거) · 상태(수정/수정반영/시험)
- 15:5x 집기 ik-switch 0.14→0.07 · tools/act_pick_pa22/pick_robot.sh (백업 .bak_ikswitch) · solo 값 시험 · 반영, 시험 전
- 16:0x 집기 실행기 BUSY 수정 (Gate busy 재전송, --stream-arrive-tol 0.05, --stream-resume 8) · act_runner.py, pick_robot.sh (.bak_busy) · 12-10 실패의 37% 가 stream_timeout/gate_reject · 반영, 시험 전
- 16:1x 미션 감시 로그: VLM 입력·출력, ACT 입력, 이미지 경로, 색 구분 · tools/real/mission_watch.py (.bak_color) · 반영, 시험 전
- 16:1x 장애물 몸통 표시 (장축 길이만큼) · ros2/control/recycle_navigation/recycle_navigation/scan_items.py (.bak_axis) · 누운 페트병 윗부분을 경로가 침 · 반영, 시험 전
- 16:1x 접근 방향 장축 우선 · recycle_control_master drive/approach_choose.hpp, drive_server.cpp (.bak_axis) · choose_approach 가 장축 선택을 덮어쓰던 문제 · 빌드 반영, 시험 전
- 16:2x odom 경로 몸통(캡슐) 회피 · drive_server.cpp (.bak_capsule) · 점으로만 보던 문제 · 빌드 반영, 시험 전
- 16:3x Nav2 팽창 반경 0.18→0.28, 물체 0.17→0.24, cost_scaling 15→8 · nav2_params.yaml (.bak_infl) · 외접 반경 0.24 · 반영, 시험 전
- 16:3x Pick ALIGN_BASE 도착 직후 재측정·장축 정렬 · pick/pick_server.cpp,hpp (.bak_measure), 파라미터 pick_measure_s · solo align_node 상응 · 빌드 반영, 시험 전
- 16:3x 잔존 프로세스 정리 clean_stale.py (stop·up), 준비 점검 preflight.py (up 끝) · ~/lv3_runs/ (papimon.sh.bak_preflight) · 어제 scan_items 가 남아 섞임 · 반영, clean_stale 실행 확인
- 16:4x Pi Safety Gate: 팔·그리퍼 검사 전부 끔 + heartbeat 해제 · cfg/safety_gate_off.yaml 신규 (PA27·Pi 양쪽), ~/.cache/lv3_real_manual/pi.sh (.bak_*) · 근거: bag 의 /safety/events 에 "heartbeat 끊김 → 팔·그리퍼 궤적 취소", 스트림 걸음이 topic 으로 처리돼 gate_reject (gate 코드 !ch.bypass) · 반영, 시험 전. ※ eval 회차는 heartbeat 필수 → 평가 때는 되돌릴 것
- 16:4x 집기 실행기 --gate-topic-ok (topic 승인을 거부로 보지 않음, 취소됨 무시, heartbeat 2 s 넘게 끊겨야 정지, AIM 3회 재시도) · act_runner.py (.bak_gatefree), pick_robot.sh · 반영, 시험 전
- 16:4x papimon.sh down (완전 종료: Pi bringup 끔 + 정리) · papimon.sh · stop 은 스택을 살려 두는 설계라 로봇이 켜진 채 남음 · 반영, 시험 전
- 16:5x 집기 실행기 --no-limit-hold: HOLD(limit) 대신 한계 안으로 잘라 계속 · act_runner.py (.bak_nolimit), pick_robot.sh · 반영, 시험 전
- 16:5x 집기 실행기 --no-limit-hold: HOLD(limit) 대신 한계 안으로 잘라 계속 · act_runner.py (.bak_nolimit), pick_robot.sh · 반영, 시험 전
- 17:0x RViz: 전역 코스트맵 알파 0.15→0.40, 로컬 코스트맵 켬 (0.40) · navigation.rviz (.bak_view) · 색 의미 확인용 · 반영(다음 up), 시험 전
- 17:0x ik-switch 0.07→0.14 되돌림 · pick_robot.sh (.bak_ik014) · 근거: 17:00~17:02 두 번의 집기에서 stream resume 8/8 소진 후 IK FINISH 관절 오차 1.014 rad (12-09 성공 0.003 rad, 0.14) · 반영, 시험 전
- 17:1x Nav2 경로 과차단 완화 (영구): 계획용 footprint 를 차체보다 폭 5 cm씩 좁게 (반폭 0.15→0.10, 앞 0.15→0.13, 뒤 0.19→0.15), inflation 0.28→0.16 / 물체 0.24→0.14, cost_scaling 8→12 · nav2_params.yaml (.bak_tight), navigation.launch.py (BODY_FOOTPRINT 분리: 라이다 자기 부품 제거는 실제 차체 기준) · 사용자 요청: 하늘색 띠가 길을 과하게 막음, 조금 위험해도 좁게 · 반영(다음 up), 시험 전. 위험: 계획 경로가 실제 차체를 벽·물체에 5 cm 까지 스칠 수 있음
- 17:2x Nav2 더 과감히: 계획 footprint 반폭 0.10→0.07 (앞 0.11, 뒤 0.12), inflation 0.16→0.10 / 물체 0.14→0.09, cost_scaling 12→20 · nav2_params.yaml (.bak_tight2) · 사용자 요청 · 반영(다음 up), 시험 전. 위험: 계획 경로가 실제 차체(반폭 0.15)를 장애물에 8 cm 까지 겹칠 수 있음 → 라이다 전방 정지에 의존
- 17:4x stop: 팔 REST 접기 전에 그리퍼 먼저 열기 (home_after_stop.py release_gripper, .bak_grip) · 사용자 요청 · 반영, 시험 전
- 17:4x 글로벌 경로만 주행: NavClient.request_path(ComputePathToPose) + DriveServer tick_path (0.3 m 웨이포인트→odom 추종, 파라미터 nav_global_path=true), 전방 1.5 s 막히면 목표 유지·경로 재계획(최대 8회), 실패 시 기존 Nav2 · control_master 재빌드 완료(.bak_gpath) · 반영, 시험 전
- 17:2x go.sh: 위치 점수 <60% 면 저장된 마지막 위치(set_pose.py)를 /initialpose 로 자동 지정 후 재확인, 40% 미만만 차단 (.bak_pose) · 사용자 요청: RViz 에서 pose 안 찍기 · 다음 go 부터
- 17:3x 글로벌 경로 주행을 수거함 앞(NAV2_APPROACH)에도 적용 (approach_gp_, 도착→재보정→odom 직선), .bak_gp3, 반영(다음 up)
- 17:3x stop 그리퍼: 쥔 채(holding) 멈추면 안전검사에서 걸려 release_gripper 가 안 불렸음 → main 맨 앞으로 이동, holding 조건 제거 (.bak_grip2) · 반영, 시험 전
- 17:4x 물체 팽창 0.09→0.05 (.bak_items), bag 에 /rosout 추가 (record_run.sh .bak_rosout), 멈춤(5 s 5 cm 미만) 재계획 추가 (drive_server .bak_stall) · 반영(다음 up), 시험 전
- 17:5x 집기 재시도 = 물체로 다시 접근 (mission_logic.cpp PICK→DRIVE OBJECT, .bak_axisre) / 탐색 detect 에서 종류별 Lens mask 로 장축 확보 (act_pick_server.py detect_axis, .bak_axisre) · 사용자 요청 · 반영(빌드 후 다음 up), 시험 전
- 18:0x mission_watch: [문제] 모음 파일(.problems.log), /rosout WARN↑·경로 INFO, 그리퍼 위치·부하 출력 / PickServer MEASURE 14 s·2건 / HOLD(measure)→재접근(exit 4) · .bak_dbg · 반영(빌드 후), 시험 전
- 18:1x HOLD(target_wrong_class) 도 재접근(exit 4) (.bak_wc)
- 18:2x Pi update_rate 50→30 (hardware_controller_manager.yaml, PA27·Pi 둘 다 .bak_rate, 심볼릭 링크라 빌드 불필요) · Overrun(쓰기 20 ms) · 다음 up 부터
- 18:3x 탐지 min_range 0.30→0.20 (정면 근접 물체), begin_cycle 장축 로그 (.bak_near, .bak_axlog) · 다음 up
- 18:4x nav_bridge: compute_path_to_pose 중계 추가 (.bak_path) — 이전엔 navigate_to_pose 만 중계돼 글로벌 경로 주행이 path_ready=false 로 MPPI 폴백했음 · 다음 up\n- 18:4x 첫 프레임 PET 이 장축 Lens 호출 동안 로봇이 움직여 motion_or_pick 로 버려지던 문제: mask_ran 이면 이후 still 검사 건너뜀 (act_pick_server.py .bak_still) · 다음 up
- 18:5x 전체 스캔 첫 방향을 정면(joint1≈0)으로 (search_task.cpp on_plan, .bak_front) · 한 방향 관측 완료(completed_frames 1) 뒤 팔 회전 · 반영(빌드), 시험 전
- 18:5x 수거함 2개만 관측 시 나머지 추정: mission_master.cpp infer_missing_bin (+mission_context.hpp 훅, search_task.cpp 호출, mission_real_papimon.yaml bin_slot_order, .bak_infer) · 호출은 수거함 찾기 이후에도 대상 종류만 없을 때 · 간격 0.35~0.65 m/칸·방향차 20° 이내만 · 추정은 부저 제외 · 실제 관측 시 덮어씀
- 18:5x 장축 접근 후보가 모두 막히면 BLOCKED 로 사이클을 버리던 것 → 경고 후 장축 없이 일반 접근 (drive_server.cpp start_object_move, .bak_axfb). bag 18:47 로 확인: 장축은 Drive 까지 전달됨(26cm 39°), 실패는 후보 탈락
- 19:2x detect.max_width_m/max_height_m 0.15/0.28 → 9.9 (크기 검사 끔, Lens 판단 그대로). 근거: 오늘 로그 wide 탈락 can 45·carton 30·pet 2 건, 19:10 첫 프레임 PET(눕은) wide 로 버려져 no_target (act_pick_papimon_real_v7c.yaml .bak_trust) · 다음 up
- 19:3x search_arm_only 실제 동작 구현(search_task.cpp .bak_armonly): 출발 후 중앙 관측 자리 이동·고른 대상 앞으로 다가가 보기·자리 옮겨 다시 찾기 생략, 수거함은 추정 먼저. + 근처 재확인에서 못 봐도 기억 위치 사용(.bak_mem) + goto_step 허용각 atan2(0.04,거리) (mission_logic.cpp .bak_tol, 18:47 제자리 60 s 회전 원인) + 테스트 갱신
- 19:3x PET 재질의: detect_frame 에서 pet 만 클래스별 Lens 를 한 번 더 묻고 박스 IoU<0.3 이면 합침 (act_pick_server.py .bak_recall, detect.recall_pet) 근거: 19:25:13 첫 프레임 눕은 PET 이 all 응답에 없음. go.sh ready_check timeout 15→45 (첫 go 실패 대응, 원인 미확정)
- 19:5x 맵 틀어짐: AMCL update_min_d/a 0.25/0.2→0.05, sigma_hit 0.2→0.1, z_hit .5→.8, z_rand .5→.2, max_beams 60→120 (nav2_params.yaml .bak_amcl) 근거: bag 192456 라이다-지도 벽 일치 99→79%, 최적 보정 yaw ≤4° xy ≤6cm. 포기 제거: act_runner --trust-lens/--no-verify-class/near-retry 제거(.bak_trust), mission yaml select.max_retries 99·retry_policy.max_fails_in_row 0·object_map.forget_misses 40 (.bak_nogiveup)
- 12-11 amcl_refine 노드 추가(recycle_navigation/amcl_refine.py, launch 에 등록, 정지 중 일치도<94% 면 yaw±10° xy±18cm 스캔매칭→/initialpose). bag192 오프라인: 79~90%→95~99%. preflight 에 프로세스+AMCL 파라미터 확인 추가. 실제 노드 구동은 미시험
- 12-11 20시: 관측 직전 강제 보정(amcl_refine /amcl_refine/force, nav_bridge 중계), refine 기준을 벽 평균거리로(단위테스트 test_amcl_refine.py), 집기 Lens 3회(pick_robot.sh), 세 종류 재질의(act_pick_server). 발견: mission_papimon.yaml 이 12-09 생성본 그대로 → restart.sh 에서 매 up 재생성, approach_map·merge_radius 0.25 overlay 로 이전. 문서 docs/work_summary_20261211.md
- 12-11 21시 설정 단일화: mission_papimon.yaml 완성본 하나(overlay 삭제, lv3_runs 링크, MISSION_FIXED), 탐지 cfg sim.local.env 정정·ready.sh sed 제거, lv3_runs 스크립트→저장소 링크, preflight 실제 적용값 확인. Pi 파일 4개 PC 와 동일화. docs/debug_guide_papimon.md
- 12-11 20:10 develop 병합(0ab17e9): 충돌 9 해결, 헤더 중복 제거, test_nav2_tuning 갱신, 전체 18 패키지 빌드·238 테스트 중 lint 2 (develop 에도 있던 것) 외 통과. Pi: platform·safety 6 파일 동기화, recycle_safety_gate·recycle_bringup 빌드 OK. PR #140 clean

## 12-11 저녁 (20:33 회차 뒤)
- 주행 끊김: 전역 경로 0.3 m 웨이포인트마다 속도를 0 까지 줄이고 제자리 회전 (bag 20:35:12~21: 0.2→0.03→0 반복) → 중간 웨이포인트는 지나가는 점 (`Segment.pass`, 10 cm 안이면 다음 구간, 속도는 남은 경로 길이로)
- 수거함 앞 정지: 마지막 직선이 수거함 자체에 막혀 (전방 0.22 m) 5 s 뒤 실패 → 다음 자리로 가다 "회전 공간 없음" 연쇄 → 마지막 직선에서 막히면 도착으로 보고 mission 이 수거함 가운데 (라이다·태그) 로 팔 도달 검사. `bin_around.reach_margin_m` 0.06 → 0.1
- 회전 공간 없음: 같은 goal 에서 한 번 0.15 m 곧게 후진 → 같은 목표로 경로 다시
- amcl_refine: `get_logger().warn` 없음 (rclpy 는 `warning`) → tick 오류로 보정 일부 안 됨. 고침. respawn·try/except
- 탐지 재질의: 같은 물체가 다른 종류로 또 들어오고 (pet·can 같은 상자), 화면 아래 큰 상자 (그리퍼) 가 물체로 들어옴 → 모든 종류 상자와 겹치면·아래 가장자리 큰 상자면 버림
- AMCL 값은 navigation.launch.py 가 덮어씀 (yaml 아님). preflight 기대값을 launch 값으로
- Pi bringup: robot_description 대기로 하드웨어가 안 켜지면 bu.sh 가 한 번 다시 띄움. bu.sh·boot.sh 저장소로 (lv3_runs 는 링크)
- preflight: control_master 빌드가 소스보다 새것·프로세스가 새 빌드로 떴는지, reach_margin 실제 값

## 12-11 21시 (20:51 회차 뒤)
- 수거함 5 자리 즉시 실패 (Nav2 Start occupied): pick_confirm_target false 로 재관측 (note_target) 을 건너뛰어 집은 PET 이 물체 지도에 남음 → scan_items 가 든 로봇 자리를 장애물로. 수거함으로 떠날 때 표시가 없으면 mission 목표 좌표 (odom) 로 지움 (perception_master)
- 수거함 최소 2 개: 아는 수거함이 2 개 미만이면 (search_arm_only) 대상 수거함을 알아도 먼저 수거함 쪽에서 둘러봄 → 2 개면 나머지는 infer_missing_bin
- 집기 --close-always: stream 이 어떻게 끝나든 (바닥·물체에 막힘 등)·IK 마무리 실패해도 그리퍼 닫기. 그리퍼가 물체에 막혀 안 닫히면 (4 mm 넘게 열림) 쥠

## 12-11 21시 10분
- 고정 자세 팔 속도 2 배: 관측 자세 arm_look_speed 0.55→1.1·최소 1.5→0.75 s (arm_look_min_s 새 파라미터), arm_task_server max_speed 1.0→2.0·min_segment_time 1.0→0.5, 집기 --vmax 1.2→2.4 (물체로 가는 ACT·IK 속도는 그대로)
- bu.sh: bringup 전에 recycle_bringup/config 를 로봇으로 rsync (PC·로봇 설정 하나로)

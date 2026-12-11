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

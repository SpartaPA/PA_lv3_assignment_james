---
name: state-1211-solo-run
description: 12-11 상태 (저녁 갱신: 오른쪽 바퀴 반대·Lens 우선·주행 설정) — 실물은 solo 구조로 전환(lv3.sh 기본=solo), feat/solo-vlm-instruction 에 VLM·VLA·회차 기록, feat/my-integration 통합 브랜치 (다음 세션 시작점)
metadata:
  type: project
---
2026-12-11. 팀 3 Master 는 Pi 에서 Nav2 활성화 실패(부하)로 주행 불가 → 사용자 결정: 실물은 solo(#136·#139, pa05 개인 미션) 구조로.
- **~/lv3.sh** (백업 ~/lv3.sh.bak_team_1211): 기본 = solo. 창: Pi 로봇 구동(robot_up.sh, ssh) → ACT·Lens 서버(호스트 act_pick_server, act_handover 없음) → Nav2·RViz(컨테이너 isaacRosDocker, nav.launch x/y/yaw=START) → 상시 명령 창(명령> 칠 때마다 mission_node 1회). `team` = 예전 흐름. `solo_setup` = 저장소 solo/(SOLO_BRANCH=origin/feat/solo-vlm-instruction) → ~/dockerWorkspace/recycle_solo_ws 복사·컨테이너 빌드 (data/·robot.env 는 안 덮음). 컨테이너는 mDNS 못 찾음 → solo_hosts 가 /etc/hosts 갱신. 호스트엔 Nav2 없음.
- **feat/solo-vlm-instruction** (push, PR 없음): mission_node command(지시, 종류 지정은 1 개 넣으면 끝)·vlm_check(vlm_source server = act_pick_server /recycle/objects 를 vlm_watch.py 로 모아 부재·모호 보류, 1 개면 그 물체 먼저)·회차 기록 data/runs/<ID>/mission.jsonl·act_pick_action.py(/act_pick)·robot_up ROBOT_SCAN_YAW/GRIPPER_REVERSED. 기존 solo 동작은 command 없으면 그대로.
- pa3 robot.env: 도메인 11, pa3rpi.local, SCAN_YAW·GRIPPER_REVERSED 빈 값(Pi 기본, pa3 실제 값 미확인).
- 미검증: 실물 전체, act_pick_server ↔ 컨테이너 액션 실통신, pa3 팔 자세 teach(data/poses.yaml 은 pa05 값 — 운반·넣기 자세 필요).
- **feat/my-integration** (로컬, 사용자 브랜치): develop + Draft #127~#132·#134 merge (6fb999c). push 는 사용자.
- Lens 사진 전체 판정(lens_ask.sh)은 빈 바닥 기둥도 캔으로 봄 → server 방식이 기본.
[[feedback-align-with-brief]] [[state-1210-one-cycle-d435]] [[worktree-layout]]


**12-11 저녁 갱신 (실물 pa3)**
- 주행 실패 근본 원인 = **pa3 오른쪽 바퀴 모터 방향 반대** (회전 명령→뒤로 직진, 전진→제자리 회전, odom 은 명령대로라 AMCL 30°+ 틀어짐).
  IMU·라이다로 확인. 소프트웨어 우회: `right_wheel_reversed` (recycle_hardware OpenCR 오른쪽 명령·엔코더 부호 반전, URDF/launch 인자, 기본 false) — feat/my-integration `bce36a0` push, Pi pull·빌드 완료.
  pa3 만 켬: 노트북 `~/dockerWorkspace/recycle_solo_ws/scripts/robot.env` 의 `ROBOT_LAUNCH_ARGS="right_wheel_reversed:=true"` (robot_up.sh 가 붙임). 확인: 전진 5 cm IMU -0.2°, 회전 odom 92° = IMU 95° = 라이다 96°.
- Pi 설치: ros-lyrical-compressed-depth-image-transport (solo 깊이 compressedDepth). 노트북 설치: python3-opencv (act_pick_server Lens 탐지 cv2). Pi unattended-upgrades 가 dpkg 를 끊음 → 끄기 권장.
- solo 브랜치 추가 커밋: Lens-0 우선(깊이 덩어리는 보정용, 없으면 Lens 위치로 ACT), vlm_watch MIN_SEEN 1 + 지도 밖 탐지 제거, VLM 부재면 재스캔 자리(center_x/y) 한 번, 위치 잃으면 즉시 정지, nav.launch bt_xml, robot_up ROBOT_LAUNCH_ARGS (최신 4a3a34f).
- lv3.sh 기본값: START (-0.34,-0.28,3.19), RESCAN (-1.65,0.05), BIN_APPROACH_DEG 180.0(정수면 파라미터 오류로 즉사), NAV_BT 복구 없는 트리, ESCAPE_TRIES 0, TURN_CLEARANCE 0.0(solo '출발 전 떼기' 끔 — 직접 바퀴 명령이 오른쪽 벽 충돌).
- bins.yaml 사용자 표시 고정값 (지도 왼쪽 벽, 위→아래 캔 0.72·페트 0.35·종이팩 -0.05, x -2.15 태그), pa05 원본은 bins.yaml.pa05_bak.
- 남은 문제: 출발 자리(칸막이 끝·외벽 사이)에서 -x 를 보면 Nav2(후진 없음) 가 90° 돌다 충돌 감시로 멈춤 → 시험으로 START_YAW=1.57(로봇을 시계 방향 90°) 중. 사용자는 출발 방향 고정 원함 → 안 되면 Nav2 제자리 회전 허용(vx_min 음수 등) 으로.
- Lens 가 출발 자리 스캔에서 캔을 자주 못 봄 (부재 보류 반복). ACT 집기(pa3) 아직 한 번도 실행 성공 확인 못 함 (경기장 밖 시험 시 robot_up 꺼져 있었음).
- 시험 주의: 로봇 주변 40 cm 비우기, 들지 않기 (들면 위치 잃음), 전선이 바퀴에 밟히면 회전량 0.65 로 틀어짐.

## 12-11 밤 (19:30~19:45 실물)
- **유령 미션**: 옛 solo_cmd 창이 안 닫혀 있다가 빈 Enter 로 지시 없는 전부-수거 미션이 같이 돎 → 그쪽이 바닥 물체로 Nav2 목표 → 오른쪽 벽, 팔 명령 "이전 arm 궤적 실행 중" 거부. lv3.sh 수정(백업 ~/lv3.sh.bak_1211b): 빈 줄 무시, mission_node 떠 있으면 새 미션 거부, stop 이 옛 명령 창도 닫음.
- 출발 자세는 원래(-x, START_YAW 기본 3.19)로 복귀. 1.57 은 내 오판(막힘 원인은 유령 미션이었음) — 사용자도 원래 자세가 맞다고 함.
- 구조: 캔 absent → 재스캔 자리(-1.65,0.05) 한 번 → 보이면 ACT 집기, 그래도 없으면 보류.
- `RTPS_TRANSPORT_SHM Error open_and_lock_file` · `logging initialized more than once` = 무해 (Fast DDS 공유메모리 포트 점유 → UDP 로 넘어감 / 노드 2 개). 무시.
- 19:43 회차(미션 1 개만): 재스캔 자리 주행 15 초 막힘 → 취소. nav: Path validation failed 반복, collision_monitor approach 반복. 막힌 뒤 위치 보정이 x +0.32 m (AMCL 어긋남), 실제 (-0.19,-0.25) 125°. right_wheel_reversed 는 켜져 있었음. 원인 미확정.
- 지도 확인: 출발 자리(-0.32,-0.40)는 주머니 안 — 앞(-x) 0.37 m 에 내부 벽(x≈-0.69, y -0.26~-0.62), 오른쪽 외벽 x≈0.03, 아래 벽 y≈-0.66, 위(+y)만 열림. 폭 0.72 m 라 inflation 0.45 m 면 주머니 전체가 팽창 영역 → Path validation 실패·기어감. 실물에 그 내부 벽이 있는지 사용자 확인 대기.

## 작업트리 미커밋 (12-11 기준, 건드리지 말 것)
- 메인 폴더 `todo.md` = 사용자 수정(20절 12-04 갱신) 미커밋 → 커밋에 넣지 않음.
- 미추적 `ros2/platform/third_party/angles_repo/` (12-08 angles 의존성 확인 세션이 한도로 끊김, 용도 미확정)·`sim/assets/pano/pa3_center_1209.jpg` → 지우거나 커밋하지 않음, 사용자에게 물을 것.
- 다음 시작점: 출발 주머니(내부 벽 x≈-0.69) 실물 존재 여부 사용자 답 → 있으면 출발 자리/inflation 조정, 없으면 지도 수정. 그 뒤 ACT 집기(pa3)·bag 기록.

## 12-11 밤 원인 추정 (20:00 이후, 실물 미검증)
- 증상: 매 회차 캔 absent → 재스캔 자리 주행 중 우회전해 벽에 박음 → 그 자리 재스캔.
- 근거: 19:43 스캔 사진(data/debug/objects_scan_high_20261211_104334.jpg) joint1 0° 앞이 열림, +60~90° 수거함, 오른쪽 벽 가까움. 사용자: 출발 시 수거함이 차체 **왼쪽**. 태그 2 개로 푼 실제 방향 ≈ 90°(지도 +y), 미션 벽 맞춤은 -170° (약 100° 어긋남, 점수 96 으로 확신).
- 결론(추정): pa3 라이다가 pa05 처럼 90° 돌아 달렸는데 scan_yaw 0 (scan_filter 로그 "yaw 0°"). → robot.env `ROBOT_SCAN_YAW=1.5708`, lv3.sh START_YAW 기본 1.57 (백업 *.bak_1211c). 예전 3.19 는 이 오류의 산물.
- 코드: wt-solo 에서 재스캔 자리 주행 실패 → 층 비우고 1 회 재시도 → 정지·보류 / nav2 inflation 0.45→0.32, scaling 5→8, padding 0.03→0.01, cost_travel 8→3. 컨테이너 빌드·배포 완료, 커밋·push 는 사용자.
- 20:16 회차: scan_yaw 1.5708·START_YAW 1.57 로 방향 91° 맞음, 캔 2 개 → ambiguous 보류. 사용자: 모호 보류 말고 진행, 가까운 것 하나 넣고 끝 → lv3.sh `vlm_hold_ambiguous:=false` (모호 시험만 HOLD_AMBIG=1). 이 회차 스캔이 bins.yaml 의 pet·carton 을 맞바꿔 저장함 (미복구, 사용자 확인 대기).
- 20:43 회차: Lens-0 가 캔을 2 번 봤는데 detect_discarded "motion_or_pick" (Lens 0.9~1.5 s > 스캔 dwell 1 s) → absent → 재스캔 자리 가다 누운 캔 침. 수정(wt-solo, 빌드·배포 완료): mission 파라미터 vlm_scan_dwell 3.0 → arena_scan dwell, costmap 쓰레기 반경 0.045→0.08.
- 20:55 회차: Lens 탐지·접근·맞춤 성공(목표와 0.006 m), ACT 즉사 "mat1 1x9 and 7x512". 원인: ~/act_pick_env/env.bash 가 ACT_CKPT 를 옛 모델(env 7)로 덮음 → lv3.sh act_server 가 source 뒤 ACT_CKPT 복원 (백업 ~/lv3.sh.bak_1211d). real_v6 은 9 차원 입력으로 추론 OK 확인. ACT 실제 궤적은 아직 미확인.
- 21:25 회차: ACT 끝까지 실행, ACT 는 5 주기 동안 거의 안 움직여 정체(pa22 학습 데이터 recycle_v6_ik_1208 89 에피소드 — 도메인 차이) → IK 마무리(목표 x0.234 z0.07)가 실제 접근, 사용자 기억: 살짝 못 미쳐 닫혀 캔이 밀림. 집는 순간 영상 없음 (solo robot_up 은 bag 녹화 안 함, 집기 중 detect 사진 저장 안 함). 후보: plan_grasp tip_advance(기본 0, 서버가 안 넘김) 0.02 정도 — 미적용, 사용자 승인 대기.
- lv3.sh stop = 미션 INT → Nav2 떠 있으면 mission_node go_home(팔 carry → START 로 Nav2, 90 s) → 끔 (NO_HOME=1 이면 바로). 백업 ~/lv3.sh.bak_1211e. 실주행 미검증.
- 21:40 반영: act_pick_server tip_advance 파라미터(설정 real_v6 0.02, 오프라인 확인 grasp 0.234→0.251 z0.07→0.06) — 메인 폴더 feat/my-integration 미커밋. solo robot_up.sh 에 bag 녹화(record.launch) — 21:37 켜자 Pi overrun·통신 끊김·ros2_control 죽음 → 기본 끔(ROBOT_RECORD=1 로 켬, b1e4155) + lv3.sh stop 이 녹화 종료. 백업 robot_up.sh.bak_1211e.
- 데이터셋 위치 (사용자 지정): ~/Downloads/drive-download-20261210T060508Z-1-001/drive/1_필수/lerobot_recycle_v6_ik_1208.tar (+ model_real_v6_025000/050000.tar, runner_code). 같은 폴더 pretrained_model/ 은 v7_3d 데이터셋 모델 (real_v6 과 다름). 복사하지 말고 참조 (디스크 97%).
- 21:52 회차: tip_advance 0.02(30° 방향) → 바닥 쪽으로 찍고 캔 앞 가장자리 집어 튕김. IK 끝점 = end_effector_link(손끝 끝, link5+0.135), 패드 가운데 ≈ 3 cm 뒤. → ik_finish tip_advance 수평만 + 0.03 (커밋 on feat/my-integration). 부저(배터리 알림)는 펌웨어 업로드 필요라 사용자 취소.
- 22:00 집기 전 팔 동작: 0.8 m 앞 '다시 재기'(arena_scan refine, 팔 3 자세 — scan_low 라 0.8 m 물체가 화면 끝에만 보임) → lv3.sh refine_distance 9.0 으로 끔 (REFINE_DIST=1.0 켬). 남은 필수 동작: align look 자세 → ACT 시작 자세(접힘). 그리퍼: Gate gripper.max_velocity 0.03 이라 2 배 불가 → grip_speed 0.029·최소 0.4 s·settle 0.5 (약 1.3 배).
- 발제: VLA 는 접근·집기·놓기 중 하나 이상, 나머지는 IK·기존 제어 허용 (overview 51·339줄). 지금 ACT 는 5 주기 정체 → IK 가 실제 접근 = VLA 점수 위험.
- 22:20 Search: lv3.sh 지시 회차 scan_poses [scan_high] + scan_sweep_step 45 (SCAN_LOW=1·SCAN_STEP 로 되돌림), solo 4fdbb34. 그리퍼: Gate gripper.max_velocity 0.06·모터 가속 40·ACT grip_speed 0.055 (8ec83a8) — **Pi pull + colcon build recycle_safety_gate recycle_description 필요** (안 하면 Gate 0.03 에 거부). Pi 꺼져 있어 미적용.
- ACT 확인: 21:52 회차 ACT 5 주기 동안 손끝이 위로만 감(z 0.18→0.20, pre-grasp 까지 0.18→0.20 m 로 멀어짐) → ACT 는 접근 못 함, IK 가 전부. pa3 데이터 수집·미세조정 필요. 팀 원본 수집은 pa22 IK 자동 수집(--ik-finish, runner_code_20261208.tar: act_runner.py·prepare_real_v6.py·episodes_to_lerobot_cmd.py·train_real_v6.sh), pa22 는 aim-geom·lock-j1·ik-switch 0.14 사용.
- 22:40 ACT 수집 0단계 착수 (사용자: pa22 와 같은 로봇 구조, 내 로봇 기준 세팅 → 12-12 확인). 수집기 = 저장소 tools/act_pick_pa22 (pick.sh·pickd.py·act_runner.py --ik-finish·place 로 자동 되놓기, Drive runner_code_20261208 과 act_runner·pick.sh 차이 있음, pick_loop.sh·prepare_real_v6.py·episodes_to_lerobot_cmd.py·train_real_v6.sh 는 저장소에 없음 → Drive tar 에서 가져와야). robots/pa3.env 초안만 작성(미커밋, 영점 = PA22_ZERO 가정 — 확인 필요). 남은 일: pick.sh 가 robots/*.env 를 어떻게 읽는지, pa3 Gate(충돌 검사 켠 기본 safety) 로 stream 가능 여부, lv3 solo 와 동시 실행 금지, 1 회 시험 수집 → 반복.
- 12-12 14:36: 캔(누움) 0.38 m 에서 ACT measure "닿는 파지 자세 없음". 원인: Lens 대상인데 깊이 덩어리 없으면 align 생략 (scan_low 생략 뒤 덩어리 없음) → 고침 (Lens 대상도 align 후 ACT). /tmp 스크래치 worktree 는 재부팅으로 사라짐 → 이 세션 scratchpad/wt-solo 로 다시 만듦. Pi 는 시작 때 'no status packet' 1 회.
- 12-12 14:43: 맞춤 성공(0.001 m) 뒤 ACT 8 주기 정체(들었다 굽혔다) → IK → 그리퍼 덜 벌어짐(open_span 0.024)·바닥 쪽 찍으며 캔 넘어짐, 빈손. 0ee9cde: open_span 0.032, max_cycles 4. "바닥을 찍음"은 IK 목표 z 0.07·pitch 30° 인데 실물이 더 낮다는 뜻 → pa3 팔 영점·처짐 실측 필요 (미실시). 집는 순간 영상 없음(녹화 꺼짐).
- 12-12 14:51 **첫 집기 성공**(캔, 그리퍼 0.0032) → can 수거함 앞 drop_near 로 "넣음"(미션은 success) 이지만 사용자: 덜 다가가 수거함에 안 들어감. 로봇이 태그에서 0.366 m(drop_near_reach 0.36), 손끝 예상은 입구 가운데 1.4 cm. lv3.sh drop_near_reach 0.33 (DROP_REACH 로 바꿈). 태그 관측 x 는 -2.07~-2.25 (bins.yaml -2.15). poses.yaml 은 pa05 teach 값 그대로.
- 12-12 15:10 인계: docs/handoff_20261212_pa3.md + tools/real/lv3.sh(사본) + pa3 수집 환경(robots/pa3.env, pickloop PICK_SCRIPT, train/ 스크립트 pa3 경로) 커밋 e55dc6d (feat/my-integration). solo 는 d1eefb7. 남의 미커밋 파일(todo.md, relocalize.py, bringup_tmux.sh)은 안 건드림. 미확인: pa3.env PI_HOSTNAME, 학습 섞기 방식.
- 12-12 dba9014: 학습 = pa3 + pa22 89 개 합치기(lerobot aggregate_datasets, 89+89 확인) + real_v6_050000 에서 이어 학습 20K. 수집은 캔·페트·종이팩 × 서기·눕기 각 10+ (사용자 지시). 인계: feat/my-integration 하나만 checkout, solo 는 solo_setup 이 가져옴. 기존 데이터 해제 위치 ~/act_pick_data/lerobot/recycle_v6_ik_1208. 디스크 95%.

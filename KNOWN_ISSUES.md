# 알려진 문제 / 일부러 뺀 부분

> 아래 1~10 은 2026-11-30 기준 검토입니다 (일부는 12-03~04 에 갱신). **2026-12-13 기준 미해결·미확인은 이 상자가 최신**입니다. 시험 결과와 원인은 [docs/submission_index.md](docs/submission_index.md) §2.

### 2026-12-13 현재 미해결·미확인 (실물)
- 수거함 투입이 안정적이지 않다: 12-08 종이팩 1회 완료가 전부. 12-09 수거함 앞 48 cm 에서 3분 속도 0 (**원인 미확인**), 12-12 pa3 에서 캔이 수거함 앞에서 떨어짐 (IK 넣기로 수정, **실물 미확인**).
- 누운 물체 집기 성공 0 (pa3 수집 12개는 전부 세움). 원인(손가락이 가려 높이 오측정)은 추정.
- ACT 가 옆 물체로 접근 못 함 — IK 마무리가 실제 뻗기를 함. 발제 VLA 항목 위험.
- 위치 어긋남(AMCL 2~4°·3~6 cm): `amcl_refine` 로 bag 재생 81~93% → 95~99% 확인, **실물 시험 전**. 3° 기울어진 지도 교체 남음.
- 집기 직전 종류 재검증을 끔(`--trust-lens`): 그리퍼를 다른 물체로 잡을 위험. 재시도 상한도 풀어 둠(`max_retries 99`) — 오탐이면 반복 가능.
- 팔 모터 `There is no status packet!` 통신 끊김(12-08·12-11): 배터리 전압 의심.
- 평가(eval) 회차·3D 위치 오차·SLAM 실측 비교·VLM 모호/부재 시험·장애물 우회 실물 시험·다른 팀원 bag 재현은 **미수행**.
- 12-09 주행 수정은 PR 없이 브랜치(`sim/pa3-bin-tags`, `feat/pa3-pi-load`)에만 있다.

2026-11-30, waffle-mpx-lyrical main `9fbf0c1` 를 읽기 전용으로 검토한 결과입니다.
아래 항목은 **이 저장소에 포함하지 않았거나**, 실물 로봇을 돌릴 때 **사람이 직접 주의해야** 하는 것입니다.
근거는 `waffle-mpx-lyrical` 기준 `파일:줄` 입니다.

## 실물 안전 — 로봇 돌리기 전에 꼭 읽기

### 1. 통신 오류 한 번에 팔 토크가 꺼져 팔이 떨어진다 (높음)
- `recycle_system.cpp` 의 `on_error` 가 `on_deactivate` 를 불러 `joints_torque(OFF)` 를 한다.
  시리얼 read/write 한 번 실패에서 같다.
- 12-04: 정상 종료(Ctrl-C = `on_shutdown`)와 `set_hardware_component_state ... inactive` 는 예전 Pi 드라이버처럼
  팔을 **기동 때 자세로 천천히(최대 3 s) 돌려놓은 뒤** 토크를 끈다. 통신이 끊긴 상태(읽기 실패)면 옮기지 않고 바로 끈다.
  실물 미확인.
- **안내:** 실물 실행 중 팔을 받칠 수 있는 사람이 옆에 있을 것. 종료 전에 팔을 낮은 자세로 내릴 것.
  팔 아래·앞(카메라)에 손이나 물건을 두지 말 것.
- 고치려면 hardware interface 수정이 필요해서 이 저장소에서는 손대지 않았다.

### 2. upstream 하드웨어 계층에는 범위 검사·NaN 검사·E-stop 이 없다 (높음 → Safety Gate 로 완화)
- `opencr.cpp` 의 rad→tick 변환과 바퀴 속도 쓰기에 클램프가 없다. upstream 에 E-stop 코드가 없다.
- **이 저장소의 대응:** `recycle_safety_gate` 가 바퀴·팔·그리퍼 명령을 모두 검사한다. `recycle_bringup/robot.launch.py` 가
  컨트롤러 입력 토픽과 액션을 `/safety/internal/...` 로 remap 해 Gate 만 컨트롤러에 닿는다 (mock 에서 확인).
  소프트웨어 E-stop: `/safety/estop` (latch), 해제 `/safety/reset`.
- **남은 위험:**
  - upstream `robot.launch.py` 로 띄우면 Gate 를 거치지 않는다. **반드시 `recycle_bringup` 으로 띄울 것.**
  - `/safety/internal/...` 이름을 알면 같은 `ROS_DOMAIN_ID` 의 누구나 직접 보낼 수 있다 (ROS 2 토픽에 인증 없음).
  - Gate 프로세스가 죽으면 바퀴는 diff_drive `cmd_vel_timeout`(0.5 s)으로 멈추지만, 실행 중인 팔 궤적은 끝까지 간다.
  - 소프트웨어 E-stop 은 전원 차단을 대신하지 못한다. **OpenCR 전원 스위치를 손 닿는 곳에.**
  - Gate 의 충돌 검사는 상자·점 근사다 (링크 메시·D435 마운트 메시·손가락 끝 미반영).
- upstream write() 단계 클램프는 upstream 수정이 필요해 손대지 않았다 (todo.md #8).

### 3. 팔 속도 제한이 사실상 없다 (중간)
- 관절 profile velocity 500 / acceleration 100 (ros2_control xacro). Dynamixel X 시리즈 단위(0.229 rpm)로 환산하면 약 114 rpm 으로, 모터 최대 속도 이상이라 제한 역할을 못 하는 것으로 추정 (미실측).
  JointTrajectory 의 `time_from_start` 를 짧게 주면 최고 속도로 움직인다.
- **이 저장소의 대응:** Gate 가 궤적 구간 평균 속도를 0.6 rad/s 이하로 제한하고, arm_task_server 는 0.4 rad/s 로 계획한다.
  구간 사이 보간은 컨트롤러(JTC) 몫이라 순간 속도는 평균보다 클 수 있다.

## 저장소에서 뺀 것

### 4. 관절 한계를 접힌 휴식 자세까지 넓혔다 (12-03, 실물 확인)
- 토크 OFF 휴식 자세 (j2, j3 ≈ -2.085, 1.517, 12-03 실측) 는 원래 URDF 한계 (j2 ≥ -1.79, j3 ≤ 1.38) **밖**이라
  ros2_control joint_limits 가 arm_controller 를 꺼 버린다. 기동 복귀(`startup_recover`)로 안쪽으로 옮기려 했으나
  실물에서 joint2 가 움직이지 않아 시간 초과로 기동이 실패했다.
  12-04 원인 추정: 펌웨어는 heartbeat 가 500 ms 끊기면 팔 목표·profile 쓰기를 무시하는데, 드라이버가 IMU 보정(3 s) 직후
  heartbeat 없이 목표를 한 번만 보냈다. 이제 쓰기 전에 heartbeat 를 보내고 목표를 계속 다시 보낸다 (실물 미확인, 그래서 아직 끔).
- **지금:** `startup_recover` 끔. URDF limit 과 ros2_control min/max 를 joint2 하한 -2.15, joint3 상한 1.65 로 넓혀
  휴식 자세 그대로 켠다. joint4 하한(손목 D435 브라켓 충돌, -1.30)은 그대로.
- 그리퍼 하한 -0.003 → -0.015: 완전히 닫힌 그리퍼가 -0.0139 로 읽혀 gripper_controller 가 기동 직후 꺼졌다
  (OpenCR 펌웨어 V261126F3, 그리퍼 모드 5). arm_task_server 는 이 하한으로 닫기 목표(하한+0.001)와 빈손 판정(하한+0.004)을
  정하므로, 닫힘 실측값에 가깝게 둔다 (더 넓히면 빈 그리퍼를 "쥐고 있음"으로 본다).
- **미해결:** 손가락 간격 모델(`finger_face_offset`: 손끝 간격 ≈ 2·q + 19.2 mm)은 q = -0.0139 에서 음수가 되어 실물과 맞지 않는다.
  그리퍼 읽음값의 영점이 모델과 어긋난 것으로 보인다. 물체 폭 기반 빈손 판정은 그리퍼 안쪽 폭 실측 후 다시 맞출 것 (todo.md #6).
- **부작용:** 계획기(arm_task_server·MoveIt)가 접힌 영역(카메라·차체와 가까운 영역)까지 갈 수 있다. Gate 충돌 검사가 막지만 근사다 (#2).
- 12-03 실물 확인 (papimon, 펌웨어 V261126F3): 컨트롤러 5개 active, E-stop, `/arm_task home`, 그리퍼 열기·닫기 통과.

### 4-1. MoveIt 경로를 막았다
- 컨트롤러 액션을 숨겼으므로 upstream MoveIt(`/arm_controller/follow_joint_trajectory` 사용)은 그대로는 동작하지 않는다.
  필요하면 `hide_controller_actions:=false` (Gate 우회 경로가 열림) 또는 MoveIt 컨트롤러 설정을 `/safety/arm/...` 로 바꾼다.

### 5. `feature/open-instruction-vla` 브랜치
- LLM/VLA 가 만든 관절 목표가 범위 clip·step 제한만 거쳐 토픽으로 바로 나간다. 자기충돌·카메라·작업공간 검사가 없다. mock 에서만 검증됨.
- **사용하지 않는다.** 기준선은 main.

## 문서·환경 차이

### 6. `ROS_DOMAIN_ID`
- waffle-mpx-lyrical 문서의 42(실물/mock), 43(Isaac) 은 원작자 기준. 이 저장소는 `tools/robot_env.bash` 로 각자 값을 쓴다 (기본 11).

### 7. 빌드 환경
- 노트북 호스트에는 `/opt/ros` 와 ros2_control 계열 패키지가 없어 빌드·mock 이 안 된다. **Pi 또는 Lyrical 컨테이너에서 빌드.**
- waffle-mpx-lyrical 문서의 `rosdep install --from-paths src` 는 저장소가 `src/` 아래 있어야 동작한다 (README 의 설치 순서를 따르면 그렇게 된다).
- D435 원본 영상(640×480@30, 컬러+깊이 약 0.5 Gbps)은 Wi-Fi 로 노트북에 보내기 어렵다. 유선 또는 Pi 쪽 압축이 필요.
  (예전 `gpu_h264` 는 노트북에서 압축해 Pi→노트북 구간을 줄여 주지 못했다. 12-04 삭제.)

## 설계상 열린 문제 (분석 도구로 확인 중)

### 8. 카메라가 팔이 집는 곳을 못 본다
- `tools/analysis/reach_fov.py` 결과: 현재 장착에서 시야(x ≥ 0.40 m)와 바닥 파지 영역(x ≤ 0.28 m)이 겹치지 않는다. 기울여도 거의 그대로.
- 선택지: (a) 멀리서 위치를 재고 다가간 뒤 보지 않고 집기 — 오도메트리·TF 오차가 그대로 파지 오차가 된다,
  (b) 손목 카메라 추가, (c) 마운트 재설계. **결정 전.**

### 9. 그리퍼 개구 폭과 물체 치수 미실측
- URDF 기준 손가락 관절 프레임 간격 22~80 mm. 손가락 안쪽 면 두께가 URDF 에 없어 실제 내측 폭은 모른다.
- 캔(≈66 mm)·페트병 몸통(≈65 mm)은 한계 근처일 수 있다. 페트병은 뚜껑/목(≈30 mm) 파지가 유력.
- **안내:** `tools/analysis/objects.yaml` 의 `finger_inner_offset_m` 과 물체 치수를 실측해 넣고 `measured: true` 로 바꿀 것.

### 10. 기타 (경미)
- 바퀴 간격이 컨트롤러 0.288 / OpenCR 변환 0.287 로 다르다.
- 바퀴 속도 명령이 ×100 정수 절삭이라 0.01 m/s 미만은 버려진다.
- `/joint_states` 의 바퀴 velocity 가 rad/s 가 아니라 m/s 로 나온다.
- 하드웨어 관절 매핑이 xacro 의 관절 선언 순서(인덱스)에 의존한다 — xacro 관절 순서를 바꾸지 말 것.

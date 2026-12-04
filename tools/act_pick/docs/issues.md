# 문제 기록

새 문제는 맨 위 표에 한 줄 추가하고, 아래에 상세를 적는다. 해결되면 상태만 바꾸고 지우지 않는다.
상태: 열림 / 우회 / 해결

| ID | 날짜 | 상태 | 요약 |
|---|---|---|---|
| I-031 | 2026-12-04 | 열림 | ACT가 Lens 조준 방향을 무시하고 정면(joint1≈0.78)으로 되돌아감 → 옆에 놓인 페트 대신 정면 종이팩 쪽으로 감 |
| I-030 | 2026-12-04 | 열림 | 물체 2개(종이팩+페트) 장면에서 ACT 집기 위치가 4~5° 옆으로 빗나가 종이팩이 미끄러짐(1/2 실패) |
| I-029 | 2026-12-04 | 열림 | ACT 실행 중 손목 카메라 프레임 6 s 끊김 → `HOLD(stale_frame)` |
| I-028 | 2026-12-03 | 열림 | 실물 관절 영점이 팀 URDF와 불일치(집는 자세 FK 높이 0.47 m, 정면이 joint1≈0.8) → IK·Gate 충돌·Isaac 재생 어긋남 |
| I-027 | 2026-12-03 | 우회 | 팀 관절·그리퍼 한계가 우리 로봇 실제 위치 밖 → 컨트롤러 비활성. 로컬 URDF·ros2_control 한계 확장(미커밋) |
| I-026 | 2026-12-03 | 우회 | Safety Gate: `check_collision=false`여도 시작 자세 충돌 판정 → 접힌 자세 시작 궤적 전부 거부. checks.cpp 1줄 수정(로컬) |
| I-025 | 2026-12-03 | 우회 | 그리퍼 값 부팅마다 기준점 변동(닫힘 0.071/0.108/0.0134/0.0140), 닫을수록 값 증가 → 세션마다 기준값 읽어 상대 명령, ACT 입력에서 제외 |
| I-024 | 2026-12-03 | 우회 | 충전기 전원에서 손 시연 중 OpenCR 반복 재시작 → joint_states 끊김. 배터리 사용 |
| I-023 | 2026-12-03 | 해결 | pi_rec 녹화기 qos 인자 위치 오류로 녹화기가 죽었는데 "저장됨" 표시 → 페트 시연 약 3회 손실. 시작·저장 검증 추가 |
| I-022 | 2026-12-03 | 우회 | Wi-Fi 멀티캐스트 탐색 불안정 → 노드 누락·수신률 저하. 양쪽 `ROS_STATIC_PEERS` 지정, 녹화는 Pi에서 |
| I-021 | 2026-12-04 | 우회 | rqt_image_view가 compressed 토픽에서 종료 → `point_cmd/view_cam.py`(cv2)로 대체 |
| I-020 | 2026-12-03 | 해결 | 실물 bringup `Failed to initialize hardware` (no status packet): OpenCR(ID 200) 무응답, 모터(1,2,11~15)는 1 Mbps 직접 응답 → OpenCR에 usb_to_dxl(통과) 펌웨어로 판단 |
| I-019 | 2026-12-03 | 열림 | 노트북에 ros2_control(controller_manager) 미설치 → 팀 bringup `mode:=mock` 실행 불가, IK 교사(`/arm_task`) mock 시험 못 함 |
| I-016 | 2026-12-02 | 우회 | ModelOpt 0.48.0 NVFP4 fake-quant가 CPU에서 동작 안 함(amax must be a CUDA tensor) → Lens-0 NVFP4 양자화 중단 |
| I-018 | 2026-12-02 | 열림 | 실물 D435 크롭 분류: 마커(펜)를 plastic bottle/aluminum can으로, 투명 플라스틱 컵을 plastic bottle로 오분류 |
| I-017 | 2026-12-02 | 열림 | 실물 D435 live 검출에서 일부 프레임이 bbox 없이 `<mask>`만 출력 → boxes=0 (Graph 켬/끔 모두 발생) |
| I-015 | 2026-12-02 | 우회 | Lens-0 NF4 디코드 CUDA Graph(torch.compile reduce-overhead) 실행 시 linear attention conv_state 덮어쓰기 오류 |
| I-014 | 2026-12-02 | 열림 | Isaac 정차 파지 시험(세운 캔): 팔이 다가가기 전에 캔이 이미 누워 있고, 파지점이 캔에서 벗어남 → 빈손 |
| I-013 | 2026-12-02 | 열림 | 팀 URDF 손목 시점에서 Lens-0 분류 정답 3/7 (R6 시점 5/5): 종이팩·세운 캔 오분류, 누운 페트 미검출 |
| I-012 | 2026-12-02 | 우회 | 팀 URDF로 Isaac 장면 실행 시 AssertionError (pi_camera 링크 없음 → 손목 모드 판단 실패) |
| I-011 | 2026-12-02 | 열림 | 설정은 팀 수정 URDF 기준으로 바꿨으나 Isaac 복사본은 아직 튜터 R6 URDF (카메라 pitch 30° vs 27.8°, 관절 상한 다름) |
| I-010 | 2026-12-02 | 열림 | Lens-0가 수거함(파랑·회색·종이 상자)을 "paper carton"으로 오분류 |
| I-009 | 2026-12-02 | 열림 | 손목 시점에서 물품이 그리퍼에 가려지거나 화면 밖 (0.5 m 앞 시작 자세 9장 중 4장) |
| I-008 | 2026-12-02 | 열림 | `/isaac/wheel_commands`로 제자리 회전 명령(약 80°)을 줬으나 몇 도만 회전 |
| I-007 | 2026-12-02 | 해결 | Isaac 손목 영상의 빨간 정육면체 = URDF `end_effector_link`의 1 cm 빨간 상자 시각 표시 |
| I-006 | 2026-12-02 | 열림 | 손목 깊이 영상 형식이 16UC1 (upstream README는 32FC1 m 단위라고 설명) |
| I-005 | 2026-12-02 | 열림 | bringup·moveit 빌드 실패 → Isaac에서 TF·팔 컨트롤러 미기동 |
| I-004 | 2026-12-02 | 우회 | `~/isaacsim6_venv`에 Isaac Sim 없음 (팀 sim.env도 이 경로 사용) |
| I-003 | 2026-12-02 | 우회 | 로컬 upstream 클론이 R6 이전(9fbf0c1) |
| I-002 | 2026-12-02 | 열림 | 이 PC에 GitHub 인증 없음 → push 불가 |
| I-001 | 2026-12-02 | 열림 | GPT 지시서 검토가 반복 반려되어 작업 지연 |

---

### I-014 Isaac 정차 파지 실패 (캔)
- 방법: 튜터 design/project3 방식 — 물품을 차체 왼쪽 (−0.08, 0.30) m에 두고(round_004 세운 캔, `--start 1.267 1.03 180`), joint1=π/2, 준비(0.295, 0.215) → 물품 위 55 mm → 파지 높이 65 mm(손목 하향 0.45 rad) → 닫기 → 50 mm 들기 → 준비 복귀. IK는 튜터 `arm_ik`(joint2 높이 0.1775 m 등, 팀 URDF와 같은 값 확인). 스크립트 `/home/pa22/waffle-mpx-fix/check/grasp_test.py`, 결과 `check/grasp_can{,2,3}/`.
- 결과: 팔 관절은 명령값을 따라감(차이 약 0.001~0.03 rad), 그리퍼 열기(0.019)·닫기(−0.003) 동작함. 그러나 닫기 후 그리퍼가 끝까지 닫힘(−0.003) = 빈손. 3회 모두 같음.
- 관찰: 팔을 높이 든 채 내려다본 영상(`grasp_can3/02_look_down.png`)에서 이미 캔이 누워 있음 → 팔이 치기 전에 쓰러짐(시작 시 로봇 생성 위치 충돌 또는 차체 미끄러짐 추정, 미확인). 누운 캔 위치도 파지점보다 앞·왼쪽으로 보임.
- 할 일: 로봇 생성 직후 차체가 움직이는지 확인(I-008과 관련, 시작 시 바퀴 속도 −1 rad/s 관찰됨), 캔을 조금 떨어뜨려 놓고 재시험, 깊이로 실제 물품 위치 측정 후 파지점 보정.

### I-013 팀 URDF 시점 분류 저하
- 조건: R6와 같음(물품 0.5 m 앞, 기본 팔 자세, `r6_views_classify.py`). 결과 원문 `/home/pa22/waffle-mpx-fix/check/views_lens0_d050.txt`, 영상 `check/views_grid.png`.
- 결과: 물품이 보인 장 7/9(R6 5/9). 대상 정답 3/7 — 페트 2(001·004), 누운 캔 1(007). 오답: 001 종이팩→plastic bottle, 004 종이팩→other, 004 세운 캔→other, 007 누운 페트 미검출(배경 종이팩만 검출).
- 해석(의견): 표본이 작아 URDF 차이 때문인지 단정 불가. 영상 차이는 카메라 숙임(27.8° vs 30°)과 팔 메시로 물품이 화면 위쪽·크게 보이는 점.
- 할 일: 같은 영상에 질문 문구·크롭 여백 바꿔 재시험, 거리·관측 자세 바꿔 표본 늘리기.
- thinking 켜고 재시험(2026-12-02, `r6_views_classify.py --think`, 분류 토큰 한도 1024, 결과 `check/views_lens0_d050_think.txt`, 원문 `check/views_lens0_think_raw.json`): 대상 정답 3/7로 같음. 004 종이팩 hit=True로 찍혔으나 실제로는 빨간 표시 상자 크롭을 "paper carton"으로 답한 것이고 종이팩 크롭은 TRUNCATED → 실제 정답 아님. 크롭 24개 중 6개는 1024토큰 안에 생각이 끝나지 않음(TRUNCATED, 주로 종이팩·그리퍼/표시 상자). 분류 시간 장당 약 1~3 s → 23~37 s. 검출 단계는 thinking이 켜져 있어도 생각 칸이 비어 있음(`detect_think_chars=1`).

### I-012 팀 URDF + project3_scene.py
- 현상: `/home/pa22/waffle-mpx-fix`에서 장면 실행 시 `project3_scene.py` 39행 `assert joint.get('type') == 'fixed'` 실패. 원인: 142행이 `pi_camera_optical_frame` 링크가 있을 때만 손목 모드(dual)로 판단 → 팀 URDF는 Pi 링크가 없어 D435를 차체 기준으로 붙이려다 손목까지의 회전 관절을 만남.
- 우회: 복사본의 `src/sim/project3_scene.py`만 수정 — 손목 모드는 `wrist_bracket` 링크로, Pi 카메라는 Pi 링크로 따로 판단 (원본은 `project3_scene.py.orig`).
- 할 일: 팀 URDF 묶음 쪽 또는 튜터 쪽에 알릴지 결정.

### I-011 설정과 Isaac URDF 불일치
- 현상: `configs/robot.yaml`·`cameras.yaml`은 팀 수정 URDF(`~/Downloads/waffle_urdf_fix (1)/waffle_urdf_fix`, 인자 `wrist_d435`) 값. Isaac 복사본 `/home/pa22/waffle-mpx-r6`은 튜터 R6(`project3_cameras`) URDF라 카메라 각도·관절 상한·그리퍼 범위·팔 메시가 다름. I-009·I-010 인지 시험 영상은 R6 URDF로 찍은 것.
- 추가: 설정 파일이 `~/Downloads` 경로를 가리킴 — 폴더를 옮기면 깨짐.
- 할 일: 팀 URDF 묶음을 고정 위치로 옮기고, Isaac 복사본에 적용해 인지 시험 재실행 여부 결정. 그리퍼 범위는 드라이버 확정 후(사용자: 별도).

### I-010 수거함 오분류
- 현상: `view_004_can_slim.png`에서 배경의 수거함 3개를 모두 "paper carton"으로 분류, `view_004_paper_pack.png`에서도 1개. 결과 원문 `/home/pa22/waffle-mpx-r6/check/views_lens0_d050.txt`.
- 영향: 종이팩 찾기에서 수거함을 집으러 갈 위험.
- 할 일: 크롭 분류 선택지에 "recycling bin" 추가, 또는 바닥 높이·크기(깊이) 조건으로 후보 제한, AprilTag 위치 주변 박스 제외.

### I-009 손목 시점 가림
- 현상: `check/views.sh`로 각 물품 0.5 m 앞(출발 구역 방향)에 로봇을 두고 기본 팔 자세로 촬영. 9장 중 물품이 보인 5장은 대상 분류 5/5 정답, 4장은 실패 — 그리퍼에 가림(007 종이팩, 004 캔 일부), 화면이 어둡고 물품 없음(001 캔·페트, 원인 미확인: 벽을 향했거나 시작 자세 문제).
- 원인: 기본 팔 자세에서 그리퍼가 화면 아래 가운데를 차지, 0.5 m는 너무 가까움.
- 할 일: 탐색용 관측 자세(팔 들기·손목 각) 정하기, 촬영 거리 0.7 m 이상으로 재시험, 001 어두운 화면 원인 확인.

### I-008 Isaac 바퀴 회전 부족
- 현상: `/home/pa22/waffle-mpx-r6/check/turn_grab.py`로 `/isaac/wheel_commands`(JointState velocity, 좌 −w·우 +w, w≈1.52 rad/s)를 약 20 Hz로 1초씩 4번 보냄(바퀴 반지름 0.033 m·간격 0.287 m 가정 시 약 80°). 손목 영상(`check/turn_grid.png`)에서 페트병 위치가 약간만 이동 → 몇 도 회전.
- 원인 미확인: 바퀴 반지름·간격 가정 오류, 캐스터 마찰, Isaac 쪽 속도 목표 처리 등.
- 우회: 인지 시험은 `project3_scene.py --start X Y YAW`로 시작 자세를 바꿔 진행.
- 할 일: diff_drive 컨트롤러(bringup, I-005)를 띄운 뒤 `/cmd_vel`로 재시험.

### I-007 빨간 정육면체 (해결)
- 원인: 팀 URDF·R6 URDF 모두 `end_effector_link`에 `<box size="0.01 0.01 0.01"/>` 빨간 시각 표시가 있음(그리퍼 끝 기준점 표시). 카메라 가까이 있어 크게 보임. 실물에는 없음.
- 현상: R6 장면(round_001) 손목 영상(`/home/pa22/waffle-mpx-r6/check/wrist_rgb.png`)에 빨간 정육면체가 있음. 발제 물품은 캔·페트병·종이팩뿐.
- 추가 관찰: 로봇을 돌려도 화면의 같은 위치에 있음(`check/turn_grid.png`) → 손목/그리퍼에 붙은 물체로 보임.
- Lens-0 결과: "other"로 분류(물품으로 오인하지 않음).
- 추정(미확인): upstream 장면의 색 블록 실습용 물체.
- 할 일: `project3_scene.py`·`round_001.usda`에서 해당 프림 확인. 학습 데이터·Lens-0 평가에 섞이지 않게 제거 또는 무시 여부 결정.

### I-006 깊이 형식
- 현상: `/camera/aligned_depth_to_color/image_raw` 인코딩 16UC1 (640×480, frame `camera_color_optical_frame`). upstream README "Isaac Sim 6.1과 Isaac Lab" 절은 "m 단위 32FC1 깊이"라고 설명.
- 추정(미확인): R6 overlay의 `ros_io.py`가 실물 D435처럼 mm 단위 16UC1로 바꿈.
- 할 일: 값 단위 확인(알려진 거리의 물체 픽셀 값), 인식 코드는 인코딩을 보고 단위를 변환.

### I-005 TF·팔 컨트롤러
- 현상: 복사본 워크스페이스 `/home/pa22/waffle-mpx-r6`에서 `turtlebot3_manipulation_bringup`, `turtlebot3_manipulation_moveit_config` 빌드 실패 (로그 `/home/pa22/waffle-mpx-r6/build_rest.log`). 원인: 의존 패키지 없음 — coin_d4_driver, dynamixel_sdk, topic_based_ros2_control, turtlebot3_manipulation_hardware.
- 영향: Isaac 장면은 뜨지만 robot_state_publisher·ros2_control이 없어 TF와 `/arm_controller` 액션이 없음. 팔은 `/isaac/arm_commands`로만 움직일 수 있음(미시험).
- 할 일: 원본 워크스페이스 `~/waffle-mpx`가 이 패키지들을 어떻게 썼는지 확인(원본 install에는 description만 있음), 필요한 의존 패키지를 복사본에 추가해 빌드.

### I-004 Isaac venv 경로
- 현상: `~/isaacsim6_venv/bin/python`에서 `import isaacsim` 실패(ModuleNotFoundError). 시스템 python3.12 링크만 있는 빈 venv.
- 실제 Isaac Sim 6.1.0 위치: `/home/pa22/pa-course/.venv-isaacsim` (Python 3.12.3, 시스템 Python과 같아 ROS rclpy 사용 가능), `/home/pa22/pa-course/IsaacLab-6.1/.venv` (Python 3.12.15).
- 우회: 우리 실행 스크립트 `/home/pa22/waffle-mpx-r6/run_isaac_r6.sh`는 `.venv-isaacsim` 사용.
- 남은 것: 팀 저장소 `sim/sim.env`의 `ISAAC_PYTHON=$HOME/isaacsim6_venv/bin/python`은 이 PC에서 동작 안 함(팀 파일이라 수정 안 함).

### I-003 upstream 클론
- 현상: `~/waffle-mpx/waffle-mpx-lyrical`, `~/waffle_ex/waffle-mpx-lyrical` 모두 9fbf0c1. R6(`project3_cameras`)은 b2d407c(2026-12-02)부터.
- 우회: git 없이 복사본 `/home/pa22/waffle-mpx-r6`에 R6 ZIP의 robot-overlay 적용. 원본은 무변경(해시 대조).
- 남은 것: 나중에 `git pull --ff-only` 하면 복사본 불필요.

### I-002 GitHub 인증
- 현상: credential helper 없음, `~/.ssh/id_ed25519.pub`가 GitHub에 등록 안 됨(`Permission denied (publickey)`).
- 영향: 개인 브랜치 `james_recycle_lens-o` push 불가. 로컬 커밋도 보류 중.
- 할 일: 사용자가 SSH 키 등록 또는 인증 설정.

### I-001 GPT 지시서 검토
- 현상: 지시서마다 1~3회 반려, 마지막은 "사용자 판단 필요". 승인 못 받은 지시서는 GPT 2차 결과 검증도 불가.
- 우회: 사용자 승인으로 실행하고, 결과는 지시자가 원본과 직접 대조.

## I-015 Lens-0 디코드 CUDA Graph 오류 (2026-12-02, 열림)
- 현상: `compile_bench.py lm_ro`(torch.compile mode=reduce-overhead, dynamic=True)에서 `RuntimeError: accessing tensor output of CUDAGraphs that has been overwritten by a subsequent run` (transformers qwen3_5 modeling 550행 conv_state = F.pad(...), 309행 torch_causal_conv1d_update).
- 배경: nsys 측정 디코드 29.2 ms/토큰(nsys 켠 상태) 중 GPU 유휴 13.0 ms, bnb NF4 GEMV 9.8 ms, lm_head 3.9 ms. 유휴 시간 제거가 목적.
- 할 일: codex에 수정 위임(`lens0_test/brief_cuda_graph.md`), 결과 `lens0_test/results/cuda_graph_report.md`.
- 2026-12-02 18:28 적용: `lens0_test/cuda_graph_patch.py` 모듈화, live_view·crop_classify·r6_views_classify·batch_classify에 `--graph`(기본 꺼짐). 7가지 경우 끔/켬 출력 동일, 긴 thinking 30.40→24.40 s. batch>1 경로는 효과 없음.
- 2026-12-02 17:10 우회: `lens0_test/cuda_graph_bench.py`의 monkeypatch(GraphDecoder, full-attention 8층 경계로 그래프 9개, linear attention 상태 고정 버퍼 copy_). live_134059.jpg(92토큰)에서 텍스트 동일, 디코드 24.21→19.57 ms/토큰, 전체 2.43→2.01 s, peak 3921→4001 MiB. attention·lm_head·generate 루프는 eager로 남음. 다른 프레임·토큰 길이는 미검증.

## I-016 ModelOpt NVFP4 CPU 미지원 (2026-12-02, 열림)
- 현상: `.venv-modelopt`(torch 2.11.0+cu128, transformers 5.4.0, nvidia-modelopt 0.48.0)에서 CPU 보정(mtq.quantize)은 통과, 생성 시 `AssertionError: amax must be a CUDA tensor for dynamic block quantization.` (modelopt/torch/quantization/tensor_quant.py:180, Triton/CUDA 커널 경로).
- 제약: BF16 전체(8.7 GB)는 VRAM 8 GB에 안 올라가 GPU 경로도 막힘.
- 부수 발견: CPU BF16 기준 출력 확보(`lens0_test/results/nvfp4_gen_bf16.json`). live_134059.jpg에서 BF16 4박스·118토큰 vs NF4 3박스·92토큰으로 결과가 다름.
- 스크립트: `lens0_test/nvfp4_cpu_eval.py`. 저장된 NVFP4 체크포인트 없음.
- 2026-12-02 우회: GPU 수동 분할(언어모델 층·norm·rotary=cuda:0, embed/lm_head/visual/mask_decoder=CPU, 훅으로 장치 이동)로 ModelOpt NVFP4 보정 성공. 분할 BF16은 CPU BF16과 박스 수 동일(IoU 0.99 이상). 변형 비교(시험 3장): nvfp4_no_linattn만 박스 수 전부 일치(평균 IoU 0.896), all 0.756, mlp_only 0.868. `lens0_test/weights_nvfp4_no_linattn/`(5.3 GB) 저장, 재로드·생성은 미검증. accelerate device_map 자동 분할은 OOM.

## I-017 실물 live 검출 bbox 누락 (2026-12-02, 열림)
- 조건: D435 손에 든/책상 고정(브라켓 없음), 정지 장면, `lens0_test/live_view.py`, NF4.
- 결과: `--graph` 9프레임 중 6프레임 boxes=0 (`lens0_test/results/live_graph_1836.log`), Graph 끔 9프레임 중 2프레임 boxes=0 (`results/live_nograph_1836.log`). 누락 프레임 출력은 `</think>` 뒤 `<mask><|mask|></mask>`만 반복(예: `live/live_183708.txt`, `live/live_183619.txt`).
- 해석: Graph 끔에서도 발생 → Graph 단독 원인은 아님. 빈도 차이(6/9 vs 2/9)는 표본이 작고 장면이 완전히 같지 않아(박스 4개 vs 5~6개) 판단 불가.
- 할 일: 같은 저장 프레임 1장으로 Graph 끔/켬 각 N회 반복해 누락률 비교, 누락 시 프롬프트·greedy 여부 확인.
- 2026-12-02 18:40 고정 프레임 비교(`lens0_test/fixed_frame_compare.py`, 결과 `lens0_test/results/fixed_compare_183948/`): 1초 간격 5장 × 끔/켬 교대 3회, greedy. 장마다 끔/켬 6회 출력 텍스트 전부 동일 → **누락은 Graph와 무관, 프레임에 따라 결정됨**. 0~2번 장 박스 6·6·5개, 3·4번 장 0개(인접 장 픽셀 평균 차 1.8~3.6/255 = 센서 잡음 수준). 즉 거의 같은 영상에서도 bbox 출력 여부가 바뀜(불안정). 원인 미확인.
- 2026-12-02 분류 추가(`lens0_test/fixed_frame_classify.py`, 결과 `results/fixed_compare_183948/classify_runs.json`): 같은 5장 × 끔/켬 × 2회. 검출된 크롭 34/34 분류 정답(캔·캔·유리병·other·펜·종이팩, 크롭별 batch-1 방식과 배치 방식 모두), 끔/켬 출력 전부 동일. 흰 몸체+빨간 뚜껑 물체 정답 'other'(사용자 확인). 박스 있는 장 평균: 검출 4.64→3.62 s, batch-1 분류 1.24→1.17 s, 배치 분류 0.66→0.79 s(Graph 미적용 경로). → 이 장면에서는 분류가 아니라 검출 누락(3·4번 장)이 문제.

## I-018 실물 크롭 분류 오분류 (2026-12-02, 열림)
- 조건: `lens0_test/fixed_frame_classify.py`, thinking 끔, 라벨 7종(aluminum can, plastic bottle, glass bottle, paper cup, paper carton, pen, other), 5장 × Graph 끔/켬 × 2회.
- 장면 B(`results/fixed_compare_185932/`, 캔 2·갈색 유리병·투명 플라스틱 컵+빨대·마커·종이팩): 검출 5장 모두 6/6(누락 없음). 분류 21/30(장당 4~5/6). 오답: 플라스틱 컵→plastic bottle 5/5장(정답 other 가정, 컵이 라벨에 없음), 마커→plastic bottle 4/5장(1장만 pen). 끔/켬 출력 전부 동일.
- 장면 A'(`results/fixed_compare_185728/`, 카메라 각도 다름, 왼쪽 검은 물체): 검은 물체 미검출, 마커→aluminum can 3장·plastic bottle 2장. 사용자가 재촬영 요청한 장면이라 참고용.
- 장면 A(18:39)에서는 같은 마커가 pen으로 정답 → 크롭 각도·크기에 따라 흔들림.
- 할 일: 라벨에 plastic cup 추가 여부 결정, 마커 크롭 여백·질문 문구 바꿔 재시험, thinking 켠 분류 비교.
- 2026-12-02 19:0x plastic cup 라벨 추가(사용자 결정): live_view·crop_classify·r6_views_classify 질문에 추가(백업 `*.bak_20261202_cup`). 장면 B 26/30(컵 5/5 정답, 마커 1/5). 장면 A 재실행 14/17 — **회귀: 흰 몸체+빨간 뚜껑 물체(정답 other)가 plastic cup으로 바뀜(3/3장)**. 7라벨 결과는 `classify_runs_7labels.json`에 보존. 끔/켬 출력 전부 동일.
- 장면 C(19:09, `results/fixed_compare_190901/`, 코카콜라 캔·종이팩·페트병, 8라벨): 검출 5장 모두 3/3, 분류 15/15(끔/켬·2회·두 방식 모두 정답, 출력 동일). 검출 2.43→2.06 s.
- 2026-12-02 19:24~19:34 실시간(`live_view.py --graph`, 8라벨, 로그 `lens0_test/results/live_graph_1924.log`): 211프레임, 캔·종이팩·페트병 배치 바꿔가며. 박스 0개 프레임 0회. 박스 2개 5프레임(19:24, 물품 옮기는 중, 페트병이 종이팩 뒤에 눕거나 화면 끝에 걸림 → 페트병 미검출, `live/live_192446_labeled.jpg`). 나온 라벨은 aluminum can·paper carton·plastic bottle뿐(오분류 0, 사람 화면 확인 필요). 프레임 시간 박스 3개 평균 2.84 s(2.68~3.52), 2개 2.12 s.


### I-019 노트북 mock 불가 (ros2_control 없음)
- 현상: 팀 저장소 a59cd90을 노트북에 빌드(11 패키지 성공) 후 `ros2 launch recycle_bringup robot.launch.py mode:=mock` → `package 'controller_manager' not found` (로그 scratchpad mock.log).
- 영향: `point_cmd/ik_teacher.py`의 `/arm_task` pick 연결을 mock으로 확인 못 함. 순수 함수 시험·`--help`만 통과.
- 할 일: `sudo apt install ros-lyrical-ros2-control ros-lyrical-ros2-controllers`(사용자) 후 mock 재시험, 또는 실물에서 dry-run → 작은 시험 순서로 확인.

### I-020 OpenCR 펌웨어가 usb_to_dxl (실물 bringup 실패)
- 현상: Pi(develop a59cd90) `robot.launch.py` → `[DynamixelSDKWrapper] There is no status packet!` → `Failed to initialize hardware 'TurtleBot3ManipulationSystem'`. 드라이버 설정은 OpenCR ID 200, 1 Mbps, /dev/ttyACM0(ros2_control xacro 14·16행).
- 진단(읽기 전용 ping, dynamixel_sdk): ID 200은 1M/57600/115200/2M/3M/4M 모두 무응답. ID 1·2(model 1030, 바퀴), 11~15(model 1020, 팔·그리퍼)는 1 Mbps에서 직접 응답 → OpenCR가 USB↔DXL 통과(usb_to_dxl) 펌웨어로 동작 중이라는 뜻(추론, 보드에서 펌웨어 이름은 직접 확인 안 함).
- 해결안: 팀 펌웨어 `ros2/opencr_fw/share_V261126F3/turtlebot3_manipulation_fast.opencr`(md5 302e94988e5c2c2b7ae216fa0c515544, README와 일치) 업로드. 팀원이 영점 측정 등으로 일부러 u2d를 올렸을 수 있어 팀 확인 후 진행. 되돌리기: build_u2d/usb_to_dxl.opencr 재업로드.
- 해결(2026-12-03): 사용자가 Pi에서 `opencr_ld_shell_arm64 /dev/ttyACM0 115200 turtlebot3_manipulation_fast.opencr 1` → CRC OK(DD219E), jump_to_fw. 재확인 ping: ID 200 응답(model 20480), ID 11 직접 응답 없음(OpenCR 경유 정상).

### I-021 rqt_image_view 종료 (2026-12-04, 우회)
- 현상: `/camera/color/image_raw/compressed`를 rqt_image_view로 열면 종료(처음엔 compressed 플러그인도 없음).
- 우회: `point_cmd/view_cam.py` (cv2 창, Hz 표시, q 종료).

### I-022 Wi-Fi 탐색 불안정 (2026-12-03, 우회)
- 현상: 노트북에서 Pi 토픽 일부 안 보이거나 수신률 낮음. 원인은 멀티캐스트 탐색(대역폭 자체가 아님, 정정됨).
- 우회: 노트북 `ROS_STATIC_PEERS=<Pi IP>`, Pi `ROS_STATIC_PEERS=<노트북 IP>`. 시연 녹화는 Pi에서 `pi_rec.py`. Pi IP는 재부팅 후 바뀔 수 있음(.204 → .210).

### I-023 녹화 실패를 저장으로 표시 (2026-12-03, 해결)
- 원인: `ros2 bag record` 명령 조립 시 qos 인자를 잘못된 위치에 넣어 녹화기가 즉시 종료, 스크립트는 "saved" 출력. 이전에는 Enter 없이 자동 시작 문제도 있었음.
- 해결: Enter로 시작/종료, "All requested topics are subscribed" 확인, 종료 후 metadata.yaml 확인, joint_states 5 Hz 미만이면 녹화 거부.

### I-024 충전기 전원에서 OpenCR 재시작 (2026-12-03, 우회)
- 현상: 토크 끈 손 시연 중 joint_states가 끊기고 bringup 재시작 필요. 추정 원인: 손으로 모터를 돌릴 때 역기전력(미검증).
- 우회: 배터리 사용. 끊기면 bringup 재시작.

### I-025 그리퍼 기준점 변동 (2026-12-03, 우회)
- 측정: 손으로 닫은 값 0.071 / 0.108 / 0.0134 / 0.0140 (세션별), 열림-닫힘 폭 약 0.036 일정, 닫을수록 값 증가(URDF와 반대).
- 우회: 세션마다 닫힌 값 읽기 → 열기 = 닫힘−0.026, 닫기 = 닫힘+0.004. 잡음 판정: 닫은 뒤 값 < 닫힘−0.004. ACT 학습·입력에서 그리퍼 상태 0. 전류 한계 파라미터 `dxl_gripper_goal_current` 120(약 320 mA).
- 미해결: 팀 드라이버와 영점·방향 통일(팀 논의, `docs/urdf_issues_for_team.md` 3절).

### I-026 Safety Gate 시작 자세 충돌 버그 (2026-12-03, 우회)
- 현상: 충돌 검사 끈 설정에서도 "start in collision"으로 거부.
- 수정(로컬, 미커밋): `recycle_safety_gate/src/checks.cpp` `start_in_collision = arm_ && limits_.check_collision && collision(from).has_value();`
- 실행은 `point_cmd/cfg/safety_gate_nocollision.yaml`(충돌 검사만 끔, 한계·속도·E-stop 유지). 또 실행 중 궤적 교체는 Gate가 거부 → 실행기는 궤적 끝까지 기다린 뒤 다음 명령.

### I-027 관절·그리퍼 한계 (2026-12-03, 우회)
- 로컬 값: joint1 ±π/2(배선 보호, 실측 아님), joint2 하한 −2.95, joint3 하한 −1.75, 그리퍼 −0.10~0.15. 상세 표는 `docs/urdf_issues_for_team.md` 2절.
- 팀 develop(df2ff25)과 충돌 → 병합은 팀 결정 대기.

### I-028 관절 영점과 URDF 불일치 (2026-12-03, 열림)
- 근거·영향·요청 사항은 `docs/urdf_issues_for_team.md` 1절. 팀이 URDF 수정 예정, 라이다 1~2 cm 뒤로 이동 가능.

### I-029 ACT 실행 중 카메라 프레임 끊김 (2026-12-04, 열림)
- 실행: `point_cmd/act_runs/20261204_111542` (페트 명령). cycle 10 뒤 새 프레임 6 s 없음 → `HOLD(stale_frame)`, 팔 정지, 그리퍼 안 닫음.
- 원인 미확인(Wi-Fi 영상 전송 정지 추정). 할 일: 재발 시 view_cam 창도 멈추는지, Pi 쪽 카메라 Hz 확인.

### I-030 두 물체 장면 집기 위치 빗나감 (2026-12-04, 열림)
- 실행: `act_runs/20261204_101558` (종이팩 명령, 페트 함께). Lens 중심 (344, 271) = 종이팩(정답). 닫기 직전 joint1 0.853 — 단독 성공 두 번(0.770, 0.793)보다 4~5° 왼쪽. 그리퍼 닫은 뒤 0.0151 > 기준 0.0133 → 빈손(`DONE(empty)`), 사용자 확인 "미끄러짐".
- 같은 장면 재시도 `act_runs/20261204_103024`: `DONE(holding)`(닫은 뒤 0.0074), joint1 0.825.
- 원인 후보(미검증): 시연이 모두 물체 1개, 놓인 위치 차이, 시도마다 편차.

### I-031 ACT가 조준 방향을 무시 (2026-12-04, 열림)
- 실행: `act_runs/20261204_111542` (페트 명령, 페트 오른쪽·종이팩 정면). Lens 중심 (554, 262) = 페트(정답), 조준 joint1 0.802 → 0.447(−20°). ACT 접근 중 joint1 0.45 → 0.58 → 0.66 → 0.75 → 0.79로 정면 복귀(종이팩 방향).
- 근거: 학습 시연 대부분 joint1 0.7~0.85(정면). 옆 위치 시연은 몇 개(ep105·109·111·213·215 등 최솟값 0.28~0.56).
- 해석(의견): ACT가 영상·class로 방향을 정하기보다 "정면으로 가서 집기"를 학습.
- 대책 후보: (1) joint1은 Lens 조준값 고정, ACT는 joint2~4만 사용 (2) 좌우 위치·방해 물체 섞은 시연 추가 후 재학습 (3) 닫기 직전 Lens 재확인.


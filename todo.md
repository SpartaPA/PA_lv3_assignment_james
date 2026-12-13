# 논의·결정 필요 (TODO)

코드는 아래 항목마다 **임시 기본값**으로 동작하게 만들어 두었습니다. 결정되면 설정이나 코드를 바꿉니다.
끝난 항목은 지우지 않고 맨 아래 **[완료 항목](#완료-항목)** 으로 옮깁니다 (절 번호는 그대로 — 다른 문서가 "todo.md 15절" 처럼 참조).

> **지금 우선순위 (2026-12-03): [20절 남은 일 — 중요도 순](#20-남은-일--중요도-순-2026-12-03)** (근거·경과는 19절).
> 마감: 12/13 23:59 까지 main 에 반영한 커밋으로 12/14 시연. 1~18절은 받침대·전방 D435 전제로 쌓은 기록이라 발제 기준으로 다시 볼 것.

## 1. 카메라가 팔이 집는 영역을 못 봄 — 파지 방식
- 사실: 현재 D435 장착(데크 앞, 수평)에서 시야는 x ≥ 약 0.40 m, 팔이 바닥 물체를 집는 곳은 차체 옆 |y| ≈ 0.19~0.24 m 등 (`tools/analysis/reach_fov.py`). 겹침 0.
- **현재 구현 (임시)**: 보고 → 접근 → 보지 않고 집기 (`recycle_mission`).
  1. 0.55 m 앞에서 재관측해 odom 기준 위치 확정
  2. 물체가 차체 옆 `grasp_cell` 에 오도록 odom 으로만 이동
  3. 그 자리에서 PICK (그리퍼가 끝까지 닫히면 빈손으로 판정)
- 위험: 오도메트리·회전 오차가 그대로 파지 오차가 됨. 실물에서 오차 측정 필요.
- 대안: (a) 손목 카메라(Pi 카메라)로 최종 정렬, (b) D435 마운트 재설계, (c) 재관측 거리 단축(최소 측정거리 실측 후).
- **결정 (2026-12-01, 사용자): 손목 카메라는 추후에 단다 (대안 a).** 지금은 위 임시 방식 유지.
  - 달 때 할 일: 장착 위치·해상도 결정 → URDF/Isaac 장면에 카메라 추가 → 최종 정렬(파지 직전 보정) →
    VLA 입력을 손목 영상으로 (7절: 전방 D435 로는 파지 영역이 안 보여 VLA 가 물체를 못 봄)
  - VLA 시연 녹화·추가 학습은 손목 카메라를 단 뒤에 하는 것이 맞음 (입력 영상이 바뀌면 다시 녹화해야 함)
- **발제 (2026-12-02): 손목 D435 가 정해짐** — 3D 위치는 손목 D435 관측을 촬영 시각 TF 로 로봇 좌표로. 위 "추후" 결정을 대신함.
  남은 일 (URDF·Gate 에 손목 카메라 반영) 은 19절.
- 결정할 것: 허용 파지 오차.

## 2. 2D 탐지기 (YOLO 는 보류 — 필요할 때 다시 도입)
- **결정 (2026-11-30):** YOLO 는 당분간 쓰지 않는다. 코드에서 제거했다 (`recycle_perception_py` 의 yolo_detector).
  필요해지면 다시 넣는다. 인터페이스(`/recycle/detections_2d`, vision_msgs/Detection2DArray)는 그대로라
  어떤 탐지기든 이 토픽만 내면 localizer·mission 이후는 바뀌지 않는다.
- 현재 탐지기:
  - 시뮬레이션: `sim_color_detector` (색 기반, **시뮬레이션 전용**), 발제 경기장은 `region_item_detector` (깊이·높이, 학습 없음)
  - 실물: **없음** — 실물 미션을 돌리려면 탐지기 결정이 먼저 필요하다.
- 실물 후보 (논의 필요):
  1. 깊이 기반 바닥 위 물체 분할 (평면 제거 + 클러스터, 학습 불필요) → 후보 상자 → VLM 으로 분류
     (17절의 `region_item_detector` floor 영역 — 덩어리 나누기·주축 — 이 이 방식의 시작점)
  2. VLM 이 직접 상자 좌표를 내는 방식 (qwen 계열 grounding, 정확도·속도 측정 필요)
  3. YOLO 커스텀 학습 (캔/페트/우유팩 데이터 수집·라벨링 필요) — 다시 도입할 경우
- 실행 위치: 2D 탐지는 노트북 GPU, `object_localizer` 는 Pi (깊이 원본은 Pi 안에서만). Pi ↔ 노트북 시계 동기화(chrony) 필수.
- 추론 지연이 1 s 를 넘으면 localizer 의 ApproximateTime 큐(30)를 넘어 짝을 잃는다 → 큐를 늘리거나 Cache 방식 검토.
- D435 원본은 Wi-Fi 로 보내기 어려움 (640×480 컬러+깊이 30 fps ≈ 0.5 Gbps). 기본 15 fps, 컬러는 compressed.
- 이전 YOLO 구현 요약 (다시 만들 때 참고): ultralytics / OpenCV-DNN ONNX 백엔드, letterbox·YOLOv8 출력 디코드·NMS,
  `class_map` 으로 모델 라벨 → can/pet/carton, 최신 프레임만 처리. COCO 사전학습에는 bottle 만 있음.

## 3. 인식 모델 / VLM
- VLM: `vlm_verifier` (Ollama, 기본 qwen3-vl:4b vision (2026-11-30 변경: Space1 종이팩 이미지에서 qwen3.5:4b 는 3/3 other, qwen3-vl:4b 는 3/3 carton, 응답 1.1 → 2.5 s)). mission 이 재관측 후 1회 묻는다 (`use_vlm`).
  첫 호출 약 11 s (모델 로딩), 이후 약 0.5 s (qwen3.5:4b 기준). 모델 상주 VRAM 약 3 GB (qwen3.5:4b 측정, RTX 5060 8 GB).
- 측정 (2026-11-30, RTX 5060 8 GB, Isaac GUI 실행 중): qwen3-vl:4b 상주 VRAM 3.6 GB (`ollama ps`), Isaac 창과 함께 GPU 전체 약 6.6 GB (`nvidia-smi` 6761 MiB), 종류 판단 약 2.5 s.
  자연어 지시 해석(sim/say.py, JSON 스키마) 16개 문장 모두 정답, 3~17 s. `ollama show` 기준 thinking 기본 켜짐이라
  `think: false` 를 줘도 추론 토큰이 나옴 → `qwen3-vl:4b-instruct` 로 비교 (아래).
- **qwen3-vl:4b-instruct 비교 (2026-12-02, RTX 5060, Isaac 없이 GPU 단독, `sim/say_bench.py`):**
  | 모델 | 명령 해석 정답 (18문장) | 해석 중앙 / 최대 | 첫 적재 | VRAM |
  |---|---|---|---|---|
  | qwen3-vl:4b (지금 기본) | 17/18 ("저거 치워" 37.6 s 뒤 빈 답 → JSON 오류) | 5.35 / 37.6 s | 7.1 s | 3.6 GB |
  | qwen3-vl:4b-instruct | 18/18 (문장당 2회 모두) | 0.96 / 1.33 s | 2.9 s | 3.6 GB |
  - 물체 판단(vlm_core PROMPT)은 남은 이미지가 빈 방 1장뿐: 4b 는 3/3 carton (오답), instruct 는 3/3 other (정답), 7~17 s → 0.4 s.
    **캔·페트·종이팩 자르기 영상으로는 아직 비교 못 함** → Isaac 에서 `save_crops_dir` 로 자르기를 모아 비교한 뒤 vlm_verifier 기본 모델 결정
  - **적용 (2026-12-02):** 명령 해석만 `SAY_MODEL=qwen3-vl:4b-instruct` (sim.env, 비우면 VLM_MODEL). 물체 확인·장면 질문은 qwen3-vl:4b 그대로.
    두 모델이 번갈아 올라감 (각 3.6 GB) → Isaac 과 함께면 Ollama 가 하나를 내렸다 다시 올림 (약 3~7 s). 물체 판단 비교 뒤 하나로 합칠지 결정
  - `sim/say.py interpret()` 가 JSON 이 아닌 답에 예외로 죽던 것 → 되묻기(clear=false)로 고침
- 시뮬레이션의 단순 도형은 VLM 이 `other` 로 답한다 → 시뮬레이션 기본은 기록만 (`--vlm-enforce` 로 적용).
- ~~실물에서 VLM 판단을 적용할지~~ → 발제가 정함: 모호·부재는 보류 + 이동·집기 차단 (19절, `feat/vlm-select-hold`).
- 결정할 것: 모델 크기, 노트북 VRAM 배분 (VLM·VLA 가 8 GB 에 같이 올라가는지 — 19절).

## 3-1. 깊이 ROI
- ROI(bbox 중앙 50%) 깊이 중앙값을 쓴다. 작은 물체는 배경이 섞여 배경 깊이가 나올 수 있다.
  (표면 → 중심 보정은 완료 — 완료 항목 10-1)

## 4. 물체 자세와 그리퍼 방향
- OpenManipulator-X 는 손목 회전(roll) 축이 없음 → 위에서 집을 때 손가락 방향이 팔 방향으로 고정됨.
  누운 캔·병은 축 방향에 따라 못 잡을 수 있음.
- 현재: 받침대는 클래스별 고정 파지. **바닥에 떨어진 물체만** 깊이 점의 주축(PCA)으로 방향을 추정해 차체 자세로 정렬한다 (17절).
  받침대 위 물체(특히 종이팩, 10-3)의 방향 정렬은 아직 없음.

## 5. 수거함 위치·높이, 실물 지도
- `recycle_mission` 의 `bin_pose` 는 비어 있음 → 비어 있으면 그 사이클을 명확한 메시지와 함께 실패 처리.
- `manipulation.yaml` 의 놓기 자세 `drop` 은 차체 왼쪽 옆 z=0.20 m 를 가정. 수거함 높이에 맞춰야 함.
- Nav2 를 쓰려면 실물 지도 필요 (현재 Isaac 지도만 있음). Cartographer 는 이 컨테이너에 없음.

## 6. 측정이 필요한 값
- 2026-12-03 실측 완료 → 완료 항목 6. 남은 측정 (joint1 축 x 재확인, 오도메트리) 은 20절.
- Gate 속도·가속 상한 (`ros2/recycle_bringup/config/drive_speed.yaml` — 시뮬레이션 기준 값. 실물 첫 시험은 낮춰서)

## 7. VLA (공식 요구사항)
- **정정 (2026-12-01):** 이전에 "VLA 는 시연 데이터가 없어 제외" 로 적었으나, 기준선 upstream main(9fbf0c1) 의
  `learning/` 에 VLA 가 이미 있다 (처음 검토 때 이 폴더를 확인하지 않은 누락).
  - `policy.py --kind vla`: SmolVLM2-500M(고정) + Waffle 행동 헤드, 행동 축별 257 구간 (RT-2 방식). 체크포인트 `learning/checkpoints/waffle-hf-vla.pt`
  - `hf_examples.py`: Hugging Face OpenMANIPULATOR-X 집기 시연 가져오기. `ros_policy.py --record`: 텔레옵 시연 녹화
  - `ros_policy.py --policy … --execute`: 실시간 추론 → `cmd_vel`·`arm_controller/joint_trajectory`·`gripper_controller/joint_trajectory`
    (범위·스텝 제한, 오래된 관측·0.45 s 넘는 추론 버림). 이 토픽 이름은 우리 Safety Gate 가 가로채는 이름과 같다 → recycle_bringup 이면 Gate 경유
  - upstream 평가: Isaac 블록 집기 0/8 → 지금 체크포인트로는 집지 못함
- **Gate 경유:** 연속 스트림 모드로 99/99 통과 (완료 항목 7). 남은 점: 사인파 추종 지연 평균 0.10 rad (주기 12 s) / 0.16 rad (주기 6 s),
  원인 미확인 (Isaac 구동 vs JTC 교체)
- **페트병 시험 (2026-12-01, Isaac, 미션 미연결 단독):** upstream ros_policy.py 그대로 + Gate 스트림 모드, 바퀴는 remap 으로 막음.
  - 파지 자세: 카메라에 벽만 보임 (병은 차체 옆). 그리퍼 예측 0.015 고정, 병 이동 0
  - 관측 자세 (받침대 정면 0.5 m, VLM "페트병" 정답 6.8 s): 323 프레임 · 적용 322 · Gate 거부 0, 추론 평균 0.045 s.
    그리퍼 예측 0.015 고정 (닫지 않음), joint1 0.86 rad 로 병에서 멀어짐, 병 이동 0 → **집기 0/2**
  - GPU: Isaac 2.2 GB + qwen3-vl 4.4 GB 상주 중엔 VLA 가 CUDA OOM. VLM 을 내린 뒤에야 실행됨
  - 실행 방법 (작성자 PC, docker): Isaac Lab venv 의 torch 를 isaacRosDocker:/root/vla_py 로 복사 + ~/git/mpx/.learning-deps,
    HF 캐시 SmolVLM2-500M-Video-Instruct (rev 4cde9d2) 를 /root/.cache/huggingface 로 복사 (다운로드 없음), HF_HUB_OFFLINE=1
  - 결론: 지금 체크포인트로는 어댑터를 붙여도 늘 계산 기반 파지로 되돌아감 → 손목 카메라(추후 장착 결정, 1절) 뒤 시연 녹화·추가 학습
- ~~없는 것 = VLA 어댑터~~ → 어댑터는 PR #9 로 들어감 (완료 항목 19). 미션 연결은 `feat/mission-vla-approach` (19절).
- **남은 것:** 우리 물품 시연 녹화·추가 학습 (손목 D435 영상으로), 접근 허용 오차 결정 (19절).
- ~~vla.sh: Gate 가 스트림을 거부해도 `stream.enabled` 파라미터는 true 로 보임~~ → 고침 (2026-12-02, 완료 항목 12)
- 참고: `feature/open-instruction-vla` 브랜치 (KNOWN_ISSUES 5) 는 여기에 LLM 지시 루프·강의 자료를 더한 것으로 별개.

## 8. upstream(waffle-mpx-lyrical) 수정이 필요한 안전 문제
- 통신 오류 시 팔 토크 OFF 로 낙하, write() 단계 클램프 없음 → upstream 수정 필요 (KNOWN_ISSUES #1, #2).
- 이 저장소에서는 건드리지 않음. 누가 어떻게 고칠지 결정 필요.

## 9. 미션 동작 정책 (구현 중 나온 항목)
- **서 있는 / 누운 물체:** search 모드는 세 클래스 모두 "누운 물체를 위에서" (grasp_cell [-0.06, 0.215], 높이 0.03 m). 서 있는 물체는 옆 파지라 cell 이 y≈0.28~0.33 m 로 다르다. 인식이 자세를 알려 줄지 결정 필요 (바닥에 떨어진 물체는 높이로 서 있음/누움을 구분 — 17절).
- **y 여유 ±2.5 cm:** 위 파지 가능 영역이 좁고 차체와 물체 틈이 약 3 cm. 오도메트리 오차가 바로 실패·접촉으로 이어진다. 실물 오차 측정 후 판단.
- **bin_pose 가 비면:** 지금은 그 클래스를 목표로 고르는 순간(움직이기 전) 실패 처리. 집은 뒤 놓을 곳이 없는 상황을 막기 위함.
- **물체를 든 채 실패:** TO_BIN·PLACE 실패 시 RECOVER 는 들고 있으면 운반 자세(CARRY)를 유지하고 정지 (빈손이면 HOME). 놓고 접을지·재시도할지 정책 결정 필요 (13절).
- **LiDAR 와 바닥 물체:** LiDAR 높이 약 0.13 m(base_scan) 라 누운 캔·팩은 전방 장애물 검사에 안 잡힐 수 있다. `scan_yaw_offset_rad` 0 가정 — 실물 확인.
- **Ctrl-C 종료:** mission 노드를 끌 때 0 명령을 보장하지 못한다 → Gate 의 입력 timeout(0.3 s)·heartbeat 로 멈춘다. 미션 실행 시 `require_heartbeat:=true` 권장.
- **mock 통합:** mock 그리퍼는 물체가 없어 항상 "빈손" 이라 TO_BIN·PLACE·VERIFY 는 가짜 팔 서버로만 확인됨 (결과는 완료 항목 9).

## 10. Isaac 시뮬레이션에서 측정된 파지 실패 원인 (2026-11-30)
ground truth 로 잰 원인 중 아직 남은 것 (조치한 것은 완료 항목 10):
- **위에서 집기 허용 오차가 손가락 방향으로 약 ±7 mm** (그리퍼 최대 약 78 mm vs 페트·캔 몸통 65~66 mm). 오도메트리·인식 오차가 이보다 크다.
- **오도메트리:** 차체 마찰 보정 후에도 회전 시 yaw 오차 약 0.8 % (284° 에 2.3°). 실패 후 재시도에서 접근 방향이 바뀌면 물체 축과 팔 방향이 어긋난다 (#4, 손목 회전 없음).
- 실패한 PICK 이 물체를 밀어 위치가 바뀐다 (재시도 시 측정 위치와 실제가 다름). 받침대 밖 바닥으로 떨어진 경우는 17절에서 바닥부터 찾음.
- 검토할 방향: 최종 접근 직전 근거리 재관측(손목 카메라), 그리퍼 열림 폭 실측.
- **놓기 문제 (미해결, 10-1):** 우유팩이 손가락 사이에 끼어 열어도 안 떨어짐 (축 기준으로 돌아가 대각선 ≈85 mm > 최대 열림 ≈78 mm 로 추정). 페트는 놓을 때 튕겨 나감.
  놓기 자세 45° → 60° 로 바꿨으나 우유팩은 그대로. 팔 단독 시험 성공률은 반복 측정 필요.
- **종이팩이 모서리로 잡힘 (미해결, 10-3):** 손가락 간격 74 mm (폭 55 mm, 24° 돌아감 → 55·(cos24+sin24)=72.6 mm). 운반 50 s 쯤 미끄러져 낙하.
  제안: 탐지에서 윗면 점으로 팩 방향(90° 주기) 추정 → 팔 접근 방향을 맞추도록 로봇을 받침대를 따라 앞뒤로 옮김 (joint1 각 = 90°+δ).
  **설계 변경이라 논의 후 진행.** 17절의 주축 추정(`DetectedObject.axis_yaw_rad`)은 받침대 물체에도 이미 나온다.
- **운반 중 물품이 손에서 빠짐 (미해결, 10-3·13·15-2):** 시뮬레이션 물리. 강성 400·손가락 마찰·운반 속도 절반·운반 각가속 0.5 를 넣어도 캔은 빠짐.

## 11. 다음 할 일 (2026-11-30 밤 정리, 논의 후 진행)
- **페트병 몸통 가운데 파지** (뚜껑 → 몸통): 그리퍼 열림 손끝 간격 86 mm > 몸통 65 mm (양쪽 여유 약 10 mm, URDF 계산).
  뚜껑(30 mm) 파지는 병이 늘어져 손 안에서 돌고 미끄러짐 (truth.jsonl). 팔 단독 시험(`sim/run.sh --pick-test`)부터.
  걱정: 여유 10 mm vs 인식 오차 2~4 cm, 실물 빈 페트병 눌림.
- **LiDAR 자기 필터**: 든 물체(특히 늘어진 페트병)가 LiDAR 높이를 지나 Nav2 가 자기 물체를 장애물로 보고 출발 못 함 (76 s 정지).
  **2026-12-01 재확인:** 뚜껑을 쥔 페트병(z 0.13)이 로봇 옆 7 cm 에서 LiDAR 에 잡힘 → collision_monitor 감속·"Failed to make progress"·spin 실패 반복
  → 수거함 가는 Nav2 300 s 시간 초과 → 든 채 정지. 페트병 수거의 다음 막힘 (집기는 2/2 성공)
- **Space3 입구 (폭 약 0.7 m) Nav2:** 집을 자리 앞까지 166~180 s ("Failed to make progress" 3회 후 도착). 받침대 면 선택·pre-pose 위치, 좁은 곳 MPPI 설정 확인 필요
  팔·물체 영역 점을 지운 /scan_filtered 를 Nav2(costmap·AMCL·collision_monitor) 에. 미션의 전방 검사·collision_monitor 는 /scan 그대로 (Safety Gate 에는 장애물 검사 없음).
- **운반 중 손에서 빠짐**: 13·15-2절의 다음 후보 (닫는 목표를 물체 폭 근처로, contact offset·손가락 충돌 형상 확인, 운반 구간 10 Hz 기록).
- **종이팩 방향 정렬** (모서리 파지, 10절), **qwen3-vl:4b-instruct** (thinking 없는 버전, 명령 해석 3~17 s → 1 s 목표. 2026-12-02 받아 비교 — 3절).
- **VLA 어댑터 (공식 요구사항)**: upstream `learning/` VLA(SmolVLM2-500M) 를 미션에 연결 — 7절 참고.

## 12. 코드 검증 팀 지적 (2026-12-01) — 남은 것
- **실물 전 필수 (미해결):** 물리 E-stop, `/cmd_vel` 출처 중재(mux), 미션 후진이 collision_monitor 를 안 거침
  (VLA 바퀴 출력은 어댑터가 성분별로 거부 — PR #9, 완료 항목 19)
  (후진 검사 각도는 `reverse_half_angle_deg` 로 분리, 기본 ±15° 그대로 — 실물에서 조정), 바퀴↔팔 인터록,
  JTC path/goal tolerance 없음, 같은 DOMAIN 에서 /safety/internal/* 직접 발행 가능, `require_heartbeat` 기본 false (실물은 true 로)
- **다음 (미해결):** 미션 tick 로직 테스트(대기열·abort·떨어뜨림 흐름 — 받침대 전제라 18절 발제 뒤),
  vlm_allows 가 다른 종류 답을 통과시킴(전부 수거 모드, 결정 보류), 스트림 사인파 추종 지연 원인
  (Gate 노드 수준 테스트는 2026-12-02 추가 — 완료 항목 12)

## 13. 운반 중 낙하 대응
- 결과 (round_001, 4 사이클): 종이팩 수거함 넣기 성공. 페트병: 들어 올린 직후 빠짐. 캔: 한 번은 최종 접근 막힘, 한 번은 운반 중 낙하
- 캔 낙하 분석 (truth.jsonl): 차체 약 0.06 m/s 로 천천히 가던 중, 그리퍼 0.0005 (간격 약 49 mm, 캔 66 mm) → 갑자기 -0.009.
  손가락이 원통에 파고든 채 쥐다가 튕겨 나간 것으로 보임.
  **정정 (15절):** 이후 두 실행(11:13, 11:53)의 캔 낙하는 모두 수거함으로 출발하며 제자리 회전하는 중이었음. 17절에서 운반 각가속을 낮춰도 같은 구간에서 빠짐
- 다음 후보: 닫기 목표를 물체 폭 근처로 (꽉 누르지 않기), 접촉 오프셋·손가락 충돌 형상 확인, 원통은 몸통 가운데 높이로 쥐기
- 정책: 물품을 든 채 수거함 이동이 실패하면 미션 정지 (다른 받침대로 가지 않음). 재시도할지 결정 필요

## 14. 종이팩 앞 정지·모든 구역 순회 — 남은 문제
- 종이팩은 그리퍼가 열린 채 다가가며 밀어 기울게 함(높이 0.070→0.094) → 놓침 (15-4). 캔은 운반 중 낙하 (13절).
  (원인 분석과 고친 내용은 완료 항목 14)

## 15. 실패 원인 분석 — 캔·페트병·종이팩 (2026-12-01, 코드 수정 없음)
근거: sim/runs/*/truth.jsonl (1 Hz 실제 위치·그리퍼·차체 기울기), mission.log. 시뮬레이션 그리퍼·물리 결과라 실물과 다를 수 있음.
(15-1 종이팩 집은 뒤 동작·운반 중 빈손 검사는 완료 항목 15)

### 15-2. 캔 (0/3)
- 쥐기는 됨: 닫은 뒤 그리퍼 0.0012 로 들어 올려 z 0.246 까지 안정, 받침대에서 후진하는 동안도 그대로
- 빠지는 때: **수거함으로 출발하며 제자리 회전하는 중** (11:13 실행 t 454→472 차체 yaw −0.03 → −0.69, 11:53 실행 t 434→445
  yaw −0.02 → −0.78). 두 번 모두 그 순간 차체 기울기 최대값이 0.0026 → 0.043~0.052 rad 로 튐. 캔은 바깥쪽으로 0.2~0.4 m 날아감
- 해석 (정정, 17절): 운반 각가속 0.5 rad/s² 를 넣어도 같은 구간에서 빠짐. 회전 관성력(약 0.003 N)은 쥐는 힘(약 4 N)에 비해 무시할 크기라
  **회전 가속이 아니라 접촉·물리 솔버 쪽 원인으로 추정**
- 기록이 1 Hz 라 회전 속도·가속 최대값은 못 봄 → 운반 구간을 10 Hz 로 기록 (`TRUTH_HZ=10 sim/run.sh`, 17절에서 가능해짐)
- 후보: 닫는 목표를 물체 폭 근처로(꽉 눌러 생기는 침투·튕김 확인), 손가락 충돌 형상·contact offset 확인, 운반 자세를 몸 안쪽·낮게

### 15-3. 페트병 (0/2)
- 지금 파지: 뚜껑(지름 30 mm, z 0.192~0.210, 볼록 분해 충돌 형상)을 손가락 중간으로 옆에서 집음 (p3_assets.GRASP)
- 11:13 실행: 열린 채(0.018) 다가가는 동안 병이 0.070 → 0.080 m 들림 (손가락이 병을 밀어 올림) → 닫으니 −0.0066 (거의 끝까지,
  뚜껑과 닿는 면이 작음) → 들어 올리며 병이 옆으로 7 cm 흔들림 → 1 s 뒤 −0.009 (놓침) → 바닥에 누움
- 11:06 실행: 뚜껑을 −0.0029 로 쥐고 들어 올려 0.45 m 운반까지는 버팀 (수거함 가는 길 Nav2 실패로 정지. 그 뒤 낙하는 실행 종료 시점으로 보임)
- 해석: ① 접근 경로가 병(또는 어깨)을 건드림 — 인식 오차 2~4 cm 에 비해 뚜껑 30 mm 는 여유가 없음 ② 뚜껑만 쥐면 병 몸통(205 mm)이
  아래로 매달려 진자처럼 흔들림 → 들어 올릴 때·움직일 때 빠짐
- 후보: 몸통 가운데 파지(손끝 간격 86 mm vs 몸통 65 mm, 양쪽 약 10 mm, 4·10절), 접근을 물체 앞에서 한 번 멈춰 재관측 후 마지막 수 cm,
  들기 속도 낮추기

### 15-4. 종이팩 (1/3 → 사용자 실행에서 추가 성공)
- 실패 2 (11:53): 열린 채 다가가는 동안 0.070 → 0.094 m 들리고 옆으로 1.5 cm 밀림 → 닫았을 때 놓침
- 페트병과 같은 유형: **열린 손가락이 물체를 먼저 건드린다.** 접근 마지막 구간의 위치 오차(인식 2~4 cm + odom) 와 손가락 두께가 원인 후보.
  손목 카메라(1절, 추후 장착)가 있으면 마지막 정렬로 해결할 문제
- 받침대 위에 누운 종이팩(높이 0.055)은 height_classes 밖이라 unknown → 집지 않음 (17절에서 확인, 이전부터 있던 한계)

## 16. 마스터 노드 구조로 재구성 (2026-12-01 사용자 승인, 미착수)
지금 mission_manager(약 2,500줄, 17절 뒤)가 /cmd_vel, Nav2 액션 2개(navigate_to_pose · compute_path_to_pose), AMCL 재보정 서비스,
footprint·/speed_limit·Nav2 파라미터(az_max), /odom, /scan, /recycle/objects · /recycle/bin_objects · /recycle/floor_regions,
/recycle/vlm_check, /arm_task, /manipulation/holding 을 전부 직접 다룬다. 영역별 마스터를 두고 미션은 마스터들과만 주고받게 한다.

| 마스터 (C++) | 옮겨 올 것 (지금 미션 안 코드) | 미션과의 인터페이스 (새로) |
|---|---|---|
| navigation_master | Nav2 호출, 받침대 경로 길이 순위, odom 정밀 이동, 멈춤 감지, AMCL 재보정, footprint·운반 중 속도·각가속 제한, 전방·후방 장애물 검사 | action `/navigation/go` (목표 종류: 받침대 관측 · 파지 자세 · 수거함 접근 · 후진, 운반 중 여부), srv `/navigation/rank` |
| perception_master | 관측 프레임 모으기·묶기(merger), 위치 확정(재관측), VLM 확인 호출, 수거함 안 확인, 떨어뜨린 곳 바닥 영역 | action `/perception/observe` (받침대·수거함·바닥 → 확정된 물체 목록 + VLM 판정) |
| manipulation_master | 지금 arm_task_server 정리 (운반 중 빈손 감시 `/manipulation/holding` 은 17절에서 이미 들어감) | action `/arm_task` (그대로), topic `/manipulation/holding` (그대로) |
| mission_manager | 작업 대기열, 받침대 기억, 상태 기계, 확인 실패 정지, 떨어뜨림 복구 순서, 기록만 남김 | — |
| Safety Gate | 그대로 (마스터가 아니라 모든 모터 명령 앞의 검사기) | — |

진행 순서 (단계마다 Isaac 회귀로 지금 동작 — 종이팩 수거, 받침대 기억, 지시 검증, 떨어뜨림 감지 — 이 그대로인지 확인):
0. 미션 코드 분석 · 인터페이스(.action/.srv) 정의 (30~40분)
1. navigation_master (1.5~2시간)  2. perception_master (1~1.5시간)  3. manipulation_master (holding 은 옮기기만, 20분)
4. 미션 정리 + 전체 회귀 2~3회 (1~1.5시간)  5. HTML 1장 구성도·2장 인터페이스·README (40분)   → 합계 약 5~6시간
위험: 미션 로직을 옮기며 지금 되는 동작이 깨질 수 있음 → 단계별 회귀 필수. 끝나면 docs/overview2.html 에 반영.

## 17. 운반 중 떨어뜨림·바닥 다시 집기 (lcy001, 2026-12-01) — 결과와 남은 일
(구현 내용은 완료 항목 17)

### Isaac 결과 (round_001, can 지시 4회 + 종이팩 2회, truth 1 Hz)
- 운반 중 낙하 2회 모두 **즉시 감지** (그리퍼 −0.009, truth 1 Hz 기준 낙하한 같은 초) → 정지 → 바닥 탐색 시작
- 바닥 재발견: 낙하 0.48 m 지점의 캔을 위치 오차 약 2 cm 로 찾음. 크기 검사로 높이 0.238 m 장애물 면을 버림
- **바닥 다시 집기는 아직 성공 사례 없음:** 시뮬레이션의 누운 캔이 멈추지 않고 굴러 (1.15 m, 벽에서 0.12 m 까지) 벽 쪽 파지 자세만 남음 →
  전방 장애물로 실패
- PICK 때 캔이 받침대 뒤 바닥으로 밀려 떨어지는 경우 확인 (0.3~0.8 m) → PICK 빈손도 바닥부터 탐색
- 종이팩 2회: ① 운반 각가속 0.5 — 집기 성공, 수거함 가는 길 장애물(blocking) 옆에서 Nav2 "Path validation failed (pose 0)"
  반복 → 180 s 시간 초과 → 든 채 정지 (안전 처리 정상). ② 비교용 각가속 1.0 — PICK 에서 들어 올린 뒤 받침대 위로 빠짐 → 바닥 탐색
  (자리 7곳 중 4곳 Nav2 거부, 1곳 90 s 상한) → 못 찾음 → 받침대 탐색 복귀 → 받침대에 누운 팩은 unknown → DONE.
  **각가속 0.5 가 ①의 원인인지는 확인 못 함** (②가 운반까지 가지 못함)

### 남은 일 (리뷰 팀 지적 포함)
- 각가속 0.5 와 종이팩 운반 Nav2 실패의 관계 — 같은 조건 반복 측정
- 바닥 다시 집기 성공 확인: 구르지 않는 물체(종이팩)로 시험, 시뮬레이션 바닥·캔 굴림 마찰(rolling friction) 확인
- 벽 가까이 누운 물체: 축 정렬 자세가 벽 쪽뿐이면 바로 정지 (지금은 시간 상한 300 s 까지 시도)
- 바닥 물체를 Nav2 costmap 에 임시 장애물로 (LiDAR 높이 0.13 m 아래라 복구 주행 중 밟을 수 있음)
- 관측 자리 시야 검사 (벽 너머 자리 제외, /map 레이캐스트). 탐색 영역 1.4 m 안 다른 물품을 떨어뜨린 종류로 볼 위험 (길이 검사로 일부만 거름)
- 바닥 탐색이 길다 (종이팩 ②에서 약 200 s): 갈 수 없는 자리를 Nav2 경로 계획으로 먼저 거르기
- 운반 중 spin 복구 동작(behavior_server rotational_acc_lim)은 각가속을 낮추지 않음
- floor_grasp_* 의 시작 시 IK·바퀴 간섭 검사 (stations 는 check_grasp_ik=false)
- 사이클 집계: 떨어뜨린 물품 하나가 사이클 2개 (실패 1 + 다시 집기)
- 이전 run.sh 로 띄운 docker 프로세스는 pgid 파일이 없어 새 정리 코드가 못 끔 (한 번 수동 정리)
- ~~console.sh 창을 닫았는데 run.sh 가 남은 경우~~ → 감시자로 고침 (2026-12-02, 완료 항목 17)

## 18. 경기장(미로)·URDF 확정 대기 — 발제 확인 결과 (2026-12-02)
(발제가 답한 항목은 완료 항목 18 로 옮김)
- 아직 모르는 것: 경기장 배치 (7개 후보 중 1일차 추첨), 수거함 높이, 통로 폭.
- 받침대가 없어져 바닥 탐지·바닥 집기(17절 `region_item_detector` floor 영역, `floor_grasp_*`)가 주 경로가 됨.
  받침대 전제 코드 (받침대 면 선택·관측 기억, 16절 마스터 노드 재구성, 사이클 집계) 는 손대지 않음 — 최소 미션 범위 밖.
- 파지·운반 물리 튜닝 (10·13·15절) 은 실물 파지 시험 뒤 다시 판단.

## 19. 프로젝트 3 발제 대응 — 남은 일 (2026-12-02)
근거: `project3overview.md` (발제), `docs/mission_spec_v1.md` (명세 v1), `docs/test_plan_v1.md`.
최소 미션 결정 (2026-12-02): 집는 물품 1종·세움만 전체 공정, 나머지 종류는 VLM 장면용 방해물, 눕힘은 VLA 비교 시험만,
VLA 는 '접근' 담당, 수량 1·수거함 고정.

### 19-1. 코드
- VLM 판정 재계산 도구 → PR #31, VLA 어댑터 시험 간헐 실패 → PR #29 (완료 항목 19, 머지 대기)
- Safety Gate 손목 카메라 충돌 판정 → PR #33, SLAM 지도 연결 → PR #35 (완료 항목 19, 머지 대기)
- 빌드: 컨테이너 isaacRosDocker. 저장소 안에 로봇 패키지가 들어온 뒤(#15) 공용 `/root/lv3_ws/src/waffle-mpx-lyrical` 과 패키지 이름이 겹치므로
  저장소만 복사한 별도 작업 공간(`/root/ws_<이름>`)에서 `colcon build/test --packages-up-to recycle_bringup recycle_mission recycle_perception_py recycle_vla`.
  알려진 실패: `Collision.StationSideGraspPregraspClear`·`PlannerVsGate.StationSideGraspFullSequence` (#15 손끝 길이, 받침대 측면 파지 — 20절).
- **문서:** 이 파일·`docs/overview2.html`·팀 공유 페이지 갱신 (20절)

### 19-2. 결정 필요 (지금은 막아 두는 기본값)
- 배치 허용 오차 (`tools/metrics/metrics.yaml` 비어 있음)
- 성공으로 인정할 재시도 횟수 (`success_allowed_retries`)
- VLA 접근 허용 오차: (A) 15 mm 유지 + 재학습 / (B) 30~50 mm 로 넓히고 남은 거리는 계산으로 보정
  (지금 체크포인트는 Isaac 집기 0/8 이라 15 mm 면 평가 회차가 모두 실패할 가능성 — 검토 팀 지적)
- 집을 물품 1종 (실물 파지 시험 뒤)

### 19-3. 실물·실행 환경에서만 할 수 있는 것
- 실제 qwen3-vl 이 `unmarked` 를 제대로 답하는지·seed 재현성, Ollama `/api/tags` digest 형식 (#12)
- VLA 접근 sim 전체 공정 (`VLA_APPROACH=1 sim/console.sh` + `sim/vla.sh --serve`), 실물 관절 속도 잡음·멈춤 기준(0.05 rad/s, 0.3 s), 정렬 상한 0.25 rad 실측 (#14)
- ~~실측 반영·바퀴 간격 재측정~~ → 2026-12-03 완료 (완료 항목 6). base_footprint = 두 구동 바퀴 축 중심의 가운데 아래 바닥 점
- 실물 SLAM 지도 생성·저장 + 실측 거리 비교, 경기장 경계 (`arena_real.yaml`) → 반사 필터의 임시 경계를 대체
- 아크릴 벽에 비친 물체가 D435 깊이에서 어떻게 나오는지 (벽 너머 깊이 / 깊이 없음)
- ~~손목 D435 를 URDF·Safety Gate 충돌 모델에 반영~~ → URDF #15, Gate PR #33 (완료 항목 19). 손가락 그리퍼 간격은 실측(완료 항목 6)
- Isaac 에서 Nav 가 장애물 앞에서 실제로 멈추는지 (MPPI), Nav 시험 러너·임시 기준값 실물 확인
- VLM 과 VLA 가 8 GB GPU 에 같이 올라가는지
- 12절 실물 전 필수 항목 (물리 E-stop, `require_heartbeat:=true` 등)

### 19-5·19-6. 실측 기준 URDF 확인 (2026-12-03)
→ 완료 항목 19-5·19-6 으로 옮김. URDF 는 바꾸지 않음 (허용 범위 안이거나 로봇별 차이). 남은 확인은 20절.

### 19-4. 마감 직전
- `contributions.md` 작성
- 코드를 `project3/` 로 옮기기 (마지막 날)

---

## 20. 남은 일 — 중요도 순 (2026-12-03)
> **2026-12-13 갱신**: 아래 표는 12-03 기준이다. 그 뒤 바뀐 것: 바닥 수거 확정(7·18절 받침대 전제는 보류), 집기는 ACT+IK(papimon·pa3), 수거함은 AprilTag 실시간 관측, main 병합 완료(PR #159).
> 현재 미해결·미수행 목록은 [KNOWN_ISSUES.md](KNOWN_ISSUES.md) 상단과 [docs/submission_index.md](docs/submission_index.md) §5 를 본다.
마감 12/13 23:59 (main). 종류: 코드 = 실물 없이 가능 / 실물 = 로봇·경기장 필요 / 결정 = 사람이 정할 것.

| 순위 | 할 일 | 종류 | 왜 | 관련 |
|---|---|---|---|---|
| 1 | **집을 물품 1종 결정** → 실물 파지 시험 | 결정·실물 | 파지 위치·VLA 허용 오차·시험 장면이 모두 여기에 달림. 그리퍼 여유: 캔 9, 페트 11, 종이팩 좁은 면 26 mm | 19-2 |
| 2 | **수거함·바닥 수거 구역 좌표를 SLAM 지도 좌표로**, 지도와 실측 거리 비교 기록 (SLAM 지도 연결은 #35 완료) | 실물 | 발제 필수 (지도 실측 비교). 경기장 배치가 정해져야 함. `project3_arena.yaml` 은 옛 미로 | 5·19-3 |
| 3 | **실물 전 필수 안전** (물리 E-stop, `require_heartbeat:=true`, `/cmd_vel` 중재, 바퀴↔팔 인터록) | 실물·코드 | 팔·주행을 사람 옆에서 돌리기 전 | 12 |
| 4 | **VLA 실물 접근 시험** + 접근 허용 오차 결정 (A 15 mm / B 30~50 mm + 계산 보정) | 실물·결정 | 발제 필수 (안 쓰면 15점 0). 지금 체크포인트 Isaac 집기 0/8 | 7·19-2 |
| 5 | **VLM 정상·모호·부재 실물 장면** 각 1개 이상 (qwen3-vl 이 unmarked 를 제대로 답하는지 포함) | 실물 | 발제 필수 | 3·19-3 |
| 6 | **Nav 장애물 정지 → 재계획 → 우회** 실물 단위 시험 | 실물 | 발제 필수. 새 미로 기준 좌표로 | 19-3 |
| 7 | **새 미로(#20) 기준 Isaac 정리**: `sim/make_mission_params.py`·`p3_assets.py`·시나리오가 받침대(`STANDS`) 전제라 #20 뒤 실행 안 됨 (`KeyError: STANDS`), 바닥 물품 배치(round JSON pose·z·pitch)로 다시 | 코드 (설계 변경) | Isaac 회귀 시험을 못 돌림 | 18 |
| 8 | **전체 공정 회차 기록 + bag 재현** (`recompute_vlm.py`·`vla_recompute` 로 다른 팀원 재계산) | 실물 | 발제 필수 (자율 성공률·사이클 타임·처리량) | 19 |
| 9 | 결정: 배치 허용 오차(`metrics.yaml`), `success_allowed_retries` | 결정 | 지표 판정 기준 | 19-2 |
| 10 | **joint1 축 x 재측정** (실측 −94 vs URDF −80 mm, J 점 불확실) | 실측 | 맞으면 집기 목표가 14 mm 앞뒤로 빗나감 | 완료 6 |
| 11 | 페트 `grasp_inward_m` 0.04 재확인 (500 ml 기준 값, 실물 170 mm) | 실물 | 물품 치수 실측 반영(#30) 때 그대로 둠 | 완료 6 |
| 12 | VLM 과 VLA 가 8 GB GPU 에 같이 올라가는지 | 실행 | Isaac 때 VLA CUDA OOM 기록 | 3·7 |
| 13 | 아크릴 벽 반사가 D435 깊이에서 어떻게 나오는지 | 실물 | 반사 필터 근거 | 19-3 |
| 14 | 바퀴 반지름 32 vs 33 mm (거리 약 3 %), footprint 앞 끝 125 vs 실측 75 mm, LiDAR 높이 145 vs URDF 132 mm | 결정 | 오도메트리는 측정 안 하기로 함 | 완료 6 |
| 15 | 마감: `contributions.md`, 코드를 `project3/` 로, `docs/overview2.html`·팀 공유 페이지 갱신 | 문서 | 12/12~13 | 19-4 |
| — | 받침대 전제 Isaac 튜닝·마스터 노드 재구성 (10·11·13~17절) | 보류 | 발제가 바닥 수거로 바뀌어 최소 미션 범위 밖 | 18 |

# 완료 항목

위 절에서 옮겨 온 것. 번호는 원래 절 번호.

### 10. FINAL_MOVE "이동 시간 초과 (구간 2)" (간헐) — 원인 찾고 고침 (2026-12-01)
- 원인 (Isaac 페트병, truth 10 Hz): 목표 7 cm 앞에서 진행 방향을 yaw_tolerance(0.03 rad) 까지 맞추려다, 가까운 목표라 조금만 움직여도
  방위가 바뀌어 방향이 −1.23 ↔ −1.36 rad 를 1 s 주기로 진동 → 60 s 시간 초과
- 고침: 목표가 `near_goal_drive_m`(0.10 m) 안이면 heading_tolerance(0.15 rad) 안에서 바로 직진하며 보정. "가까우면 방향 보정 끔" 거리도
  하드코딩 0.05 → `steer_off_distance_m`. 단위 테스트 `Motion.NearGoalDrivesWithinHeadingTolerance`
- 확인: 같은 자리(Space3 페트병)에서 마지막 직선 접근 14 s 로 통과 → PICK 성공

### 3-1. 깊이 ROI
- 위치가 물체 표면이라 중심과 반지름만큼 차이 → localizer `center_offsets` (시선 방향으로 반지름만큼, 10-1), region_item_detector 높이 클래스별 `center_offset`

### 7. VLA — Gate 경유 (2026-12-01)
- Isaac, VLA 모델 없이 같은 형식 명령 (5 Hz · 점 1개 · 0.25 s · 스텝 ≤ 0.07 rad). 전: 100/100 거부 (첫 점 0.25 s < 0.5 s, 앞 궤적 실행 중 거부)
- Safety Gate **연속 스트림 모드** 추가 (`stream.enabled`, launch `safety_stream:=true`, 기본 꺼짐):
  점 1개 + 현재값 대비 팔 ≤ 0.1 rad · 그리퍼 ≤ 0.006 m 일 때만 첫 점 하한 0.2 s, 스트림 걸음끼리만 교체,
  액션 경로(arm_task_server) goal 은 끊지 않음, 0.5 s 끊기면 취소(현재 위치 정지). 한계·구간 속도·충돌·NaN 은 그대로
- 후: 99/99 통과, 끊김 정지 0.62 s, 액션 동작 중 스트림 5/5 거부·액션 완료. 단위 테스트 Stream 3개
- 실물 차단 (17): `use_sim_time` 또는 `stream.allow_hardware` 일 때만, `mode:=hardware safety_stream:=true` 는 launch 거부

### 9. 미션 동작 정책
- **위치 기준점:** 물체 축 중심까지 반지름 보정 → localizer `center_offsets` 로 (10-1)
- **mock 통합 결과 (2026-11-30):** 실제 Gate·arm_task_server·mock 컨트롤러로 SEARCH→…→PICK→RECOVER→재시도→제외→DONE 확인, Gate 거부 0건

### 10. Isaac 파지 실패 원인 — 조치한 것
- **10-1 파지 개선 1차 (2026-11-30, `sim/run.sh --pick-test`):**

  | 원인 (측정) | 조치 |
  |---|---|
  | 물체 축을 팔 방향으로 두면 로봇 쪽 끝이 바퀴(y≈0.153)와 겹침 → 시작부터 캔이 15 cm 굴러감 | `grasp_cell` 을 물체 **중심** 위치로 바꾸고 바깥으로 (캔 0.23, 페트 0.27, 우유팩 0.225). 시작 시 로봇 쪽 끝 검사 (`object_length_m`) |
  | 페트는 중심이 팔 도달 범위(y≈0.19~0.24) 밖 | 중심에서 4 cm 안쪽을 집음 (`grasp_inward_m`) |
  | 차체 옆 낮은 곳에서 8 cm 위로 들기가 IK 불가 | 들기 높이·각도 후보 (8 → 6 → 4.5 cm, 90°~45°) |
  | 관절 공간 보간으로 내려가며 물체를 침 | 물체 위 높은 점 + 수직 하강 중간점 2개 |
  | 인식 위치가 물체 표면 | localizer `center_offsets` (시선 방향으로 반지름만큼) |
  | Isaac 에서 가벼운 물체가 튕겨 나감 | 시뮬레이션 물리 안정화 (objects.json) |
  | 시뮬레이션이 실시간의 약 0.7 배 → 실제 시계 기준 제한 시간이 먼저 끝남 | mission·arm_task 의 동작 제한 시간을 ROS 시계로 (실물에서는 같음) |
  | 시뮬레이션 그리퍼가 물체를 파고듦 | 시뮬레이션 그리퍼 최대 힘 8 N (실물은 전류 제한) |

  결과: 캔·페트·우유팩 모두 들어올린 시도가 있음 (각 1~2회)
- **10-1 확인(VERIFY) 허점** ("원래 자리에 없음" 만 봄) → stations 모드는 수거함 안 영역 탐지로 확인 (10-3), 놓기 전 빈손 검사
- **10-2 전체 미션 재측정:** 개선 전 3/8 → 전체 수정 후 PICK 5/5, 3/3. 이동 실패(직선 이동이 장애물을 못 돌아감) →
  **수거함·받침대 이동을 Nav2 로** (`use_nav2`, 발제 경기장 지도), 정밀 이동만 odom 직선
- **10-3 발제 경기장 전체 실행 (round_001):**

  | 발견 | 조치 |
  |---|---|
  | "성공" 2건이 실제로는 운반 중 낙하 | 빈손 판정을 들어 올린 뒤·놓기 전에도 (arm_task). 운반 중 감시는 17 |
  | VERIFY 오탐 (AMCL 23 cm 어긋남, 수거함 영역이 벽 안쪽 면에 딱 맞음) | 수거함 영역 벽에서 2.5 cm 안쪽 (`make_map.py BIN_MARGIN`), AMCL 갱신 0.1 m/0.1 rad, 멈춰서 `/request_nomotion_update` (`relocalize_s`) → AMCL 평균 오차 3.8~5.4 cm |
  | 실패 뒤 받침대 전부 건너뜀 (Nav2 시간 초과를 SEARCH 상태 시간으로 잼) | Nav2 목표를 보낸 시각부터 (`nav_elapsed`) |
  | 수거함 옆에서 Nav2 출발 실패 (code 6) | 수거함 옆에서 실패하면 확인 자세까지 odom 으로 물러난 뒤 SEARCH |
  | 수거함 앞 Nav2 목표 실패 (code 6) | `bin_approach_pose` 를 Nav2 목표로, 마지막은 odom |
  | PICK 직후 받침대 옆 제자리 회전으로 캔이 받침대를 침 | PICK 뒤 회전 없이 0.40 m 후진 (`pick_backout_m`, 뒤쪽 LiDAR 섹터) |
  | 운반 중 회전이 Gate 한계보다 큼 | MPPI·spin 을 Gate 이하로 (이후 `drive_speed.yaml` 한 곳으로) |
  | FINAL_MOVE "이동 시간 초과" 원인 미확인 | 시간 초과 때 단계·남은 거리·방향 오차 로그 |
  | 동적 footprint (빈손일 때도 넓은 footprint) | 운반 중에만 넓은 footprint 를 costmap `footprint` 토픽으로 (`footprint_topics`) |

### 11. 다음 할 일 중 끝난 것
- 떨어뜨린 뒤 빈손 footprint → `/manipulation/holding` 으로 즉시 빈손 footprint·속도 (17)

### 12. 코드 검증 팀 지적 (2026-12-01) 중 고친 것
- Gate 응답 전 액션 취소 유실 · 스트림 velocities 거부 · 부동소수점 경계 · E-stop 뒤 중복 정지
- 팔 서버 닫기 실패를 "집음" 으로 보고 → 실패 (`gripper_still_open`)
- 미션: 물품을 든 채 다음 받침대로 감 → 정지, 실패로 IDLE 이 되면 대기 작업 취소, 정지·시작 때 이전 단계 표시 초기화 / Nav2 vx_min / run.sh 정리 두 번
- 정지 키워드는 VLM 없이 바로 정지·E-stop (say.py, 14), console.sh 정리 (KILL·프로세스 그룹·HUP/TERM, 14)
- (17) heartbeat 끊길 때 실행 중 팔 궤적 취소, 스트림 모드 실물 차단, empty_hand 순수 함수 테스트, odom 끊김 SEARCH↔RECOVER 무한 반복,
  DONE 에서 대기 작업 시작 실패 시 남은 작업 버림, 대기열 순서 역전, run.sh 가 같은 컨테이너의 다른 ros2 작업까지 끝냄
- (2026-12-02) **Gate 노드 수준 테스트** `recycle_safety_gate/test/test_gate_node.py` (실제 safety_gate + 가짜 FollowJT 서버, ROS_DOMAIN_ID 격리):
  바퀴 제한·끊김 정지, 팔 통과·관절 한계 거부·실행 중 중복 거부, E-stop latch·실행 중 궤적 취소·reset, joint_states 오래됨 거부,
  heartbeat 끊김 → 실행 중 궤적 취소(1.5 s 안)·새 goal 거부·복구 뒤 다시 수락, 스트림 거부 표시, 실행 중 파라미터 변경 거부. 7개, 3회 반복 통과
- (2026-12-02) **Gate 파라미터 표시**: 실물에서 스트림 모드를 거부하면 `stream.enabled` 를 false 로 되돌림 (vla.sh 가 켜진 줄 알던 문제),
  실행 중 `ros2 param set` 은 전부 거부 (값만 바뀌고 동작은 그대로라 오해 — 예: base.max_linear). 바꾸려면 launch 인자로 재시작

### 13. 운반 중 낙하 대응 (2026-12-01) — 반영
- sim/objects.json gripper_stiffness 150 → 400, grip_friction 1.2 (손가락·발제 물품, combine max, recycle_scene.py)
- mission carry_speed_scale 0.5 (든 동안 odom 이동 + Nav2 /speed_limit), navigation.launch.py movement_time_allowance 30 s
- 종이팩 수거함 넣기 첫 성공 (실제 위치 확인)

### 14. 종이팩 앞 정지·모든 구역 순회 (2026-12-01, 사용자 지적)
- 원인 1 (정지): VLM 확인이 "other" → 대상 지정 수거라 제외 → 조용히 DONE. 새 프롬프트(받침대 위, 태그 무시, 종류별 모양): 어긋난 자르기 5/5 carton (이전 3/5)
- 원인 2 (순회): 본 내용을 기억하지 않아 매번 순회
- 고침: (A1) sim/say.py 지시 검증 — clear/reask, 문장 근거 검사(종류·구역·장소), "저거" 류·전부 수거 확인, 멈춤·위험은 VLM 없이
  (A2) 대상 지정 수거에서 VLM 불일치면 정지 + "다시 지시해 주세요" (console.sh 가 [미션] 으로 띄움)
  (B) 받침대 관측 기억 → 다음 지시는 본 곳으로 바로, 없던 곳은 건너뜀 (Isaac: 캔 지시에서 Space1·3 건너뛰고 Space2 직행 확인)
  (C) 주행 속도 recycle_bringup/config/drive_speed.yaml 하나로 (Gate·Nav2·mission), 약 2배: Nav2 0.26 m/s·1.0 rad/s, 미션 0.20·1.0
- console.sh 를 닫았는데 run.sh 가 남은 일 → stop_sim 에 강제 종료·HUP 처리

### 15-1. 종이팩을 집은 뒤 수거함으로 가는 것 (사용자 질문)
- 정상 흐름: 하나씩 원칙 — 집으면(PICK) 바로 그 종류 수거함으로 이동(TO_BIN) → 놓기(PLACE) → 수거함 앞 0.75 m 로 물러나 카메라로
  안에 들어갔는지 확인(VERIFY) → 다음. 13:55 실행: 종이팩이 종이팩 수거함 안 (0.24, 1.92) 에 들어감 (실제 위치 확인)
- 그 실행 끝의 "VERIFY 실패: odom 끊김" 은 확인 도중 Isaac 을 닫아서
- 운반 중 빈손 검사가 없던 결함 → 17 에서 `/manipulation/holding` 으로 운반 중 감시, 즉시 정지·RECOVER

### 17. lcy001 (2026-12-01) — 구현
- (2026-12-02) console.sh 창을 닫아도 run.sh 가 남던 문제: 별도 세션 감시자가 console.sh 가 사라지면 run.sh 를 TERM → 60 s 뒤 그룹 KILL.
  가짜 run.sh 재현: 원래 console.sh 는 SIGKILL 뒤 85 s 넘게 남음 / 고친 뒤 SIGKILL 7 s · HUP 2 s · TERM 무시하는 run.sh 67 s 에 정리
- 빌드: `recycle_manipulation` 이 git 에 없는 빈 `config/` 를 설치하려 해 새로 clone 하면 빌드 실패 → 고침
- 미션: odom 끊김 → 팔 정리 뒤 정지 / 대기 작업 시작 실패는 1 s 간격 10 회 재시도 후 사유 알리고 취소 / DONE 직후 새 지시도 대기열 뒤로 /
  후진 섹터 `reverse_half_angle_deg` 분리
- Safety Gate: heartbeat 끊기는 순간 실행 중 팔·그리퍼 궤적 1회 취소 / 스트림 모드 실물 차단
- 팔: 빈손 판정 순수 함수(`grasp_state`) + 테스트, `/manipulation/holding` (std_msgs/Bool, 10 Hz, transient_local). 운반 중 판정은
  "끝까지 닫힘" 기준만 (폭 기준은 쥔 물체가 눌려도 빈손으로 나와 오판), 새 그리퍼 샘플일 때만 debounce 에 셈
- 인식: `region_item_detector` 임시 floor 영역 (`/recycle/floor_regions`), 받침대·수거함·지도 점유 칸 근처 점 제외, 덩어리 나누기,
  `DetectedObject.axis_yaw_rad` · `length_m` (주축)
- 미션 떨어뜨림: 운반·놓기 중 holding false → 즉시 정지, 손끝 위치(map) 기록, RECOVER(빈손 footprint·속도) → 주변 바닥 관측 →
  크기·길이·축 일관성 검사, 보이는 면 → 중심 보정 → 축이 팔 방향이 되는 자세로 위에서 다시 집기 (`floor_grasp_*`) → 수거함.
  PICK 빈손도 바닥부터 보고 없으면 받침대 탐색으로. 운반 중 낙하인데 못 찾거나 `drop_timeout_s`(300 s) 넘으면 위치를 알리고 정지
- 운반 각가속: `drive_speed.yaml carry_angular_accel` 0.5 rad/s² → 미션 odom 회전 변화율 + Nav2 `FollowPath.az_max` 실행 중 변경
  (시작 때 현재 값을 빈손 값으로 읽어 되돌림)
- sim: `TRUTH_HZ` (명령줄 값 우선), docker 모드도 setsid + pgid 파일로 자기 프로세스만 정리, `CONTAINER_WS`
- 리뷰 팀 (Tester 2 · Safety Reviewer 2 · Devil's Advocate) 지적 약 25건 중 결함은 반영, 나머지는 17절 남은 일

### 18. 경기장·URDF — 발제가 답한 것 (2026-12-02)
- 받침대 없음: 물품은 **바닥**에, 같은 물품을 **세움·눕힘** 둘 다
- 카메라: **손목 D435** (1절)
- 경기장: 7개 후보 중 1일차 추첨, 지도는 **실물 SLAM** 으로 만든 것만 인정 (도면·에셋 좌표 지도 불인정)
- 수거함: 고정 위치 (최소 미션 결정)

### 19. 프로젝트 3 발제 대응 — 머지된 것 (2026-12-02)
- **#5** 발제 원문 (`project3overview.md`)
- **#6** 미션 명세 v1 · 시험 계획 v1 · `contributions.md` 틀
- **#7** Safety Gate: 바닥 여유 검사 (링크 원점 0.01 · 손끝 0.02 · 손가락 윤곽 0.005 m), 손가락 두 단 윤곽 + keepout 여유 0.01 m,
  플래너와 Gate 가 같은 충돌 검사 공유, 요청 추적 이벤트 (seq·source_stamp)
- **#8** 회차 기록: `/mission/collect` 한 번 = 회차 하나, 회차 폴더 하나 (`<root>/<run_id>/`), 결과 success·fail·cycle_limit·no_target·unconfirmed·hold·aborted,
  개입 서비스, 설정 지문, bag 녹화 정리, console.sh `:평가` / `:연습`
- **#9** VLA 어댑터 (`recycle_vla`): 접근 단계 판정 (FK 15 mm, 20 s), 범위 밖 값은 자르지 않고 거부, 바퀴·그리퍼 닫기 출력 성분별 거부,
  연속 10회 거부면 창 닫음, 실물은 접근 역할만 (ros_policy 발행자가 있으면 시작 거부), 원출력·변환값·거부 기록 (7·12절)- **#10** Nav 장애물 단위 시험 러너·판정 (`tools/nav_test`, 정지 → 재계획 → 우회·재개, 실물 속도 상한 0.15 m/s·SLAM 지도 필수, 사람 체크리스트가 주 판정)
- **#11** 지표·bag 재현 (`tools/metrics`): 자율 성공률·사이클 타임·처리량·배치 오차, VLA 판정을 원출력으로 다시 계산해 대조,
  보류 뒤 바퀴·Nav·팔 무동작을 원시 토픽으로 확인
- **#12** VLM 대상 선택·보류 + 아크릴 반사 필터: 번호 상자 영상으로 VLM 이 select/ambiguous/absent/unmarked, 반사 필터는 바깥쪽 여유,
  로봇이 경기장 밖이면 보류(지도 불일치), 벽 띠·깊이 없음·unmarked → filter_conflict 보류, 부재 기본 보류, 평가 회차 필터 끄기 거부,
  run_log 에 vlm_verdict/final_action 분리·번호 그린 영상 bag 기록. Safety·DA 검토 반영
- **#14** 미션의 VLA 접근 연결: pre-grasp 까지 VLA → 멈춤 확인 → start_from_pregrasp PICK, 평가 회차 VLA 강제
- (docs/status-1202) #12 병합 때 시험 계획 test_type 이 run_record 가 거부하는 이름(`vlm_normal`·`full_process` 등)으로 들어간 것 → `unit_*`·`full` 로,
  지표 도구 VLM 기록 필드명 `vlm_verdict`·`vlm_hold_reason` (예전 이름도 읽음)

### 6. 측정이 필요한 값 — 2026-12-03 실측 (#28, #30)
- 기입표 `tools/measure/measurements.yaml`, 판정 `check_measurements.py` (렌즈 실측이 비면 URDF 카메라 위치로 C-3 판정, #30)
- 바퀴 간격 289 mm (URDF 288, 이전 기입 282 는 잘못 잰 값), 팔 받침 좌우 0, 그리퍼 0.0191→59 / 0.0101→40 / 0.000→22 mm,
  빈손으로 끝까지 닫으면 −0.010 (18 mm) 에서 멈춤 → `gripper.empty_closed_position` (#30), 손가락 두께 7.5 mm, 오프셋 18 mm
- 손목 D435 최소 측정거리 154 mm (`d435.yaml` 0.28 → 0.154, #30), 바닥 물체 3점 오차 평균 17·최대 23 mm (URDF 카메라 위치)
- 물품: 코카콜라 250 ml 캔 50×130, 몬스터볼 소다 220 ml 몸통 48·높이 170·뚜껑 28, 초코에몽 190 ml 45×33×120 mm →
  `mission.yaml`·`perception.yaml`·`objects.yaml` 반영 (#30, 이전 값은 PR 표와 줄 주석). 누운 초코에몽은 중심(16.5 mm)이 손끝 바닥 여유 아래라 22 mm 에서 잡음
- 남은 것 (20절): joint1 축 x 재확인, 오도메트리(측정 안 함), 바퀴 반지름·footprint·LiDAR 높이 결정

### 19-5. 손목 D435 실측 (2026-12-03) — URDF 유지
원칙: 실측과 URDF 가 다르면 URDF 를 실측에 맞춘다 (`check_measurements.py` 가 DIFF 로 알려 줌, 허용 ±10 mm).
- 기준 자세 실측 관절값 `ref_joints: [-0.0015, -0.9971, 0.7332, 0.3053]` (목표 `[0, -1.0, 0.7, 0.3]`)
- 1차 측정 (렌즈 잰 자세와 관절값 읽은 자세가 같은지 불확실 → **기준 자세에서 다시 재는 중**):

  | 항목 | 실측 1차 | URDF (위 관절값) | 차이 |
  |---|---|---|---|
  | 바퀴 중심 간격 w | 290 mm | 288 mm | +2 |
  | lens_x_mm (컬러 렌즈, base_footprint 기준) | −47 | −5 | **−42** |
  | lens_y_mm | +18 | +32 | −14 |
  | lens_z_mm | 370 | 362 | +8 |
  | pitch_down_deg (휴대폰 수평계) | 35 | 30.2 | +4.8 |

  측정법: 두 바퀴 중심 아래 바닥 점 L·R, 렌즈 다림추 점 P → 로봇 치우고 w·dL·dR → y=(dR²−dL²)/(2w), x=±√(dL²−(w/2−y)²)
- 다시 재서 차이가 남으면 바꿀 곳:
  - `ros2/recycle_description/urdf/wrist_d435.xacro` — `sensor_d435` origin xyz `0.03254423 0 0.05809733`, rpy `0.0279 0.4851 0` (pitch 27.8° 는 12-02 깊이 바닥면 실측, 수평계 값과 다르면 C-3 오차로 어느 쪽이 맞는지 판정)
  - 바꾼 뒤 `tools/expand_urdf.sh` 로 `models/robot/recycle_bot.urdf` 재생성, Isaac 용 `tools/export_urdf.py`
  - `check_measurements.py` 가 출력하는 "link5→camera_link 를 xyz … rpy … 로" 값을 그대로 사용
- 최종 판정: C-3 바닥 물체 3곳 이상 (줄자 vs `measure_ros.py point`) 오차 ≤ 20 mm
- C-2 `depth_min_mm` = **154 mm** (2026-12-03, measurements.yaml 반영)
- C-3 `depth_samples` 3점 (2026-12-03, measurements.yaml 반영). **URDF 카메라 위치 기준** 줄자 대비 오차: 12·23·17 mm (평균 17, 최대 23, 목표 ≤ 20)
  - 남은 오차는 측정 방식의 한계로 설명됨: 픽셀이 팩 앞면(폭 45 mm)의 **어느 점**에 맞았는지 모름 (줄자는 팩 가운데) → 좌우 ±20 mm 불확실.
    2D 강체 보정(yaw 5.9°, 이동 26 mm)을 해도 잔차 19 mm 로 거의 안 줄어듦 → **URDF 카메라 위치를 바꿀 근거 없음, 현행 유지**
  - C-1 (줄자로 렌즈 위치) 은 재측정 안 함: C-3 이 카메라→로봇 좌표 전체를 직접 검증하므로 더 정확. 1차 C-1 값은 자세·L/R 기준이 불확실해 기록만
  - 더 정밀하게 하려면: 폭이 좁은 물체(세운 펜·막대)로 C-3 을 다시 재면 픽셀-표시점 불일치가 줄어듦 (선택)
  - 측정 도구 버그: `measure_ros.py point` 가 TF 실패 시 30 s 를 다 기다림 (`pts` 로 개수를 세서) → `cams` 로 세게 고칠 것

### 19-6. LiDAR·기타 실측 (2026-12-03)
- **LiDAR 앞뒤:** 처음 실측 +40 mm (축 앞) vs URDF −24 mm → **실물 LiDAR 를 URDF 위치(축 24 mm 뒤)로 옮김** (2026-12-03). **재측정 −30 mm (좌우 −3) → URDF −24 와 6 mm, 허용 안 — URDF 그대로.**
  높이: 창 가운데 약 145 mm (바닥 기준) vs URDF 132 → 옮긴 뒤 높이도 다시 확인, 다르면 `recycle_bot_base.urdf.xacro` `scan_joint` z 수정
  - #18 SLAM 지도는 LiDAR 가 +40 에 있을 때 만든 것이면 다시 만들어야 함
  - **LiDAR 방향: 정면 물체가 scan 에서 +1.9° (왼쪽) 로 보임 → LiDAR 가 위에서 볼 때 시계 방향으로 약 2° 돌아가 있음.**
    2 m 에서 약 7 cm. **결정 (2026-12-03): 실물·URDF 모두 그대로 둠** — 조립마다 2~3° 씩 다를 수 있어 로봇별 보정은 하지 않음
  - **손목 카메라 USB 선이 LiDAR 앞(13~16 cm 높이)을 지나가 145~230 mm 거리에 가짜 장애물로 잡혔음** → 선을 팔 따라 묶어 해결.
    팔 자세(바닥 보기 등)에 따라 그리퍼·선이 다시 LiDAR 높이로 내려올 수 있음 → Nav 중 팔은 운반 자세 유지, 필요하면 LiDAR 각도 필터
  - LiDAR 레이저 높이 약 145 mm → 바닥 물품(캔 130, 종이팩 120 mm)은 LiDAR 에 안 잡힘 (카메라로만 찾고 피해야 함). 장애물 상자(200 mm)는 잡힘
- 그리퍼: 0.000 → −0.010 에서 간격이 22 → 18 mm 로 4 mm 만 줄어듦 (끝까지 안 닫힘). 집기 판정(빈손/쥠) 코드가 최소 간격 18 mm 를 알아야 함
- Isaac 물품 에셋(발제 치수)과 실물 차이: 캔 50×130 (에셋 53×134), 페트 몸통 48·높이 170 (에셋 65×210), 종이팩 45×33×120 (에셋 55×55×95)
- 바퀴 간격 289 mm (yaml 의 282 는 잘못 잰 값) → URDF 288 과 일치, 수정 불필요

### 19. 프로젝트 3 발제 대응 — 2026-12-03 올린 것
- **#28** 실측 결과 기록 (머지)
- **#29** VLA 어댑터 시험 간헐 실패 (그래프 탐색 대기, 이름 미확정 발행자 거부 명시) — 3회 통과
- **#30** 그리퍼 빈손 판정 실측 반영, 물품 치수 실측, `measure_ros.py point` 30 s 대기 버그, 측정·분석 시험을 #21 한계에 맞춤
- **#31** VLM 선택·보류 재계산 도구 (`recompute_vlm.py` + C++ `vlm_recompute`, 기록 필드 추가, `replay_check.py --vlm-recompute`)
- **#33** Safety Gate 충돌 판정에 손목 D435·브라켓 몸체 추가 (URDF box·브라켓 STL 경계 상자, 새 시험 6개),
  `wrist_floor_clearance`·`wrist_keepout_margin` 을 Gate·arm_task_server·mission yaml 에 연결,
  받침대 옆 파지 시험 2개 건너뜀 (받침대 없어짐). develop(#30) 과 통합 시험 245 tests 0 failures
- **#35** 실물 SLAM 지도를 기본으로: `recycle_navigation config/real/map/arena_slam` 설치·기본 지도, `recycle_bringup` 실물 기본 지도·초기 자세,
  미션 반사 필터 경기장 다각형을 SLAM 지도 외벽(2.28 × 1.93 m)으로, `tools/nav_test` 지도 경로. Isaac 은 에셋 지도 유지
- 확인 (코드): 미션은 주행 전 팔을 HOME/CARRY 로 보내고 PICK·PLACE 는 정지 상태, VLA 접근은 바퀴 출력 거부 →
  팔이 내려간 채 주행하는 경로 없음 (손목 카메라 선이 LiDAR 를 가리는 문제는 선 정리로 해결, 실물에서 확인)

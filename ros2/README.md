# ros2/ 패키지 지도

미션은 팀 설계 문서의 **Mission / Perception / Control 3 Master** 로 나뉜다. 이 폴더의 패키지가 어느 Master 에 붙는지,
어떤 노드를 띄우는지, 어느 launch 가 띄우는지를 한 장으로 본다. 사용법·명령은 [docs/team_guide.md](../docs/team_guide.md).

> 폴더는 아직 평평하다 (패키지 19개가 한 줄로). 아래 **묶음** 열대로 하위 폴더 (`common/ mission/ perception/ control/ safety/ platform/`)
> 로 옮기는 것은 팀원 브랜치를 정리한 뒤 별도 PR 로 한다. 그때까지는 이 표가 폴더 구조를 대신한다.

## 묶음별 패키지

| 묶음 | 패키지 | 실행 파일 (노드) | 하는 일 | 띄우는 곳 |
|---|---|---|---|---|
| **common** | `recycle_interfaces` | — | msg·srv·action (Master 간 Action 6개, MissionStatus 등) | — |
| | `recycle_kinematics` | — (라이브러리) | URDF 순기구학·IK·충돌 상자 (Gate·팔·VLA·미션 공용) | — |
| | `recycle_mission_core` | — (라이브러리) | 세 Master 공용 로직: 전이 규칙·파라미터·대상 선택·회차 기록 | — |
| **mission** | `recycle_mission` | `mission_master`, `vlm_recompute` | Mission(IDLE/RUN/COMPLETE/ERROR)·Task(SEARCH/DRIVE/PICK/PLACE/FAIL/RETRY) 상태기계, 재시도 판단, 회차 기록 | `recycle_mission/mission.launch.py` |
| **perception** | `recycle_perception_master` | `perception_master` | SEARCH (관측 병합·VLM 대상 선택·보류), PICK 전 재확인·PLACE 수거 확인 | `mission.launch.py` |
| | `recycle_perception` | `region_item_detector`, `object_localizer` | 깊이 + 지도 영역 위 바닥 물품 탐지 / 2D 탐지 + 깊이 위치 (실물 2D 탐지기 없음) | `recycle_perception/perception.launch.py` |
| | `recycle_perception_py` | `vlm_verifier`, `sim_color_detector` | **VLM** (qwen3-vl, `/recycle/vlm_select`·`/recycle/vlm_check`) / Isaac 색 탐지 | `perception.launch.py` (`vlm:=true`) |
| **control** | `recycle_control_master` | `control_master` | DRIVE·PICK(차체 정렬·VLA 접근·팔)·PLACE·RETRY 실행, `/cmd_vel`·heartbeat 발행, 팔–바퀴 인터록 | `mission.launch.py` |
| | `recycle_navigation` | `scan_filter`, `footprint_marker`, `auto_localize`, `wifi_relay` | Nav2 설정·실물 지도·AMCL 보조 (Nav2 = 경로 계획·추종) | `recycle_navigation/navigation.launch.py` |
| | `recycle_manipulation` | `arm_task_server` | 팔 작업 (`/arm_task`: IK → 궤적, 빈손 판정·`/manipulation/holding`) | `robot.launch.py` |
| | `recycle_vla` | `vla_adapter`, `vla_recompute` | **VLA** 출력 검사·변환 (`/vla/enable` 창, 원출력 기록) | `recycle_vla/vla_adapter.launch.py` |
| **safety** | `recycle_safety_gate` | `safety_gate` | 모든 바퀴·팔 명령의 마지막 필터 (속도·관절 한계·충돌·E-stop·heartbeat). 어느 Master 에도 속하지 않음 (설계 7절) | `robot.launch.py` |
| **platform** | `recycle_bringup` | `teleop`, `image_throttle.py` | 실행 진입점: `robot.launch.py`·`navigation.launch.py`(같은 도메인)·`record.launch.py`, 속도·컨트롤러 설정 | — |
| | `recycle_description` | `gripper_linkage_state` | URDF·메시 (TF 의 근원) | `robot.launch.py` |
| | `recycle_hardware` | — (ros2_control 플러그인) | OpenCR·다이나믹셀 하드웨어 인터페이스 | `robot.launch.py` |
| *third_party* | `coin_d4_driver`, `dynamixel_sdk`, `topic_based_ros2_control` | `single_coin_d4_node` 등 | LiDAR 드라이버 / 다이나믹셀 SDK / Isaac 연결 (upstream 그대로) | `robot.launch.py` |
| *firmware* | `opencr_fw` (ROS 패키지 아님) | — | OpenCR 펌웨어 바이너리·소스·업로드 도구 (`tools/dxl/opencr_dump.sh`) | — |

## 흐름 한 줄
`mission_master` → (Action) → `perception_master` (탐지기·VLM) / `control_master` (Nav2·`arm_task_server`·VLA 어댑터) → **`safety_gate`** → 하드웨어

| 설계 Task | mission 쪽 | 실제 실행 |
|---|---|---|
| SEARCH | `recycle_mission/src/tasks/search` | `recycle_perception_master/src/search` (+ 회전은 control `drive`) |
| DRIVE (OBJECT·BIN) | `tasks/drive` | `recycle_control_master/src/drive` (+ Nav2) |
| PICK | `tasks/pick` | perception `observe` (재확인·VLM) → control `pick` (차체 정렬 → VLA 접근 → 팔) |
| PLACE | `tasks/place` | control `place` → perception `observe` (수거 확인) |
| FAIL / RETRY | `tasks/fail`, `tasks/retry` | control `recover` (팔 안전 자세·물러나기) |

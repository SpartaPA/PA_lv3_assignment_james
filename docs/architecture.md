# 구조와 인터페이스 규약

## 노드와 실행 위치

| 노드 | 패키지 | 언어 | 기본 실행 위치 |
|---|---|---|---|
| waffle 하드웨어·컨트롤러, LiDAR, D435 | recycle_hardware, recycle_bringup, coin_d4_driver, realsense2_camera (저장소 `ros2/`) | C++ | Pi |
| `safety_gate` | recycle_safety_gate | C++ | **Pi** (Wi-Fi 가 끊겨도 동작해야 함) |
| `arm_task_server` | recycle_manipulation | C++ | Pi |
| 2D 탐지기 (미정, todo.md #2) / `sim_color_detector` (시뮬레이션 전용) | recycle_perception_py | Python | 노트북 GPU |
| `vlm_verifier` (VLM 작업 대상 판단, Ollama) | recycle_perception_py | Python | 노트북 |
| `object_localizer` | recycle_perception | C++ | **Pi** (깊이 원본을 Wi-Fi 로 보내지 않기 위해. 노트북은 compressed 컬러만 받고 탐지 결과만 돌려준다) |
| `mission_master` (Mission·Task 상태기계, 회차 기록) | recycle_mission | C++ | Pi 또는 노트북 |
| `perception_master` (관측 병합·대상 선택·확인 action 서버) | recycle_perception_master | C++ | Pi 또는 노트북 |
| `control_master` (주행·팔·VLA action 서버, 미션 쪽 `/cmd_vel` (+ control 이 보낸 Nav2 goal 의 collision_monitor 출력) · `/safety/heartbeat` 유일 발행자) | recycle_control_master | C++ | **Pi** (바퀴·팔 명령 경로) |

> 세 Master 는 `ros2 launch recycle_mission mission.launch.py masters:=container|process` 로 띄운다
> (container = 한 프로세스, process = 노드마다. 파라미터 `config/mission.yaml` 의 세 구역).
> 패키지: mission_master·launch·config = `recycle_mission`, perception_master = `recycle_perception_master`,
> control_master = `recycle_control_master`, 세 Master 공통 라이브러리 (노드 없음) = `recycle_mission_core`.
> 폴더 = 설계 Task (예: SEARCH → `recycle_mission/src/tasks/search` → `recycle_perception_master/src/search`). 표는 각 패키지 `README.md`.
> `colcon build --packages-up-to recycle_mission` 이 네 패키지를 모두 빌드한다.

> **실물 집기 경로 (papimon·pa3, 12-08 이후)**: 노트북의 `act_pick_server` (`tools/act_pick/`) 가 **Lens-0 서버(VLM 탐지)와 ACT 서버를 상주**시킨다.
> 탐지(Search)와 집기가 Lens 하나를 **공유**하고 (PR #111, 종류별 3회 질문 → 한 번 질문 + 분류), 집기 팔 명령은 ACT 접근 → 깊이 IK 마무리 → 닫기 → 들기 순이며
> 모두 Safety Gate 를 지난다. 로봇별 설정은 `tools/act_pick/cfg/`, 팀 집기 코드는 `tools/act_pick_pa22/` (PR #107·#110).
> pa3·pa05 는 `solo/` 미션 (Pi 는 드라이버만, Nav2 는 노트북 컨테이너) — `docs/handoff_20261212_pa3.md`.

> Pi 와 노트북에 노드가 나뉘므로 **시계 동기화(chrony)가 필요**하다. localizer 가 탐지 stamp 로 깊이·TF 를 맞춘다.

## 토픽 · 액션 · 서비스

### 명령 경로 (Safety Gate 를 반드시 지남)

| 이름 | 타입 | 발행/서버 | 구독/클라이언트 | 비고 |
|---|---|---|---|---|
| `/cmd_vel` | geometry_msgs/TwistStamped | Nav2 (collision_monitor), teleop, **control_master** | **safety_gate** | 원래 diff_drive 입력 이름. Gate 가 가로챈다. 미션 쪽 바퀴 명령은 control_master 와 control 이 보낸 Nav2 goal 의 collision_monitor 출력뿐 — mission·perception master 는 내지 않는다 (R1) |
| `/safety/cmd_vel_out` | TwistStamped | safety_gate | diff_drive_controller | recycle_bringup 이 remap |
| `/arm_controller/joint_trajectory` | trajectory_msgs/JointTrajectory | (외부) | **safety_gate** | JTC 쪽은 `/safety/internal/...` 로 remap |
| `/safety/arm/follow_joint_trajectory` | control_msgs/FollowJointTrajectory (action) | safety_gate | arm_task_server | 검사 후 `/arm_controller/follow_joint_trajectory` 로 전달 |
| `/safety/gripper/follow_joint_trajectory` | 〃 | safety_gate | arm_task_server | 검사 후 `/gripper_controller/follow_joint_trajectory` 로 |
| `/arm_task` | recycle_interfaces/ArmTask (action) | arm_task_server | control_master | pick / place / home / carry. `start_from_pregrasp` = VLA 접근 뒤 pre-grasp 에서 바로 집기 |
| `/vla/enable` | recycle_interfaces/VlaEnable (srv) | vla_adapter | control_master (Pick/MOVE_ARM_TO_PREGRASP), sim/vla.sh | VLA 접근 창. 어댑터가 VLA 원출력을 검사해 `/safety/arm/...` 로만 보냄 |
| `/vla/result` | recycle_interfaces/VlaResult | vla_adapter | control_master | 창 결과 reached / timeout / stopped / rejected |

### 안전

| 이름 | 타입 | 설명 |
|---|---|---|
| `/safety/estop` | std_msgs/Bool | true 를 받으면 latch: 바퀴 0, 팔 goal 취소·거부. control_master 도 직접 받아 Nav2·팔·VLA 취소 + 활성 goal abort (SAFETY_STOP), 해제 뒤 재개 없음 (R4) |
| `/safety/reset` | std_srvs/Trigger | latch 해제 (사람이 호출) |
| `/safety/heartbeat` | std_msgs/Empty | `require_heartbeat:=true` 이면 끊길 때 정지. control_master 가 mission 생존 신호 (`/mission/status`, `mission_lease_s`) 가 있을 때만 낸다 (R5) |
| `/safety/status` | recycle_interfaces/SafetyStatus | 상태 |
| `/safety/events` | recycle_interfaces/SafetyEvent | accept/clip/reject/stop 기록 (rosbag). 팔·그리퍼 궤적 요청(action/topic/stream)마다 accept 또는 reject 하나 + `seq`·`source_stamp`(요청 header.stamp)·마지막 점. 같은 seq 의 stop 은 둘일 수 있음 (스트림 끊김 → 취소됨). 필드 추가로 이전 bag 의 /safety/events 는 새 타입으로 디코딩 안 됨 |

### 인식

| 이름 | 타입 | 설명 |
|---|---|---|
| `/camera/color/image_raw` (또는 `/compressed`) | sensor_msgs/Image | realsense |
| `/camera/aligned_depth_to_color/image_raw` | sensor_msgs/Image (16UC1, mm) | realsense align_depth |
| `/camera/color/camera_info` | sensor_msgs/CameraInfo | |
| `/recycle/detections_2d` | vision_msgs/Detection2DArray | 2D 탐지기 (시뮬레이션: sim_color_detector). `results[0].hypothesis.class_id` = can/pet/carton |
| `/recycle/vlm_check` | recycle_interfaces/CheckObject (srv) | vlm_verifier. mission 이 재관측 후 호출 |
| `/recycle/vlm_select` | recycle_interfaces/SelectTarget (srv) | vlm_verifier. mission 이 Nav 로 물품에 가기 전 호출 (반사 필터 → set-of-mark 선택, 모호·부재면 보류 → COMPLETE(hold)) |
| `/recycle/vlm_log` | std_msgs/String (JSON) | VLM 요청·원출력·판단 기록. `run_id`·지시·입력 영상 토픽·영상 시각(`image_stamp`)·저장한 입력 JPEG 경로(`crop_path`) 포함. 같은 내용을 `<log_dir>/<run_id>/vlm_log.jsonl`, 입력 JPEG 를 `<log_dir>/<run_id>/vlm/` 에 (`log_dir` 기본 `$LV3_RUN_DIR` 또는 `~/lv3_runs`) |
| `/recycle/objects` | recycle_interfaces/DetectedObjectArray | object_localizer. frame 은 파라미터 (기본 `odom`) |

### 미션

| 이름 | 타입 | 설명 |
|---|---|---|
| `/mission/start` | std_srvs/Trigger | 사람이 시작 (전부 수거). 받아들여 시작되면 새 회차 |
| `/mission/collect` | recycle_interfaces/Collect | 대상 지정 수거. `instruction`(원문)·`interpretation`(해석기 원출력) 은 선택. 바로 시작하면 응답에 `run_id` |
| `/mission/stop` | std_srvs/Trigger | 즉시 정지 (바퀴 0, 팔 현재 위치 유지). 회차 결과 `aborted` |
| `/mission/intervention` | recycle_interfaces/Intervention | 사람 개입 기록 (종류·사유). 지금 회차를 자율 성공에서 뺀다. 로봇은 건드리지 않음. 회차 밖(끝난 뒤·시작 전)이면 거부하고 `run_id: "none"` 으로 `<log_dir>/no_run/interventions.jsonl` 에만 남긴다 (끝난 회차·다음 회차에 넣지 않음) |
| `/mission/status` | recycle_interfaces/MissionStatus | 상태 (`state` = Mission IDLE·RUN·COMPLETE·ERROR, `task`·`action`·`drive_target`) + 회차 (`run_id`, `run_active`, `run_outcome`, `interventions`). 회차 조건·설정 지문은 `/mission/run_log` 의 `run_start` 줄에만 |
| `/mission/instruction` | std_msgs/String (JSON, transient_local) | 회차를 시작한 지시: 원문·해석 원출력·종류·구역·회차 조건 |
| `/mission/run_log` | std_msgs/String (JSON) | 기록 파일 `<log_dir>/<run_id>/mission.jsonl` 과 같은 줄 (`run_start`, `cycle`, `intervention`, `mission_end`, `run_end`) — bag 재현용 |

### Master 간 action (3 Master)

| 이름 | 타입 | 서버 | 클라이언트 | 비고 |
|---|---|---|---|---|
| `/perception/search_object` | SearchObject | perception_master | mission_master | OBSERVE (방향마다 관측) · SELECT (규칙·VLM 선택·보류) |
| `/perception/observe_check` | ObserveCheck | perception_master | mission_master | TARGET (재관측·VLM 확인) · SPOT_EMPTY · IN_BIN |
| `/control/drive` | Drive | control_master | mission_master | OBJECT · BIN (nav2_approach 는 `final_pose`, around 는 수거함 둘레 자리를 하나씩) · HEADING (Search 회전) · VIEW (확인 자세) |
| `/control/pick` | Pick | control_master | mission_master | ALIGN_BASE → (인터록) → VLA 창 또는 계산 접근 → 팔 PICK. 파지 설정은 goal 로 |
| `/control/place` | Place | control_master | mission_master | 팔 PLACE (`place_pose`, around 는 `target` 점) |
| `/control/recover` | Recover | control_master | mission_master | Retry: SAFE_ARM (VLA 뒤 멈춤 확인 → HOME/CARRY) → 물러나기 |
| `/control/status` | ControlStatus (msg, 4 Hz + REJECT 마다) | control_master | mission_master | 회차 시작 검사 (odom·scan·/arm_task·E-stop·heartbeat (R10)·VLA 준비), 마지막 REJECT 사유 (`last_reject_code`·`reason`·`action`·`seq`·`run_id`·`reject_count`) |
| `/control/run_log` | std_msgs/String (JSON) | control_master | (bag) | control 이 만든 회차 기록 줄 (`vla_approach`·`vla_settle`) 을 만들자마자. 같은 줄이 Pick/Recover result `record_lines` 로 mission.jsonl 에도 (취소·abort 결과 포함) |

모든 goal 에 `run_id`·`cycle`·`seq`·`lease_s`, 모든 result 에 `success`·`code` (FailureCode)·`reason`·`failed_step`·`steps`.
control_master 안전 (R1~R11, `recycle_control_master/src/node/control_master.hpp`): 활성 goal 하나만 (팔 ↔ 바퀴 동시 goal 은 REJECT INTERLOCK,
같은 쪽은 BUSY), 팔 단계는 바퀴 0·odom 정지 `interlock_still_s` 뒤, cancel 은 바로 바퀴 0, goal lease (`lease_s`) 만료 → abort,
VLA 창 열림·창 뒤 팔 멈춤 확인 전 Drive REJECT, Drive `carrying` 과 `/manipulation/holding` 이 다르면 REJECT.
mission 쪽 클라이언트 (`recycle_mission/src/node/master_client.hpp`) 는 늦게 수락된 goal 을 seq 로 걸러 취소하고 (R11), 앞 goal 결과가 오기 전에는
새 control goal 을 보내지 않는다 (R7). control 이 goal 을 REJECT 하면 `/control/status` 의 `last_reject_*` 를 seq·run_id 로
찾아 그 FailureCode·사유를 결과로 만든다 (1 s 안에 못 찾으면 INVALID_GOAL "goal 거부"). 취소·대체한 goal 의 결과는
`poll()` 로 돌려주지 않지만 기록 줄 (VLA 접근 기록) 은 그 goal 의 회차 기록에 남긴다.

### 3 Master 구조

```
                 사람 (/mission/collect · /mission/start · /mission/stop · /mission/intervention)
                                         │
                       ┌─────────────────▼──────────────────┐  /mission/status (1 Hz = 하위 Master lease, R5·R6)
                       │ mission_master                     │  /mission/run_log · mission.jsonl (회차·사이클 기록)
                       │  Mission: IDLE·RUN·COMPLETE·ERROR  │
                       │  Task: Search·Drive·Pick·Place·    │
                       │        Fail(RetryPolicy)·Retry     │
                       └───┬─────────────────────────────┬──┘
     SearchObject · ObserveCheck (action)       Drive · Pick · Place · Recover (action)   ▲ /control/status
                           │                             │                                  │ (준비·REJECT 사유)
           ┌───────────────▼─────────┐       ┌───────────▼──────────────────────────────────┴──┐
           │ perception_master       │       │ control_master  (안전 R1~R11)                    │
           │  관측 병합·반사 필터     │       │  BaseMotion (/cmd_vel 유일) · NavClient (Nav2)   │
           │  VLM 선택·보류·확인      │       │  ArmClient (/arm_task) · VlaApproach (/vla/enable)│
           └──┬──────────────┬───────┘       │  CarryGuard · Interlock · heartbeat               │
              │              │               └──┬───────────┬───────────┬──────────────┬────────┘
   /recycle/objects   /recycle/vlm_select·    /cmd_vel   Nav2 action  /arm_task     /vla/enable·/vla/result
   /recycle/bin_objects  vlm_check (VLM)      → safety_gate            arm_task_server  vla_adapter
```

Perception 은 Control 을 부르지 않는다 (Search 회전은 mission 이 `Drive(HEADING)` 로). 데이터 주인: 물체 관측 = perception,
대상·RetryBook·수거함 위치·회차 기록 = mission (`MissionContext`, 단일 소유자), 차체 pose·든 상태 감시 = control.

| Master | 노드 · 클래스 (파일) | 서버 / 클라이언트 | 발행 | 구독 |
|---|---|---|---|---|
| mission | `MissionMaster` (`recycle_mission/src/node/mission_master.*`) · `MissionContext` · `StageRecorder` · `TaskBase` ─ `SearchTask` · `DriveTask` · `PickTask` · `PlaceTask` · `FailTask` · `RetryTask` (`recycle_mission/src/tasks/<task>/*_task.*`) · `MasterClient` | srv `/mission/*` / action client 6 개 | `/mission/status` · `/mission/run_log` · `/mission/instruction` | `/control/status` · `/safety/status` · `/safety/estop` · `/robot_description` |
| perception | `PerceptionMaster` · `SearchServer` · `ObserveCheckServer` (`recycle_perception_master/src/{node,search,observe}/`) | action `/perception/search_object` · `/perception/observe_check` | (VLM 기록은 vlm_verifier) | `/recycle/objects` · `/recycle/bin_objects` · `/mission/status` (lease) · TF |
| control | `ControlMaster` · `DriveServer` · `PickServer` · `PlaceServer` · `RecoverServer` (`GoalServer` 틀) · `BaseMotion` · `NavClient` · `ArmClient` · `VlaApproach` · `CarryGuard` · `Interlock` (`recycle_control_master/src/{node,drive,pick,place,recover,shared,safety}/`) | action `/control/drive` · `pick` · `place` · `recover` / client `/arm_task` · Nav2 · `/vla/enable` | `/cmd_vel` · `/safety/heartbeat` · `/control/status` · `/control/run_log` · footprint · `/speed_limit` | `/odom` · `/scan` · `/manipulation/holding` · `/safety/estop` · `/safety/status` · `/mission/status` (lease·회차) · `/vla/result` · `/joint_states` |

안전 R1~R11 이 코드 어디에 있나:

| 요구 | 위치 |
|---|---|
| R1 미션 쪽 바퀴 명령 = control_master 와 control 이 보낸 Nav2 goal 의 collision_monitor 출력 (stop_repeat 포함) | control `BaseMotion` · `NavClient` (mission·perception 에 `/cmd_vel` 발행자 없음, test_control_master R1). teleop·RViz 의 Nav2 goal 은 미션 밖 — 팔 단계 중이면 R3 감시가 멈춘다 |
| R2 전방 장애물·odom/scan 끊김·운반 중 낙하 | control `BaseMotion::tick` · `DriveServer` (바퀴 명령 루프 안) |
| R3 팔–바퀴 인터록, 활성 goal 하나 | control `Interlock` · `GoalServer::on_goal` (`admit`) · `ControlMaster::arm_motion_allowed`. 팔 단계 (`/arm_task`·VLA 창) 중 odom 속도가 정지 임계를 넘으면 (외부 teleop·RViz goal) `ControlMaster::arm_phase_base_motion` → halt + abort (INTERLOCK) |
| R4 E-stop 직접 구독 → 취소·abort, 재개 없음 | control `ControlMaster::on_estop` · `halt` · `abort_active`. 해제는 Safety Gate `/safety/reset` (`/safety/status estop_latched=false`) 만 — `/safety/estop false` 로는 control·mission 모두 풀지 않는다. mission 은 SAFETY_STOP 결과도 E-stop 과 같게 (aborted·IDLE), 회차 시작 검사에서 control·Gate latch 를 모두 본다 |
| R5 heartbeat 는 mission 생존 신호가 있을 때만 | control `ControlMaster::tick` · `hb_timer_` (`mission_lease_s`) |
| R6 goal lease | control `GoalServer::tick` (`lease_expired`), perception 서버도 같음. mission 은 `/mission/status` 1 Hz |
| R7 cancel 즉시 바퀴 0, 앞 goal 끝나기 전 새 goal REJECT | control `GoalServer::on_cancel` · `Interlock`, mission `MasterClient` (앞 결과 뒤 보냄) |
| R8 VLA 창은 control 만, 창 중 Drive REJECT | control `VlaApproach` · `ControlMaster::wheels_blocked`, `recycle_vla` `safe_publishers: [control_master]` |
| R9 Drive `carrying` ↔ `/manipulation/holding` | control `DriveServer::check_goal`, mission 은 Retry 결과 `holding` 으로 든 상태를 맞춤 |
| R10 heartbeat 필수 회차 검사는 control 기준 | mission `start_mission` (`/control/status heartbeat_active`) |
| R11 늦게 수락된 goal 바로 취소 (seq) | mission `MasterClient`, control `ArmClient` · `NavClient` |
| 하위 Master 사망 | mission `MissionMaster::control_lost` · `perception_lost` (`/control/status` · `/perception/status` 4 Hz 가 `master_status_timeout_s` 2 s 넘게 없음) → 진행 중 goal 을 `MASTER_LOST` 로 끝냄 (`MasterClient::set_alive_check`, 결과 시간 초과를 기다리지 않음) → `ERROR` (perception 만 죽었으면 팔 안전 자세 뒤). 회차 시작 검사도 같은 기준 |
| 든 채 다른 물체 금지 | control `PickServer::check_goal` (`/manipulation/holding=true` 면 REJECT INVALID_GOAL), mission `retry_policy` (든 채 실패 → `DRIVE_BIN`), 회차 시작 검사 (들고 있으면 거부) |

footprint·Nav2 가속의 "회차 진행 중" 은 `/mission/status` 의 상태 문자열이 아니라 mission lease (생존 신호) + 열린 회차
(`run_active`·`run_id`) + control 이 그 회차의 goal 을 받았는지로 정한다 (`ControlMaster::update_mission_active`).

#### 미션 상태기계 (3계층)

`mission_master` 는 노드 하나에서 상위 **Mission** → 중위 **Task** → 하위 **Action** 3계층으로 돈다
(전이 규칙은 `recycle_mission_core/logic/mission_logic.hpp` `next_task`, 실패 뒤 다시 할 Task 는 `retry_policy` — 순수 함수·gtest).
Task 마다 클래스 (`TaskBase` ─ `SearchTask` · `DriveTask` · `PickTask` · `PlaceTask` · `FailTask` · `RetryTask`, `recycle_mission/src/tasks/<task>/*_task.*`):
`begin()` 으로 들어가고 주기마다 `step()` 이 `TaskResult` (OK · FAIL(FailureCode·실패 Action) · ABORT(보류 등)) 를 돌려주면
`MissionMaster::finish` 가 `next_task` 로 다음을 정한다. 공통 상태는 `MissionContext`, 사이클·단계 기록은 `StageRecorder`.
Action 은 하위 Master 의 feedback.step 을 그대로 표시한다 (Search 회전·Place 확인 자세의 Drive 는 표시를 바꾸지 않음).
Task·Action 이름은 팀 설계 문서 (`recycling_robot_master_state_task_architecture.md` 4절·13절) 를 따른다.

- **Mission**: `IDLE` (지시 대기) · `RUN` · `COMPLETE` (이유 success·no_target·cycle_limit·hold — 회차 결과는 `run_outcome`)
  · `ERROR` (Retry 실패 = 사람 확인 뒤 새 지시로 다시 시작 가능 / grasp_cell 설정 오류 = 다시 시작 불가)
- **시작**: `IDLE` → `RUN` 시작 처리 (회차 조건 검사) 안에서 수거함 위치를 준비한다 (지금은 yaml `bin_pose`, Task 아님).
- **Task 흐름**: `Search` → `Drive(OBJECT)` → `Pick` → `Drive(BIN)` → `Place` → (사이클 한도 ? `COMPLETE` : `Search`).
  Search 에서 목표 없음 → `COMPLETE` (success/no_target), VLM 보류 → `COMPLETE(hold)`.
  **어느 Task 든 실패 → `Fail`** (재시도 횟수 + RetryPolicy 로 `retry_target` 결정) → `Retry` (Recover) →
  (한도 ? `COMPLETE` : `retry_target` = `Search` | `Pick` (같은 물체, 재관측부터) | `Place` (한 번 더) | `Drive(BIN)` (든 채 수거함으로 다시)),
  Retry 실패 → `ERROR`. 들고 있으면 한도여도 `COMPLETE` 하지 않고 `Place`·`Drive(BIN)` 를 이어 간다 (그 밖이면 `ERROR`).
  `retry_target` 이 `ERROR` (E-stop·lease 만료·설정 오류·하위 Master 사망·놓기 재실패) 면 control 이 살아 있고 E-stop 이 아니면
  Retry 로 팔 안전 자세 (Recover `CARRY_IF_HOLDING`, 물러나기 없음) 만 한 번 한 뒤 (실패해도) `ERROR`, 아니면 Retry 없이 `ERROR`.
  표는 `docs/mission_spec_v1.md` 12절.
  control 이 E-stop 으로 끝낸 goal (SAFETY_STOP) 은 Fail 로 가지 않고 `/safety/estop` 수신과 같게 회차를 aborted 로 닫는다 (IDLE).
  따로 확인(VERIFY) 상태는 없다 — `Pick`·`Place` 안의 확인 Action 이 결과를 검사한다.
- `Drive` 는 Task 하나를 목표(`drive_target` OBJECT = 물체 앞 standoff, BIN = 수거함 앞)만 바꿔 두 번 부른다.
  전방 장애물·운반 중 낙하 감시 (PATH_MONITOR) 는 Action 이 아니라 `FOLLOW_PATH` 중 상시 기능.
- 회차 기록: 사이클 `stages[].name` = Task 이름, 실패한 단계와 `fail_stage` = `"Task/ACTION"` (예: `Pick/MOVE_ARM_TO_PREGRASP`).
  3단계에서 필드만 더함: 사이클 `fail_code` (FailureCode 이름 — 같은 `Pick/MOVE_ARM_TO_PREGRASP` 라도 VLA 실패는 `VLA_FAILED`,
  계산 접근 pre-grasp 팔 실패는 `ARM_FAILED`) · `retry` (Fail 이 정한 다음 Task), `stages[].code`.
- `/mission/status`: `state` = Mission, `task` · `action` · `drive_target` (RUN 이 아니면 "").

| 옛 상태 (PR1 전) | 새 Task / Action |
|---|---|
| `IDLE` | Mission `IDLE` |
| — (새로) | `IDLE`→`RUN` 시작 처리 안 수거함 위치 준비 (yaml `bin_pose` 사용. 수거함 탐지는 다음 단계) |
| `SEARCH` (회전 관측·대상 선택) | `Search` / `DETECT_ITEMS` → `ESTIMATE_POSE` → `SELECT_TARGET` (VLM 대상 선택·보류 포함) |
| `STANDOFF` | `Drive(OBJECT)` / `SET_DRIVE_GOAL` → `PLAN_PATH` → `PATH_CHECK` → `FOLLOW_PATH` → `ARRIVE_CHECK` |
| `REOBSERVE` (+ VLM 종류 확인) | `Pick` / `CONFIRM_TARGET` (perception_master ObserveCheck TARGET) |
| `FINAL_MOVE` | `Pick` / `ALIGN_BASE` (control_master Pick 첫 단계) |
| `PICK` 안 VLA 접근 (`APPROACH_VLA`) | `Pick` / `MOVE_ARM_TO_PREGRASP` (VLA 를 안 쓰면 팔 PICK 의 pre-grasp 구간) |
| `PICK` (팔 집기·빈손 판정) | `Pick` / `APPROACH_OBJECT` → `CLOSE_GRIPPER` → `LIFT_OBJECT` (팔 feedback `descend`·`grasp` / `close` / `lift`·`carry`) → `CHECK_GRASP_SUCCESS` (팔 결과·빈손 판정) |
| `TO_BIN` | `Drive(BIN)` / `SET_DRIVE_GOAL` → `PLAN_PATH` → `PATH_CHECK` → `FOLLOW_PATH` (전방 장애물·운반 중 낙하 상시 감시) [→ `RELOCALIZE` → `FOLLOW_PATH`] → `ARRIVE_CHECK` |
| `PLACE` (팔 작업 하나) | `Place` / `MOVE_ARM_TO_PLACE_POSE` → `OPEN_GRIPPER` → `RETRACT_ARM` (팔 feedback `release` 에 맞춰 표시) → `CHECK_RELEASE_SUCCESS` (팔 결과 "놓음" → 빈손) |
| `VERIFY` | `Place` / `CONFIRM_IN_BIN` (`verify_method`: `spot_empty` 기본 · `bin_region`) |
| `RECOVER` | `Fail` / `CLASSIFY_FAILURE` (RetryBook + RetryPolicy) → `Retry` / `SAFE_ARM` (HOME·CARRY) → `SELECT_RETRY` (물러나기 — PLACE 다시면 안 물러남) → `retry_target` |
| `DONE` | Mission `COMPLETE` (success · no_target · cycle_limit) |
| `HOLD` (VLM 보류, 안에서는 IDLE) | Mission `COMPLETE` (hold) |
| 옛 복구 실패 → `IDLE` | Mission `ERROR` (Retry 실패, 다시 시작 가능) |
| `CONFIG_ERROR` | Mission `ERROR` (설정 오류, 다시 시작 불가) |

받침대(stations) 모드는 삭제했다 (발제는 바닥 수거). `Collect.srv` 의 `stations` 는 호환용으로 남아 있고 무시된다.

#### Pick 의 VLA 접근 (평가 회차는 항상, 연습은 `use_vla_approach`; mission_spec §8-1)

```
Pick/ALIGN_BASE → ┬ [MOVE_ARM_TO_PREGRASP] pre-grasp 목표 계산 (ArmPlanner, 회차마다 읽은 /arm_task_server 파라미터, TF ≤ 0.5 s)
                  │   → /vla/enable (approach, pick_and_place) → /vla/result (run_id 대조)
                  │   → 멈춤 확인 (/safety/status arm_busy=false + /joint_states 속도 ≈ 0)
                  │       reached        → [APPROACH_OBJECT …] /arm_task PICK (start_from_pregrasp) → Drive(BIN) …
                  │       timeout (1회)  → /arm_task HOME (관측 자세) → 창 다시
                  │       그 밖 · eval   → 사이클 실패 (fail_stage Pick/MOVE_ARM_TO_PREGRASP) → Fail → Retry (멈춤 확인 뒤 HOME)
                  │       그 밖 · practice + vla_fallback_in_practice → 개입 vla_fallback 기록 → /arm_task PICK (계산 접근, MOVE_ARM_TO_PREGRASP 부터)
                  └ 연습 + use_vla_approach=false → [MOVE_ARM_TO_PREGRASP …] /arm_task PICK (계산 접근)
```

창은 control_master 만 연다 (R8, 어댑터 `safe_publishers` 에 `control_master`). 미션 정지·Fail (control goal 취소)·E-stop 은 열린 창을 `/vla/enable(enable=false)` 로 닫는다. 열기 응답이 늦으면 닫기를 보내고, 늦게 열린 창도 닫는다.
VLA 정책은 `pick_and_place` 단일 작업 — 무엇을 집을지는 VLM 선택과 pre-grasp 목표가 정한다. VLA 실행기·어댑터 실행은 `ros2/control/recycle_vla/README.md`.

### 회차 (run)

지시 하나가 받아들여져 시작되면 회차 하나 (`/mission/start`, `/mission/collect`; 대기열에 있던 지시는 시작될 때).
회차 ID `<YYYYmmdd-HHMMSS>-<run_kind>-<번호>`. 회차 조건은 mission_master 파라미터로 시작 전에 정한다
(`run_kind` practice|eval, `test_type` full|unit_<기능>, `env` real|sim|offline, `mission_version`, `input_source`
live_camera|sim_camera|recorded|test_input — `env`·`input_source` 를 비우면 use_sim_time 으로 정함). 회차 사이에
`ros2 param set /mission_master run_kind eval` 로 바꿀 수 있고, 진행 중 회차에는 반영되지 않는다.

`run_start` 줄에는 회차 조건과 함께 설정 지문 `params` 가 들어간다: 실제로 읽은 `--params-file` (mission.yaml 등) 의
경로·sha256, 회차 시작 때 노드 파라미터 전체의 sha256 (`effective_sha256`, `ros2 param set` 으로 바꾼 값 포함),
소스 `git rev-parse HEAD` (`git_commit`) 와 `git_dirty` (clean|dirty). git 이 없거나 저장소 밖이면 `unknown`
(--symlink-install 이 아니면 설치된 yaml 이 저장소 밖이라 `unknown` 이 될 수 있다 — 그때는 커밋을 회차 표에 손으로 적는다).

결과 (`run_end.outcome`, 판정은 `decide_outcome` 한 곳):

| 결과 | 언제 | 자율 성공에 넣나 |
|---|---|---|
| `success` | 더 찾을 대상이 없어 끝났고 (요청 대상 모두 수거·Place/CONFIRM_IN_BIN 확인), 남긴 대상 0, 실패 사이클이 `success_allowed_retries` (기본 0) 이하, 관측 못 한 사이클 0 | 개입 0건일 때만 |
| `fail` | 남긴 대상이 있음 (재시도 한도·갈 수 없음), 허용보다 많은 실패, 성공 0 에 실패만, 복구(Retry) 실패 (Mission `ERROR`), 자율 동작 실패로 스스로 멈춤 (대상 지정 수거에서 재관측 뒤 VLM 확인 불일치 — `fail_stage: Pick/CONFIRM_TARGET`) | 아니오 |
| `unconfirmed` | 최종 관측을 못 해 완료를 판단할 수 없음 (Place/CONFIRM_IN_BIN 프레임 부족·시간 초과). 다른 실패가 없을 때만 (mission_spec_v1 10절) | 아니오 |
| `no_target` | 요청 대상을 하나도 찾지 못하고 끝남 (성공·실패 사이클 0. 전부 수거에서 VLM 이 모두 "대상 아님" 으로 거른 경우 포함) | 아니오 |
| `aborted` | 사람이 멈춤 (`/mission/stop`, 사람이 보낸 `/safety/estop`) 또는 노드 종료 (`reason: node_shutdown`) | 아니오 |
| `hold` | VLM 이 대상 선택 단계에서 보류 (모호·부재·VLM 오류, 이동·팔 명령 미전송). `aborted` 와 별도. `/mission/status` state=`COMPLETE`, run_outcome=`hold` | 아니오 (VLM 단위 시험에서는 모호·부재 정답 판정 근거) |
| `cycle_limit` | `max_cycles` 에 닿아 끝남 (남은 목표가 있을 수 있음). 남긴 목표가 있으면 `fail` | 아니오 |

`fail_stage` 는 실패·중단·보류한 단계 (`"Task/ACTION"`, 예: `Search/SELECT_TARGET`). 개입이 한 건이라도 있으면 `autonomous_success=false`.
노드가 Ctrl-C·SIGTERM 으로 끝나면 열린 회차를 `aborted` (`node_shutdown`) 로 닫는다. SIGKILL·전원 차단은
`run_end` 가 남지 않으므로 `sim/summarize.py` 는 회차를 `run_start` 로 세고, `run_end` 가 없으면 `aborted` (사유 모름) 로 센다.
(`/safety/estop` 은 지금 사람·say.py 만 보낸다. Safety Gate 의 자동 정지는 미션을 멈추지 않으므로 회차 결과에 들어가지 않는다.)

기록 위치: 회차 하나의 파일은 한 폴더 `<log_dir>/<run_id>/` 에 — `mission.jsonl`, `vlm/` (VLM 입력 JPEG, 회차당
`max_crops_per_run` 장, 기본 200), `vlm_log.jsonl`, `say_log.jsonl`. `log_dir` 를 비우면 `$LV3_RUN_DIR`, 없으면
`~/lv3_runs` (mission·vlm_verifier·say.py 가 같은 규칙). 회차 밖 기록은 `<log_dir>/no_run/`.

#### 회차 종류를 나중에 바로잡기

2-4 규칙: 연습 회차는 끝난 뒤 평가용으로 바꾸지 않는다. 그래서 기록 파일·bag 은 고치지 않는다.
- **연습 → 평가: 하지 않는다.** 평가가 필요하면 `:평가` (또는 `ros2 param set /mission_master run_kind eval`) 후 새 지시로 새 회차.
- **평가 → 연습 (잘못 eval 로 시작함), 단위/전체 공정 표시 착오, 무효 처리**: 원본은 그대로 두고 회차 폴더 옆
  `relabel.jsonl` 에 한 줄을 덧붙인다. 집계할 때 이 파일을 원본 위에 적용하고, 제출 표에 정정 사실을 같이 적는다.
  ```json
  {"run_id": "20261202-141503-eval-3", "field": "run_kind", "from": "eval", "to": "practice",
   "reason": "시작 전 :연습 을 잊음", "by": "<이름>", "wall": "2026-12-02T15:10:00+0900"}
  ```
  평가 회차를 정정할 때는 분모에서 빼는 것이 되므로 사유를 반드시 적는다 (⑩: 실패 회차를 분모에서 빼면 불인정).

#### 함께 맞출 것

- **PC 와 Pi 는 같은 커밋에서 `recycle_interfaces` 를 빌드한다.** MissionStatus·Collect·Intervention 필드가 다르면
  메시지 타입 해시가 달라 서로 받지 못하거나 (토픽이 조용히 비어 있음) 서비스 호출이 실패한다.
  `ros2 interface show recycle_interfaces/msg/MissionStatus` 결과를 양쪽에서 비교하고, `run_start.params.git_commit` 도 맞춘다.
- **bag 과 회차 폴더는 한 묶음으로 낸다.** bag (`~/recycle_bags/recycle_<…>/`) 에는 토픽이, 회차 폴더
  (`<log_dir>/<run_id>/` 의 `mission.jsonl`·`vlm/` 입력 JPEG·`vlm_log.jsonl`·`say_log.jsonl`, `no_run/`) 에는
  파일만 있는 기록이 있다. 다른 팀원이 재계산하려면 둘 다 필요하므로 같은 압축 파일로 제출·공유한다.

## 좌표계

- `odom → base_footprint`: diff_drive_controller. 실물 지도가 생기면 `map → odom` (Nav2/AMCL).
- 물체 위치는 `odom` 에 저장한다. 차체가 움직여도 물체는 제자리라 odom 기준이 자연스럽다.
- 팔 IK 는 `base_footprint` 기준. arm_task_server 가 TF 로 변환한다.

## 파지 전략 (기본: 보고 → 접근 → 보지 않고 집기)

D435 시야(x ≥ 약 0.40 m)와 팔 도달 영역이 겹치지 않으므로 (tools/analysis/reach_fov.py):

1. 탐색 (Search): 제자리 회전하며 `/recycle/objects` 수집 → 목표 선택
2. 대기점 (Drive OBJECT): 물체 정면 `standoff_m` (기본 0.55 m) 에 정지
3. 재관측 (Pick/CONFIRM_TARGET): N 프레임 평균으로 odom 기준 위치 확정
4. 최종 이동 (Pick/ALIGN_BASE): 물체가 base_footprint 기준 `grasp_cell` (차체 옆, 클래스별 설정) 에 오도록 odom 으로만 이동
5. 집기 (Pick/MOVE_ARM_TO_PREGRASP → … → CHECK_GRASP_SUCCESS): arm_task PICK → 그리퍼 닫힌 값으로 빈손 판정
6. 수거함 이동 (Drive BIN) → 놓기 (Place) → 원래 자리를 다시 보고 물체가 사라졌는지 확인 (Place/CONFIRM_IN_BIN)

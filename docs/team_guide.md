# 팀원 사용 안내 (docker 없이 직접 설치한 PC·Pi 기준)

미션이 3 Master · 4 패키지로 나뉜 뒤 (커밋 c8c6bab) 의 사용법입니다. 설치·빌드 자체는 [README.md](../README.md) 를 따릅니다.
구조 상세는 [architecture.md](architecture.md), 판정 기준은 [mission_spec_v1.md](mission_spec_v1.md),
실물 단계별 점검표는 [real_robot_test.md](real_robot_test.md).

> **작성자 PC 전용 (Isaac)** 표시가 붙은 것 — `sim/run.sh` · `sim/console.sh` · `sim/vla.sh` · `sim/say.py`, Isaac Sim,
> `ROS_DOMAIN_ID=99` (`sim/sim.env` `SIM_DOMAIN_ID`) — 은 Isaac Sim 과 작성자 PC 경로를 전제로 합니다. 실물 팀원은 쓰지 않습니다.

"확인 필요" 로 표시한 것은 코드·launch 로 확인하지 못했거나 실물에서 아직 돌려 보지 않은 것입니다.

## 목차

1. [폴더 구조](#1-폴더-구조)
2. [팀원이 꼭 알아야 할 변경 (공지)](#2-팀원이-꼭-알아야-할-변경-공지)
3. [실물 실행 순서 (터미널별)](#3-실물-실행-순서-터미널별)
4. [미션 ↔ VLM ↔ VLA 연동](#4-미션--vlm--vla-연동)
5. [실물 전에 아직 막혀 있는 것](#5-실물-전에-아직-막혀-있는-것)
6. [mock 으로 혼자 확인하기](#6-mock-으로-혼자-확인하기)

---

## 1. 폴더 구조

### 1-1. 미션 4 패키지 (`ros2/`)

폴더 이름 = 설계 Task (SEARCH · DRIVE · PICK · PLACE · FAIL · RETRY). 패키지는 역할별 묶음 폴더 (`common/ mission/ perception/ control/ safety/ platform/`) 아래에 있다
(패키지 이름·`ros2 run`·`ros2 launch` 명령은 그대로). 전체 지도는 [ros2/README.md](../ros2/README.md).

```
ros2/
├── mission/recycle_mission/         노드 mission_master — Mission(IDLE·RUN·COMPLETE·ERROR) + Task 상태기계, 재시도, 회차 기록
│   ├── src/node/                    mission_master.*, stage_recorder.*, master_client.hpp (하위 Master action 클라이언트)
│   ├── src/tasks/                   task_base.hpp + Task 마다 폴더
│   │   ├── search/  drive/  pick/  place/  fail/  retry/     (*_task.{hpp,cpp} — "무엇을 시킬지")
│   ├── src/tools/                   vlm_recompute (VLM 선택 기록 재계산)
│   ├── config/mission.yaml          세 Master 파라미터 (구역 mission_master: · perception_master: · control_master:)
│   ├── launch/mission.launch.py     세 Master 실행 (masters:=container 기본 | process)
│   └── test/                        세 Master 통합 시험
├── perception/recycle_perception_master/   노드 perception_master — 관측 병합·VLM 대상 선택·확인 (바퀴·팔 명령 없음)
│   ├── src/node/
│   ├── src/search/                  action /perception/search_object (OBSERVE · SELECT)          ← SEARCH
│   └── src/observe/                 action /perception/observe_check (TARGET · SPOT_EMPTY · IN_BIN) ← PICK · PLACE
├── control/recycle_control_master/  노드 control_master — 주행·팔·VLA, /cmd_vel·/safety/heartbeat 유일 발행자, 안전 R1~R11
│   ├── src/node/
│   ├── src/drive/                   action /control/drive, Nav2 goal, 운반 중 낙하 감시          ← DRIVE
│   ├── src/pick/                    action /control/pick, VLA 접근 창 (/vla/enable)               ← PICK
│   ├── src/place/                   action /control/place                                         ← PLACE
│   ├── src/recover/                 action /control/recover                                       ← RETRY
│   ├── src/shared/                  바퀴 명령 (base_motion) · /arm_task 클라이언트 (arm_client)
│   └── src/safety/                  goal 받기 전 E-stop·lease·팔–바퀴 인터록 검사 (모든 서버 공통)
└── common/recycle_mission_core/     라이브러리 (노드 없음) — 세 Master 공통
    └── src/{logic,params,select,record}/   상태기계 순수 로직·파라미터·VLM 대상 선택 규칙·회차 기록

(그 밖: control/recycle_navigation · control/recycle_manipulation · control/recycle_vla · safety/recycle_safety_gate ·
 platform/{recycle_bringup, recycle_description, recycle_hardware, third_party/, firmware/opencr_fw} — ros2/README.md)
```

| 설계 Task | mission_master (지시) | 하위 Master (실행) |
|---|---|---|
| SEARCH | `recycle_mission/src/tasks/search` | `recycle_perception_master/src/search` (+ 방향 바꾸기는 `recycle_control_master/src/drive`) |
| DRIVE | `recycle_mission/src/tasks/drive` | `recycle_control_master/src/drive` |
| PICK | `recycle_mission/src/tasks/pick` | `recycle_perception_master/src/observe` (집기 전 재확인) → `recycle_control_master/src/pick` |
| PLACE | `recycle_mission/src/tasks/place` | `recycle_control_master/src/place` → `recycle_perception_master/src/observe` (수거 확인) |
| FAIL | `recycle_mission/src/tasks/fail` | (mission_master 안에서 원인 분류·재시도 결정) |
| RETRY | `recycle_mission/src/tasks/retry` | `recycle_control_master/src/recover` |

근거: `ros2/mission/recycle_mission/README.md` "설계 Task → 폴더", 각 패키지 README.

### 1-2. 하위 노드 패키지가 어느 Master 에 붙는가

| 패키지 | 노드 | 붙는 Master | 연결 (토픽·서비스·action) | 실행 위치 |
|---|---|---|---|---|
| `recycle_perception` | `object_localizer`, `region_item_detector` | perception_master | `/recycle/objects` · `/recycle/bin_objects` 구독 | Pi (깊이 원본) |
| `recycle_perception_py` | `vlm_verifier` | perception_master | 서비스 `/recycle/vlm_select` (SEARCH) · `/recycle/vlm_check` (PICK 재확인) | 노트북 (Ollama) |
| `recycle_vla` | `vla_adapter` | control_master | 서비스 `/vla/enable`, 토픽 `/vla/result` (PICK) | 노트북 (VLA 실행기와 같이) — 확인 필요 |
| `recycle_manipulation` | `arm_task_server` | control_master | action `/arm_task`, 토픽 `/manipulation/holding` | Pi |
| `recycle_safety_gate` | `safety_gate` | control_master | `/cmd_vel` 받음, `/safety/heartbeat` 감시, `/safety/status` · `/safety/estop` · `/safety/reset` | Pi |
| `recycle_navigation` · `recycle_bringup` (navigation.launch.py) | Nav2 | control_master (`use_nav2: true` 일 때만) | action `navigate_to_pose` | 5절 참고 (확인 필요) |
| `recycle_bringup` | robot.launch.py · record.launch.py | — | 하드웨어·컨트롤러·LiDAR·D435·Gate·arm_task_server 를 띄움, 녹화 | Pi |

근거: `docs/architecture.md` 3~24·51~62행, `recycle_perception_master/src/node/perception_master.hpp:5`, `recycle_control_master/README.md`.

### 1-3. 예: Pick 을 따라가는 경로

```
mission_master   recycle_mission/src/tasks/pick/pick_task.cpp
  ├─ Pick/CONFIRM_TARGET   → action /perception/observe_check (mode TARGET)
  │     perception_master   recycle_perception_master/src/observe/observe_check_server.cpp
  │       재관측 (reobserve_*) → use_vlm 이면 /recycle/vlm_check (vlm_verifier)
  ├─ Pick/ALIGN_BASE ~ CHECK_GRASP_SUCCESS → action /control/pick
  │     control_master      recycle_control_master/src/pick/pick_server.cpp
  │       src/safety/       goal 받기 전 E-stop·lease·인터록 검사
  │       src/pick/vla_approach.cpp   MOVE_ARM_TO_PREGRASP: /vla/enable → /vla/result → 팔 멈춤 확인
  │       src/shared/arm_client.cpp   /arm_task (pick, start_from_pregrasp) → arm_task_server → Safety Gate → 팔
  └─ 결과 줄 (vla_approach·vla_settle 등) 을 mission.jsonl 에 기록 (record_pick_result)
공통 로직: recycle_mission_core/src/logic/vla_approach_logic.cpp (VLA 결과 처리), logic/grasp_check.cpp (파지 cell 검사)
```

---

## 2. 팀원이 꼭 알아야 할 변경 (공지)

| 무엇 | 전 | 지금 | 근거 |
|---|---|---|---|
| 노드 이름 | `mission_manager` 하나 | `mission_master` · `perception_master` · `control_master` | `recycle_mission/launch/mission.launch.py:78-99` |
| 파라미터 파일 구역 | `mission_manager:` | `mission_master:` · `perception_master:` · `control_master:` (키 이름은 그대로) | `recycle_mission/config/mission.yaml:1-4` |
| 옛 구역 파일 | — | `mission_manager:` 구역이 있으면 launch 가 **시작 전에 멈춤** | `mission.launch.py:47-64` |
| 노드 하나씩 실행 | `ros2 run recycle_mission mission_manager` | `ros2 run recycle_mission mission_master`, `ros2 run recycle_perception_master perception_master`, `ros2 run recycle_control_master control_master` | `recycle_mission/README.md:39-41` |
| 빌드 | `--packages-up-to recycle_mission` | **그대로** (네 패키지 모두 빌드) | `recycle_mission/README.md:37` |
| 서비스·토픽 | `/mission/*` | **그대로** (`/mission/start`·`collect`·`stop`·`intervention`, `/mission/status`) | `mission_master.cpp:116-168` |

### 2-1. 옛 파라미터 파일 옮기기

내 파라미터 파일이 아래처럼 생겼으면 launch 가 거부합니다.

```yaml
mission_manager:
  ros__parameters:
    use_vlm: true
    use_nav2: true
    can:
      bin_pose: [1.0, -0.5, 0.0]
```

키 이름은 그대로 두고, 키마다 `recycle_mission/config/mission.yaml` 에서 그 키가 있는 구역으로 옮깁니다.

```yaml
mission_master:
  ros__parameters:
    can:
      bin_pose: [1.0, -0.5, 0.0]      # 수거함·클래스 파지 설정·회차 설정 = mission_master
perception_master:
  ros__parameters:
    use_vlm: true                    # 관측·VLM = perception_master
control_master:
  ros__parameters:
    use_nav2: true                   # 주행·팔·VLA·heartbeat = control_master
```

`ros2 launch recycle_mission mission.launch.py params_file:=<새 파일>` 로 씁니다. 한 키는 한 구역에만 둡니다.
`can:` 처럼 클래스 묶음을 일부만 적어도 되는지 (나머지 키가 기본값으로 남는지) 는 확인 필요 — 안전하게는 `mission.yaml` 을 복사해 고칩니다.

### 2-2. 이전에 빌드한 작업 공간 (패키지 분리·폴더 이동 뒤 첫 빌드)

미션 4 패키지 분리 (#59) 와 `ros2/` 묶음 폴더 이동 (#60) 뒤에는 옛 빌드 결과가 옛 소스 경로를 가리켜
`CMake Error: The source directory ".../ros2/<패키지>" does not exist.` (다시 configure 하면
`... does not match the source ... used to generate cache`) 로 멈춥니다. **빌드 결과(build·install·log)를 모두 지우고 전체 빌드**합니다. `--packages-up-to recycle_mission` 만 빌드하면
bringup·Safety Gate·인식·Nav 패키지가 설치되지 않아 `robot.launch.py` 등이 "package not found" 로 멈춥니다.
저장소 폴더 자체는 옮기거나 지우지 마세요 (지우는 것은 빌드 결과뿐).

```bash
cd $WAFFLE_WS                                   # 저장소 = 작업 공간 (README "2. 빌드")
rm -rf build install log
MAKEFLAGS=-j1 colcon build --symlink-install --executor sequential   # Pi. 노트북은 MAKEFLAGS·executor 생략 가능
source install/setup.bash
ros2 pkg executables | grep -E "mission_master|perception_master|control_master"
git status --ignored ros2/                      # 옛 패키지 폴더에 남은 잔재 (개인 지도·yaml 등) 확인
```

정상이면: `recycle_mission mission_master`, `recycle_perception_master perception_master`, `recycle_control_master control_master` 세 줄.

### 2-3. 안전 동작 (바뀌었거나 꼭 알아야 할 것)

| 동작 | 내용 | 근거 |
|---|---|---|
| E-stop 해제 | **`/safety/reset` 서비스만** 풀림. `/safety/estop` 에 `false` 를 보내도 Gate·control_master 둘 다 무시 | `safety_gate_node.cpp:194-212`, `control_master.cpp:210-221` |
| 해제 뒤 | 하던 goal 을 이어 하지 않음. 새로 지시해야 함 | `control_master.cpp:77-83` |
| 팔 동작 전 정지 확인 | 바퀴 명령 0 이고 odom \|v\| ≤ 0.01 m/s, \|w\| ≤ 0.02 rad/s 가 **0.5 s** 이어진 뒤에만 팔을 움직임 (10 s 넘으면 INTERLOCK 실패) | `mission.yaml:122-128` (`interlock_*`) |
| 들고 있으면 시작 거부 | `/manipulation/holding=true` 면 회차 시작 거부 ("그리퍼에 물건이 있음") | `mission_master.cpp:448-449` |
| 미션이 죽으면 | control_master 가 `mission_lease_s` (3 s) 뒤 모든 goal abort·바퀴 0·heartbeat 중단 → `require_heartbeat:=true` Gate 가 정지 | `mission.yaml:121-124`, `mission.launch.py:16-21` |
| `masters:=container` (기본) | 한 노드가 죽으면 셋 다 죽음 | `mission.launch.py:16-18` |

### 2-4. 파라미터 바꾸기 — 어느 것이 실행 중에 바뀌는가

| 파라미터 | 실행 중 `ros2 param set` | 바꾸는 법 |
|---|---|---|
| `/mission_master` 의 `run_kind` · `test_type` · `env` · `mission_version` · `input_source` | **됨** — 다음 회차 시작 때 읽음 (진행 중 회차에는 반영 안 됨) | `ros2 param set /mission_master run_kind eval` |
| `/control_master` · `/perception_master` 의 값 (`use_vla_approach`, `use_nav2`, `use_vlm`, `vlm_select.*`, 속도·인터록 등), `/mission_master` 의 나머지 | **반영 안 됨** — 노드 시작 때 한 번 읽어 둠. `ros2 param set` 은 값만 바뀌고 동작은 그대로 | yaml 을 고치고 mission.launch 를 다시 띄움 |

근거: 회차 조건은 `recycle_mission_core/src/params/mission_params.cpp:97-104` (`read_run_meta`, 회차 시작 때 `get_parameter`),
나머지는 `control_master.cpp:28,43`·`perception_master.cpp:43` 에서 시작 때 선언·저장하고 파라미터 콜백이 없음 (`add_on_set_parameters_callback` 없음).

yaml 고치기: `--symlink-install` 로 빌드했으면 `ros2/mission/recycle_mission/config/mission.yaml` 을 고치고 다시 띄우면 됩니다.
아니면 복사본을 만들어 `params_file:=` 로 줍니다 (회차 기록 `run_start.params` 에 파일 sha256 이 남음).

```bash
cp $WAFFLE_WS/ros2/mission/recycle_mission/config/mission.yaml ~/my_mission.yaml   # 고친 뒤
ros2 launch recycle_mission mission.launch.py params_file:=$HOME/my_mission.yaml
ros2 param get /control_master use_vla_approach      # 실제로 받은 값 확인
```

---

## 3. 실물 실행 순서 (터미널별)

각 단계 아래 "정상이면" 이 보이면 다음 단계로 갑니다. **[Pi]** = 로봇 Raspberry Pi, **[노트북]** = GPU 노트북.

### 0) 공통 환경 — 모든 터미널

```bash
# ~/.bashrc 에 한 번 (README "2. 빌드" 마지막 줄)
export WAFFLE_WS=$HOME/git/PA_lv3_assignment_james      # 내 저장소 경로 (다르면 그 경로)
source $WAFFLE_WS/tools/robot_env.bash                  # ROS_DOMAIN_ID 기본 11, ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET, install/setup.bash
```

- 이 문서의 `$WAFFLE_WS/learning`·`$WAFFLE_WS/tools`·`$WAFFLE_WS/ros2` 는 **저장소 = 작업 공간** 배치 (README "2. 빌드") 기준입니다.
  README "설치" 처럼 `~/lv3_ws` 안에 저장소를 받았으면 `WAFFLE_WS=~/lv3_ws` (install/ 이 있는 곳) 이고 저장소 경로는 `~/lv3_ws/PA_lv3_assignment_james` 입니다 — 그 경로로 바꿔 읽으세요.
- **Pi 와 노트북은 같은 `ROS_DOMAIN_ID` (실물 11)·같은 서브넷.** 같은 공간의 다른 팀 로봇과는 다른 값.
- **Pi 와 노트북은 같은 커밋에서 빌드** (`git log -1 --oneline` 비교). `recycle_interfaces` 가 다르면 서로 통신하지 못합니다.
- **시계 동기화** (VLA 어댑터가 영상 나이로 창을 닫음 — `recycle_vla/README.md` "시계 동기화"): 둘 다에서
  `chronyc tracking | grep -E 'System time|Leap status'` → 오프셋 수 ms, `Leap status : Normal`.
- 시작 전 점검 (전원 스위치 손 닿기, 팔 자세, 주변 비우기) 은 [real_robot_test.md](real_robot_test.md) "0. 시작 전".

정상이면: `[robot_env] ROS_DISTRO=lyrical ROS_DOMAIN_ID=11` 출력.

### 한 줄 실행 (권장) — Pi 1줄 · 노트북 1줄 · 지시는 `tools/real/collect.sh`

아래 1)~8) 의 터미널들을 launch 두 개로 묶은 것입니다. 안에서는 같은 launch 를 그대로 부릅니다 (`recycle_bringup` 의
`pi_all.launch.py`·`laptop_all.launch.py`). 노드·토픽·기록 위치는 따로 띄울 때와 같습니다.

**ROS_DOMAIN_ID 는 각자 터미널 값을 자동으로 씁니다.** 두 launch·`collect.sh`·`ros2` 명령 모두 실행한 터미널의
`ROS_DOMAIN_ID` 를 읽고, 없으면 11. Pi·노트북은 서로 다른 컴퓨터라 번호를 자동으로 맞출 수는 없으니 **각 컴퓨터의 `~/.bashrc` 에 같은 번호를 한 번** 적어 둡니다:
```bash
echo 'export ROS_DOMAIN_ID=11' >> ~/.bashrc      # Pi·노트북 모두 같은 번호 (같은 Wi-Fi 의 다른 팀·로봇과 다르게)
```
launch 시작 때 `[domain] ROS_DOMAIN_ID=11 (이 터미널 값)` 처럼 쓴 번호를 보여 줍니다. 아래 명령 앞의 `export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:?…} &&` 는 터미널에 번호가 없으면 실행하지 않고 멈춥니다 (11 로 몰래 떠서 다른 팀원 로봇과 섞이지 않게). 그 자리에서만 바꾸려면 `domain_id:=<번호>`.

```bash
# [Pi] 로봇 구동 + 깊이 인식(region) + 지도·AMCL·Nav2 + 미션 세 Master  (= 아래 1)·2)·3)(가)·6))
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:?ROS_DOMAIN_ID 를 먼저 설정하세요} && ros2 launch recycle_bringup pi_all.launch.py                                  # require_heartbeat 기본 true
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:?ROS_DOMAIN_ID 를 먼저 설정하세요} && ros2 launch recycle_bringup pi_all.launch.py params_file:=$HOME/my_mission.yaml record:=true   # 내 yaml + 녹화 (= 7))

# [노트북] VLM + VLA 실행기 + VLA 어댑터  (= 아래 4)·5))
ollama pull qwen3-vl:4b                                                       # 처음 한 번
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:?ROS_DOMAIN_ID 를 먼저 설정하세요} && ros2 launch recycle_bringup laptop_all.launch.py vla_python:=<torch 있는 파이썬>
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:?ROS_DOMAIN_ID 를 먼저 설정하세요} && ros2 launch recycle_bringup laptop_all.launch.py vla:=false                  # VLM 만 (연습 회차, use_vla_approach false)

# [아무 PC] 지시·상태 (= 아래 8)·9))
tools/real/collect.sh eval            # 평가 회차면 지시 "전에" (되돌리기: collect.sh practice)
tools/real/collect.sh pet             # 종류 지정 수거 (can | pet | carton, 여러 개: collect.sh can carton). instruction 은 "pet 수거" 자동
tools/real/collect.sh all             # 전부 수거 (/mission/start)
tools/real/collect.sh status          # /mission/status 한 번
tools/real/collect.sh stop            # 멈춤 (대기열까지 비움)
tools/real/collect.sh estop           # E-stop (/safety/estop true)
tools/real/collect.sh reset           # E-stop 해제 (/safety/reset). 미션은 다시 지시
```

`pi_all.launch.py` 인자 (`--show-args` 로 전체). 빈 값('')인 넘김 인자는 비워 두면 그 하위 launch 의 기본값을 씁니다.

| 인자 | 기본 | 뜻 |
|---|---|---|
| `domain_id` | '' | 비우면 실행한 터미널의 `ROS_DOMAIN_ID` (없으면 11). 그 자리에서 바꿀 때만 (0~101) |
| `mode` | `hardware` | `hardware` \| `mock` (robot.launch.py `mode`) |
| `require_heartbeat` | `true` | Safety Gate heartbeat 감시. 실물 평가 회차는 true 필수 |
| `params_file` | 설치된 `recycle_mission/config/mission.yaml` | 미션 yaml (mission.launch.py `params_file`) |
| `masters` | `container` | `container` \| `process` (mission.launch.py `masters`) |
| `perception` · `navigation` | `true` | false 면 perception.launch.py (region) · navigation.launch.py 를 띄우지 않음 (mock 용. 실물에서 끄면 경고) |
| `record` | `false` | true 면 record.launch.py (평가 회차는 true) |
| 넘김: robot | '' | `opencr_port` `lidar_port` `camera` `camera_profile` `camera_mount_xyz` `camera_mount_rpy` `wrist_d435` `drive_speed` `safety_params` `manipulation_params` |
| 넘김: perception | '' | `detector` (비우면 `region`) `region_params` `perception_params`(→`params_file`) `target_frame` |
| 넘김: navigation | '' | `map` `initial_pose` `nav_params`(→`params_file`) `drive_speed` |
| 넘김: record | '' | `record_images`(→`images`) `record_image_hz` `record_depth` `record_output` `record_run_id` |

`laptop_all.launch.py` 인자:

| 인자 | 기본 | 뜻 |
|---|---|---|
| `domain_id` | '' | 비우면 실행한 터미널의 `ROS_DOMAIN_ID` (없으면 11). Pi 와 같은 번호여야 함 |
| `vla` | `true` | false 면 VLM 만 (vlm_verifier) |
| `repo` | `$WAFFLE_WS` | 저장소 경로 (`learning/ros_policy.py` 가 있는 곳, 한 단계 아래 폴더도 찾음). 비어 있으면 안내 후 멈춤 |
| `vla_python` | `python3` | ros_policy.py 를 돌릴 파이썬 (rclpy + torch + transformers, 아래 5) "파이썬 환경 주의") |
| `vla_policy` | `checkpoints/waffle-hf-vla.pt` | 체크포인트 (상대 경로면 `<repo>/learning` 기준) |
| `instruction` | `pick_and_place` | ros_policy `--instruction` 과 vla_adapter `instruction` 에 같은 값 |
| `vla_hz` · `vla_trace` · `vla_device` | `5` · `/tmp/vla_trace.jsonl` · '' | ros_policy `--hz` · `--trace` · `--device` |
| 넘김 | '' | `vlm_model` `ollama_url` `vlm_log_dir` `vlm_enforce` `vlm_compressed` `perception_params` (perception) · `vla_log_dir`(→`log_dir`) `safety_params` `vla_params`(→`params`) (vla_adapter) |

- VLA 실행기는 `--execute` 없이, 명령 토픽을 `/vla/blocked/*` 로 돌려 띄웁니다 (아래 5) 와 같은 remap).
  실행기가 죽거나 (torch 없음·GPU 메모리) `vla_python`·체크포인트를 못 찾아도 **launch 는 끝나지 않고** vlm_verifier·vla_adapter 는 계속 돕니다
  — 로그의 `[laptop_all]` 줄을 보고 고친 뒤 laptop_all 을 다시 띄웁니다. 실행기가 없으면 평가 회차는 시작이 거부됩니다.
- Ctrl-C 는 그 PC 에서 이 launch 로 띄운 노드를 함께 끕니다 (하나만 끌 수 없음). 노드 하나만 다시 띄우려면 아래 "따로 띄울 때" 의 그 명령을 씁니다.
- **Pi 에서 Ctrl-C 하기 전에 팔을 쉬는 자세로 두고 바닥에 물건이 없게 합니다.** ros2_control 도 함께 꺼져 팔 토크가 풀립니다 (든 채 끄면 떨어짐). 다 꺼지는 데 약 15 s 걸립니다 (Nav2 가 늦게 끝나 마지막에 강제 종료됨).
- `collect.sh estop` 은 2 s 동안 여러 번 보내고 Gate 의 `/safety/status` 에서 걸렸는지 확인합니다. 확인이 안 되면 OpenCR 전원을 끕니다.
- `pi_all` 이 VLA·인식 패키지를 함께 띄우므로 Pi 에서 `--packages-up-to recycle_bringup` 빌드는 recycle_vla·recycle_perception 까지 빌드합니다.
- 각 단계의 "정상이면" 확인은 아래 1)~8) 그대로입니다.

### 따로 띄울 때 (터미널별)

한 줄 실행 대신 단계별로 띄우거나, 노드 하나만 다시 띄울 때의 명령입니다.

### 1) [Pi] 터미널 1 — 로봇 구동

```bash
ros2 launch recycle_bringup robot.launch.py require_heartbeat:=true
```

- 하드웨어·컨트롤러·LiDAR·D435 (손목, 640x480 15 fps)·Safety Gate·arm_task_server.
- `require_heartbeat:=true` 는 **실물 평가 회차 필수** (아니면 미션이 시작 거부). 이 상태에서는 미션(control_master) 이 heartbeat 를 내기 전까지
  Gate 가 바퀴를 막습니다. 텔레옵·측정만 할 때는 `require_heartbeat:=false` (기본).
- 영상 압축 (`/camera/color/image_raw/compressed`) 은 Pi 에 `ros-lyrical-image-transport-plugins` 가 있어야 나옵니다.

정상이면: `ros2 control list_controllers` 에 컨트롤러 active, `ros2 topic echo /safety/status --once` 에 `estop_latched: false`,
`ros2 node list` 에 `/safety_gate`, `/arm_task_server`. (근거: `robot.launch.py:119-141`, `real_robot_test.md` 1절)

### 2) [Pi] 터미널 2 — 깊이 인식

```bash
ros2 launch recycle_perception perception.launch.py detector:=region
```

- `region_item_detector` 가 깊이 + 지도 (map TF, `/map`) 로 경기장 바닥·수거함 위 물품을 찾아 `/recycle/objects` · `/recycle/bin_objects` 를 냄.
  영역 파일은 실물이면 `recycle_bringup/config/project3_arena_real.yaml` (자동).
- **map TF 가 있어야** 동작합니다 → 3) 지도·위치 추정이 같은 도메인에서 돌아야 함.

정상이면: `ros2 node list` 에 `/region_item_detector` (와 `/object_localizer`), 물품을 두면 `ros2 topic echo /recycle/objects --once` 에 물체.
(근거: `perception.launch.py:39-50, 76-79`, `region_item_detector_node.cpp:1-11, 203-205`)

### 3) 지도·위치 추정·Nav2

**미션은 기본으로 Nav2 를 쓰지 않습니다** (`control_master.use_nav2: false`, `mission.yaml:157`) — 주행은 odom 직선 (회전 → 직진 → 회전).
그래도 **지도 좌표 (map → odom TF)** 는 필요합니다: 2) 의 region 탐지와 perception_master 의 반사 필터 (`vlm_select.arena`) 가 map 좌표를 씀
(`target_select_step.cpp:148-163` — TF 가 없으면 보류 `vlm_error`, 로봇이 경기장 밖이면 `arena_map_mismatch`).

launch 는 둘 있습니다. 미션과 같이 쓸 때 어느 것을 어디서 띄울지는 **확인 필요** (5절).

```bash
# (가) recycle_bringup — upstream nav2.yaml, 같은 도메인(11) 에서 map·AMCL·Nav2. 지도 기본 = 실물 SLAM 지도
ros2 launch recycle_bringup navigation.launch.py
# (나) recycle_navigation — Wi-Fi 중계 (노트북). Nav2 주행 시험용 (docs/nav2_commands.md)
ros2 launch recycle_navigation navigation.launch.py robot_ip:=<Pi IP> rviz:=true
```

- (가) 지도: `recycle_navigation/config/real/map/arena_slam.yaml`, 초기 자세 0 0 0 = SLAM 지도 원점 (`recycle_bringup/launch/navigation.launch.py:1-12`).
  노트북에서 중계 없이 띄우면 Nav2 노드마다 Pi 토픽을 Wi-Fi 로 받아 막혔던 기록이 있음 (`docs/navigation_notes.md` 1절, 8.7 MB/s).
- (나) 중계 모드는 Nav2·RViz 가 노트북 안 도메인 31 에서 돌고, 중계가 Pi 로 넘기는 것은 `/cmd_vel` 하나뿐
  (`wifi_relay.py:37-49`) → **`/map`·map TF 가 Pi 로 가지 않아** Pi 의 region 탐지·미션이 지도 좌표를 받지 못함.

정상이면 (가): `ros2 topic echo /amcl_pose --once` 가 나오고 `ros2 run tf2_ros tf2_echo map base_footprint` 가 값을 냄.

### 4) [노트북] 터미널 3 — VLM (Ollama)

```bash
ollama pull qwen3-vl:4b                         # 처음 한 번 (perception.yaml model 기본값)
ros2 launch recycle_perception perception.launch.py localizer:=false vlm:=true
```

- `localizer:=false` 필수 — 안 끄면 노트북이 raw 깊이를 구독합니다 (README "4. 실행").
- 실물은 `vlm_compressed:=auto` 가 `/camera/color/image_raw/compressed` 를 받음. Ollama 가 다른 PC 면 `ollama_url:=http://<IP>:11434`.
- VLM 입력 영상·`vlm_log.jsonl` 은 **노트북의** `~/lv3_runs/<회차 ID>/` 에 남습니다 (vlm_verifier `log_dir` 규칙).

정상이면: `ros2 node list` 에 `/vlm_verifier`, `ros2 service list | grep vlm` 에 `/recycle/vlm_check`, `/recycle/vlm_select`.
(근거: `perception.launch.py:50-62, 80-87`, `perception.yaml:14-15`, `vlm_verifier_node.py:119-120`)

### 5) [노트북] 터미널 4·5 — VLA 실행기 + 어댑터

평가 회차는 VLA 필수 (없으면 시작 거부). 연습 회차는 `use_vla_approach: true` 일 때만 필요합니다.

```bash
# 터미널 4: VLA 실행기 (GPU). 반드시 --execute 없이, 명령 토픽을 /vla/blocked/* 로 돌림
cd $WAFFLE_WS/learning
python3 ros_policy.py --policy checkpoints/waffle-hf-vla.pt --instruction pick_and_place --hz 5 \
  --trace /tmp/vla_trace.jsonl \
  --ros-args -r cmd_vel:=/vla/blocked/cmd_vel \
             -r arm_controller/joint_trajectory:=/vla/blocked/arm \
             -r gripper_controller/joint_trajectory:=/vla/blocked/gripper

# 터미널 5: 어댑터 (instruction 은 위 --instruction 과 같게)
ros2 launch recycle_vla vla_adapter.launch.py instruction:=pick_and_place
```

- **파이썬 환경 주의**: `ros_policy.py` 는 `rclpy` 와 `torch` (`learning/policy.py:8`)·`transformers` 를 한 파이썬에서 씁니다.
  `learning/requirements.txt` 에는 torch 가 없고 "Isaac Lab 3 PyTorch 환경에 추가" 라고만 되어 있어, docker·Isaac 없는 PC 에서 맞추는 방법은 **확인 필요**.
  SmolVLM2-500M (Hugging Face) 을 첫 실행 때 받습니다.
- remap 이 없으면 어댑터가 창 열기를 거부합니다 (명령 토픽에 `control_master`·`collision_monitor` 외 발행자가 있으면 거부, `vla_adapter.yaml:42`).
- 미션 없이 단독 시험 (팔이 관측 자세일 때):
  ```bash
  ros2 service call /vla/enable recycle_interfaces/srv/VlaEnable \
    "{run_id: real01, instruction: pick_and_place, role: approach, has_pregrasp_target: true,
      pregrasp_target: {x: 0.25, y: 0.0, z: 0.12}, pos_tolerance_m: 0.015, timeout_s: 20.0, enable: true}"
  ros2 topic echo /vla/result --once      # reached | rejected | timeout | stopped
  ```

정상이면: `ros2 service list | grep vla` 에 `/vla/enable`, `ros2 topic hz /learning/predicted_action` 이 약 5 Hz.
(근거: `recycle_vla/README.md:30-55`, `learning/ros_policy.py:27-36`, `VlaEnable.srv`)

### 6) [Pi] 터미널 6 — 미션 (세 Master)

```bash
ros2 launch recycle_mission mission.launch.py                     # 세 노드를 컨테이너 하나에 (기본)
ros2 launch recycle_mission mission.launch.py masters:=process    # 노드마다 프로세스 (로그 나눠 보기, 하나 죽어도 나머지 lease 로 정지)
ros2 launch recycle_mission mission.launch.py params_file:=$HOME/my_mission.yaml
```

- control_master 가 `/cmd_vel`·`/safety/heartbeat` 를 내므로 Pi 에서 띄웁니다 (README "4. 실행").
- 실물 (`use_sim_time` false) 속도는 `recycle_bringup/config/drive_speed.yaml` 의 `real:` (정밀 이동 0.10 m/s, 0.5 rad/s).
- **`bin_pose` 가 비어 있으면** 대상을 고른 뒤 움직이기 전에 그 사이클을 실패시킵니다 (5절).

정상이면: `ros2 node list` 에 `/mission_master`, `/perception_master`, `/control_master` (container 면 `/mission_masters` 도),
`ros2 topic echo /mission/status --once` 의 `state: IDLE`. 로그에 `Pick VLA 접근: ...` 는 회차 시작 때 나옵니다.
(근거: `mission.launch.py:1-24, 67-110`)

### 7) [Pi 또는 노트북] 터미널 7 — 녹화

```bash
ros2 launch recycle_bringup record.launch.py                      # 압축 컬러 5 Hz, 깊이 없음 → ~/recycle_bags/recycle_<시각>
ros2 launch recycle_bringup record.launch.py run_id:=<회차 ID>    # 폴더 이름에 회차 ID
ros2 launch recycle_bringup record.launch.py depth:=true          # 정렬 깊이도 (디스크 많이 씀)
```

평가 회차는 영상을 끄지 않습니다 (`images:=false` 금지). 어느 PC 에서 녹화할지 (Wi-Fi 부하) 는 확인 필요.
정상이면: `ros2 node list` 에 rosbag 기록 노드, `~/recycle_bags/` 에 새 폴더. (근거: `record.launch.py:1-23, 72, 96-104`)

### 8) 지시·상태 보기 (아무 터미널)

```bash
# 평가 회차면 지시 "전에" (연습이면 생략. 기본 practice)
ros2 param set /mission_master run_kind eval

# 종류 지정 수거 (can | pet | carton, 비우면 전부). instruction 은 기록용 원문 (선택)
ros2 service call /mission/collect recycle_interfaces/srv/Collect "{classes: [pet], instruction: '페트병 수거해줘'}"
# 전부 수거
ros2 service call /mission/start std_srvs/srv/Trigger
# 멈춤 (대기열까지 비움)
ros2 service call /mission/stop std_srvs/srv/Trigger
# 사람이 손댔으면 기록 (로봇은 움직이지 않음, 그 회차는 자율 성공에서 빠짐)
ros2 service call /mission/intervention recycle_interfaces/srv/Intervention "{kind: manual_drive, reason: '벽에 걸려 손으로 뺌'}"

# 상태
ros2 topic echo /mission/status       # state · task · action · run_id · run_outcome · interventions
ros2 topic echo /mission/run_log      # 회차 기록 줄 (mission.jsonl 과 같은 내용)
ros2 topic echo /control/status
ros2 topic echo /perception/status
```

- `kind`: `reinstruct | select_target | reposition_object | reposition_robot | manual_drive | manual_arm | other`, `reason` 비우면 거부.
- 응답 `success: false` 면 `message` 에 거부 사유 (E-stop, 들고 있음, /scan 없음, VLA 없음 등).
- 실물용 자연어 명령 창은 없습니다 — 서비스로 지시합니다 (`sim/console.sh`·`sim/say.py` 는 작성자 PC 전용 (Isaac)).

정상이면: 응답 `success: True`, `message: '시작 (수거 대상: pet). 회차 <ID>. 기록: ~/lv3_runs/<ID>/mission.jsonl'`,
`/mission/status` 의 `state: RUN`, `task: Search`. (근거: `Collect.srv`, `Intervention.srv`, `mission_master.cpp:148-168, 509-511`, `MissionStatus.msg`)

### 9) E-stop · 해제

```bash
ros2 topic pub --once /safety/estop std_msgs/msg/Bool "{data: true}"   # 정지 (Gate latch + control_master 모든 goal abort)
ros2 service call /safety/reset std_srvs/srv/Trigger                     # 해제 — 이것만 풀림
```

정상이면: `ros2 topic echo /safety/status --once` 의 `estop_latched` 가 true → reset 뒤 false. 해제 뒤 미션은 이어 하지 않으므로 다시 지시.
소프트웨어 E-stop 은 보조입니다 — 이상하면 OpenCR 전원부터 끕니다 (`real_robot_test.md` 0절).

### 10) 끝난 뒤 — 기록 위치·재계산

| 기록 | 위치 (기본, `$LV3_RUN_DIR` 로 바꿈) | 남기는 노드 |
|---|---|---|
| 회차 기록 | `~/lv3_runs/<run_id>/mission.jsonl` (줄 `run_start` · `cycle` · `vlm_select` · `vla_approach` · `vla_settle` · `intervention` · `run_end` …) | mission_master (Pi) |
| VLM 입력·판단 | `~/lv3_runs/<run_id>/vlm/`, `vlm_log.jsonl` | vlm_verifier (노트북) |
| VLA 창 기록 | `~/lv3_runs/<run_id>/vla.jsonl` (회차 밖이면 `no_run/vla.jsonl`) | vla_adapter (띄운 PC) |
| 회차 밖 개입 | `~/lv3_runs/no_run/interventions.jsonl` | mission_master |
| bag | `~/recycle_bags/recycle_<run_id 또는 시각>` | record.launch.py |

노드마다 **자기 PC 의** `~/lv3_runs` 에 씁니다 → Pi·노트북의 회차 폴더를 한곳에 모아 bag 과 같이 제출합니다.

```bash
python3 tools/metrics/metrics.py ~/lv3_runs --window <시작> <끝> --expect-commit <시연 커밋> --repo . --out report.md   # ROS 불필요
python3 tools/metrics/replay_check.py <bag> ~/lv3_runs --by <재현자> --out replay.md                                       # ROS 2 환경
python3 tools/metrics/recompute_vlm.py <bag 또는 회차 폴더>                                                              # VLM 대상 선택 재계산
ros2 run recycle_vla vla_recompute ~/lv3_runs/<run_id>/vla.jsonl --urdf <robot.urdf>                                       # VLA 판정 재계산
ros2 bag play <bag> --clock
```

(근거: `mission_master.cpp:315, 566-587, 644`, `recycle_vla/README.md:21-27`, `metrics.py:488-500`, `replay_check.py:530-538`,
`recompute_vlm.py:324-329`, `vla_recompute_main.cpp:3-4`, `tools/metrics/README.md`)

### 11) 다른 노트북에서 `sim/real_manual.sh` 쓰기 — 준비 체크리스트

`sim/real_manual.sh` 는 작성자 노트북 기준 기본값을 쓴다. 다른 노트북에서는 아래를 먼저 맞춘다.
스크립트는 고치지 말고 `sim/sim.local.env` (git 에 안 올라감) 나 환경변수로 덮어쓴다.

- [ ] **같은 커밋으로 빌드**: `git pull` → 빌드 → `source install/setup.bash`. Pi 도 같은 커밋인지 확인
- [ ] **`sim/sim.local.env` 만들기**: 없으면 첫 줄에서 `REAL_DOMAIN_ID` 가 없다고 멈춘다

  ```bash
  # sim/sim.local.env 예시 (값은 팀 공지 기준으로)
  REAL_DOMAIN_ID=11          # 로봇 도메인. 다른 사람 로봇 도메인과 겹치지 않게
  REAL_HOST=pa05.local       # Pi 이름 또는 IP
  REAL_NAV_DOMAIN=31         # 노트북 안 Nav2·RViz 도메인
  VLM_MODEL=qwen3.5:4b       # 이 노트북에 설치된 Ollama 모델
  ```
- [ ] **SSH**: `~/.ssh/config` 에 `pa05` 항목 + 키 로그인 (`ssh pa05` 가 비밀번호 없이 되어야 함). 이름이 다르면 `PI_SSH=<이름>`
- [ ] **경로가 다르면 덮어쓰기** (`sim.local.env` 에 한 줄씩)

  | 변수 | 기본값 (작성자 노트북) | 뜻 |
  | --- | --- | --- |
  | `ROS_SETUP` | `~/waffle_mpx/src/tools/lyrical_env.bash` | ROS Lyrical 환경 |
  | `ACT_ENV` | `~/act_pick_env/env.bash` | 탐지기 파이썬 환경 |
  | `REAL_WS` | 이 저장소 | `install/` 이 있는 작업 공간 |
  | `PI_REPO` | `git/PA_lv3_assignment_james` (Pi 홈 기준) | Pi 저장소 위치 |
  | `BINS_YAML`, `MISSION_YAML` | `~/lv3_runs/...` | `go` 가 만든다. 그대로 둬도 된다 |
- [ ] **GPU·Ollama**: `ollama list` 에 `VLM_MODEL` 이 있어야 전체 스캔이 끝난다. 탐지(Lens-0)도 GPU 를 쓴다
- [ ] **Pi 쪽 파일** (같은 pa05 면 이미 있음): `~/recycle_cfg/safety_gate_nocollision.yaml`, `~/.cache/lv3_fastdds_wide_peers.xml`
- [ ] **터미널**: 기본은 `gnome-terminal`. Terminator 를 쓰면 `TERM_APP=terminator`

> ⚠️ **한 로봇에는 한 노트북만.** 두 노트북이 같은 `REAL_DOMAIN_ID` 로 같은 Pi 에 bringup 하면 둘 다 로봇에 명령을 보낸다.
> 다른 사람이 쓰고 있으면 그 사람이 `sim/real_manual.sh down` 한 뒤에 켠다.

---

## 4. 미션 ↔ VLM ↔ VLA 연동

### 4-1. 어느 단계에서 무엇을 부르나

| Task / Action | 부르는 Master | 서비스·토픽 | 받는 노드 | 켜는 파라미터 (구역) | 기본 |
|---|---|---|---|---|---|
| Search / `SELECT_TARGET` (물품으로 가기 전 1회) | perception_master (`src/search`) | `/recycle/vlm_select` (`SelectTarget`) | vlm_verifier | `vlm_select.enabled` (perception_master) | true |
| Pick / `CONFIRM_TARGET` (재관측 뒤 1회) | perception_master (`src/observe`) | `/recycle/vlm_check` (`CheckObject`) | vlm_verifier | `use_vlm` (perception_master) | false |
| Pick / `MOVE_ARM_TO_PREGRASP` | control_master (`src/pick/vla_approach`) | `/vla/enable` (`VlaEnable`) → `/vla/result` | vla_adapter (+ ros_policy) | `use_vla_approach` (control_master) | false |
| (VLA 실패 시, 연습만) | control_master | 계산 접근으로 PICK + 개입 `vla_fallback` 기록 | arm_task_server | `vla_fallback_in_practice` (control_master) | false |
| Place / `CONFIRM_IN_BIN` | perception_master (`src/observe`) | VLM 없음 — `/recycle/objects`·`/recycle/bin_objects` 관측 | — | `verify_method` (mission_master) | spot_empty |

근거: `mission.yaml:174-206, 229-246`, `search_task.cpp:100-122`, `observe_check_server.cpp:15, 153-200`, `docs/mission_spec_v1.md` §8-1.

### 4-2. 평가 회차 (`run_kind: eval`) 강제 규칙

| 규칙 | 결과 | 근거 |
|---|---|---|
| VLM 대상 선택 | `vlm_select.enabled=false` 여도 **켬** (경고) | `mission_master.cpp:493-497` |
| 반사 필터·detector_guard | `vlm_select.arena.enabled=false` 또는 `detector_guard=false` 면 **시작 거부** | `mission_master.cpp:457-463, 474-477` |
| VLA 접근 | `use_vla_approach=false` 여도 **켬**. `/vla/enable` 없거나 pre-grasp 계산 준비 안 됐으면 **시작 거부** | `vla_approach_logic.cpp:46-71` |
| VLA 실패 대체 | `vla_fallback_in_practice` 와 무관하게 **대체 안 함** → 사이클 실패 (`fail_stage: Pick/MOVE_ARM_TO_PREGRASP`) | `mission.yaml:181-183`, mission_spec §8-1 표 |
| Safety Gate heartbeat (실물) | Gate `require_heartbeat:=true` 가 아니거나 control_master heartbeat 가 없으면 **시작 거부** | `target_select.cpp:297-312` |
| `use_vlm` (Pick 재확인) | 강제 없음 — yaml 값 그대로 | `mission_master.cpp` (eval 검사에 없음) |

연습 회차에서 `use_vla_approach: true` 인데 `/vla/enable` 이 없으면 시작은 하고 경고만 냅니다 — 그 회차의 PICK 은 VLA 단계에서 실패합니다.

### 4-3. 보류 (hold)

VLM 대상 선택이 **모호 · 부재 · VLM 오류 · 시간 초과 · 필터 충돌** 이면 보류합니다.

- Mission 은 `COMPLETE`, `/mission/status.run_outcome = hold`. **이동·팔 명령을 보내지 않고** 새 지시 또는 `/mission/stop` 을 기다립니다.
- 이동으로 대신하는 경우는 없습니다 (탐지기 수는 보류 쪽으로만 씀, `detector_guard`).
- 회차에서 아직 하나도 수거하지 못했을 때의 부재 = 보류. 하나 이상 수거한 뒤의 부재 = "남은 대상 없음" 으로 정상 종료.

근거: `search_task.cpp:125-145`, `mission.yaml:234-238`, mission_spec §9.

### 4-4. 기록 줄 (`mission.jsonl`)

| 줄 `type` | 내용 |
|---|---|
| `run_start` | 회차 조건 (run_kind 등)·설정 지문 (파라미터 sha256·git commit) |
| `vlm_select` | VLM 대상 선택 입력·판단 (select / hold 사유) — perception_master 가 만든 JSON 그대로 |
| `vla_approach` | VLA 창 결과, `run_instruction`·`policy_instruction`, `final_ee_error_m` |
| `vla_settle` | 창 뒤 팔 멈춤 확인, `ee_error_after_settle_m` |
| `cycle` | 사이클 결과·단계 시간 |
| `intervention` | 사람 개입 (`vla_fallback` 포함) |
| `run_end` · `mission_end` | 회차 결과 |

근거: `recycle_mission_core/src/record/run_record.cpp:348-407` (`run_start`·`intervention`·`run_end`), `recycle_mission_core/src/select/target_select.cpp:381` (`vlm_select`),
`recycle_control_master/src/pick/vla_approach.cpp:467, 498` (`vla_settle`·`vla_approach`), `recycle_mission_core/src/record/cycle_log.cpp:56` (`cycle`), `mission_master.cpp:976` (`mission_end`).

---

## 5. 실물 전에 아직 막혀 있는 것

사실만 적습니다. 해결 방법은 정해지지 않았습니다.

| 항목 | 현재 상태 | 근거 |
|---|---|---|
| 수거함 위치 `bin_pose` | 세 클래스 모두 **비어 있음**. 비어 있으면 대상을 고른 뒤 움직이기 전에 사이클 실패 (`INVALID_GOAL`). 실물 수거함 위치 실측 필요 | `mission.yaml:84-85`, `search_task.cpp:164-168` |
| 지도 좌표를 Pi 로 | Nav2 중계 모드 (`recycle_navigation ... robot_ip:=`) 는 Pi 로 `/cmd_vel` 만 넘김 → `/map`·map TF 가 Pi 에 안 감. Pi 의 region 탐지·perception_master 반사 필터는 map 좌표가 필요. 미션과 함께 쓸 지도·AMCL 배치 미정 | `wifi_relay.py:37-49`, `region_item_detector_node.cpp:203-205`, `target_select_step.cpp:148-163` |
| `use_nav2: true` 로 미션 주행 | control_master (Pi) 가 `navigate_to_pose` 를 봐야 함 — 중계 모드에서는 Nav2 가 다른 도메인(31) 이라 안 보임. 실물 미시험 | `mission.yaml:157-159`, `recycle_navigation/launch/navigation.launch.py:103-112` |
| 실물 자연어 명령 창 | 없음. `/mission/collect` 서비스로 지시 (`sim/console.sh`·`say.py` 는 작성자 PC 전용 (Isaac)) | `README.md` "시뮬레이션" |
| VLA 파이썬 환경 | `ros_policy.py` 에 torch·transformers + rclpy 가 같이 필요. `learning/requirements.txt` 에 torch 없음, docker 없는 설치 절차 문서 없음 | `learning/requirements.txt:1`, `learning/policy.py:8` |
| 인터록·멈춤 임계 | `interlock_linear_mps 0.01`·`interlock_angular_rps 0.02` (팔 전 정지 판정) 와 `settle_max_joint_velocity 0.05` (VLA 창 뒤 멈춤 판정) 가 실물 odom·관절 속도 잡음보다 큰지 실물 확인 필요 (settle 쪽은 yaml 에 "실물 속도 잡음 미실측"). 잡음이 더 크면 팔 단계가 INTERLOCK·settle 실패로 막힘 | `mission.yaml:125-128, 202-206` |
| 반사 필터 여유 | `arena.margin_m`·`conflict_band_m`·`floor_check.max_z_m` 은 `[임시값]` | `mission.yaml:256-263` |
| 실물 속도 | `drive_speed.yaml real:` 은 "미확인 실물 속도 — 첫 시험용" | `drive_speed.yaml:21` |

---

## 6. mock 으로 혼자 확인하기

하드웨어 없이 배선·거부 동작만 봅니다. **mock 결과는 실물 성공이 아닙니다.** 이 절의 미션 부분은 문서 작성 때 돌려 보지 않았습니다 (확인 필요).

```bash
# 터미널 1: 가짜 하드웨어 (LiDAR·카메라 없음)
ros2 launch recycle_bringup robot.launch.py mode:=mock
# 터미널 2: Gate·팔 작업 서버 배선 확인
python3 $WAFFLE_WS/tools/mock_smoke_test.py
```

미션까지 띄우려면 mock 에는 LiDAR 가 없어서 (`robot.launch.py:95-98`, LiDAR 는 `mode == 'hardware'` 일 때만) 그대로는
"`/scan 없음 (control_master require_scan=true)`" 으로 회차 시작이 거부됩니다 (`mission_master.cpp:456`, `control_master.cpp:396`).
복사본 yaml 에서 `control_master:` 구역의 `require_scan: false` 로 바꿔 띄웁니다 (실물에서는 쓰지 말 것).

```bash
cp $WAFFLE_WS/ros2/mission/recycle_mission/config/mission.yaml /tmp/mock_mission.yaml    # require_scan: false 로 고침
ros2 launch recycle_mission mission.launch.py params_file:=/tmp/mock_mission.yaml
ros2 service call /mission/collect recycle_interfaces/srv/Collect "{classes: [can]}"
ros2 topic echo /mission/status
```

예상 (코드 기준): 탐지 노드가 없어 `/recycle/objects` 가 오지 않으므로 Search 의 대상 선택이 이동·팔 명령 없이 끝납니다 —
`vlm_select.enabled: true` (기본) 면 보류 (`vlm_error`, "관측 프레임 없음", `run_outcome: hold`), 끄면 대상 없음으로 끝남
(`target_select_step.cpp:136`, `search_task.cpp:136-144`). 물품을 잡는 흐름은 mock 으로 확인할 수 없습니다.

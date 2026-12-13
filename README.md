# PA_lv3_assignment_james — 분리수거 로봇

TurtleBot3 Waffle + OpenManipulator-X 로 발제 경기장 **바닥**에 놓인 **알루미늄 캔 · 빈 페트병 · 우유 종이팩**을
찾아 집고 종류별 수거함에 넣는 ROS 2 Lyrical 프로젝트입니다. 말로 지시합니다 ("종이팩 수거해줘").
로봇 모델(팀 URDF 12-02, 손목 D435)·모터/LiDAR 드라이버·컨트롤러 설정까지 이 저장소 하나에 들어 있고 (따로 받을 저장소 없음),
그 위에 Safety Gate · 팔 작업 · 인지 · VLM · 미션을 얹습니다.

> **팀 공유 문서**: [docs/overview2.html](docs/overview2.html) — 노드 구조, 상세 명세, 실행 방법, TODO, 지금까지 결과.
> **팀원 사용 안내**: [docs/team_guide.md](docs/team_guide.md) — 미션 4 패키지 폴더 구조, 3 Master 로 나뉜 뒤 바뀐 것 (공지),
> 실물 터미널별 실행 순서, 미션 ↔ VLM ↔ VLA 연동, 실물 전에 막혀 있는 것.
> 실물 로봇을 켜기 전에 [KNOWN_ISSUES.md](KNOWN_ISSUES.md) 와 [docs/real_robot_test.md](docs/real_robot_test.md) 를 읽어 주세요.
> 현재 상태 (2026-12-13): **실물 시험 진행 중** (papimon·pa3·pa05). 대상 1개 자율 완주 1회 (12-08 종이팩), 캔 집기·수거함 앞 운반 성공 (12-12 pa3).
> 수거함 투입은 아직 안정적이지 않고, 누운 물체 집기·평가(eval) 회차·bag 재현은 미수행입니다. 회차별 결과와 한계는 [docs/submission_index.md](docs/submission_index.md).

## 폴더

| 경로 | 내용 |
|---|---|
| `ros2/` | ROS 2 패키지 (아래 표). 역할별 묶음 폴더 `common/ mission/ perception/ control/ safety/ platform/` — 지도는 [ros2/README.md](ros2/README.md) |
| `sim/` | Isaac Sim 시뮬레이션: 한 줄 실행(`console.sh`, `run.sh`), 장면, 시나리오, 결과 판정, 센서·명령 브리지(`isaac_bridge/`) |
| `learning/` | VLA 실행기(`ros_policy.py`)·정책·체크포인트 |
| `docs/` | 팀 공유 문서(overview2.html), 실물 시험 절차, 구조 |
| `tools/` | 보조: 실물 터미널 환경(`robot_env.bash`)·지시(`real/collect.sh`), URDF 펼치기, mock 시험, 오프라인 분석과 그 입력(카메라·물품 치수, `tools/analysis/`) |
| `models/arena/` | 발제 경기장 에셋 (미로·수거함·바닥 물품·회차, project3_isaac_assets 12-03 판의 미로 부분. 로봇 파일 제외) |
| `models/robot/` | 로봇 URDF (`ros2/platform/recycle_description` 을 펼친 한 벌, 테스트·분석용) |

| 패키지 | 폴더 (`ros2/` 아래) | 언어 | 역할 |
|---|---|---|---|
| `recycle_interfaces` | `common/` | msg/srv/action | 물체·미션·안전·팔 작업 인터페이스 |
| `recycle_kinematics` | `common/` | C++ | URDF 순기구학, OpenManipulator-X 해석적 IK, 충돌 근사 |
| `recycle_safety_gate` | `safety/` | C++ | 모든 바퀴·팔·그리퍼 명령이 지나는 안전 검사 |
| `recycle_manipulation` | `control/` | C++ | `/arm_task` 액션 (pick · place · home · carry), 빈손 판정 |
| `recycle_perception` | `perception/` | C++ | 받침대·수거함 위 물체 위치·종류 (깊이 기반) |
| `recycle_perception_py` | `perception/` | Python | VLM 물체 확인 (Ollama) |
| `recycle_mission` | `mission/` | C++ | 미션: `mission_master` (Mission·Task 상태기계, Task 별 폴더 `src/tasks/`) · `mission.launch.py` (세 Master 실행) · `config/mission.yaml` · 세 Master 통합 시험 |
| `recycle_perception_master` | `perception/` | C++ | `perception_master`: 관측 병합 · VLM 대상 선택 (`src/search/`) · 집기 전 재확인·수거 확인 (`src/observe/`) action 서버 |
| `recycle_control_master` | `control/` | C++ | `control_master`: 주행 (`src/drive/`) · 집기·VLA 접근 (`src/pick/`) · 놓기 (`src/place/`) · 복구 (`src/recover/`) action 서버, `/cmd_vel` 유일 발행자, 안전 R1~R11 (`src/safety/`) |
| `recycle_mission_core` | `common/` | C++ | 세 Master 공통 라이브러리 (노드 없음): 상태기계 순수 로직 · 파라미터 · VLM 대상 선택 · 회차 기록 |
| `recycle_bringup` | `platform/` | launch·설정 | 로봇 / Nav2 / 기록 launch, 한 줄 실행 (`pi_all`·`laptop_all.launch.py`), 지도, **주행 속도(`config/drive_speed.yaml`)**, 컨트롤러 설정(`hardware_controller_manager.yaml`: 바퀴·팔·그리퍼), `nav2.yaml`, 텔레옵 |
| `recycle_description` | `platform/` | URDF·메시 | 로봇 모델 (팀 URDF 12-02: 손목 D435, Onshape 팔·그리퍼, LDS-03) |
| `recycle_hardware` | `platform/` | C++ | ros2_control 하드웨어 플러그인 (OpenCR·다이나믹셀) |
| `dynamixel_sdk` · `coin_d4_driver` · `topic_based_ros2_control` | `platform/third_party/` | C++ | 다이나믹셀 통신 · LDS-03 LiDAR · Isaac↔ros2_control |

## 설치 (docker 없이, PC 에 직접)

필요한 것: Ubuntu 24.04, **ROS 2 Lyrical**, **Isaac Sim 6.x** (pip venv 또는 설치본), **Ollama**, NVIDIA GPU 8 GB 이상, `python3-opencv`.

```bash
mkdir -p ~/lv3_ws && cd ~/lv3_ws
git clone https://github.com/SpartaPA/PA_lv3_assignment_james.git   # 로봇 모델·드라이버 포함, 따로 받을 것 없음
rosdep install --from-paths PA_lv3_assignment_james --ignore-src -y -r
source /opt/ros/lyrical/setup.bash
colcon build --symlink-install
ollama pull qwen3-vl:4b                     # 기본 VLM (다른 모델로 바꾸는 법은 아래)
```

빌드가 막히면:
- 필요한 것만 빌드: `colcon build --symlink-install --packages-up-to recycle_bringup recycle_mission recycle_perception recycle_perception_py`
- **`CMake Error: The source directory ".../ros2/<패키지>" does not exist.`** (다시 configure 하면 `... does not match the source ... used to generate cache`):
  `ros2/` 패키지를 묶음 폴더(common·mission·perception·control·safety·platform)로 옮긴 뒤 (PR #60) 옛 빌드 결과가 남아 있을 때.
  **이동 뒤 첫 빌드는 빌드 결과를 모두 지우고 전체 빌드** (`--packages-up-to recycle_mission` 만 하면 bringup·Gate·인식 등이 빠짐):
  `rm -rf build install log && colcon build --symlink-install` (Pi 는 앞에 `MAKEFLAGS=-j1`, 뒤에 `--executor sequential`).
  pull 뒤 `git status --ignored ros2/` 로 옛 패키지 폴더에 남은 잔재(개인 지도·yaml 등)도 확인
- **미션 패키지가 4개로 나뉨** (`recycle_mission` · `recycle_perception_master` · `recycle_control_master` · `recycle_mission_core`):
  `--packages-up-to recycle_mission` 이 넷을 모두 빌드. 노드 하나씩 띄울 때만 `ros2 run recycle_perception_master perception_master`,
  `ros2 run recycle_control_master control_master`
- **`control_msgs` · `nav2_msgs` · `vision_msgs` 를 못 찾음**: apt 로 설치
  `sudo apt install ros-lyrical-control-msgs ros-lyrical-nav2-msgs ros-lyrical-vision-msgs`
- **`Killed signal terminated program cc1plus`** (라즈베리파이 등 메모리 부족): `MAKEFLAGS=-j1 colcon build --executor sequential ...`
- **라즈베리파이**: 확인된 순서와 증상별 해결은 아래 [실물 로봇 (Pi)](#실물-로봇-pi) 의 "빌드"

**로봇 URDF**: xacro·메시는 `ros2/platform/recycle_description/` (팀 URDF 12-02, 손목 D435).
`models/robot/recycle_bot.urdf` 는 그것을 펼친 한 벌 (`tools/expand_urdf.sh`). 저장소 하나만 받으면 모든 PC 가 같은 로봇이 됩니다.

경로가 다르면 `PA_lv3_assignment_james/sim/sim.env` 를 고칩니다: `LV3_WS` (워크스페이스), `ISAAC_PYTHON` (Isaac Sim 파이썬).

## 시뮬레이션 (Isaac Sim + VLM)

```bash
cd ~/lv3_ws/PA_lv3_assignment_james
sim/console.sh                  # Isaac 창 + 자연어 명령 창 (1~2 분 뒤 "준비 완료")
```

명령 창에서: `종이팩 수거해줘` · `구역 2 캔 치워줘` · `구역 1로 가` · `앞에 뭐가 보여?` · `멈춰` · `:상태` · `:끝`
(알아듣지 못한 말은 실행하지 않고 다시 묻습니다. 로봇은 시작 구역에서 출발해 주행합니다.)

그 밖에: `sim/run.sh` (사람 없이 전부 수거하고 결과 판정, 종료 코드 0 = 전부 성공), `sim/console.sh --record` (rosbag 기록),
결과는 `sim/runs/<시각>/`.

### VLM 바꾸기

```bash
ollama pull <모델이름>                          # 영상을 받는(vision) 모델
VLM_MODEL=<모델이름> sim/console.sh            # 이번 실행만
```

계속 쓰려면 `sim/sim.env` 의 `VLM_MODEL=` 한 줄을 바꿉니다. 물체 확인 · 장면 질문이 이 모델을 씁니다.
자연어 명령 해석은 `SAY_MODEL` (기본 `qwen3-vl:4b-instruct`, 비우면 `VLM_MODEL`). 먼저 `ollama pull qwen3-vl:4b-instruct`.
모델 비교: `python3 sim/say_bench.py <모델> [<모델> ...]` (명령 문장 18개 정답률·시간).
Ollama 가 다른 PC 에 있으면 `OLLAMA_URL` 을 바꿉니다.

## 회차 기록과 bag (평가·재현)

지시 하나가 시작되면 회차 하나입니다 (회차 ID `<시각>-<practice|eval>-<번호>`). 평가 회차는 지시 **전에**
`:평가` (console) 또는 `ros2 param set /mission_master run_kind eval`. 사람이 손대면 `:개입 <종류> <사유>`
(또는 `/mission/intervention`). 결과 종류·정정 방법은 [docs/architecture.md](docs/architecture.md) "회차 (run)".

```bash
ros2 launch recycle_bringup record.launch.py                 # 기본: 컬러 영상 5 Hz, 깊이 없음
ros2 launch recycle_bringup record.launch.py depth:=true     # 정렬 깊이도 (3D 검출 재실행용)
```

| 기록 | 디스크 (추정, 640x480 — 실측 전) |
|---|---|
| 기본 (컬러·디버그 영상 5 Hz) | 약 25~45 MB/분 |
| `images:=false` | 약 5~10 MB/분 |
| `depth:=true` 추가 | 약 130~540 MB/분 더 |

실측: 1 분 기록 후 `du -sh ~/recycle_bags/recycle_<…>` 로 확인하고 이 표를 고칩니다.

- **bag 과 회차 폴더는 한 묶음으로** 제출·공유합니다: bag 폴더 + 회차 폴더 `~/lv3_runs/<run_id>/`
  (`mission.jsonl`·VLM 입력 JPEG `vlm/`·`vlm_log.jsonl`·`say_log.jsonl`) + `~/lv3_runs/no_run/`.
  뿌리 폴더는 `$LV3_RUN_DIR` 로 바꿀 수 있습니다 (mission `log_dir`, vlm_verifier `log_dir` 로도).
- **PC 와 Pi 는 같은 커밋에서 빌드**합니다 (특히 `recycle_interfaces`). 메시지 정의가 다르면 서로 통신하지 못합니다.
  회차 기록 `run_start.params.git_commit` 으로 확인할 수 있습니다.

**다른 팀원이 수치 재현** ([tools/metrics/README.md](tools/metrics/README.md)):

```bash
python3 tools/metrics/metrics.py <회차 뿌리> --window <시작> <끝> --expect-commit <시연 커밋> --repo . --out report.md  # ROS 불필요
python3 tools/metrics/replay_check.py <bag> <회차 뿌리> --by <재현자> --out replay.md                    # ROS 2 환경 (rosbag2_py)
```

`metrics.py`: 자율 성공률(사전 지정 회차 `planned_runs.yaml` + 시작한 eval 전체 공정 회차가 분모)·사이클 타임·처리량(관측 시간당
완료 수)·배치 오차(`placement.csv` 사람 실측)를 내고, 설정 지문(`git_commit`·파라미터 sha256)이 다르면 경고합니다.
`replay_check.py`: VLA 후보 판정을 같은 `decide()` 로 **재계산** (`vla_recompute`), 보류 뒤 후속 동작 차단을 원 토픽으로 **재계산**,
회차 결과·사이클 타임은 bag·폴더 **무결성** 확인 — 행마다 방식을 적습니다.

## 실물 로봇 (Pi)

Ubuntu 26.04 arm64 + ROS 2 Lyrical. 빌드 (2026-12-01, 15 패키지, 약 11 분)와 실물 구동 (12-03 이후 papimon·pa3·pa05) 을 Pi 에서 확인했습니다.
로봇마다 PC·`ROS_DOMAIN_ID` 가 다르니 [docs/handoff_20261212_pa3.md](docs/handoff_20261212_pa3.md) 3절과 [docs/debug_guide_papimon.md](docs/debug_guide_papimon.md) 를 참고하세요.
실물 첫 시험 전에 [KNOWN_ISSUES.md](KNOWN_ISSUES.md) 와 [docs/real_robot_test.md](docs/real_robot_test.md) 를 읽어 주세요.

### 1. ROS 2 Lyrical

[ROS 2 Lyrical Ubuntu 설치](https://docs.ros.org/en/lyrical/Installation/Ubuntu-Install-Debs.html) 절차로 저장소를 등록한 뒤:

```bash
sudo apt install ros-lyrical-ros-base ros-dev-tools \
  ros-lyrical-ros2-control ros-lyrical-ros2-controllers ros-lyrical-xacro \
  ros-lyrical-robot-state-publisher ros-lyrical-urdf ros-lyrical-tf2-ros ros-lyrical-tf2-geometry-msgs \
  ros-lyrical-vision-msgs ros-lyrical-cv-bridge ros-lyrical-image-transport-plugins \
  ros-lyrical-realsense2-camera ros-lyrical-rosbag2 ros-lyrical-nav2-msgs
sudo usermod -aG dialout $USER        # OpenCR(/dev/ttyACM0), LDS-03(/dev/ttyUSB0). 다시 로그인
ls -l /dev/ttyACM0 /dev/ttyUSB0       # 포트가 다르면 launch 인자로 지정
```

### 2. 빌드

받은 저장소 폴더를 그대로 워크스페이스로 씁니다 (빌드 결과 `build/` `install/` `log/` 는 `.gitignore` 가 제외). **폴더를 옮기지 마세요.**

```bash
mkdir -p ~/git && cd ~/git
git clone https://github.com/SpartaPA/PA_lv3_assignment_james.git
cd PA_lv3_assignment_james
rosdep install --from-paths ros2 --ignore-src -y -r
source /opt/ros/lyrical/setup.bash
MAKEFLAGS=-j1 colcon build --symlink-install --executor sequential
echo "export WAFFLE_WS=$HOME/git/PA_lv3_assignment_james; source \$WAFFLE_WS/tools/robot_env.bash" >> ~/.bashrc
```

빨리 끝내려면 마지막 빌드에 `--packages-up-to recycle_bringup recycle_mission recycle_perception recycle_perception_py`.

| 증상 | 원인 · 해결 |
|---|---|
| 예전 `src/waffle-mpx-lyrical` 이 워크스페이스에 남아 있음 | 같은 이름 패키지가 둘이라 colcon 이 거부 → 그 폴더와 `build/` `install/` 의 `turtlebot3_manipulation_*` 등을 지우고 다시 빌드 |
| `c++: fatal error: Killed signal terminated program cc1plus` | 메모리 부족. `MAKEFLAGS=-j1 ... --executor sequential`, 그래도 나면 스왑을 늘림 |
| `ament_cmake_symlink_install_directory() can't find .../recycle_manipulation/config` | 예전 develop 의 버그 (PR #3 에서 고침). `git pull` |
| `CMake Deprecation Warning`, `parameter passing ... changed in GCC 10.1`, `tests_require` | 경고일 뿐. 마지막 `Summary: N packages finished` 에 Failed 가 없으면 성공 |

### 3. 네트워크

- Pi 와 노트북을 같은 서브넷, 같은 `ROS_DOMAIN_ID` 로 (`tools/robot_env.bash`: 기본 11, `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`).
  실물은 11 로 맞춥니다. 목적이 달라 다른 값을 쓰는 곳: Isaac 시뮬레이션 99 (`sim/sim.env` `SIM_DOMAIN_ID`, 작성자 PC 전용 —
  실물과 섞이지 않게), Nav2 Wi-Fi 중계 (`recycle_navigation navigation.launch.py robot_ip:=`) 의 노트북 안 도메인 31
  (`local_domain`, Nav2 노드가 Wi-Fi 를 직접 건너지 않게. 로봇 쪽은 `robot_domain` = 지금 `ROS_DOMAIN_ID`).
- AP 격리·멀티캐스트 차단이 있는 Wi-Fi 에서는 서로 안 보일 수 있습니다 (`ros2 topic list` 로 확인). 카메라 영상은 유선 권장.

### 4. 실행

실물 시험 순서는 [docs/real_robot_test.md](docs/real_robot_test.md), 터미널별 전체 실행 순서 (VLM·VLA·녹화·지시 포함) 는
[docs/team_guide.md](docs/team_guide.md) 3절, 실측은 `tools/measure/`.
실물(`mode:=hardware`, `use_sim_time:=false`)은 `ros2/platform/recycle_bringup/config/drive_speed.yaml` 의 `real:` 값
(최대 0.15 m/s)으로 달립니다. 위쪽 기본값(0.26 m/s)은 시뮬레이션 기준입니다.

깊이 원본(`aligned_depth_to_color`)을 쓰는 노드(localizer·영역 탐지)는 **Pi 에서** 돌립니다. 노트북은 압축 컬러만 받습니다
(raw 깊이·컬러는 Wi-Fi 로 못 보냄 — `perception.launch.py` 머리 주석).

**한 줄 실행 (권장)** — Pi 1줄 · 노트북 1줄 · 지시 스크립트 (인자 표는 [team_guide.md](docs/team_guide.md) 3절 "한 줄 실행"):

```bash
# Pi: 구동 + 깊이 인식(region) + 지도·AMCL·Nav2 + 미션 세 Master (require_heartbeat 기본 true, record:=true 면 녹화)
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:?ROS_DOMAIN_ID 를 먼저 설정하세요} && ros2 launch recycle_bringup pi_all.launch.py params_file:=$HOME/my_mission.yaml
# 노트북: VLM + VLA 실행기(learning/ros_policy.py, --execute 없음) + VLA 어댑터. repo 기본 $WAFFLE_WS
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:?ROS_DOMAIN_ID 를 먼저 설정하세요} && ros2 launch recycle_bringup laptop_all.launch.py vla_python:=<torch 있는 파이썬>
# 지시 (아무 PC): pet | can carton | all | stop | estop | reset | status | eval
tools/real/collect.sh pet
```

따로 띄울 때 (터미널별):

```bash
# Pi (구동 + 깊이 인식)
ros2 launch recycle_bringup robot.launch.py require_heartbeat:=true
ros2 launch recycle_perception perception.launch.py detector:=region
# 노트북 (VLM 만 — localizer 를 끄지 않으면 노트북이 raw 깊이를 구독함)
ros2 launch recycle_perception perception.launch.py localizer:=false vlm:=true
# Pi (미션: mission_master · perception_master · control_master. control 이 /cmd_vel·/safety/heartbeat 유일 발행자,
#     mission 생존 신호가 끊기면 control 이 멈추고 heartbeat 를 끊는다 — masters:=process 면 노드마다 프로세스)
ros2 launch recycle_mission mission.launch.py
# 비상 정지 / 해제
ros2 topic pub --once /safety/estop std_msgs/msg/Bool "{data: true}"
ros2 service call /safety/reset std_srvs/srv/Trigger
```

하드웨어 없이 배선 확인: `ros2 launch recycle_bringup robot.launch.py mode:=mock` + `python3 tools/mock_smoke_test.py`

## 테스트

```bash
colcon build --cmake-args -DBUILD_TESTING=ON && colcon test && colcon test-result --all   # ROS 137개
python3 -m pytest PA_lv3_assignment_james/tools/analysis                                                  # 분석 8개 (ROS 불필요)
python3 -m pytest -q PA_lv3_assignment_james/tools/metrics/tests                                         # 지표·bag 대조 (ROS 없으면 bag 시험은 건너뜀)
```

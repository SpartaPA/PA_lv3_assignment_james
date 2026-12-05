# Nav2 + RViz 명령어 (저장 지도 주행, 실물)

2026-12-04 정리. 노트북은 이 저장소(`~/PA_lv3_assignment_james`)를 빌드해서 쓴다
(`install/` 에 `recycle_navigation`·`recycle_bringup` 이 symlink-install 로 들어 있어 launch·config 수정은 바로 반영된다.
새 파이썬 노드·의존성을 추가했을 때만 다시 빌드). 예전 `~/project3` 워크스페이스는 `tools/nav/relocalize.py`·`pose_error_monitor.py` 만 빌려 쓴다.

| | 값 |
|---|---|
| Pi | `pa05` (`ssh pa05`). **DHCP 라 IP 가 자주 바뀐다** (12-03 .52 → 12-04 .95) → 숫자 대신 `PI=$(getent hosts pa05.local \| cut -d' ' -f1)` |
| 노트북 | 10.2.150.177 (`ip -4 addr`) |
| 로봇 도메인 | **Pi launch 를 띄운 셸의 `ROS_DOMAIN_ID`** 와 같아야 한다. Pi `~/.bashrc` 는 16 이지만 12-04 저녁엔 55 로 떠 있었다 → Pi 에서 `echo $ROS_DOMAIN_ID` 로 확인 |
| Nav2·RViz 도메인 | 중계(`robot_ip:=`) 쓰면 **31**, 안 쓰면 로봇 도메인과 같게 |

## 한눈에 보기

```bash
# Pi (도메인은 노트북과 같은 값을 직접 지정. ~/.bashrc 기본은 16)
ssh pa05
source ~/git/PA_lv3_assignment_james/install/setup.bash   # ~/.bashrc 는 waffle_mpx 만 불러온다
export ROS_DOMAIN_ID=55 ROS_STATIC_PEERS=10.2.150.177
ros2 launch recycle_bringup robot.launch.py camera:=false scan_yaw:=1.5708

# 노트북 터미널 1: Nav2 + RViz (지도 기본값 = arena_slam, 위치는 auto_localize 가 찾음)
cd ~/PA_lv3_assignment_james && source ~/waffle_mpx/src/tools/lyrical_env.bash && source install/setup.bash
export ROS_DOMAIN_ID=55                               # Pi 와 같은 값 (Pi 에서 echo $ROS_DOMAIN_ID)
PI=$(getent hosts pa05.local | cut -d' ' -f1)         # Pi IP (바뀜)
ros2 launch recycle_navigation navigation.launch.py robot_ip:=$PI rviz:=true

# RViz: 스캔(빨간 점)이 지도 벽에 맞는지 보고 → 틀리면 '2D Pose Estimate' → 'Nav2 Goal' 로 목표
```

## 1. Pi: 로봇 드라이버

```bash
ssh pa05
source ~/git/PA_lv3_assignment_james/install/setup.bash   # 팀 저장소 빌드 (안 하면 Package 'recycle_bringup' not found)
export ROS_DOMAIN_ID=55 ROS_STATIC_PEERS=10.2.150.177     # 도메인 = 노트북과 같게, 노트북 IP
ros2 launch recycle_bringup robot.launch.py camera:=false scan_yaw:=1.5708
```

| 인자 | 기본값 | 설명 |
|---|---|---|
| `camera` | `true` | 주행만 하면 `false` (Wi-Fi 대역폭 절약) |
| `scan_yaw` | `$RECYCLE_SCAN_YAW` 또는 `0.0` | 라이다 장착 방향 (rad). **pa05 는 1.5708** — 라이다 0° 가 차체 왼쪽이라 안 주면 Nav2 가 방향을 90° 틀리게 본다. Pi `~/.bashrc` 에 `export RECYCLE_SCAN_YAW=1.5708` 을 넣으면 생략 가능. 12-04 추가라 Pi 워크스페이스를 develop 으로 다시 빌드해야 인자가 있다 |
| `mode` | `hardware` | `mock` (하드웨어 없이), `isaac` (sim/run.sh) |
| `drive_speed` | `config/drive_speed.yaml` | Safety Gate 상한: 직진 0.26 m/s, 회전 1.0 rad/s, 가속 1.5 m/s²·2.0 rad/s² |

- 켜기 전에 팔이 접힌 자세인지 본다 (켤 때 joint2·joint3 가 천천히 조금 움직인다).
- 정상이면 `Configured and activated all the parsed controllers list : [... 'imu_broadcaster']`.
- 무시해도 되는 메시지: `Parameter 'lidar_port' is not supported`, `Could not enable FIFO RT scheduling policy`,
  시작 때 한 번 `[DynamixelSDKWrapper] There is no status packet!`, `camera: Depth stream start failure` (D435, Nav2 무관).
- Nav2 `/cmd_vel` (collision_monitor 출력) → Safety Gate → 바퀴. 확인: `ros2 topic info /cmd_vel -v` 에 collision_monitor publisher 와 `safety_gate` subscriber.

## 2. 노트북 터미널 1: Nav2 + RViz

```bash
cd ~/PA_lv3_assignment_james && source ~/waffle_mpx/src/tools/lyrical_env.bash && source install/setup.bash
export ROS_DOMAIN_ID=55                               # Pi 와 같은 값. 중계는 이 값을 robot_domain 으로 쓴다
PI=$(getent hosts pa05.local | cut -d' ' -f1)
echo $PI                                              # 비어 있으면 Pi 가 꺼졌거나 다른 망
```

**A. Wi-Fi 중계 (권장)** — `wifi_relay` 하나만 Pi 와 통신하고 Nav2·RViz 는 노트북 안 도메인 31 에서 돈다.
노드마다 직접 받으면 Pi 송신이 8.7 MB/s 까지 늘어 Wi-Fi 가 막혔다 (12-03, 중계 쓰면 116 kB/s).

```bash
ros2 launch recycle_navigation navigation.launch.py robot_ip:=$PI rviz:=true
```

**B. 직접 통신 (예전 방식)** — 노드마다 Pi 와 통신. 도메인 = Pi 와 같게.

```bash
export ROS_STATIC_PEERS=$PI
ros2 launch recycle_navigation navigation.launch.py rviz:=true
```

`Managed nodes are active` 가 나오면 준비 끝. 로봇이 안 보이면 `Timed out waiting for transform ... odom` 이 반복된다 (Pi 쪽 확인).

### 인자 (`recycle_navigation navigation.launch.py`)

| 인자 | 기본값 | 설명 |
|---|---|---|
| `map` | `config/real/map/arena_slam.yaml` | = `models/arena/maps/auto_slam-20261202-212617` (mission.yaml 경기장 polygon 과 같은 지도). 다른 지도는 절대 경로로 |
| `x` `y` `yaw` | 비움 (= 0) | 초기 위치 (m, rad). 대칭 후보 가르기에 쓴다: 주면 그쪽, 비우면 지도별 저장 위치 `~/.ros/recycle_navigation/last_pose_<지도>.yaml` 쪽. **로봇을 손으로 옮겼으면 준다** |
| `auto_localize` | `true` | 브링업 때 스캔을 지도 전체에 맞춰 위치를 찾아 AMCL 에 알림 |
| `robot_ip` | 비움 | Pi IP. 주면 Wi-Fi 중계 (A 방식) |
| `robot_domain` / `local_domain` | `$ROS_DOMAIN_ID` / `31` | 중계 양쪽 도메인 |
| `rviz` | `false` | 정확히 `true` 여야 켜진다 (`config/navigation.rviz`, NVIDIA GPU 로 실행) |
| `max_speed` / `max_accel` | `0.22` / `1.5` | m/s, m/s² |
| `max_turn` / `max_turn_accel` | `1.0` / `1.0` | rad/s, rad/s². Gate 상한(1.0 rad/s)과 같게. 더 크게 주면 MPPI 계획과 실제가 어긋난다. 위치가 자주 번지면 `max_turn:=0.6` |
| `model_delay` | 비움 → 실물 `0.1`, 시뮬 `0` | s. 명령 → 바퀴 지연을 MPPI 예측에 반영 (`real_robot_report_20261203.md` §4) |
| `clearance_weight` | `8.0` | 클수록 장애물에서 멀리 돈다 |
| `footprint_padding` | `0.03` | m. 0 으로 하면 위치 5 cm 오차에 벽에 붙어 갇혔다 (12-03) |
| `use_sim_time` | `false` | 시뮬레이션이면 `true` |

인자 전체 보기: `ros2 launch recycle_navigation navigation.launch.py --show-args`

## 3. RViz

### 화면 (`config/navigation.rviz` = `nav2_default_view.rviz` 수정본)

- **TF 끔** (팔·카메라 좌표축이 겹쳐서). 필요하면 Displays 에서 TF 체크.
- **Robot Footprint** (`/robot_footprint`): 초록 = 로봇 0.33 × 0.32 m (팔 접음), 주황 = padding 포함, 파란 화살표 = 앞, 글자 = `0.33x0.32m_pad0.03m`.
- costmap 색: 분홍 = 장애물, **하늘색 = 로봇 중심이 들어가면 차체가 닿는 구역** (0.125 m + padding),
  빨강→파랑 = 장애물에서 멀어질수록 낮아지는 비용 (inflation 0.7 m), 회청색 = 모르는 곳.
- MPPI 후보 궤적 (`/controller_server/candidate_trajectories`)·최적 경로 (`/controller_server/optimal_path`) 표시.

### 도구 (상단 툴바)

| 도구 | 쓰는 법 |
|---|---|
| `2D Pose Estimate` | 스캔이 벽과 어긋났을 때 실제 위치를 클릭 → 앞 방향으로 드래그. `/initialpose` 로 AMCL 에 전달 |
| `Nav2 Goal` | 목표 위치 클릭 → 도착 방향으로 드래그. 벽·칸막이에서 0.35 m 이상 떨어진 곳 |
| Navigation 2 패널 (왼쪽 아래) | 진행 상태, `Cancel` 로 주행 취소, `Reset` |

### RViz 만 따로 띄우기 (Nav2 는 이미 돌고 있을 때)

터미널 2 환경(4번)에서:

```bash
QT_SCALE_FACTOR_ROUNDING_POLICY=Floor __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia \
  rviz2 -d $(ros2 pkg prefix recycle_navigation)/share/recycle_navigation/config/navigation.rviz
```

`Floor` 는 이 노트북 글자 배율 1.5 에서 3D 화면이 검게 깜박이는 것 (ros2/rviz#1052), NVIDIA 두 줄은 Intel Mesa 로 RViz 가 깨지는 것을 막는다.

## 4. 노트북 터미널 2: 명령용 환경

Nav2 와 같은 도메인·DDS 설정이어야 서로 보인다.

```bash
cd ~/PA_lv3_assignment_james && source ~/waffle_mpx/src/tools/lyrical_env.bash && source install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  FASTDDS_DEFAULT_PROFILES_FILE=$PWD/install/recycle_navigation/share/recycle_navigation/config/fastdds_slam.xml
export ROS_DOMAIN_ID=31                                   # A. 중계
# export ROS_DOMAIN_ID=55 ROS_STATIC_PEERS=$(getent hosts pa05.local | cut -d' ' -f1)   # B. 직접 통신 (Pi 와 같은 도메인)
```

## 5. 위치 맞추기

보통은 launch 의 `auto_localize` 가 알아서 찾는다. RViz 에서 스캔이 벽에 맞지 않을 때만:

1. RViz `2D Pose Estimate` 로 대략 찍기, 또는
2. `relocalize.py` (터미널 2 환경, 정합 오차 3 cm 넘으면 안 보냄):

```bash
MAP=$PWD/ros2/recycle_navigation/config/real/map/arena_slam.yaml     # 터미널 1 과 같은 지도
python3 ~/project3/tools/nav/relocalize.py --map $MAP --publish            # 조금 어긋났을 때
python3 ~/project3/tools/nav/relocalize.py --map $MAP --global --publish   # 어디 있든 찾기 (약 10 s)
```

`--global` 이 "대칭 경기장" 경고로 안 보내면 `2D Pose Estimate` 로 대략 찍고 `--global` 없이 다시 실행.
로봇을 옮긴 뒤 다시 켤 때는 launch 에 `x:= y:= yaw:=` 를 주는 게 가장 확실하다.

## 6. 목표 보내기 (명령, 터미널 2)

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 0.85, y: 1.08}, orientation: {w: 1.0}}}}" --feedback
# 모든 목표 취소
ros2 service call /navigate_to_pose/_action/cancel_goal action_msgs/srv/CancelGoal "{}"
```

`orientation` 은 yaw 의 쿼터니언 (`z = sin(yaw/2)`, `w = cos(yaw/2)`. 90° → `z: 0.707, w: 0.707`).

확인된 목표점은 **211815 지도 기준**: (0.85, 1.08) (0.35, 0.46) (-0.17, 0.77) (1.35, 0.70).
기본 지도(212617)는 원점이 달라 이 좌표를 그대로 쓰면 안 된다 — RViz 에서 마우스를 올리면 아래 상태줄에 좌표가 나온다.

## 7. 상태 확인 (터미널 2)

```bash
for n in map_server amcl planner_server controller_server bt_navigator; do echo -n "$n: "; ros2 lifecycle get /$n; done
ros2 topic echo /amcl_pose --once
ros2 topic hz /scan --qos-reliability best_effort   # 약 10 Hz
ros2 topic hz /odom                                  # 약 50 Hz
python3 ~/project3/tools/nav/pose_error_monitor.py 180   # 0.5 s 마다 위치 어긋남 출력
```

## 끄는 순서

노트북 터미널 1 Ctrl+C → Pi Ctrl+C (팔이 기동 자세로 내려간 뒤 `Arm settled ..., torque OFF`).
Nav2 본체(`component_container`)는 Ctrl+C 뒤 완전히 꺼지기까지 최대 1분. 그 전에 다시 켜지 않는다.

## 참고: 팀 진입점 `recycle_bringup navigation.launch.py`

upstream `nav2.yaml` (AMCL + MPPI + collision_monitor) 기반. RViz·auto_localize·중계는 없다. Isaac 은 `sim/run.sh` 가 이것을 쓴다.

```bash
ros2 launch recycle_bringup navigation.launch.py                                 # 실물, arena_slam 지도, 초기 0 0 0
ros2 launch recycle_bringup navigation.launch.py initial_pose:="0.3 0.5 1.57"    # 초기 위치 x y yaw
ros2 launch recycle_bringup navigation.launch.py use_sim_time:=true              # Isaac (maps/project3.yaml, 0.55 0.55 0)
```

속도는 `drive_speed.yaml` 에서 읽고 `vx_max`·`wz_max`·`ax_max`·`az_max` 로 덮어쓴다. RViz 는 3번 "따로 띄우기" 명령으로.

## 자주 나는 문제

| 증상 | 원인 → 해결 |
|---|---|
| **RViz 에 지도만 뜨고 로봇·스캔·costmap 이 안 보임** | Pi 와 통신 안 됨. ① `robot_ip` 가 옛 IP (12-04: .52 로 줬는데 실제 .95) ② 도메인이 Pi 와 다름 (노트북 16, Pi 55). 확인: `ROS_DOMAIN_ID=<값> ROS_STATIC_PEERS=$PI ros2 topic echo --once --no-daemon /odom --field header` 에 stamp 가 나와야 한다 → 맞는 값으로 Nav2 를 다시 띄운다 |
| Pi 에서 `There is no status packet!` 반복, `Deactivating ... RecycleSystem`, `diff_drive_controller` 활성화 실패 | 배터리 부족 → 충전한 배터리로 교체 |
| Pi 에서 `Package 'recycle_bringup' not found` | Pi `~/.bashrc` 는 `waffle_mpx` 만 source → `source ~/git/PA_lv3_assignment_james/install/setup.bash` |
| `file 'navigation.launch.py' was not found ... recycle_bringup` | `install/setup.bash` 를 안 했거나 다른 워크스페이스. 이 저장소에서 source |
| Nav2 는 뜨는데 RViz 창이 안 뜸 | `rviz:=trueclear` 처럼 다른 글자가 붙음. 정확히 `true` |
| RViz 에서 로봇이 옆으로 누워 있거나 목표로 옆걸음 | `scan_yaw` 안 줌 (pa05 라이다 90°) → Pi launch 에 `scan_yaw:=1.5708` |
| 터미널 2 에서 `ros2 lifecycle`·`send_goal` 이 노드를 못 찾음 | 도메인·DDS 설정이 Nav2 와 다름 → 4번 환경 (중계면 31) |
| **목표를 줘도 안 움직임**, 로그에 `Failed to make progress`, `Robot to approach ... away from collision`, `backup failed: Collision Ahead` | 라이다에 찍힌 차체 자기 부품을 collision_monitor 가 장애물로 봄 (pa05 뒤쪽 0.15~0.22 m, 12-04). `scan_filter` 가 이제 footprint + 2 cm 안의 점을 지운다 — 시작 로그에 `차체 안(footprint + 0.02 m) 점도 제거` 와 `라이다 위치 ... yaw 90°` 가 나와야 한다. 확인: `ros2 topic echo /collision_monitor_state` (터미널 2) |
| RViz 위치가 실제와 몇 cm 다르고 벽에 붙어 멈춤 | AMCL 위치 어긋남 → 5번. 벽에 갇혔으면 손으로 10~15 cm 떼고 다시 |
| 위치가 경기장 반대편으로 잡힘 | 경기장 좌우 대칭 → launch 에 `x:= y:= yaw:=` 를 주거나 `2D Pose Estimate` |
| `gripper_controller` 만 `out of bounds` 로 꺼짐 | 그리퍼 값이 범위 밖. 주행에는 영향 없음 |

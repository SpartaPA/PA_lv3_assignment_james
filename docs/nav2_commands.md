# Nav2 자율주행 명령어 (저장 지도 주행, 실물)

Nav2 만 따로 시험할 때의 명령입니다 (미션은 기본 `use_nav2: false` 라 Nav2 없이 odom 직선으로 주행 — [team_guide.md](team_guide.md) 3절 3)).
`recycle_navigation` 은 이 저장소 `ros2/control/recycle_navigation` 에 있습니다 (예전 `~/project3` 워크스페이스 불필요).
Nav2 launch 는 둘입니다:

| launch | 쓰임 | 도메인 |
|---|---|---|
| `recycle_navigation navigation.launch.py robot_ip:=<Pi IP>` (이 문서) | 노트북. Wi-Fi 중계 (`wifi_relay`) 로 Pi 와 통신하는 노드를 하나로 줄임 | 로봇 쪽 = 지금 `ROS_DOMAIN_ID` (실물 11), 노트북 안 Nav2·RViz = `local_domain` 31 |
| `recycle_bringup navigation.launch.py` | upstream `nav2.yaml` + 실물 SLAM 지도, 같은 도메인 (Isaac 은 `sim/run.sh` 가 씀) | 지금 `ROS_DOMAIN_ID` |

중계 모드는 Pi 로 `/cmd_vel` 하나만 넘깁니다 (`wifi_relay.py`) — `/map`·map TF 는 Pi 에 가지 않으므로 Pi 의 region 탐지·미션과 같이 쓰는 방법은 아직 정해지지 않았습니다.

IP 는 DHCP 라 바뀝니다 (예: Pi `pa05` → `getent hosts pa05.local`, 노트북 `ip -4 addr`). 두 PC 모두 `source $WAFFLE_WS/tools/robot_env.bash` (`ROS_DOMAIN_ID` 기본 11).

## 1. Pi: 로봇 드라이버

노트북에서 Pi 로 접속한다 (`~/.ssh/config` 에 이름을 두면 IP 가 바뀌어도 이름으로 붙는다).

```bash
ssh pa05
```

켜기 전에 팔이 접힌 자세인지 본다 (켤 때 joint2·joint3 가 천천히 조금 움직인다).

```bash
source $WAFFLE_WS/tools/robot_env.bash   # ~/.bashrc 에 넣어 두었으면 생략 (README "2. 빌드")
export ROS_STATIC_PEERS=<노트북 IP>       # Wi-Fi 자동 탐색이 불안정할 때
ros2 launch recycle_bringup robot.launch.py camera:=false   # 주행만. 미션 없이 쓰므로 require_heartbeat 는 기본 false
```

> 진입점은 `recycle_bringup` 하나다 (예전 `turtlebot3_manipulation_bringup robot.launch.py` 는 삭제).
> **Safety Gate 를 거친다** — Nav2 `/cmd_vel` 을 Gate 가 받아 `config/drive_speed.yaml` 상한으로 자른 뒤 바퀴로 보낸다.
> 실물 (`mode:=hardware`) 은 `real:` 값으로 덮어써 **직진 0.15 m/s, 회전 0.8 rad/s** (가속 1.5 m/s²·2.0 rad/s²) — 위쪽 0.26 m/s·1.0 rad/s 는 시뮬레이션 값.
> `recycle_navigation` 의 collision_monitor 출력은 `cmd_vel` 이라 그대로 Gate 로 들어간다 (`nav2_params.yaml` `cmd_vel_out_topic`, 12-04 확인).
> 확인: `ros2 topic info /cmd_vel -v` 에 collision_monitor publisher 와 `safety_gate` subscriber 가 같이 보인다 (중계 모드면 Pi 쪽에서는 `wifi_relay_robot`).

정상이면 `Configured and activated all the parsed controllers list : [... 'imu_broadcaster']` 가 나온다.
아래 메시지는 무시해도 된다 (2026-12-03, 예전 launch 로 확인):
- `Parameter 'lidar_port' is not supported` / `Could not enable FIFO RT scheduling policy`
- 시작 때 한 번 `[DynamixelSDKWrapper] There is no status packet!`
- `camera: Depth stream start failure` — D435 깊이 스트림 문제. Nav2 와는 무관 (인식에는 영향)

노트북에서 로봇이 보이는지 확인 (같은 도메인, 터미널 1 을 띄우기 전):

```bash
ros2 topic hz /scan --qos-reliability best_effort   # 약 10 Hz
ros2 topic hz /odom                                  # 약 50 Hz
```

끌 때는 Pi 터미널에서 Ctrl+C — `Arm settled ..., torque OFF` 가 나오면 끝.

## 2. 노트북 터미널 1: Nav2 + RViz

```bash
source $WAFFLE_WS/tools/robot_env.bash               # ROS_DOMAIN_ID 11 (= robot_domain 기본값)
ros2 launch recycle_navigation navigation.launch.py robot_ip:=<Pi IP> rviz:=true
# 다른 지도: map:=$WAFFLE_WS/models/arena/maps/auto_slam-20261202-211815.yaml
```

`Managed nodes are active` 가 나오면 다음 단계. 로봇이 아직 안 보이면 `Timed out waiting for transform ... odom` 이 반복된다 (Pi 쪽 확인).

| 인자 | 기본값 | 설명 |
|---|---|---|
| `map` | `recycle_navigation/config/real/map/arena_slam.yaml` (실물 SLAM 지도) | 지도 yaml 절대 경로. 예전 지도는 `models/arena/maps/auto_slam-*.yaml` |
| `robot_ip` | (비움) | Pi IP. 주면 Wi-Fi 중계, Nav2·RViz 는 `local_domain` 에서. 비우면 노드마다 직접 통신 (Wi-Fi 막힘, `navigation_notes.md` 1절) |
| `robot_domain` / `local_domain` | `$ROS_DOMAIN_ID` (없으면 30) / `31` | 중계 양쪽 도메인. 실물은 `robot_env.bash` 로 11 |
| `x` `y` `yaw` | `0 0 0` | 초기 위치. SLAM 출발 자리·방향에 두면 그대로 |
| `auto_localize` | `true` | 브링업 때 스캔을 지도에 맞춰 위치를 찾음 (대칭 후보는 지난 위치, 처음이면 x/y/yaw 쪽) |
| `max_speed` / `max_turn` | `0.22` / `1.82` | m/s, rad/s (Nav2 계획 상한). 실물은 Gate 가 0.15 m/s · 0.8 rad/s 로 자르므로 그보다 크게 줘도 효과가 없다. 위치가 자주 어긋나면 `max_turn:=0.6` 처럼 낮춘다 |
| `max_accel` | `1.5` | m/s². `drive_speed.yaml max_linear_accel` 과 같게 |
| `clearance_weight` | `8.0` | 클수록 장애물에서 멀리 돈다 |
| `footprint_padding` | `0.03` | footprint 여유 (m). costmap 하늘색 띠 = 0.125 m + 이 값. 0 으로 달리니 AMCL 위치가 5 cm 어긋났을 때 벽에 붙어 갇혀서 0.03 으로 되돌림 (2026-12-03) |
| `rviz` | `false` | `true` 면 NVIDIA 로 RViz 실행 (`recycle_navigation/config/navigation.rviz`) |
| `use_sim_time` | `false` | 시뮬레이션이면 `true` |

### RViz 화면 (`rviz:=true`)

`nav2_default_view.rviz` 를 고친 `config/navigation.rviz` 를 쓴다.

- **TF 끔** (팔·카메라 좌표축이 겹쳐 보이던 것). 필요하면 Displays 에서 TF 체크.
- **Robot Footprint** (`/robot_footprint`, `footprint_marker` 노드): 초록 = 로봇 크기 0.33 × 0.32 m (팔 접은 상태),
  주황 = padding 을 더한 판정 크기 (padding 0 이면 안 그림), 파란 화살표 = 앞, 글자 = 크기·padding (`0.33x0.32m_pad0.03m`).
- Global/Local Costmap 투명도 0.3/0.7 → 0.15/0.3 (하늘색이 덜 진하게).

색 뜻 (costmap): 분홍 = 장애물, **하늘색 = 로봇 중심이 들어가면 차체가 닿는 구역** (폭 = 중심~앞면 0.125 m + padding),
빨강→파랑 = 장애물에서 멀어질수록 낮아지는 비용 (inflation 0.7 m), 회청색 = 모르는 곳.
하늘색 띠는 로봇 크기라 padding 0 보다 더 줄이면 벽에 부딪힌다. padding 0 은 위치 오차를 흡수할 여유가 없어 기본은 0.03.

## 3. 노트북 터미널 2: 위치 맞추기 · 명령 환경

위치는 launch 의 `auto_localize` 가 브링업 때 찾는다. 틀리면 RViz `2D Pose Estimate` 로 알려 준다
(예전 `tools/nav/relocalize.py`·`pose_error_monitor.py` 는 이 저장소에 없다).

중계 모드에서 Nav2 에 명령·확인을 보내는 터미널은 Nav2 와 같은 노트북 안 도메인 설정이어야 서로 보인다:

```bash
source $WAFFLE_WS/tools/robot_env.bash
export ROS_DOMAIN_ID=31 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_STATIC_PEERS= \
  FASTDDS_DEFAULT_PROFILES_FILE=$WAFFLE_WS/install/recycle_navigation/share/recycle_navigation/config/fastdds_slam.xml
```

## 4. 목표 보내기

RViz `Nav2 Goal` 로 벽·칸막이에서 0.35 m 이상 떨어진 곳을 찍는다.
`auto_slam-20261202-211815` 지도에서 확인된 점: (0.85, 1.08) (0.35, 0.46) (-0.17, 0.77) (1.35, 0.70) — 기본 지도 `arena_slam` 에서는 원점이 달라 그대로 쓸 수 없을 수 있다 (확인 필요).

터미널 2 환경 (3절) 에서 명령으로:

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 0.85, y: 1.08}, orientation: {w: 1.0}}}}" --feedback
# 모든 목표 취소
ros2 service call /navigate_to_pose/_action/cancel_goal action_msgs/srv/CancelGoal "{}"
```

## 5. 상태 확인 (터미널 2 환경)

```bash
for n in map_server amcl planner_server controller_server bt_navigator; do echo -n "$n: "; ros2 lifecycle get /$n; done
ros2 topic echo /amcl_pose --once
```

## 끄는 순서

노트북 터미널 1 Ctrl+C → Pi Ctrl+C (팔이 천천히 처음 자세로 돌아간 뒤 토크가 꺼진다).
Nav2 본체(`component_container`)는 Ctrl+C 뒤 완전히 꺼지기까지 최대 1분 걸린다. 그 전에 다시 켜지 않는다.

## 자주 나는 문제 (2026-12-03)

| 증상 | 원인 → 해결 |
|---|---|
| Pi launch 에서 `There is no status packet!` 반복, `Deactivating ... RecycleSystem`, `diff_drive_controller` 활성화 실패 | 배터리 부족 (곧 Pi 도 꺼짐) → 충전한 배터리로 교체 |
| Nav2 는 뜨는데 RViz 창이 안 뜸 | `rviz:=trueclear` 처럼 다른 글자가 붙음. 값이 정확히 `true` 여야 켜진다 |
| RViz 위치와 실제가 몇 cm 다르고 벽에 붙어 멈춤 | AMCL 위치 어긋남 → RViz `2D Pose Estimate` 로 다시 알려 줌. 벽에 갇혔으면 손으로 10~15 cm 떼고 다시 |
| 위치가 경기장 반대편으로 잡힘 | 경기장 좌우 대칭이라 반대편과 구별 못 함 (`auto_localize` 는 지난 위치·x/y/yaw 에 가까운 쪽) → RViz `2D Pose Estimate` 로 대략 찍음 |
| `gripper_controller` 만 `out of bounds` 로 꺼짐 | 정전기 이후 그리퍼 값이 범위 밖. 주행에는 영향 없음 |

# Nav2 자율주행 명령어 (저장 지도 주행, 실물)

이 노트북에서 실제로 동작하는 스택은 `~/project3` 워크스페이스의 `recycle_navigation` 입니다
(`models/arena/maps/auto_slam-*` 지도를 만든 곳, `auto_slam.launch.py` = slam_toolbox).
팀 저장소의 `recycle_bringup navigation.launch.py` 는 이 노트북에 빌드되어 있지 않아
`file 'navigation.launch.py' was not found ... recycle_bringup` 오류가 납니다.

IP: Pi `pa05` 10.2.150.52, 노트북 10.2.150.177 (2026-12-03 확인. Pi IP 는 DHCP 라 바뀐다 → `getent hosts pa05.local` 로 확인). `ROS_DOMAIN_ID=16`.

## 1. Pi: 로봇 드라이버

노트북에서 Pi 로 접속한다 (`~/.ssh/config` 의 `pa05` = `pa05.local`, IP 가 바뀌어도 이름으로 붙는다).

```bash
ssh pa05
```

Pi 의 `~/.bashrc` 가 `ROS_DOMAIN_ID=16` 과 `source ~/waffle_mpx/src/tools/lyrical_env.bash` 를 이미 해 준다.
켜기 전에 팔이 접힌 자세인지 본다 (켤 때 joint2·joint3 가 천천히 조금 움직인다).

```bash
export ROS_STATIC_PEERS=10.2.150.177      # 노트북 IP (ip -4 addr 로 확인)
ros2 launch recycle_bringup robot.launch.py            # 카메라 기본 켜짐. 주행만 하면 camera:=false
```

> 2026-12-04: 예전 `ros2 launch turtlebot3_manipulation_bringup robot.launch.py project3_cameras:=true` 는 삭제됐다
> (진입점은 `recycle_bringup` 하나). Pi 워크스페이스에 이 저장소 develop 을 받아 다시 빌드한 뒤 위 명령을 쓴다.
> 새 진입점은 **Safety Gate 를 거친다** — Nav2 `/cmd_vel` 을 Gate 가 받아 `config/drive_speed.yaml` 상한
> (직진 0.26 m/s, 회전 1.0 rad/s, 가속 1.5 m/s²·2.0 rad/s²) 으로 자른 뒤 바퀴로 보낸다.
> `recycle_navigation` 의 collision_monitor 출력은 `cmd_vel` 이라 그대로 Gate 로 들어간다 (`nav2_params.yaml` `cmd_vel_out_topic`, 12-04 확인).
> 확인: `ros2 topic info /cmd_vel -v` 에 collision_monitor publisher 와 `safety_gate` subscriber 가 같이 보인다.

정상이면 `Configured and activated all the parsed controllers list : [... 'imu_broadcaster']` 가 나온다.
아래 메시지는 무시해도 된다 (2026-12-03, 예전 launch 로 확인):
- `Parameter 'lidar_port' is not supported` / `Could not enable FIFO RT scheduling policy`
- 시작 때 한 번 `[DynamixelSDKWrapper] There is no status packet!`
- `camera: Depth stream start failure` — D435 깊이 스트림 문제. Nav2 와는 무관 (인식에는 영향)

노트북에서 로봇이 보이는지 확인 (터미널 1 환경에서):

```bash
ros2 topic hz /scan --qos-reliability best_effort   # 약 10 Hz
ros2 topic hz /odom                                  # 약 50 Hz
```

끌 때는 Pi 터미널에서 Ctrl+C — `Arm settled ..., torque OFF` 가 나오면 끝.

## 2. 노트북 터미널 1: Nav2 + RViz

```bash
cd ~/project3 && source ~/waffle_mpx/src/tools/lyrical_env.bash && source install/setup.bash
export ROS_DOMAIN_ID=16 ROS_STATIC_PEERS=10.2.150.52
MAP=$HOME/PA_lv3_assignment_james/models/arena/maps/auto_slam-20261202-211815.yaml
ros2 launch recycle_navigation navigation.launch.py map:=$MAP rviz:=true
```

`Managed nodes are active` 가 나오면 다음 단계. 로봇이 아직 안 보이면 `Timed out waiting for transform ... odom` 이 반복된다 (Pi 쪽 확인).

| 인자 | 기본값 | 설명 |
|---|---|---|
| `map` | (필수) | 지도 yaml 절대 경로. `~/project3/results/maps/` 에는 211815·212617 이 없다 |
| `x` `y` `yaw` | `0 0 0` | 초기 위치. SLAM 출발 자리·방향에 두면 그대로 |
| `max_speed` / `max_turn` | `0.22` / `1.82` | m/s, rad/s (2026-12-03 직진 0.15 → 0.22, 회전 0.4 → 1.82 = 로봇 상한). 라이다 10 Hz라 빨리 돌면 위치가 번질 수 있다 → 위치가 자주 어긋나면 `max_turn:=0.6` 처럼 낮춘다. `recycle_bringup` 으로 띄우면 Gate 가 회전을 1.0 rad/s 로 자르므로 1.0 보다 크게 줘도 효과가 없다 |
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

## 3. 노트북 터미널 2: 위치 맞추기 (2D Pose Estimate 대신)

```bash
cd ~/project3 && source ~/waffle_mpx/src/tools/lyrical_env.bash && source install/setup.bash
export ROS_DOMAIN_ID=16 ROS_STATIC_PEERS=10.2.150.52 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  FASTDDS_DEFAULT_PROFILES_FILE=$HOME/project3/install/recycle_navigation/share/recycle_navigation/config/fastdds_slam.xml
MAP=$HOME/PA_lv3_assignment_james/models/arena/maps/auto_slam-20261202-211815.yaml   # 터미널 1과 같은 지도
python3 tools/nav/relocalize.py --map $MAP --global --publish   # 어디 있든 찾기 (약 10 s)
python3 tools/nav/relocalize.py --map $MAP --publish            # 조금 어긋났을 때
```

정합 오차가 3 cm 를 넘으면 보내지 않는다. 로봇을 손으로 옮긴 뒤나 위치가 이상할 때 다시 실행한다.
`ROS_AUTOMATIC_DISCOVERY_RANGE`·`FASTDDS_DEFAULT_PROFILES_FILE` 은 launch 가 Nav2 에 거는 설정과 같아야 서로 보인다.

## 4. 목표 보내기

RViz `Nav2 Goal` 로 벽·칸막이에서 0.35 m 이상 떨어진 곳을 찍는다.
211815 지도에서 확인된 점: (0.85, 1.08) (0.35, 0.46) (-0.17, 0.77) (1.35, 0.70)

터미널 2 환경에서 명령으로:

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
python3 tools/nav/pose_error_monitor.py 180   # 0.5 s 마다 위치 어긋남 출력
```

## 끄는 순서

노트북 터미널 1 Ctrl+C → Pi Ctrl+C (팔이 천천히 처음 자세로 돌아간 뒤 토크가 꺼진다).
Nav2 본체(`component_container`)는 Ctrl+C 뒤 완전히 꺼지기까지 최대 1분 걸린다. 그 전에 다시 켜지 않는다.

## 자주 나는 문제 (2026-12-03)

| 증상 | 원인 → 해결 |
|---|---|
| Pi launch 에서 `There is no status packet!` 반복, `Deactivating ... TurtleBot3ManipulationSystem`, `diff_drive_controller` 활성화 실패 | 배터리 부족 (곧 Pi 도 꺼짐) → 충전한 배터리로 교체 |
| Nav2 는 뜨는데 RViz 창이 안 뜸 | `rviz:=trueclear` 처럼 다른 글자가 붙음. 값이 정확히 `true` 여야 켜진다 |
| RViz 위치와 실제가 몇 cm 다르고 벽에 붙어 멈춤 | AMCL 위치 어긋남 → 3번 `relocalize.py --publish`. 벽에 갇혔으면 손으로 10~15 cm 떼고 다시 실행 |
| `relocalize.py --global` 이 "대칭 경기장" 경고로 안 보냄 | 경기장 좌우 대칭이라 반대편과 구별 못 함 → RViz `2D Pose Estimate` 로 대략 찍고 `--global` 없이 실행 |
| `gripper_controller` 만 `out of bounds` 로 꺼짐 | 정전기 이후 그리퍼 값이 범위 밖. 주행에는 영향 없음 |

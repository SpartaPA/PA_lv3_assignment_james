# 실물 시험 절차

mock 에서 통과한 것은 배선·거부 동작뿐입니다. 실물에서는 **한 단계씩** 확인하고 다음으로 넘어갑니다.
각 단계 결과(통과/실패, 측정값)를 기록해 두세요. 터미널별 전체 실행 순서·지시 명령은 [team_guide.md](team_guide.md) 3절.

측정값은 `tools/measure/measurements.yaml` 에 적고 `python3 tools/measure/check_measurements.py` 로 코드 값과 비교합니다.
로봇을 켜고 읽는 값(깊이 최소거리·위치, LiDAR 각, 오도메트리, 그리퍼 간격)은 `python3 tools/measure/measure_ros.py <depth|point|scan|odom|gripper>`
(토픽 구독만 — 로봇은 텔레옵·Gate 액션으로 사람이 움직입니다).

## 0. 시작 전 (매번)

- [ ] OpenCR 전원 스위치에 손이 닿는다. 이상하면 **전원부터 끈다** (소프트웨어 E-stop 은 보조).
- [ ] 팔을 손으로 **살짝 편 자세**로 옮겨 둔다. 접힌 휴식 자세(j2≈-2.06, j3≈1.54, j4≈-1.84)는 main 9fbf0c1 관절 한계 밖이다 (KNOWN_ISSUES #4).
- [ ] 팔 아래·카메라 앞에 손·물건이 없다. 바닥 1 m 반경을 비운다.
- [ ] 통신 오류·종료 시 팔 토크가 꺼져 떨어질 수 있다 (KNOWN_ISSUES #1). 팔을 받칠 사람이 옆에 있다.
- [ ] Pi·노트북 모두 `source tools/robot_env.bash` → `ROS_DOMAIN_ID=11` (같은 네트워크의 다른 로봇과는 다른 값). 두 PC 가 같은 커밋으로 빌드됐다.

## 1. 기동 (카메라 없이)

```bash
ros2 launch recycle_bringup robot.launch.py camera:=false
```

- [ ] `ros2 control list_controllers` → 4개 active (+ imu_broadcaster)
- [ ] `ros2 topic echo /safety/status --once` → estop_latched false, joint_state_ok true
- [ ] `ros2 action list` 에 `/arm_controller/follow_joint_trajectory` 가 **없다** (Gate 우회 차단)

## 2. E-stop

```bash
ros2 topic pub --once /safety/estop std_msgs/msg/Bool "{data: true}"
ros2 topic echo /safety/status --once            # estop_latched: true
ros2 service call /safety/reset std_srvs/srv/Trigger
```

## 3. 팔 (작은 동작부터)

```bash
ros2 action send_goal /arm_task recycle_interfaces/action/ArmTask "{task: home}" --feedback
```

- [ ] 천천히 운반 자세로 간다. 카메라·차체에 닿지 않는다.
- [ ] `ros2 topic echo /safety/events` 에 accept 기록.

그리퍼: 손으로 물체를 손가락 사이에 대고 pick 을 시험하기 전에, 열기/닫기만 먼저.

```bash
ros2 action send_goal /safety/gripper/follow_joint_trajectory control_msgs/action/FollowJointTrajectory \
 "{trajectory: {joint_names: [gripper_left_joint], points: [{positions: [0.018], time_from_start: {sec: 2}}]}}"
```

- [ ] **그리퍼 안쪽 폭을 자로 재서** `tools/analysis/objects.yaml` 에 기록 (todo.md #6).

## 4. 바퀴

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/TwistStamped "{twist: {linear: {x: 0.05}}}"
# Ctrl-C 하면 0.3 s 안에 감속 정지해야 함
```

- [ ] `/odom` 속도가 0.15 m/s 를 넘지 않는다. 명령을 끊으면 멈춘다.

## 5. 카메라 + 인식

```bash
ros2 launch recycle_bringup robot.launch.py                                   # 카메라 포함 (Pi)
ros2 launch recycle_perception perception.launch.py detector:=region          # Pi: 깊이 + 지도 영역 탐지 (map TF 필요)
ros2 launch recycle_perception perception.launch.py localizer:=false vlm:=true  # 노트북: VLM (먼저 ollama pull qwen3-vl:4b)
```

- [ ] region 탐지는 map 좌표를 쓴다 → 지도·AMCL (`ros2 launch recycle_bringup navigation.launch.py`) 이 같은 도메인에서 돌고 있다 (team_guide 3절 3)).
- [ ] 물체를 로봇 앞 0.5 / 0.7 / 1.0 m 에 두고 `/recycle/objects` 위치를 줄자 값과 비교 (오차 기록).
- [ ] `ros2 service list | grep vlm` 에 `/recycle/vlm_check` · `/recycle/vlm_select`.
- [ ] D435 최소 측정거리 실측 → `tools/analysis/d435.yaml`.

## 6. 집기 (차체 고정)

물체를 손으로 `grasp_cell` 위치(예: base_footprint 기준 x=0.0, y=0.21)에 놓고:

```bash
ros2 action send_goal /arm_task recycle_interfaces/action/ArmTask \
 "{task: pick, target: {header: {frame_id: base_footprint}, point: {x: 0.0, y: 0.21, z: 0.033}}, approach_pitch_rad: 1.5708}" --feedback
```

- [ ] 집음/빈손 판정이 실제와 맞는다. 10회 성공률 기록.

## 7. VLA 접근 (미션 없이)

노트북에서 VLA 실행기 (`--execute` 없이, 명령 토픽 `/vla/blocked/*` 로 remap) 와 `ros2 launch recycle_vla vla_adapter.launch.py instruction:=pick_and_place`
를 띄운다 (명령 전체는 [ros2/control/recycle_vla/README.md](../ros2/control/recycle_vla/README.md) "실물에서 실행"). 두 PC 에서 `chronyc tracking` 으로 시계를 먼저 확인.

- [ ] 팔을 관측 자세(`home`)에 두고 `/vla/enable` (role `approach`) → `ros2 topic echo /vla/result --once` 가 `reached` 또는 사유 있는 `timeout`·`rejected`.
- [ ] `/safety/events` 에 Gate accept/reject 기록, 바퀴는 움직이지 않는다.

## 8. 미션 (물체 1개, 수거함 1개)

- [ ] 수거함 위치를 odom(`bin_frame`) 기준으로 재서 `mission.yaml` 의 `mission_master:` 구역 클래스 `bin_pose` 에 기록 (비어 있으면 대상을 고른 뒤 사이클 실패).
- [ ] Pi 구동을 `robot.launch.py require_heartbeat:=true` 로 다시 띄웠다 (평가 회차 필수).
- [ ] `ros2 launch recycle_bringup record.launch.py` 로 기록 시작.
- [ ] `ros2 launch recycle_mission mission.launch.py` → `ros2 node list` 에 `/mission_master` · `/perception_master` · `/control_master`.
- [ ] 평가 회차면 `ros2 param set /mission_master run_kind eval` 뒤
      `ros2 service call /mission/collect recycle_interfaces/srv/Collect "{classes: [carton], instruction: '종이팩 수거해줘'}"`
      (전부 수거는 `ros2 service call /mission/start std_srvs/srv/Trigger`).
- [ ] 결과 기록 `~/lv3_runs/<run_id>/mission.jsonl` (Pi), VLM 기록 `~/lv3_runs/<run_id>/vlm/` (노트북), VLA 기록 `vla.jsonl` (어댑터 PC) 에서
      사이클 시간·성공 여부 확인 (`python3 tools/metrics/metrics.py ~/lv3_runs ...`).

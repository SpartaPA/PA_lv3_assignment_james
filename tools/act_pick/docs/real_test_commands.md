# 실물 시험 명령어 (터미널별, 2026-12-07)

PC(노트북)와 로봇(papimon)으로 나눠 적었습니다. 터미널 하나에 명령 하나씩 띄워 두고 디버깅합니다.
IP는 DHCP로 바뀔 수 있습니다. papimon은 `getent ahostsv4 papimon.local`로 확인하고,
노트북 IP는 papimon에 접속할 때 사용되는 주소를 확인합니다.

## 0. 공통 환경 (모든 터미널 맨 처음)

PC 터미널마다:
```bash
source /opt/ros/lyrical/setup.bash && source ~/lv3_ws/install/setup.bash && source ~/act_pick_env/env.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_DOMAIN_ID=27 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
export ROS_STATIC_PEERS="$(getent ahostsv4 papimon.local | awk 'NR==1 {print $1}')"
cd ~/PA_lv3_assignment_james
```

papimon 터미널마다 (PC에서 `ssh papimon` 후):
```bash
source /opt/ros/lyrical/setup.bash && source ~/lv3_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI=file://$HOME/lv3_ws/config/cyclonedds.xml \
       ROS_DOMAIN_ID=27 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
export ROS_STATIC_PEERS="${SSH_CONNECTION%% *}"
```
- papimon `~/.bashrc`는 도메인 30을 씁니다. act_pick 시험은 27로 맞춥니다 (위 export가 덮어씀).
- PC↔papimon은 CycloneDDS만 됩니다 (Fast DDS는 서로 못 찾음).

---

## A. ACT 집기 시험 (act_runner)

### 로봇 (papimon)

| 터미널 | 할 일 | 명령 |
| --- | --- | --- |
| R1 | 로봇 구동 (스트림 Gate, 팔 가속 40/속도 100) | 아래 |
| R2 | 상태 감시 (메모리·디스크) | `watch -n 2 'free -m; df -h /'` |

R1:
```bash
ros2 launch recycle_bringup robot.launch.py \
  safety_params:=$HOME/lv3_ws/PA_lv3_assignment_james/tools/act_pick/cfg/safety_gate_stream.yaml \
  safety_stream_hardware:=true arm_profile_acceleration:=40 arm_profile_velocity:=100
```
- 정상: 로그에 `Successful 'activate' of hardware`, 부저가 올라가는 소리(도미솔)
- `There is no status packet` = OpenCR·모터 전원 꺼짐
- 끌 때: R1에서 Ctrl+C. ssh로 원격에서 끌 땐 `pkill -f "[r]os2_control_node"` (대괄호 필수, 없으면 ssh 셸까지 죽음)

### PC

| 터미널 | 할 일 | 명령 |
| --- | --- | --- |
| P1 | 연결 확인 → 집기 실행 | 아래 |
| P2 | 관절·카메라 수신 속도 | `ros2 topic hz /joint_states` / `ros2 topic hz /camera/color/image_raw/compressed` (약 15 Hz) |
| P3 | Gate 거부·E-stop 사유 | `ros2 topic echo /safety/events` |
| P4 | 결과 부저 확인 | `ros2 topic echo /recycle/buzzer` |
| P5 | 손목 카메라 화면 | `python3 tools/act_pick/view_cam.py` (q로 끝) |

P1 순서:
```bash
# 1) 연결 확인: papimon 토픽이 보이는지
ros2 topic list | grep -E "joint_states|camera/color"

# 2) 그리퍼 닫힘 값 읽기: 손으로 끝까지 닫은 상태에서 gripper_left_joint 값
ros2 topic echo --once /joint_states

# 3) 부저 손으로 울려 보기 (1 올라감 / 3 ERROR / 0 내려감)
ros2 topic pub --once /recycle/buzzer std_msgs/msg/UInt8 '{data: 1}'

# 4) 집기 (하이브리드: ACT 접근 + IK 마무리 + 수직 들기). 첫 시험은 --speed 낮게, 손은 E-stop 위에
python3 tools/act_pick/act_runner.py --command "캔을 집어" --execute \
  --joint-offset 0.822,-0.788,-0.764,-0.072 --gripper-closed <2)의 값> --gripper-dir -1 --open-span 0.024 --wait-data 30 \
  --stream --stream-traj 1.2 --stream-period 0.2 --stream-step 0.25 --stream-min-dur 0.12 --vmax 1.6 --speed 2.5 \
  --no-aim --return-direct --ik-finish --no-think --converge-tol 0.08 --stream-calm 0.3 --lift-z 0.05
```
- 물체 바꾸기: `--command "페트병을 집어"`, `"종이팩을 집어"`
- 눕힌 물체: `--lying --ik-switch 0.15` 추가
- 비스듬한 종이팩: `--finish-lateral 0.02 --finish-radius 0.022`
- 여러 번: `--trials 5 --place-back`
- 결과 확인: 터미널 끝 줄 `END DONE(holding)` / `END HOLD(...)`, 부저(잡음 = 올라감, 그 밖 = ERROR), 기록 `tools/act_pick/act_runs/<시각>/log.jsonl`
- 멈출 때: Ctrl+C. 이상하면 OpenCR 전원부터 끄기

---

## B. papimon ACT 전체 미션

노트북의 `sim/sim.local.env`에 `ACT_GRASP=1`을 설정한 뒤 `sim/real_manual.sh`로 필요한 노드를 띄웁니다.
RViz에서 초기 자세를 지정한 뒤 `sim/real_manual.sh go`를 실행합니다. 탐지기와 ACT 응답 노드의 준비 확인을 통과하면 수거를 시작합니다.

`ACT_PICK_CFG`의 기본 설정은 `tools/act_pick/cfg/act_pick_papimon.yaml`입니다. `real_v5`를 시험할 때는
`tools/act_pick/cfg/act_pick_papimon_real_v5.yaml`을 지정합니다. 두 설정 모두 Lens-0가 종이팩·페트병·캔을 번갈아 조회합니다.
`real_v5`는 ACT 집기 모델입니다. Lens-0가 물체를 찾고, ACT는 관절·영상·종류·중심축 입력을 사용해 집기 동작을 생성합니다.

초기 태그 촬영 전에 손목 카메라 영상 수신을 확인합니다. 물체 탐색은 지도 위치를 기준으로 방향을 정하고,
각 방향에서 팔을 멈춘 상태로 프레임을 처리합니다. 지도 기반 방향을 계획할 수 없으면 회차를 중단합니다.

### 정지 관측만 시험

로봇에서 카메라·관절·오도메트리·TF가 올라온 상태에서 차체와 팔을 멈춥니다.
노트북 공통 환경을 적용한 뒤 물체를 앞에 놓고 아래 명령으로 Lens-0 관측만 시작합니다.

```bash
python3 tools/act_pick/act_pick_server.py --ros-args \
  --params-file tools/act_pick/cfg/act_pick_papimon.yaml -p detect.only:=true
```

`/recycle/objects`에서 바닥 좌표를, `/recycle/detect_image/compressed`나 서버 기록의
`detect/`에서 검출 상자와 탈락 이유를 확인합니다. `log.jsonl`의 같은 `frame` 값 아래에 세 종류의 결과가 기록됩니다.
가까운 거리와 수거함까지의 중간 거리에서 각각 확인합니다.

## C. 팀 전체 미션 시험 (pi_all + laptop_all + collect.sh)

자세한 내용은 `docs/team_guide.md` 3절과 `docs/real_robot_test.md`.

### 로봇 (papimon)

| 터미널 | 할 일 | 명령 |
| --- | --- | --- |
| R1 | 로봇 + 인식 + Nav2 + 미션 세 Master | `ros2 launch recycle_bringup pi_all.launch.py` |
| R2 | 상태 감시 | `watch -n 2 'free -m; df -h /'` |

- 녹화가 필요하면 `record:=true`를 붙입니다. 다만 papimon SD 카드가 95% 차 있으니 bag은 PC에서 녹화하는 것을 권장합니다.
- 물체 지도 로그는 R1 터미널에 나옵니다:
  - 확정: `물체 지도: <종류> #<id> 확정 map (x, y) 관측 n 퍼짐 s cm`
  - 지움: `물체 지도: … 근처 n 항목 지움 — 집어 감`
  - 수거함: `수거함 등록: <종류> bin_pose …`
- 좌표 정확도는 먼저 이렇게 확인합니다: 줄자로 잰 자리에 물체를 두고, 전체 스캔 후 `/perception/object_map` 좌표와 비교합니다.

### PC

| 터미널 | 할 일 | 명령 |
| --- | --- | --- |
| P1 | VLM + VLA | `ros2 launch recycle_bringup laptop_all.launch.py` (VLM만: `vla:=false`) |
| P2 | 지시 | `tools/real/collect.sh can` / `all` / `stop` / `status` |
| P3 | 미션 상태 | `ros2 topic echo /mission/status` |
| P4 | control 상태·거부 사유 | `ros2 topic echo /control/status` |
| P5 | Gate 거부·E-stop | `ros2 topic echo /safety/events` |
| P6 | 결과 부저 | `ros2 topic echo /recycle/buzzer` |
| P7 | 물체 지도 (확정 항목, map) | `ros2 topic echo /perception/object_map` (RViz: MarkerArray `/perception/object_map/markers`) |

- 비상: `tools/real/collect.sh estop` → 해제 `tools/real/collect.sh reset` (소프트웨어 E-stop은 보조, 먼저 OpenCR 전원)
- 액션(Drive·Pick·Place·Recover)이 끝날 때마다 부저: 성공 = 올라감, 실패 = ERROR, 취소 = 내려감. 터미널에는 control_master의 `<액션> 성공: …` / `<액션> 실패 [code …]: …` 로그

---

## 부저 소리 정리 (/recycle/buzzer, PR #69 · #70 · #71)

| 소리 × 횟수 | 언제 | 누가 |
| --- | --- | --- |
| 올라감 (도미솔) ×1 | 액션 성공, ACT 집기에서 물체를 잡음. 로봇 구동을 시작할 때도 같은 소리 | control_master, act_runner |
| ERROR ×1 | 액션 실패, ACT 집기에서 못 잡음·중단 | control_master, act_runner |
| 내려감 (솔미도) ×1 | 액션 취소. 로봇 구동을 끌 때도 같은 소리 | control_master |
| 내려감 ×2 | 캔이 물체 지도에 새로 확정됨 | perception_master (#71) |
| 내려감 ×3 | 페트가 새로 확정됨 | perception_master (#71) |
| 내려감 ×4 | 종이팩이 새로 확정됨 | perception_master (#71) |
| 올라감 ×2 | 수거함 등록 (회차 시작 때 새로 생겼거나 옮겨진 bin_pose) | mission_master (#71) |

- 여러 번 울리기는 #70(BuzzerQueue)이 있어야 소리가 깨지지 않습니다. 같은 노드의 묶음 사이는 1 s 쉽니다.
- 끄는 방법:
  - control_master, act_pick_server: `action_buzzer:=false`
  - act_runner: `--no-beep`
  - perception_master: `object_map.beep:=false`
  - mission_master: `bin_beep:=false`
- 소리가 안 나면: P4에 메시지가 오는지 → R1 로그에 `Buzzer: listening on /recycle/buzzer`가 있는지 확인

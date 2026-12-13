# recycle_solo_ws

> **팀 저장소 안의 사본입니다.** 팀 코드(`ros2/`)와 따로 돌고, `COLCON_IGNORE` 로 팀 빌드에서 빠집니다.
> 아래 명령은 `~/recycle_solo_ws` 에 있다고 보고 씁니다. 여기서 쓰려면 먼저 이 폴더를 그 이름으로 복사하고 `COLCON_IGNORE` 를 지웁니다:
> ```bash
> cp -r solo ~/recycle_solo_ws && rm ~/recycle_solo_ws/COLCON_IGNORE
> ```
> **`data/`, `scripts/robot.env`, `act_pick/robots/pa05.env` 는 로봇 pa05 와 그 경기장에서 잰 값입니다. 다른 로봇에서는 다시 재야 합니다.**
> ACT 집기(`pick_method:=act`)에는 모델(`~/real_v6_050000`), 가상환경(`~/act_pick_env`), 팀 저장소 빌드가 따로 필요합니다.

개인 재활용 수거 미션 구현 (팀 프로젝트와 분리). 설계: "재활용 수거 미션 설계" 문서.

로봇(Pi) 드라이버는 Pi 에 설치된 팀 bringup 을 실행만 하고, 이 폴더에는 노트북에서 도는 코드만 둔다.

## 빌드

```bash
cd ~/recycle_solo_ws && source /opt/ros/lyrical/setup.bash && colcon build --symlink-install
```

## 실물 검증 1단계: 집기 단독 (teach)

1. 터미널 1 — Pi 드라이버 켜기 (Ctrl+C 로 끔)
   ```bash
   ~/recycle_solo_ws/scripts/robot_up.sh
   ```
2. 터미널 2 — teach 노드
   ```bash
   source ~/recycle_solo_ws/scripts/env.bash && ros2 run recycle_solo teach_node
   ```
3. 물체를 손으로 이상적인 위치에 놓고, 키보드로 팔을 움직여 자세를 저장한다 (`p`).
   자세 이름: `above_standing`, `grasp_standing`, `above_lying`, `grasp_lying` (`data/poses.yaml` 의 sequences 가 이 이름을 쓴다).
4. `x` → `pick_standing` 또는 `pick_lying` 으로 순서를 실행하고, 끝에 나오는 그리퍼 값으로 쥐었는지 본다.
   빈손일 때와 종류별로 쥐었을 때의 그리퍼 값을 적어 두고 `gripper_empty_min` 을 정한다.

자세 값은 `data/poses.yaml` 에 저장된다. sequences 는 파일에서 직접 고치고 `u` 로 다시 읽는다 (저장하면 주석은 사라진다).

실측 (2026-12-07): 빈손으로 닫으면 0.0150, 쥐었을 때 -0.0063~-0.0011 → 빈손 기준 0.007.
기록 자리에서 좌우·앞뒤 2 cm 옮겨도 집힘, 각도도 어느 정도 그리퍼가 닫히며 맞춰 줌 → 화면 맞춤 목표 ±1.5 cm, ±15°.

## 실물 검증 2단계: 깊이 탐지 (화면 맞춤 준비)

1. teach 로 "내려다보기" 자세를 `look` 으로 저장한다: 기록 자리에 놓은 물체가 손목 카메라 화면 가운데쯤 보이고, 그리퍼 손가락이 화면에 안 보이는 자세.
2. 터미널 3 — 깊이 탐지
   ```bash
   source ~/recycle_solo_ws/scripts/env.bash && ros2 run recycle_solo depth_object_node
   ```
   1초마다 `물체: x y (m), 긴 축 (°), 높이 (m), 서 있음/누워 있음` 이 찍힌다 (base_footprint 기준). 결과는 `/solo/object` 토픽.
3. 확인할 것: 물체를 1 cm 옮기면 x·y 가 1 cm 바뀌는지, 누운 물체를 돌리면 긴 축 각도가 따라 도는지, 서 있음/누워 있음이 맞는지.

주요 파라미터 (`--ros-args -p 이름:=값`): `roi_x_min/max`, `roi_y_half` (관심 영역), `standing_min_height` (서 있음 기준 높이 0.09 m),
`min_range` (카메라에서 이보다 가까운 점 무시, 손가락 제외 0.15 m), `depth_transport` (기본 compressedDepth).

실측 (2026-12-07): look = [0, -1, 0.7, 0.45]. 카메라 각도 약 1° 오차로 먼 바닥이 1~2 cm 떠 보여서, 바닥은 매 프레임 RANSAC 평면으로 맞춘다.
집기 자리의 서 있는 캔: x 0.234, y 0.003 m, 높이 13.5 cm (흔들림 1 mm).

영상 보기 (look 자세 맞출 때만, 끝나면 q 로 끔 — Wi-Fi 절약):
```bash
source ~/recycle_solo_ws/scripts/env.bash && ros2 run recycle_solo camera_view_node
```

## 실물 검증 2단계: 화면 맞춤 (align_node)

depth_object_node 가 떠 있는 상태에서 (터미널 3), 터미널 4:

1. 목표 기록 — 물체를 집기 자리에 놓고 (서 있음·누워 있음 각각 한 번)
   ```bash
   source ~/recycle_solo_ws/scripts/env.bash && ros2 run recycle_solo align_node --ros-args -p mode:=record
   ```
   `data/targets.yaml` 에 `standing`, `lying` 으로 저장된다.
2. 맞춤 — 물체를 집기 자리에서 옮기거나 로봇을 조금 옮긴 뒤
   ```bash
   source ~/recycle_solo_ws/scripts/env.bash && ros2 run recycle_solo align_node
   ```
3. 맞춤 + 집기 (`pick_standing` / `pick_lying` 자동 선택)
   ```bash
   source ~/recycle_solo_ws/scripts/env.bash && ros2 run recycle_solo align_node --ros-args -p pick:=true
   ```

바퀴가 움직인다 (최대 0.05 m/s, 0.3 rad/s). 로봇 주변 30 cm 를 비울 것. 멈추려면 Ctrl+C (안전 게이트가 0.3 s 안에 멈춤).
주요 파라미터: `position_tolerance` 0.015 m (누워 있음), `standing_position_tolerance` 0.007 m (서 있음), `yaw_tolerance_deg` 15, `backoff` 0.20 m, `max_rounds` 6, `max_drive` 0.80 m, `max_turn_deg` 180.

## 연결 설정

`scripts/robot.env` — 로봇 도메인 55, Pi `pa05.local`, ssh 이름 `pa05`.
안전 게이트는 기본 설정(팔 충돌 검사 켜짐)으로 켠다. 바닥 가까이 집기가 거부되면 `SAFETY_PARAMS=<Pi 경로>` 로 다른 설정을 준다.

## 3단계-1: 지도 위치 추정 + Nav2 주행

지도·Nav2 설정은 팀 recycle_navigation 의 실물 값(12-07)을 `src/recycle_solo/config/nav` 로 복사해 둔 것이다 (팀 저장소는 건드리지 않음).
Wi-Fi 중계(`wifi_relay_node`)만 로봇 도메인 55 에서 Pi 와 통신하고, Nav2·RViz 는 노트북 안 도메인 56 에서 돈다.
`/amcl_pose` 는 로봇 도메인으로도 옮겨 준다 (내 노드들이 지도 위 위치를 쓸 수 있게).

```bash
source ~/recycle_solo_ws/scripts/env.bash && ros2 launch recycle_solo nav.launch.py   # 출발 위치 기본 = 시작 모서리 (-1.86, 0.82, -1.55 rad)
```

RViz 에서 빨간 스캔이 지도 벽에 겹치는지 보고, 아니면 `2D Pose Estimate` 로 위치를 알려 준다. 목표는 `2D Goal Pose`.

## 3단계-2·3: 경기장 스캔 (수거함 AprilTag + 바닥 물체)

먼저 teach 로 카메라를 최대한 높이 든 자세를 `scan_high` 로 저장한다 (손가락이 화면에 안 보이게).
미션은 바닥 물체를 `scan_low` (카메라 높이 0.31 m, 36° 아래, 바닥 약 0.2~1.16 m, URDF 로 계산) 로 스캔한다. 수거함 태그는 처음에 `scan_high` 로 한 번 찾아 `bins.yaml` 에 두면 미션 동안 그대로 쓴다.
nav.launch.py 가 떠 있는 상태에서 (지도 위치 `/amcl_pose` 필요):

```bash
source ~/recycle_solo_ws/scripts/env.bash && ros2 run recycle_solo arena_scan_node
```

팔이 `scan_high` 에서 joint1 을 -120°~+120° 30° 씩 돌리며 (각도마다 멈춘 뒤 0.5 초 기다리고 1 초 모음):
- 수거함: 태그 30 캔 / 31 페트 / 32 종이팩, 태그 안쪽 깊이 중앙값 → `data/bins.yaml`. `[x, y, 잰 거리]` 로 저장. 1.2 m (`bin_max_range`) 안에서 3 번 넘게 본 것만 쓰고, 저장된 값보다 가까이서 잰 것이면 바꾼다 (잰 거리가 없는 예전 값은 바꿈, 무조건 다시 재려면 `-p refresh_bins:=true`). 12-08: 전날 값을 계속 써서 수거함이 12 cm 어긋났다. 태그가 다른 수거함 자리 0.15 m (`bin_swap_distance`) 안에서 3 번 넘게 보이면 두 수거함이 맞바뀐 것으로 보고 자리를 서로 바꾼다 (12-10).
  이전에 찾은 수거함은 남기고 다시 찾은 것만 바꾼다. 못 찾은 것이 있으면 경기장 가운데로 옮겨 다시 돌린다.
- 바닥 물체: 깊이 점의 바닥 평면 위 높이 → 지도 2 cm 격자에 모아 덩어리로 → `data/objects.yaml` (매번 새로).
  지도 벽 5 cm·수거함 30 cm 안은 빼고 (벽에서 15 cm 안의 폭 한 칸짜리 줄, 벽에서 10 cm 안의 높이 18 cm 넘는 덩어리는 벽 조각·기둥으로 보고 장애물로), 팔 각도 2 곳 이상에서 보인 덩어리만 남긴다. 긴 변 25 cm 미만·짧은 변 13 cm 미만·높이 28 cm 미만이면 `item`, 아니면 `obstacle`.
  종류(캔·페트·종이팩)는 물체 앞에서 가까이 보고 정한다.

실측 (2026-12-07, 가운데에서): 캔 (-0.05, 0.84), 페트 (0.01, 0.38), 종이팩 (0.05, -0.10). 시작 자리 스캔과 6~7 cm 차이 (AMCL).

## 3단계-4: 미션 (스캔 → 집기 → 넣기 반복)

위치 보정: 스캔 전·넣기 전, 그리고 주행이 막히거나 실패할 때마다 멈춰서 라이다를 지도 벽에 맞춰 보고 (±16 cm·±8°, 점수 0.7 미만이면 먼저 ±0.6 m·±30°), 점수가 0.08 넘게 오르고 0.3 이상이면 `/initialpose` 로 AMCL 을 고친다 (`recycle_solo/scan_matcher.hpp`). 점수 = (벽 5 cm 안 점 − 2 × 벽 너머 경기장 밖 점) / 전체 점. 경기장 안 빈 칸에 떨어진 점은 상자·다른 로봇일 수 있어 0 점 (12-08: 장애물이 많아 맞는 자리 42 %, 37 cm 틀린 자리 51 % 였음). Nav2 MPPI 는 뒤로 가지 않고(`vx_min: 0`, 12-08: 뒤로 가며 안쪽 벽에 옆구리를 붙임) 앞으로 가기를 선호한다 (`PreferForwardCritic`). 차체 사각형 충돌 검사(`consider_footprint: true`)는 좁은 경기장에서 MPPI 가 거의 안 움직여 되돌렸다. 진행 검사는 15 초에 5 cm 또는 0.2 rad. Nav2 로 떠나기 전과 막혔을 때, 차체 가운데에서 0.30 m (`turn_clearance`, 제자리 회전 때 뒤 모서리 반지름 0.26 m + 여유) 안에 라이다 점이 있으면 먼저 `/cmd_vel` 로 직접 천천히 떼어 낸다 (제자리 회전 a 뒤 직진 d 후보 중 움직이는 내내 더 붙지 않고 가운데가 가장 멀어지는 것, 4 번까지). 벽에 닿으면 Nav2 후진·직진이 출발 자리부터 충돌로 보고 거부하기 때문 (12-08). 쓰레기가 안 보여 가운데에서 다시 스캔할 때는 방금 있던 쪽 반대(수거함 쪽)를 본다. AMCL 도 장애물 점을 덜 믿게 바꿈 (`config/nav/nav2_params.yaml` z_rand 0.4·sigma_hit 0.08·beam_skip 0.5·alpha 0.3). 지금 위치는 마지막 `/amcl_pose` + 그 뒤 odom 변화 (`recycle_solo/amcl_tracker.hpp`).

스캔은 `scan_high`(수거함 태그·먼 바닥) 뒤 `scan_low`(0.2~1.2 m 가까운 바닥) 두 자세로 하고 찾은 쓰레기를 합친다 (`data/objects_<자세>.yaml`, `-p scan_poses:="[scan_low]"` 로 바꿈).

준비: teach 로 넣기 자세 2 개를 joint1 = 0 (정면) 으로 저장한다. 물체를 쥔 채 수거함 위로 내밀어 놓으면 들어가는 자세:
- `drop_near`: 손끝 앞 0.20 m, 높이 0.30 m (12-07 IK 로 구해 실물 확인). 로봇 중심이 수거함 태그에서 0.30 m (`drop_near_reach`). 자세 이름은 `-p drop_near_pose:=이름` 으로 바꾼다 (예전 낮은 자세는 `drop_near_low`)
- `drop_far`: 0.40 m (`drop_far_reach`)

nav.launch.py 가 떠 있는 상태에서 (depth_object_node 는 미션이 띄운다):

```bash
source ~/recycle_solo_ws/scripts/env.bash && ros2 run recycle_solo mission_node
```

반복: arena_scan_node → 가장 가까운 item 이 1 m 보다 멀면 그 앞 0.8 m 에 서서 scan_low 로 앞 ±30° 만 다시 재 위치를 고침 (0.45 m 안에 없으면 실패로 셈) → item 앞 0.38 m 로 Nav2 (막히면 다른 방향) →
align_node pick:=true (맞춤·종류·집기 → data/last_pick.yaml) → 그 종류 수거함 입구 가운데(태그에서 경기장 쪽 0.12 m)에
손끝이 떨어지는 둘레 자리(입구에서 0.18·0.23·0.28 m, 옆 ±80°, 입구를 정면·±40° 에 두는 방향) 중 라이다·Nav2 costmap 으로
비어 있고 가까운 곳으로 Nav2 → 가는 도중이라도 손끝이 입구 가운데 6 cm 안에 떨어지면 (drop_near 0.18 m / drop_far 0.28 m,
joint1 ±70°) 멈추고, drop_near 손끝이 입구 가운데 2 cm 안에 오도록 지금 방향 그대로 앞뒤로 움직인 뒤(Nav2 drive_on_heading / backup, 0.2 m 까지) joint1 을 입구 쪽으로 돌려 놓기. 자리는 drop_near 거리를 우선한다 (12-08: drop_far 로 0.34 m 밖에서 놓은 캔이 튕겨 나옴). 못 가면 0.1 m 물러나 다음 자리 (최대 6 곳, 자리마다 30 초).

넣기만 시험 (스캔·집기 없이, 그리퍼에 든 것을 그 수거함에 놓음):

```bash
source ~/recycle_solo_ws/scripts/env.bash && ros2 run recycle_solo mission_node --ros-args -p drop_test:=carton
```

같은 자리에서 2 번 실패하면 건너뛴다. item 이 없으면 끝.

스캔에서 기억한 쓰레기(지금 집으러 가는 것 빼고)는 1 초마다 `/scan_items_cloud` (지도 좌표, 반지름 4 cm 원판)로 내서
Nav2 costmap 의 `scan_items_layer` 에 장애물로 찍는다 — 라이다보다 낮은 캔을 밀고 가지 않게.
스캔마다 각도별 컬러 사진을 `data/debug/objects_<자세>_<시각>.jpg` 한 장으로 남긴다 (못 찾은 물체 확인용).
이 층은 스스로 안 지워지므로 스캔·집기 시작·넣기 뒤마다 `clear_except_*_costmap` 으로 이 층만 비우고 다시 찍는다.

쓰레기 크기 검사 (align_node, 집기 전): 서 있음 바닥 긴 변 0.13 m, 누워 있음 0.27 × 0.12 m 를 넘으면 쓰레기가 아님 → 집지 않고 미션은 그 자리를 건너뜀. 스캔에서는 어느 자세에서든 장애물로 본 덩어리 가운데에서 (짧은 변/2 + 0.05 m) 안의 쓰레기는 뺀다 (12-08: 종이 상자 아랫부분을 scan_low 가 쓰레기로, align 이 서 있는 페트로 봄).

종류 판단 (align_node, 깊이 크기): 서 있음 — 높이 17 cm 이상 페트, 종이팩 표시 셋(윗면 채움 0.825 이상 — 윗면 점 볼록 껍질 / 감싸는 사각형, 높이 0.131 m 미만, 길쭉함 1.5 이상) 중 둘 이상이면 종이팩, 아니면 캔 (12-08 실측: 캔 0.80·0.137 m·1.1, 종이팩 0.84~0.90·0.125 m·1.9~2.7).
누워 있음 — 긴 축 17 cm 이상 페트, 종이팩 표시 셋(길이 0.140 m 미만, 폭÷두께가 1.1~1.45 밖, 두께 0.045 m 미만 또는 윗면 채움 0.945 이상) 중 둘 이상이면 종이팩, 아니면 캔 (12-08 실측: 캔 0.149 m·1.25·0.051 m·0.91, 종이팩 납작 0.131·1.7·0.040·0.93, 옆으로 0.128·0.95·0.055·0.97).
주행이 막히면(15 초 동안 5 cm·10° 도 못 움직임, `stuck_time`) 또는 Nav2 가 실패하면 0.15 m 뒤로 빠진 뒤(뒤가 막혔으면 앞으로 0.1 m) 같은 목표로 다시 경로를 찾는다 (2 번까지, `escape_tries`). 12-08: 상자 사이에 끼어 목표마다 60 초씩 기다리기만 했다.
Nav2 도착 허용: 6 cm, 0.15 rad (팀 값 25 cm 에서 줄임: 물체 앞에 정확히 서야 함).

## 지시·VLM 보류·회차 기록 (12-11, 팀 미션에서 옮김)
`command` 를 주면 켜진다. **안 주면 위 미션과 똑같다** (기록도 안 남김).
```bash
source ~/recycle_solo_ws/scripts/env.bash && ros2 run recycle_solo mission_node --ros-args -p command:="페트병 수거해줘" -p vlm_check:=true
```
- 지시: "페트병/캔/종이팩 …" → 그 종류만, **하나 넣으면 끝**. "전부 수거해줘" (종류 낱말이 없거나 둘 이상) → 남은 것 전부
- 종류를 정한 지시면 집기 전에 물체 앞에서 종류부터 본다 (align_node 맞춤만 → 종류가 맞으면 집기). 다르면 그 자리를 건너뜀
- `vlm_check:=true`: 첫 스캔 사진(`data/debug/objects_<자세>_*.jpg`)을 Lens-0 에 물어 (`scripts/lens_ask.sh`, `~/act_pick_env` 필요, GPU 약 4 GB)
  요청 종류가 어느 사진에도 없으면 **부재**, 종류 지정인데 한 사진에 2 개 이상이면 **모호** → 보류 (바퀴·팔 안 움직이고 끝). `vlm_hold_ambiguous:=false` 로 모호 보류만 끔
- 기록: `data/runs/<회차 ID>/mission.jsonl` — `run_start`(지시) · `vlm_select`(사진·문장·Lens 원출력) · `vlm_verdict` · `cycle`(종류·결과·사이클 시간) · `run_end`(success/fail/hold/no_target, 넣은 수, 회차 시간). `runs_dir` 로 위치 바꿈
- 12-13: `mission_node` 기본값이 `tools/real/lv3.sh` 가 넘기던 값과 같다 — `pick_method:=act`, `act_pick_script:=<solo>/scripts/act_pick_action.py`, `act_fallback:=false`, `vlm_check:=true`, `vlm_hold_ambiguous:=false`, `bin_approach_deg:=180`, `escape_tries:=0`, `turn_clearance:=0` (출발 전 벽에서 떼기 끔), `drop_near_reach:=0.33`, 다시 스캔 자리 `center (-1.20, 0.20)`. `nav.launch.py` 의 `bt_xml` 기본은 복구 동작 없는 트리. 인자 없이 `ros2 run recycle_solo mission_node` 로 돌려도 lv3.sh 와 같게 동작한다
- 12-13 추가: 수거함을 드나들 때 트인 곳 `drop_via (-1.40, 0.10)` 를 거치고, 수거함 몸통(라이다가 못 보는 15 cm)을 costmap 에 장애물로 찍는다. 접근·들어가기 전 자리는 둘레 `turn_room` 0.30 m 에 돌 공간이 있을 때만. 못 찾으면 이번 스캔들이 못 본 바닥 한 곳만 가서 search (`blind_spot.hpp`, 시험 `blind_spot_test`). 막힘 판정 5 초 (넣는 중 15 초)

### VLM·VLA 를 팀 ACT 서버로 (12-11)
- `pick_method:=act -p act_pick_script:=<solo>/scripts/act_pick_action.py`: 팀 `act_pick_server` (`/act_pick` 액션, Lens-0 + ACT) 에 집기를 맡김.
  로봇별 값(관절 영점·그리퍼·URDF)은 서버 설정(ACT_CFG) 하나로. 결과·단계 시간은 회차 기록 `act_pick` 줄로 (SOLO_RUN_DIR)
- `vlm_source` (기본 `server`): 첫 스캔 동안 서버의 Lens-0 탐지 `/recycle/objects` 를 `scripts/vlm_watch.py` 로 모아 종류별 물체로 묶음
  → 요청 종류 0 개 부재 · (종류 지정) 2 개 이상 모호 → 보류, 1 개면 그 물체를 먼저 집음. `sheet` = 예전 묶음 사진 한 장 방식
- 두 스크립트는 rclpy·recycle_interfaces 가 필요 → 팀 저장소 install 을 같이 source
- `scripts/robot.env` 에 `ROBOT_SCAN_YAW=`·`ROBOT_GRIPPER_REVERSED=` (빈 값) 을 두면 Pi 기본값을 씀. 안 두면 pa05 값 (1.5708·true)

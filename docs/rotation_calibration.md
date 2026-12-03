# 제자리 회전 보정 (LiDAR·IMU 기준)

> 시험 규칙은 발제 원문 2-4, 회차 형식은 [test_plan_v1.md](test_plan_v1.md) 0절을 따른다.
> 보정은 **연습(practice)** 이다 — 기능을 조정하는 작업이므로 평가용 지표에 넣지 않고, 끝난 뒤 평가용으로 바꾸지 않는다.
> 보정 효과는 보정값을 적용한 뒤의 평가용 Nav 시험(U4)·전체 공정(E1)에서 따로 확인한다.
> **[TBD]** = 팀이 정할 값, **[작성 예정]** = 아직 없는 도구.

## 1. 목적과 평가표 연결

경로에 제자리 회전을 넣으려면 ① 실제로 몇 도 돌았는지 ② 어디를 중심으로 도는지 ③ 한 번 돌 때 얼마나 밀리는지를 알아야 한다.

| 평가표 | 이 문서가 남기는 근거 |
|---|---|
| 2 시스템 설계 | 회전 판단에 쓰는 센서와 좌표계·단위 (아래 2절) |
| 5 SLAM·Nav | 방향 오차·회전 후 위치 밀림의 실측값 → U4 도착 방향 오차와 경로 여유 폭의 근거 |
| 10 재현·제출 | `stops.csv`·`stop_scans.npz`·bag 으로 다른 팀원이 `analyze` 를 다시 실행해 같은 수치를 얻는다 |

## 2. 방식

| 센서 | 역할 |
|---|---|
| LiDAR `/scan` | **정답.** 정지할 때마다 직전 정지 스캔과 점-선 ICP → 실제 회전각·레이저 이동 |
| IMU `/imu` | 회전 중 각속도 적분 → 정지 판단. LiDAR 와 비교해 방향별 자이로 스케일을 구한다 |
| 엔코더 `/odom` | 비교용 기록만. 회전 판단·보정에 쓰지 않는다 |

- 칼만 필터(EKF)는 쓰지 않는다. 보정은 정지 때만 ICP 를 계산하므로 로봇 부하가 거의 없다.
- 좌표계·단위: `base_footprint` 원점(바퀴축 중심), x 앞 +, y 왼쪽 +, 길이 mm, 각 deg, 회전 + = CCW(좌회전).
- 회전 중심: 180° 회전 전후의 레이저 이동 t 와 각 θ 에서 C = (I − R(θ))⁻¹·t, TF `base_footprint→base_scan` 으로 base 기준 변환.
  360° 근처는 수학적으로 정해지지 않으므로 **회전 중심은 180° 회차로만** 구한다.
- 정지 판단: IMU 적분각이 `목표 − ω²/(2·감속)` 에 닿으면 0 명령 → 0.5 s 동안 |ω| < 0.02 rad/s 이면 정지로 본다.

## 3. 사전 관측 (2026-12-02, 연습, 회차 ID 없음)

영상(위에서 촬영, 카펫)과 엔코더만 남은 시험. LiDAR·IMU 는 기록되지 않았다 (`/amcl_pose` 만 구독했고 AMCL 미기동, bag 없음).

| 속도 | 회전 중심 (바퀴축 중심 기준) | 180° 1회 바퀴축 이동 | 엔코더 회전각 |
|---|---|---|---|
| 저속 | CCW: 오른쪽 15~20 mm / CW: 왼쪽 6~8 mm, 뒤 3~12 mm | 평균 30 mm | ±181.2~182.2° |
| 0.30 rad/s | CCW: 오른쪽 23~24 mm / CW: 왼쪽 1~4 mm, 뒤 4~16 mm | 평균 40 mm | ±181.4~182.0° |

- 영상 mm 환산은 바퀴 바깥 폭을 Waffle 사양 306 mm 로 가정했다. 실측(`measurements.yaml` 바퀴 바깥면 y 150 mm → 폭 300 mm) 기준이면 위 값이 약 2 % 작아진다. 이번 LiDAR 보정으로 대체한다.
- 방향에 따라 중심이 반대로 치우침 = 앞으로 도는 바퀴가 덜 나감 → 정·역방향 바퀴 속도 차이 의심.

## 4. 절차

### 0) 시작 전

- [ ] [real_robot_test.md](real_robot_test.md) 0절 안전 항목. 회전 반경 0.5 m 안을 비운다.
- [ ] LiDAR 8 m 안에 벽 모서리·가구 등 특징이 있다. 긴 복도·텅 빈 공간·유리벽은 피한다.
- [ ] 시험 중 LiDAR 높이에서 움직이는 사람·물체가 없다 (사람은 시야 밖 또는 정지).
- [ ] 회차 ID 를 먼저 정한다: `YYYYMMDD-CAL-NNN` (`test_type: unit_rotation_calib` — mission 의 `full | unit_<기능>` 형식).

### 1) 기동과 기록

```bash
ros2 launch recycle_bringup robot.launch.py camera:=false                # 터미널 1
ros2 launch recycle_bringup record.launch.py                             # 터미널 2 (/imu 포함)
```

### 2) 구동 없이 확인

```bash
python3 tools/measure/rotation_calib.py check
```

- [ ] Gate 가 `/cmd_vel` 구독 = 예
- [ ] 레이저 위치가 TF 에서 읽힘 (URDF 기본값이면 TF 확인)
- [ ] 정지 ICP 이동 ≤ 5 mm, 각 ≤ 0.2° — 넘으면 장소를 바꾼다

### 3) 측정 (회차마다 새 ID)

| 회차 | 명령 | 얻는 값 |
|---|---|---|
| CAL-001 | `run --run-id <ID> --plan 360x3,-360x3 --speed 0.15 --floor <바닥>` | 방향별 자이로 스케일, 엔코더 오차 |
| CAL-002 | `run --run-id <ID> --plan 180,-180,180,-180,180,-180 --speed 0.15` | 저속 회전 중심·밀림 |
| CAL-003 | `run --run-id <ID> --plan 180,-180,180,-180,180,-180 --speed 0.30` | 빠른 회전 중심·밀림 (12-02 와 비교) |
| CAL-004 | CAL-001 과 같게 + `--gyro-scale-ccw <값> --gyro-scale-cw <값>` | 보정값 검증 |

- 명령 앞에 `python3 tools/measure/rotation_calib.py` 를 붙인다. `--bag <경로> --video <링크>` 로 원본을 연결한다.
- 회전은 Safety Gate 를 거친다. 이상하면 **OpenCR 전원부터** 끈다. Ctrl-C 는 0 명령을 보내고 기록을 `aborted` 로 남긴다.
- 중단 후 손으로 되돌려 다시 하면 **새 회차 ID** 로 기록한다 (발제 2-4).

### 4) 분석

```bash
python3 tools/measure/rotation_calib.py analyze ~/lv3_runs/<CAL-001> --out ~/lv3_runs/<CAL-001>/summary.md
python3 tools/measure/rotation_calib.py analyze ~/lv3_runs/<CAL-002> ~/lv3_runs/<CAL-003>
```

출력: 방향별 IMU 과다 회전(°)·자이로 스케일 제안·엔코더 과다 회전(°)·회전 중심(mm, 평균 ± 표준편차)·1회 이동(mm),
그리고 `tools/measure/measurements.yaml` `odometry.rotation` 에 붙일 줄 (actual = LiDAR).

### 5) 판정 (CAL-004)

- 360° 1회당 |IMU − LiDAR| ≤ **[TBD, 제안 0.5°]** (CCW·CW 각각) 이면 통과.
- 회전 중심 표준편차 ≤ **[TBD, 제안 5 mm]** 이면 회전 중심을 고정값으로 쓴다. 넘으면 방향별 값으로 쓴다.

## 5. 기록

`$LV3_RUN_DIR` 또는 `~/lv3_runs` 아래 `<run_id>/` 에 저장 (mission·vlm 기록과 같은 뿌리, `run.yaml` 은 test_plan_v1 0절 형식):

| 파일 | 내용 |
|---|---|
| `run.yaml` | run_id, run_kind=practice, test_type=unit_rotation_calib, env=real, commit, operator, 시각, 설정(계획·속도·스케일·레이저 위치·바닥), 정지 측정(자이로 영점·잡음, 정지 ICP), 요약, outcome, bag·영상 |
| `stops.csv` | 정지마다: 목표·IMU·LiDAR·엔코더 각(deg), ICP 이동·잔차(mm), 회전 중심(mm), 바퀴축 이동(mm), 회전 시간, 최대 각속도 |
| `stop_scans.npz` | 정지 스캔 원본 (거리 중앙값) — bag 없이도 ICP 재계산 가능 |
| bag | `record.launch.py` 출력 (`/scan /imu /odom /tf /cmd_vel …`) |

결과표 (회차가 끝나면 채운다):

| 회차 ID | 바닥 | 속도 | 방향 | IMU 과다 회전 (°) | 자이로 스케일 | 엔코더 과다 회전 (°) | 회전 중심 x, y (mm) | 1회 이동 (mm) | 원본 |
|---|---|---|---|---|---|---|---|---|---|
| | | | | | | | | | |

## 6. 적용 [작성 예정]

- 자이로 스케일·영점 → IMU 방향 기반 odom 노드 (엔코더는 직진 속도만, `diff_drive_controller enable_odom_tf: false`).
- 회전 중심·1회 이동 → 제자리 회전 허용 공간(차지 반경 + 밀림)과 회전 후 AMCL 재확인 규칙.
- 정·역방향 속도 차이가 확인되면 바퀴 명령 보정 (판단 근거는 LiDAR 실측).

## 7. 한계

- 바닥 재질이 바뀌면 밀림이 달라진다 → 아레나 바닥에서 다시 잰다.
- 정지 ICP 잡음보다 작은 차이(예: 0.1° 미만)는 판단하지 않는다.
- 360° 회차의 IMU 초기값이 수십 도 틀리면 ICP 가 다른 자리에 맞을 수 있다 → 잔차(`icp_rmse_mm`)가 정지 측정보다 크게 늘면 그 회차는 제외한다.

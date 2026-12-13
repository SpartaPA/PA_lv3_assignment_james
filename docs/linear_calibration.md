# 직진(전진·후진) 보정

제자리 회전 보정([rotation_calibration.md](rotation_calibration.md))과 같은 방식: **정지할 때마다 LiDAR 스캔 정합(ICP)을 정답**으로
엔코더(odom) 거리·직진 중 휨·정지 거리를 잰다. 도구: `tools/measure/linear_calib.py`.

## 재는 것과 보정값

| 측정 | 방법 | 보정값 (diff_drive_controller) |
|---|---|---|
| 엔코더 거리 | LiDAR 이동 ÷ odom 이동 (전·후진 각각) | 실제/odom (analyze 의 `wheel_radius_multiplier`) → 이 diff_drive 판에는 공통 배율이 없어 `left/right_wheel_radius_multiplier` 에 곱해 넣는다 |
| 직진 중 휨 | LiDAR 방향 변화 − odom 방향 변화 (°/m) | `left/right_wheel_radius_multiplier` (좌우 반지름 차 ≈ φ·sep/d) |
| 바퀴 간격 | 위 반지름 배율 ÷ 제자리 회전 실제/odom (0.904, 12-03) | `wheel_separation_multiplier` |
| 정지 거리 | 정지 명령 때 속도와 그 뒤 더 간 거리 | 감속 계획 (`--profile-delay`, `--profile-stop-decel`) |
| 옆 밀림 | LiDAR 옆 방향 이동 (mm/m) | 기록만 |

## 절차

로봇 앞 0.7 m, 뒤 0.2 m 이상 비우고, 정면에 벽이 보이게 둔다. 노트북 Nav2·중계는 끈다 (`/cmd_vel` 이 겹치지 않게).
드라이버를 다시 띄워 IMU 를 재보정한 뒤 (Pi):

```bash
source ~/lv3_ws/robot_env_test.sh && cd ~/lv3_ws/PA_lv3_assignment_james
python3 tools/measure/linear_calib.py check
python3 tools/measure/linear_calib.py run --run-id <날짜>-LIN-001 --plan 0.5,-0.5x... --speed 0.10 --floor <바닥>
python3 tools/measure/linear_calib.py run --run-id <날짜>-LIN-002 --speed 0.26                 # 보정 없음: 정지 거리
python3 tools/measure/linear_calib.py run --run-id <날짜>-LIN-003 --speed 0.26 --profile       # 감속 계획 검증
python3 tools/measure/linear_calib.py analyze ~/lv3_runs/<날짜>-LIN-00{1,2,3}
```

- 진행 방향 몸 끝에서 `--clear`(0.10 m) 안에 장애물이 들어오면 즉시 멈춘다. 시작 전 공간이 부족하면 시작하지 않는다.
- 방향은 잡지 않는다 (각속도 0) — 휨을 그대로 재기 위해서.
- 기록: `~/lv3_runs/<run_id>/` (`run.yaml`, `stops.csv`, `stop_scans.npz`).

## 결과표

| 회차 ID | 바닥 | 속도 | 방향 | 실제/odom | 휨 (°/m) | 정지 오차 (mm) | 원본 |
|---|---|---|---|---|---|---|---|
| 20261203-LIN-004 | 경기장 가운데 | 0.10 | 전진 | 0.894 | −3.4 | −36 ± 3 (odom 은 목표 +20) | ~/lv3_runs (Pi) |
| 20261203-LIN-004 | 경기장 가운데 | 0.10 | 후진 | 0.971 | +6.0 | +11 ± 3 | 〃 |
| 20261203-LIN-005 | 경기장 가운데 | 0.26 (보정 없음) | 전진 | 0.90 | −2.3 | +38 (정지 뒤 93 mm 더 감) | 〃 |
| 20261203-LIN-005 | 경기장 가운데 | 0.26 (보정 없음) | 후진 | 0.965 | +4.1 | +75 | 〃 |
| 20261203-LIN-006 | 경기장 가운데 | 0.26 감속 계획 | 전진 | 0.904 | −4.6 | −48 ± 1 (odom 은 목표 ±5) | 〃 |
| 20261203-LIN-006 | 경기장 가운데 | 0.26 감속 계획 | 후진 | 0.972 | +3.9 | −13 ± 6 | 〃 |
| 20261203-LIN-007 | 재부팅 뒤, 배율 0.90 | 0.10 | 전진 | 1.08 (배율 없으면 0.97) | +5.0 | +64 | 〃 |
| 20261203-LIN-007 | 재부팅 뒤, 배율 0.90 | 0.10 | 후진 | 1.007 (배율 없으면 0.906) | −5.9 | +26 | 〃 |
| 20261203-LIN-008 | **배율 0.93 / 간격 1.03** | 0.26 감속 계획 | 전진 | 1.02 | +3.2 | **+12 ± 3** | 〃 |
| 20261203-LIN-008 | **배율 0.93 / 간격 1.03** | 0.26 감속 계획 | 후진 | 0.99 | +5.0 | **−9 ± 5** | 〃 |

### 12-03 해석

- **최고 속도**: 0.26 m/s 명령에 odom 0.27 m/s, 실제(LiDAR) 약 0.25 m/s. 펌웨어가 바퀴 속도를 0.267 m/s
  (`LIMIT_X_MAX_VELOCITY` 337) 에서 자르고 XM430-W210 이 77 rpm 이라 **설정을 올려도 빨라지지 않는다**.
  0.26 → 0 정지에 약 90 mm (Gate 가속 상한 0.5 m/s² 와 맞음) → 더 빨리 다니려면 Gate·Nav2 가속 상한을 올린다.
- **감속 계획**(LIN-006)은 odom 기준 목표 ±5 mm, 0.5 m 에 2.9 s (보정 없음 3.3 s). 남는 오차는 아래 배율뿐이다.
- **전진만 실제가 10 % 짧다** (후진 3 %). 두 방향 모두 오른쪽으로 밀리고 (−50 ~ −100 mm/m) 오른쪽으로 휜다.
  왕복마다 뒤로 약 5 cm 밀린다. 바닥은 앞뒤 기울기 0.1° (IMU). 방향과 상관없이 같은 쪽(뒤·오른쪽)으로 끌리는
  모양이라 **케이블 등 끌리는 것·캐스터 걸림을 먼저 확인**한다. 원인을 없앤 뒤 다시 재서 보정값을 넣는다
  (지금 값으로 넣으면 analyze 제안: wheel_radius 0.932, left 0.938, right 0.927, separation 1.031).

### 적용 (12-03, `hardware_controller_manager.yaml`)

LIN-007 에서 끌리는 방향이 바뀌었다 (로봇을 다시 켜고 놓은 뒤 전진이 더 가고 왼쪽으로 밀림) → 실제/odom 은 자리·끌림에
따라 0.89 ~ 0.97. 경기장이 작아 한 번에 0.5 ~ 1.5 m 만 가고 AMCL 이 위치를 잡아 주므로 **평균 맞춤값**을 넣었다:
`left/right_wheel_radius_multiplier: 0.93`, `wheel_separation_multiplier: 1.03` (= 0.93 / 회전 0.904).
LIN-008 (최고 속도 + 감속 계획): 0.5 m 에 오차 −15 ~ +14 mm (약 3 %), odom 속도가 실제와 같아졌다 (0.25 m/s).

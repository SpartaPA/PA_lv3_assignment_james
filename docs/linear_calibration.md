# 직진(전진·후진) 보정

제자리 회전 보정([rotation_calibration.md](rotation_calibration.md))과 같은 방식: **정지할 때마다 LiDAR 스캔 정합(ICP)을 정답**으로
엔코더(odom) 거리·직진 중 휨·정지 거리를 잰다. 도구: `tools/measure/linear_calib.py`.

## 재는 것과 보정값

| 측정 | 방법 | 보정값 (diff_drive_controller) |
|---|---|---|
| 엔코더 거리 | LiDAR 이동 ÷ odom 이동 (전·후진 각각) | `wheel_radius_multiplier` = 실제/odom |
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

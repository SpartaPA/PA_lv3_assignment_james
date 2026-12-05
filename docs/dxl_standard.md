# Dynamixel 모터 설정 팀 기준

같은 구성 로봇 4대의 모터 설정을 하나로 맞춘다. 기준값의 원본은 `tools/dxl/standard.json` 이고, 이 표는 그 내용이다 (바꿀 때 둘 다 고친다).
2026-12-04 papimon 과 팀원 로봇 1대를 실측해 비교한 결과, 그리퍼 게인 2개 외에는 모두 같아 그 공통값 + 아래 결정으로 정했다.

## 1. 기준표

모터: 바퀴 XM430-W210 (ID 1·2), 팔·그리퍼 XM430-W350 (ID 11~15), 펌웨어 v50. **굵게** = 공장값과 다름.

| 항목 | 1 바퀴L | 2 바퀴R | 11 j1 | 12 j2 | 13 j3 | 14 j4 | 15 그리퍼 | 공장값 | 이유 (공장값과 다를 때) |
|---|---|---|---|---|---|---|---|---|---|
| Baud Rate | **3** (1M) | **3** | **3** | **3** | **3** | **3** | **3** | 1 | OpenCR 펌웨어가 1 Mbps 로 통신 |
| Return Delay Time | 250 | 250 | **0** | **0** | 250 | 250 | 250 | 250 | joint1·2 응답 대기 없음 (두 로봇 공통 초기 설정) |
| Drive Mode | 0 | **1** | 0 | 0 | 0 | 0 | 0 | 0 | 오른쪽 바퀴 역방향 (좌우 대칭 장착) |
| Operating Mode | **1** | **1** | **4** | 3 | 3 | 3 | **5** | 3 | 바퀴 속도(1), joint1 확장 위치(4), 그리퍼 전류 기반 위치(5, 펌웨어도 켤 때 설정) |
| Homing Offset | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | |
| Moving Threshold | 10 | 10 | 10 | 10 | 10 | 10 | 10 | 10 | |
| Temperature Limit | 80 | 80 | 80 | 80 | 80 | 80 | 80 | 80 | |
| Max / Min Voltage Limit | 160 / 95 | 〃 | 〃 | 〃 | 〃 | 〃 | 〃 | 160 / 95 | 16.0 V / 9.5 V |
| PWM Limit | 885 | 885 | 885 | 885 | 885 | 885 | 885 | 885 | |
| Current Limit | 1193 | 1193 | 1193 | 1193 | 1193 | 1193 | 1193 | 1193 | |
| Velocity Limit | 330 | 330 | 200 | 200 | 200 | 200 | 200 | 330 / 200 | 모델별 공장값 |
| Max / Min Position Limit | 4095 / 0 | 〃 | 〃 | 〃 | 〃 | 〃 | 〃 | 4095 / 0 | |
| Shutdown | 52 | 52 | 52 | 52 | 52 | 52 | 52 | 52 | 과열·전기 충격·과부하 시 토크 OFF |
| Startup Configuration | 0 | 0 | 0 | 0 | 0 | 0 | **2** | 0 | 그리퍼: 켤 때 RAM 백업 복원 (아래 게인 유지) |
| PWM Slope | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | |
| Position P Gain (RAM) | - | - | - | - | - | - | **4700** | 800 | 그리퍼를 단단히 잡게 (12-04 팀 결정) |
| Position D Gain (RAM) | - | - | - | - | - | - | 0 | 0 | papimon 에 잘못 들어가 있던 4700 → 0 |

- 게인은 RAM 값이라 전원을 끄면 공장값으로 돌아가고, OpenCR 펌웨어 제어표에 게인 항목이 없어 하드웨어 플러그인이 쓸 수 없다.
  그래서 모터 자체 기능(Control Table Backup + Startup Configuration RAM 복원)으로 켤 때마다 복원한다.
- 기준에 없는 값(속도·가속 프로파일, 그리퍼 목표 전류)은 펌웨어·플러그인이 기동할 때마다 쓴다 (`recycle_bot.ros2_control.xacro`).

## 2. 내 로봇을 기준에 맞추기 (한 번)

U2D2·노트북 필요 없음. 로봇 컴퓨터에 ssh 로 들어가서:

```bash
# 준비: 로봇 기동(robot.launch.py) 끄기, 배터리 12V 켜기, 팔 접어 두기
cd <저장소> && git pull
tools/dxl/opencr_dump.sh setup $(hostname)     # 다른 항목을 보여 주고 'yes' 한 번
git add tools/dxl/robots/$(hostname).json && git commit -m "모터 설정 실측: $(hostname)" && git push
```

`setup` 이 하는 일: OpenCR 를 잠깐 중계 펌웨어로 바꿈 → 읽기 → 기준과 다른 값만 (그 모터만 토크 OFF) 쓰기 →
그리퍼 게인 백업·RAM 복원 켜고 재부팅해 확인 → 다시 읽어 `robots/<호스트>.json` 저장 → 로봇 펌웨어 V261126F3 로 복구
(실패해도 복구). 마지막에 `로봇 펌웨어 응답 OK, 배터리 12.xx V` 가 나오면 정상.

- ID·통신 속도가 기준과 다르면 쓰지 않고 알리기만 한다 (바꾸면 로봇이 모터를 못 찾을 수 있음 → Wizard 로 직접).
- Homing Offset(관절 영점)도 기준(0)으로 쓴다. 일부러 영점을 보정해 둔 로봇이면 'yes' 전에 확인.
- 읽기만: `tools/dxl/opencr_dump.sh $(hostname)`. 로봇끼리 비교: `python3 tools/dxl/dxl_check.py compare`.

## 2-1. 관절 영점 확인 (setup 전후 각 한 번)

영점 = 팔을 ㄱ자(joint2 수직, joint3·4 수평 전방)로 세웠을 때 `/joint_states` 가 0, 0, 0, 0.
드라이버는 보정 없이 `rad = (모터 Present Position − 2048) × π/2048` (`recycle_hardware/src/opencr.cpp`) 이므로
영점을 바꾸는 곳은 **모터 Homing Offset(위자드 값)** 과 **혼 조립 각도(기구)** 둘뿐이다. Drive Mode 역방향 비트는 부호를 바꾼다(기준표로 통일).

```bash
tools/dxl/opencr_dump.sh zero $(hostname)    # 팔 토크 OFF → 직각자로 ㄱ자를 잡고 Enter, 여러 번 가능, q 로 끝
```
- 관절마다 읽은 값(rad), 판정(±0.05 rad), 현재 Homing Offset, **HO 를 0 으로 바꿀 때 joint_states 변화량**을 보여준다. 모터에 쓰지 않는다.
- **setup 전에 먼저 실행해 변화량을 기록**한다. 그 로봇으로 모은 ACT 데이터는 이 값만큼 변환한다
  (`tools/act_pick/data_tools/episodes_to_lerobot.py --joint-offset`).
- setup 뒤 다시 실행해 모두 OK 면 확정. HO 가 0 인데도 0.05 rad 를 넘으면 혼 조립 각도 문제 → 다시 조립하거나 팀에서 보정 방식을 정한다.

## 3. 빌드할 때 자동 확인

OpenCR 가 꽂힌 로봇 컴퓨터에서 `colcon build` 하면 `recycle_bringup` 이 매번 `dxl_check.py check --warn` 을 돌린다:

- `tools/dxl/robots/<호스트>.json` 이 없거나 기준과 다르면 `--- stderr: recycle_bringup` 에 `[dxl] 경고 …` 와 다른 항목이 나온다 → 2절 실행.
- 빌드는 멈추지 않는다. 모터에 쓰려면 펌웨어 전환과 토크 OFF 가 필요해 빌드가 자동으로 쓰지는 않는다.
- 하드웨어 없이 직접 확인: `python3 tools/dxl/dxl_check.py check` (기준과 다르면 종료 코드 1).

## 4. 기준 바꾸기

`tools/dxl/standard.json` 과 위 표를 함께 고치고 커밋 → 각 로봇이 2절을 다시 실행.
`python3 -m unittest tools/dxl/test_dxl_check.py` 가 기준 파일 형식(모터 7개, 그리퍼 게인·복원 설정)을 확인한다.

# 전체 스캔 (overview_scan)

시작 위치에서 팔을 위로 뻗고 **joint1 만 돌려** 경기장을 여러 장 찍는다.
수거함 태그를 다 못 찾으면 **수거함 줄 앞 약 1 m 두 번째 자리**로 바퀴로 옮겨 한 번 더 찍고, 두 자리 사진을 함께 분석한다.
찍은 사진으로 다음을 지도(실물 SLAM 지도) 위에 놓는다.

- **수거함**: 흰 수거함 상자 안쪽 뒷벽의 AprilTag (tag36h11). 30 = 캔, 31 = 페트, 32 = 종이팩.
  검은 사각 크기 기본값은 Isaac 에셋의 48 mm. **실물은 50 mm (12-07 실측)** → 노트북 `sim/sim.local.env` 에
  `if [ "${REAL_ROBOT:-0}" = 1 ]; then export SCAN_TAG_SIZE=0.050; fi` (실물 스캔에만 적용), 또는 `analyze --tag-size 0.050`.
- **바닥 물품**: VLM(Ollama `qwen3.5:4b`) 이 준 상자와 정렬 깊이(`aligned_depth_to_color`)로 위치를 구한다.
- **경로**: Nav2 `ComputePathToPose` 로 계산한 "가까운 물품 앞 → 그 종류 수거함 앞" 순서.

이 단계는 줍고 내려놓지 않는다 (2 단계에서 할 일).

## 실행

```bash
sim/say_real.sh "전체 스캔해"
```

`스캔`·`둘러봐` 같은 말이 들어가면 말 해석 없이 바로 확인을 묻고 시작한다.
로봇 bringup(카메라 포함)과 노트북 Nav2(`recycle_navigation navigation.launch.py`)가 떠 있어야 한다.
결과는 `~/lv3_runs/scans/<시각>/` 에 남는다.

| 파일 | 내용 |
| --- | --- |
| `pose.json` | 촬영할 때 로봇 위치 (map) |
| `shotN.jpg`, `shotN_depth.npy` | 각도별 컬러 사진·깊이 [m] |
| `capture.json` | camera_info, 각 장의 관절값·`T_base_cam` |
| `summary.json` | 수거함(태그별)·물품 위치, 발제 배치와의 차이 |
| `contact.jpg` | 사진 모음 (태그 테두리·VLM 상자) |
| `map.png` | 지도 그림 (채운 네모 = 태그로 찾은 수거함, 빈 네모 = 발제 배치, 점 = 물품, 선 = 경로) |
| `paths.json` | 구간별 Nav2 경로·길이·실패 이유 |
| `view2/` | 두 번째 자리 촬영 (`vantage.json` = 목표·도착 자리·찍은 각도, 나머지는 위와 같음) |

### 두 번째 자리 (`vantage`)

- 시작 자리에서 수거함 3 개를 다 찾으면 건너뛴다. `SCAN_SECOND_VIEW=0` 이면 하지 않는다 (바퀴 안 움직임).
- 찾은 태그(없으면 발제 배치 수거함 자리)에 가장 가까운 경기장 벽을 수거함 벽으로 본다.
  그 벽 위 수거함 줄 정면 0.9~1.4 m 앞, 옆으로 0~±0.6 m 후보 중 줄 양 끝까지 먼 쪽 거리가 짧은 곳부터 고른다.
- 바닥 물품에서 0.35 m 안 자리는 빼고, Nav2 경로가 물품 0.25 m 안을 지나는 자리도 뺀다 (Nav2 지도에는 낮은 물품이 없다).
- 도착하면 그 자리에서 수거함 줄 양 끝을 덮는 joint1 각도로 찍는다. 같은 태그는 가까이서 본 것에 무게(1/거리²)를 더 준다.
- 경로(`paths`)는 마지막 촬영 자리(= 지금 로봇 위치)에서 시작한다.

단계를 따로 돌릴 수도 있다 (`pose`·`vantage`·`paths` 는 Nav2 도메인, `capture`·`rest` 는 로봇 도메인).

```bash
python3 tools/overview_scan/overview_scan.py analyze --dir ~/lv3_runs/scans/<시각>   # 다시 분석 (ROS 불필요)
python3 tools/overview_scan/overview_scan.py rest                                    # 촬영 중 멈췄을 때 팔 접기
```

## 정해 둔 값 (`scan_geometry.py`)

- 스캔 자세 (joint2, joint3, joint4) = (-0.35, -0.85, 1.04) rad. 카메라 높이 0.49 m, 약 20° 내려다봄 (바닥 0.55 m ~ 수평선).
  처음 값 1.24 (31.7° 숙임) 는 2 m 앞 수거함 윗부분과 태그가 사진 위로 잘렸다 (12-04 첫 실물 스캔).
- joint1 각도는 시야(camera_info)·경기장 다각형(`mission.yaml` arena.polygon)·알려진 수거함 슬롯으로 자동으로 정한다.
  수거함 세 슬롯이 한 시야에 들어오는 방향을 반드시 포함하고, 아직 안 본 경기장 면적을 8% 이상 추가하는 방향만
  보완한다. 전체 물품 스캔은 같은 각도를 joint1 총 이동이 가장 짧은 순서로 찍는다. 슬롯 정보를 읽지 못하면 기존
  경기장 전체 덮기로 돌아간다. `SCAN_NO_VLM=1` 태그 전용 스캔은 슬롯 방향을 먼저 찍고 태그 30·31·32를 모두 읽는
  즉시 남은 촬영을 생략하며, 못 읽었으면 보완 각도를 끝까지 찍는다 (Lens-0 없이 동작).
- 팔은 Safety Gate 입력 토픽(`/arm_controller/joint_trajectory`)으로 0.3 rad/s 로 움직인다. 끝나면 joint1 을 먼저 되돌린 뒤 팔을 내린다.
- 태그는 3 배로 키운 뒤 찾는다 (`CORNER_REFINE_APRILTAG`). 합성 사진에서 2.5 m 까지 위치 오차 3 cm 이하였다.
  흰 수거함 상자는 깊이가 실제보다 멀게 나온다 (바로 뒤 회색 벽 1.87 m 보다 상자 면이 1.92~1.97 m).
  그래서 태그 거리는 PnP 로 재고 깊이는 `summary.json` 의 `depth_dist` 로 비교용만 남긴다 (`--tag-depth` 로 바꿀 수 있음).
  작은 태그는 면 방향이 크게 틀릴 수 있어서, 벽 30 cm 안의 수거함은 벽 방향을 입구 방향으로 쓴다.
- 수거함 가운데 = 태그(상자 안쪽 뒷벽, 12-05)에서 상자 깊이 절반 앞 (`TAG_TO_BIN_CENTER` +0.100). 실물 안쪽 깊이 200 mm (12-07 실측), 에셋 0.196 m.
- 로봇에서 0.4 m 안이나 경기장 밖으로 잡힌 물품은 버린다 (차체·팔 부품을 물품으로 잘못 보는 일이 있었다).
- 깊이로 잰 실제 너비·높이가 0.28 m 보다 큰 것도 버린다 (VLM 이 골판지 상자를 carton 으로 봤다).

## 시험

```bash
python3 -m pytest tools/overview_scan/tests -q
```

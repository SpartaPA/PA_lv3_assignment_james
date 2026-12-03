# Nav2 실물 주행 메모 — 네트워크 비용 · 라이다에 안 보이는 물체 · 직진 보정 (2026-12-03)

지금 가진 것만으로: Waffle Pi (Pi 4, Wi-Fi 5 GHz), LDS-03 (바닥에서 스캔 높이 약 0.13 m), 손목 D435 하나
(640×480 15 Hz 컬러 + 정렬 깊이), IMU 26 Hz, 노트북 1 대 (Nav2·인식). 실물 주행 시험 결과는 PR 본문 참고.

## 1. 주행 중 네트워크 비용

### 측정 (12-03, KANT_15F 5 GHz, Pi 신호 −45 dBm)

| 항목 | 값 |
|---|---|
| ping (Nav2 주행 중, 중계 사용) | 평균 9 ms, 95 % 10 ms, 손실 0 (3 분 중 538 ms 한 번) |
| ssh 로 잰 전송 속도 | Pi→PC 18 Mbit/s, PC→Pi 17 Mbit/s (암호화 포함, 하한) |
| Nav2 주행 통신량 (중계) | Pi 송신 167 kB/s ≈ 1.3 Mbit/s, 수신 70 kB/s |
| Nav2 주행 통신량 (중계 없음) | Pi 송신 **8.7 MB/s** → Wi-Fi 막힘 (ping 600 ms, 손실 70 %) |

중계 없이 Nav2 노드마다 Pi 토픽을 받으면 구독자 수만큼 (`/tf` 14 개) 따로 보내고 재전송이 겹친다.
`navigation.launch.py robot_ip:=<Pi IP>` 로 중계(`wifi_relay.py`)를 쓰면 Wi-Fi 를 건너는 구독이 토픽당 하나다.

### 카메라를 켜면

| 토픽 | 한 장 | 15 Hz |
|---|---|---|
| 컬러 640×480 rgb8 | 0.92 MB | 13.8 MB/s (110 Mbit/s) |
| 정렬 깊이 640×480 16bit | 0.61 MB | 9.2 MB/s (74 Mbit/s) |

**원본 영상은 Wi-Fi 로 보낼 수 없다** (측정 용량의 10 배). 원칙:

1. **깊이 처리는 Pi 에서** 하고 결과(점 몇 백 개·물품 위치)만 보낸다 (아래 2 절 `low_obstacles`, 이미 있는
   `region_item_detector` 의 출력 `/recycle/objects`).
2. 노트북에 영상이 꼭 필요하면 (VLM 확인) **필요할 때 한 장만** 요청하거나 압축(JPEG ≈ 40 kB, 2 Hz ≈ 0.6 Mbit/s).
3. 중계(`wifi_relay.py`) 토픽 목록에 넣는 것만 Wi-Fi 를 건넌다 → 카메라 토픽은 기본으로 넣지 않는다.
4. 예산: 주행 1.3 + 장애물 점 0.1 + 압축 영상 0.6 Mbit/s ≈ **2 Mbit/s**, 측정 하한 18 Mbit/s 의 약 11 %.
5. 확인: `~/lv3_ws/navtest/netmon.sh` (1 초마다 ping·Pi 송수신) 를 주행마다 같이 남긴다.

## 2. 라이다에 안 보이는 물체 (캔·종이팩·쓰러진 병)

LDS-03 스캔 면이 바닥에서 약 0.13 m 라 **캔(높이 약 122 mm)·종이팩(< 115 mm)·쓰러진 병은 안 보인다**.
선 페트병(205 mm)만 보인다. Nav2 costmap·collision_monitor 는 `/scan_nav` 만 보므로 이 물체들을 그대로 밀고 간다.

### 방법 A — 이미 찾은 물체를 지도에 남기기 (카메라 스트림 없음, 먼저 할 것)

미션은 시작할 때 물품을 찾는다 (`region_item_detector` → `/recycle/objects`, map 좌표·높이·주축).
새 노드 `object_obstacles` (노트북) 가 이 목록을 받아 **물체마다 반지름 (지름/2 + 2 cm) 원을 점으로 채운
PointCloud2** 를 낸다 → global·local costmap 의 obstacle layer 에 `marking: true, clearing: false` 소스로 추가.

- 지금 집으러 가는 목표 물체는 빼고 낸다 (NAV_TO_OBJECT 접근 자리가 막히지 않게).
- 집은 물체·수거함에 넣은 물체는 목록에서 지운다 (mission 상태로).
- 통신량 0 (노트북 안), 계산량 무시할 정도. 한계: 처음 볼 때 못 본 물체, 주행 중 넘어진 물체.

### 방법 B — 주행 중 D435 깊이로 낮은 장애물 (Pi 에서 처리)

Pi 노드 `low_obstacles`: 정렬 깊이를 **4 픽셀 간격으로 건너뛰며** 3D 로 옮기고 (TF base_footprint),
**높이 0.02 ~ 0.14 m, 거리 1.5 m 안** 점만 3 cm 격자로 줄여 5 Hz PointCloud2 로 낸다 (보통 수백 점, < 10 kB/s).
local costmap obstacle layer 와 collision_monitor 소스로 추가.

- 손목 카메라라 **주행 자세(팔을 앞·아래로)** 일 때만 쓴다: 팔 관절이 주행 자세에서 벗어나면 내지 않는다.
- 바닥 높이 오차: 바닥 평면을 시작 때 한 번 맞추고 (정지 상태 깊이 평균), 바닥 ±2 cm 는 버린다.
- 지도 벽 근처 점은 버린다 (`region_item_detector` 와 같은 방식) → 벽이 두 겹으로 찍히지 않게.
- 카메라 시야 (수평 87°) 밖은 못 본다 → 제자리 회전 전에 방법 A 의 기억이 필요.

### 방법 C — 경로 계획에서 미리 피하기

방법 A 점이 global costmap 에 들어가면 Smac 계획기가 처음부터 돌아간다.
inflation 반경은 물체 반지름 + 로봇 회전 여유 (0.29 m, 회전 중심이 바퀴축 뒤 3 ~ 4 cm) 를 생각해 정한다.

권장 순서: **A (바로, 통신량 0) → B (카메라 주행 자세 정한 뒤) → collision_monitor 에 B 추가**.

## 3. 전진 주행 보정

`tools/measure/linear_calib.py` + `docs/linear_calibration.md` (PR 별도). 순서:

1. LIN-001 (0.10 m/s): 엔코더 거리 배율, 직진 중 휨 → `wheel_radius_multiplier`, 좌우 배율.
2. LIN-002 (0.26 m/s, 보정 없음): 정지 명령 뒤 더 가는 거리 → 감속 계획 값.
3. LIN-003 (0.26 m/s, 감속 계획): 검증.
4. 회전 보정 (실제/odom 0.904) 과 합쳐 `wheel_separation_multiplier` → `hardware_controller_manager.yaml` 에 넣고
   Nav2 주행으로 다시 확인 (AMCL 보정량이 줄어드는지).

## 4. 12-03 주행에서 남은 문제

- 지도(12-02)와 지금 경기장이 다르다 (스캔이 지도와 맞는 비율 56 ~ 83 %) → **지도 다시 만들기가 먼저**.
  경로 무효 375 번·진행 실패 8 번의 주원인으로 본다.
- 경기장이 앞뒤 대칭이라 자동 위치 찾기 후보가 둘 → 손으로 옮기면 RViz 로 한 번 확인.
- inflation 0.32 m 에서 벽에 붙어 회전 여유가 없어 갇혔다 → 시험 설정 0.40 m / 감쇠 6.
- Pi 시계가 노트북보다 약 0.1 s 빠르다 (둘 다 NTP, ±0.12 s) — Nav2 허용 범위 안이지만 기록해 둔다.

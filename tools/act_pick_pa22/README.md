# act_pick_pa22 — pa22(lens) 로봇용 Lens-0 + ACT 집기 실행기

`tools/act_pick`(팀 버전)과 **별도**인 pa22 로봇 전용 버전입니다. 같은 뿌리에서 갈라져 옵션 구성이 다릅니다(공통 옵션 21개, 팀 전용 47개, 이 폴더 전용 31개). 두 버전의 통합은 팀 합의 후 진행합니다. 팀 버전 파일은 건드리지 않았습니다.

## 팀 운영 규칙 (2026-12-07 PR 정리)

- **위치: 실험용.** 미션(papimon 등 팀 로봇)이 쓰는 집기 경로는 하나만 둔다: `tools/act_pick/act_pick_server.py`(`/act_pick` 액션) → `act_handover.py`. 이 폴더는 pa22 로봇 실험·데이터 수집용.
- **같이 띄우지 않기:** `act_pick_server.py` 와 이 폴더의 `pick.sh`/`pickd.py`/`act_runner.py` 는 둘 다 `/arm_controller/joint_trajectory`·`/gripper_controller/joint_trajectory` 에 직접 명령한다. 같은 로봇(같은 도메인)에서 동시에 띄우면 팔 명령이 섞인다. `pick.sh` 는 `act_pick_server.py` 가 떠 있으면 시작하지 않는다 (다른 로봇·도메인이면 `PICK_ALLOW_WITH_SERVER=1`).
- **ACT 서버 공용:** `act_server.py` 는 팀 `tools/act_pick/act_server.py` 를 같이 쓴다 (내용이 같던 복사본을 지움).
- **로봇별 값:** 관절 상수(`LIMITS`, `CARRY_POSE`, `ZERO`, `AIM_J1_ZERO`)는 pa22 전용. 다른 로봇에서 이 폴더 스크립트를 실행하지 말 것. 통합할 때 cfg yaml 로 뺀다.
- **통합 기준 = 실물 성공률:** 같은 로봇·같은 종이팩 배치로 두 경로를 각 10 회 집기해서 높은 쪽을 기준 코드로 하고, 다른 쪽의 기능을 모듈로 가져온다. `floor_guard.py`(FK 바닥 보호)는 결과와 상관없이 팀 경로에도 가져올 예정.
- **확인 필요:** `/gripper_calib` 을 발행하는 노드는 `lens-profile` 브랜치 bringup 에 있다(이 저장소 develop 에는 없음). `floor_guard.ZERO` 의 joint1 = 0.0 은 높이 계산에 joint1 이 안 쓰여서이며, 실제 pa22 joint1 영점은 −2.356.

## 데이터셋·모델 (GitHub에 없음)

용량 때문에 데이터셋·모델은 Google Drive에 있습니다. 내용과 형식은 [docs/DATASET.md](docs/DATASET.md).

**Drive: https://drive.google.com/drive/folders/1f31oltFcY6eXVL2-JBaBjAbEUC47R820**

- `1_필수/` (1.1 GB): 학습 변환본 `lerobot_recycle_v5_mask_1206.tar`, 모델 `model_real_v5_030000.tar`, 마스크 축 라벨, 에피소드 목록
- `2_원본_선택/` (3.8 GB): 실물 손 시연 원본 `real_eps_20261207.tar`
- `3_실행로그/` (23 MB): 12-06~07 실물 자동 실행 로그

## pa22 관절 기준 (다른 로봇에 그대로 쓰지 말 것)

- 관절값은 **pa22 로봇 기준**입니다. pa22는 2026-12-04 joint1 모터를 180° 돌려 재조립했고, joint2~4 영점도 팀 URDF와 약 ±45° 다릅니다.
- 정면 joint1 = −2.36, 휴식 자세 ≈ [−2.36, −2.85, 0.73, 0.65], 관절 한계 joint1 [−1.5π, −0.5π] (`lens-profile` 브랜치 `lens.yaml`).
- pa22 ↔ 팀 URDF: URDF = pa22 − ZERO, ZERO = (−2.356, −0.788, −0.764, −0.072) — `floor_guard.py`의 `ZERO`, `act_runner.py`의 `AIM_J1_ZERO`. 2026-12-07 pa22 바닥 4점 FK 시험으로 약 1 cm 확인.
- 그리퍼 raw 기준점·방향은 부팅마다 바뀜(혼 밀림 포함). `rest`/bringup 보정값 사용.

## 실행

```bash
# 경로 기본값은 저장소 구조 기준. 필요하면 환경변수로 지정
export PICK_CKPT=~/models/real_v5_030000/pretrained_model   # Drive model_real_v5_030000.tar 압축 해제 위치
export LENS_ROOT=~/waffle_ex/lens0_test                      # Lens-0 가중치·venv
bash tools/act_pick_pa22/pick.sh "종이팩을 집어" --speed 1.0 --vmax 0.55 --lock-j1 --aim-geom --virtual-j1 -2.36 --max-cycles 30
```

| 환경변수 | 기본값 |
|---|---|
| `RECYCLE_URDF` | 저장소 `models/robot/recycle_bot.urdf` |
| `PICK_CKPT` | `~/waffle_ex/act_test/runs/real_v5/checkpoints/030000/pretrained_model` |
| `MASK_AXIS_TOOLS` | 이 폴더(`mask_axis.py`) |
| `REAL_AUTO_DIR` | `~/act_pick_data/real_auto` (실행 기록) |
| `PI_USER`, `PI_HOSTNAME`, `PI_IP_FILE`, `ROBOT_DOMAIN_ID`, `RECYCLE_WS` | pa22, pa22, `~/.pa22_ip`, 22, 저장소 루트 |

## 2026-12-07 추가 옵션

| 옵션 | 내용 | 실물 |
|---|---|---|
| `--lock-j1` | ACT 시작 시 측정한 joint1로 고정, ACT는 joint2~4·그리퍼만 | 확인 |
| `--aim-geom`, `--aim-z` | 카메라 FK로 대상을 바닥 위 평면에 투영해 팔 평면을 대상에 맞춤(카메라가 팔 평면에서 약 3 cm 옆이라 화면 중심 조준은 그리퍼가 약 2.8 cm 비켜 감) | 확인 |
| `--virtual-j1 REF` | 잠금 중 ACT 입력 joint1을 REF(정면)로 보여 줌. 안전 처리는 실제 값 | ACT 방향 일치 확인, 집기 미해결 |
| 로그 `raw_j1` | 잠금 전 ACT joint1 예측 기록 | — |

그 밖에(12-06): 좌우 스캔(`--sweep`), 빈손 재시도(`--retry-empty`), 먼 대상 판정(`--min-mask-cy`, 종료 코드 4), 실행 기록(`--record`), 스트림 모드(`--stream`).

종료 코드: 0 잡음, 1 HOLD, 2 빈손, 3 대상 없음, 4 재접근 필요.

## 알려진 문제 (2026-12-07)

- 지시 물체 방향으로는 가지만 ACT가 대상 4~5 cm 앞 13~17 cm 높이에서 머물며 내려가지 않음. 팀 버전의 `--ik-finish`(IK 마무리)와 결합 검토 필요.
- 그리퍼 혼 밀림으로 보정값 변동. `rest`가 벌어진 상태에서 시작하면 보정 오류. 임시 해결: 그리퍼를 먼저 닫고(`/gripper_controller/joint_trajectory` 에 0.031) `rest` 실행.
- Lens-0가 바닥 테이프 같은 작은 물체를 대상으로 답하는 경우 있음(박스가 작으면 runner가 거부).

## 2026-12-08 추가 옵션 (Depth 3D 파지 · 근거리 우선 · 고속 스트리밍)

| 옵션 / 파일 | 내용 | 실물 |
|---|---|---|
| `--ik-finish`, `--ik-switch` | Lens-0 마스크 + RealSense 정렬 Depth로 3D `(x, y, z)`를 측정하고 `ik_finish_pa22.py`(LiDAR keepout >= 9.5 cm, 75° 누운 파지, 투명 0-depth 마스크 광선 폴백)로 정밀 파지 마무리 | 확인 (페트병·캔 성공, 오차 0.010~0.018 rad) |
| `--auto-lying` (기본 켜짐) | 3D 점군 90백분위 높이(`z < 9.2 cm`)로 세움/누움을 자동 판별 (`--lying` 수동 생략 가능) | 확인 |
| `--near-retry` (`pick.sh` 기본 전달) | Lens-0가 사거리 밖(`far`) 물체를 먼저 찍으면 해당 박스를 가리고 1회 근거리 재질의. `lens_server.py`도 여러 물체 중 가장 가까운(화면 아래쪽) 1개 우선 선택 | 확인 |
| `--stream --ens-k 0.01` + `cfg/safety_gate_pa22_stream.yaml` | 5 Hz 연속 스트리밍 ACT 접근 + `ik_switch` 자동 넘김 + `ik_clear_lidar` 병렬 그리퍼 개방 + Wi-Fi 지터 스킵 + `joint_states` 일시 지연 1회 재시도 (`arm.max_velocity: 1.35 rad/s`) | 확인 (`bringup safety_stream:=true`) |

```bash
# Pi: bringup safety_stream:=true (safety_params:=cfg/safety_gate_pa22_stream.yaml)
bash tools/act_pick_pa22/pick.sh "페트병을 집어" \
  --stream --ens-k 0.01 --ik-finish --ik-switch 0.14 \
  --aim-geom --lock-j1 --virtual-j1 -2.36 --sweep-angle 0.7 \
  --no-probe-gripper --vmax 1.2 --finish-vmax 1.2 --finish-speed 0.25 \
  --lens-tries 1 --lens-agree 1
```

## 시험

```bash
cd tools/act_pick_pa22 && python3 -m pytest -q .
```
160 통과, 4 건너뜀(ROS·pa22 노트북 경로가 필요한 항목).

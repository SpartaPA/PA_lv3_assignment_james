# act_pick_pa22 — pa22(lens) 로봇용 Lens-0 + ACT 집기 실행기

`tools/act_pick`(팀 버전)과 **별도**인 pa22 로봇 전용 버전입니다. 같은 뿌리에서 갈라져 옵션 구성이 다릅니다(공통 옵션 21개, 팀 전용 47개, 이 폴더 전용 31개). 두 버전의 통합은 팀 합의 후 진행합니다. 팀 버전 파일은 건드리지 않았습니다.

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

## 시험

```bash
cd tools/act_pick_pa22 && python3 -m pytest -q .
```
102 통과, 4 건너뜀(ROS·pa22 노트북 경로가 필요한 항목).

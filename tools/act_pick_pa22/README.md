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

### Lens-0 가속 설치와 실행

**처음 설치하는 경우**: 저장소 루트에서 `bash tools/act_pick/install.sh` (가중치를 이미 받았으면 `SKIP_WEIGHTS=1`). 끝나면 `~/act_pick_env/env.bash`에 `export LENS_CUDA_GRAPH=1`이 들어 있다.

**이미 `~/act_pick_env`가 있는 경우 (권장 절차)**: `install.sh`를 다시 돌리면 `env.bash`를 새로 써서 손으로 고친 내용이 지워진다. 아래 3단계만 실행한다(저장소 루트에서, `git pull` 후).

```bash
LENS_PY=~/act_pick_env/lens/.venv/bin/python        # 미션이 쓰는 Lens 파이썬 (env.bash 의 LENS_PY 값과 같아야 함)
uv pip install --python "$LENS_PY" fla-core==0.6.0
(cd tools/act_pick/wheels && sha256sum -c SHA256SUMS) && \
  uv pip install --python "$LENS_PY" tools/act_pick/wheels/causal_conv1d-1.7.0-cp312-cp312-linux_x86_64.whl
grep -q LENS_CUDA_GRAPH ~/act_pick_env/env.bash || echo 'export LENS_CUDA_GRAPH=1  # 끄려면 unset LENS_CUDA_GRAPH' >> ~/act_pick_env/env.bash
```

확인: `"$LENS_PY" -c "import causal_conv1d, fla; print('ok')"` 가 ok, `nvidia-smi` 의 CUDA Version 12.8 이상.

**미션에 적용되는 방식**: `sim/real_manual.sh` 의 detect 탭과 `sim/act_bridge/start_servers.sh` 는 `~/act_pick_env/env.bash`(또는 `ACT_ENV`)를 source 한 뒤 Lens 서버를 띄운다. 따라서 위 설치 후 미션을 평소처럼 다시 시작하면 자동으로 켜진다. 이미 떠 있는 Lens 서버에는 재시작해야 적용된다. detect 탭 로그에 `LENS_FAST kernels_available={… 네 개 모두 True} graph=on` 이 보이면 적용된 것이다. 문제가 있으면 `env.bash` 의 `LENS_CUDA_GRAPH` 줄을 지우거나 주석 처리하고 미션을 다시 시작하면 기존 동작으로 돌아간다(퓨전 패키지는 남아 있어도 결과 종류·판단은 같음).

저장소 루트에서 설치한다. `LENS_FAST=0`은 해당 설치 실행의 퓨전 패키지 추가를 생략한다. CUDA Graph는 서버 실행 셸에서 별도로 제어한다.

```bash
bash tools/act_pick/install.sh
# 퓨전 패키지 추가 생략
LENS_FAST=0 bash tools/act_pick/install.sh
```

- Lens venv에 `fla-core==0.6.0`과 저장소의 causal-conv1d 1.7.0 휠을 설치한다. `flash-linear-attention==0.6.0`은 transformers 5.6.2 이상을 요구하므로 이 환경의 transformers 5.4.0과 함께 설치하지 않는다.
- 휠은 Linux x86_64, Python 3.12, torch 2.11.0+cu128, sm_120(RTX 50 계열, 팀 RTX 5060 Laptop)용이다. SHA-256은 `84a0683168d0ff553b73f3f23328be49dfc2b260f8fcc56abc4f7eced3e42de5`이다. 빌드 메모는 [공유 휠 README](../act_pick/wheels/README.md)에 있다.
- 설치 뒤 `source ~/act_pick_env/env.bash`를 실행한다(`PREFIX`를 지정했다면 해당 경로 사용). 미션 Lens 서버 시작 전 `export LENS_CUDA_GRAPH=1`로 켜고 `unset LENS_CUDA_GRAPH`로 끈다. 실행 중인 서버에는 재시작 후 적용된다.
- 서버 stderr에서 `LENS_FAST kernels_available=… graph=on`과 네 심볼의 `True`를 확인한다. 이는 심볼 가용성을 뜻한다. `LENS_GRAPH_STATS`에서 `graph_steps`가 증가하면 Graph 재실행을 확인할 수 있다.
- 드라이버의 `nvidia-smi` 표시가 CUDA 12.8 미만이면 퓨전 설치를 건너뛴다. 드라이버를 갱신한 뒤 다시 설치한다. 체크섬이 맞지 않으면 causal-conv1d 휠 설치를 건너뛴다. 저장소에서 올바른 휠을 확보하고 `sha256sum -c SHA256SUMS`로 확인한다. `LENS_GRAPH_FALLBACK`은 해당 서버가 eager로 전환해 요청을 한 번 다시 처리했음을 뜻한다. 로그 사유를 확인하고 필요하면 Graph를 끈 뒤 다시 시작한다.
- 2026-12-10 검증 (RTX 5060 Laptop, 드라이버 595.99.02, 사진 10장 × 미션 요청 4종, 원본은 pa22 노트북 `~/waffle_ex/lens0_test/results/mission_fastpath_20261210_r2/`):
  - 새 위치에 `install.sh` 설치 재현 성공: fla-core만 설치(강제 설치 없음)로 커널 심볼 4개 True, transformers 5.4.0 유지.
  - Graph 미설정 시 수정 전 서버와 응답·마스크 완전 동일. Graph만 켬: 응답 완전 동일.
  - 퓨전(causal-conv1d): 종류·판단 32개 상자 모두 동일, 상자 2개가 y 좌표 약 1.4 px 차이(IoU 0.965).
  - 요청 1회 평균 (현재 / Graph / 퓨전+Graph): 전체 탐지 1.053 / 0.986 / 0.960 s, 마스크+종류 확인 1.397 / 1.341 / 1.295 s, 일반 탐지 0.925 / 0.844 / 0.837 s. VRAM 최대 4411 → 4597 MiB(Graph).
  - Graph 고장 복구는 CPU 시험 3건 통과, 실제 실행 중 복구 발생 0회. 다른 GPU·드라이버는 미검증.
  - develop 분류 프롬프트 반영 버전에서도 재확인: 기본 대비 퓨전+Graph 종류·판단 동일, 요청 1회 약 7~10% 단축.

## 시험

```bash
cd tools/act_pick_pa22 && python3 -m pytest -q .
```
160 통과, 4 건너뜀(ROS·pa22 노트북 경로가 필요한 항목).

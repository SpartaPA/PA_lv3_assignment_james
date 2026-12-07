# pa22(lens) 로봇 집기 데이터셋·모델 (2026-12-07)

와플봇 + OpenMANIPULATOR-X, 손목 Intel RealSense D435(컬러 640×480). Lens-0(VLM)이 지시한 물체를 고르고, ACT가 팔을 움직여 집는 구조입니다.

## 받는 곳

GitHub(팀 저장소 `tools/act_pick_pa22/`)에는 코드·문서만 있습니다. 용량 때문에 GitHub에 올리지 않은 데이터셋·모델 파일은 아래 Google Drive 폴더에 있습니다.

**Drive: https://drive.google.com/drive/folders/1f31oltFcY6eXVL2-JBaBjAbEUC47R820**

## 묶음 목록 (Drive)

| 폴더 / 파일 | 내용 | 크기 |
|---|---|---|
| **`1_필수/`** | 학습·실행에 필요한 것 | 1.1 GB |
| ├ `lerobot_recycle_v5_mask_1206.tar` | real_v5 학습에 쓴 LeRobot 변환본(91개, env 9, 영상 mp4) | 854 MB |
| ├ `model_real_v5_030000.tar` | real_v5 체크포인트(3만 스텝, LeRobot ACT `pretrained_model`) | 197 MB |
| ├ `axis_labels_20261207.tar` | 첫 프레임 Lens 마스크 축 라벨·검수 그림 | 35 MB |
| └ `real_eps_manifest.csv` | 에피소드별 종류·자세·프레임 수·마스크 축 | — |
| **`2_원본_선택/`** | 다시 변환하거나 라벨을 새로 만들 때만 필요 | 3.8 GB |
| └ `real_eps_20261207.tar` | 실물 손 시연 원본 133개(PNG, `real_eps/epNNN_<종류>_<자세>/`) | 3.8 GB |
| **`3_실행로그/`** | 12-06~07 실물 자동 실행 39회 로그(log.jsonl, Lens 오버레이) | 23 MB |
| ├ `act_runs_20261206-07.tar` | 실행별 사이클 로그·오버레이 사진(분석용, 성공 0) | 23 MB |
| └ `real_auto_manifest.csv` | 기록된 19회의 결과 상태 | — |
| 각 폴더 `SHA256SUMS` | tar 체크섬 | — |

올리지 않은 것: 자동 실행의 프레임 원본(`real_auto`, 496 MB, 전부 실패 기록이라 학습에 안 씀), 시뮬 데이터·모델(팀 URDF 기준이라 실물에 못 씀), 시뮬 원본(v4c 20 GB, v3 36 GB). 필요하면 요청하세요.

## 실물 에피소드 형식 (`real_eps/epNNN_*/`)

- `rgb/000000.png …` 손목 카메라 10 Hz, 640×480
- `data.npz`: `state` (N, 5) = joint1~4 [rad] + 그리퍼, `action` (N, 5) = **다음 프레임 측정값**(손 시연이라 명령값 없음), `t`
- `meta.json`: `target_class`(can·pet·carton), `pose`(upright·lying), `task`(예: "페트병을 집어"), `gripper_closed_raw`, `gripper_open_sign`, `joint1_frame`
- `data_raw_gripper.npz`: 그리퍼 원시값
- `data_j1_old.npz`: joint1 재조립 이전 기준 원본(참고용)

수집 방식: Pi에서 토크를 끄고 사람이 팔을 손으로 움직여 녹화(rosbag) → 10 Hz 에피소드로 변환. 시작은 항상 그리퍼를 닫은 휴식 자세, 끝은 물체를 들어 올린 자세(복귀 구간 제외).

### 반드시 알아야 할 기준
- **관절값은 pa22 로봇(lens 프로필) 기준**입니다. pa22는 2026-12-04에 joint1 모터를 180° 돌려 재조립했고, joint2~4 영점도 팀 URDF와 약 ±45° 다릅니다. 정면 joint1 = −2.36, 휴식 자세 ≈ [−2.36, −2.85, 0.73, 0.65].
- pa22 ↔ 팀 URDF 변환: URDF 관절값 = pa22 관절값 − ZERO, ZERO = (−2.356, −0.788, −0.764, −0.072). 2026-12-07 pa22 바닥 4점 FK 시험으로 약 1 cm 정확도 확인. **다른 로봇은 영점이 다르므로 이 값을 그대로 쓰면 안 됩니다.**
- **그리퍼 값은 부팅마다 기준점·방향이 바뀝니다.** 학습용 그리퍼 = open_sign × (raw − 첫 프레임 raw): 0 = 닫힘, + = 열림.
- 모든 133개가 `joint1_frame = reassembled_20261204`(이미 변환됨, 다시 옮기지 말 것).

## 구성 (real_eps 133개)

| 종류·자세 | 개수 |
|---|---|
| can upright | 27 |
| can lying | 16 |
| pet upright | 12 |
| pet lying | 17 |
| pet (자세 미기재) | 12 |
| carton upright | 17 |
| carton lying | 14 |
| carton (자세 미기재) | 18 |

- real_v5 학습: ep219~ep310 중 ep296 제외 91개 (`real_eps_manifest.csv`의 `used_in_real_v5 = 1`).
- 마스크 축 라벨 `mask_axis` = [cx/640, cy/480, e·cos2θ, e·sin2θ, L], 무효 = [−1, −1, 0, 0, −1]. real_v5 91개 중 유효 62개(멀거나 박스가 작으면 무효).
- 모든 시연은 **장면에 대상 하나**입니다. 그래서 이 데이터만으로 학습한 ACT는 지시(env)를 무시합니다(지시만 바꿔도 joint1 변화 0.03~0.06 rad). 여러 물체 중 지시 대상을 집게 하려면 같은 배치에서 대상만 바꾼 시연이 필요합니다.

## 모델 사용

```bash
# act_test venv (lerobot) 기준
python point_cmd/act_server.py --ckpt <압축 푼 경로>/pretrained_model
```
입력: 손목 사진(240×320으로 축소), state 5, env 9 = [종류 one-hot 3, 마스크 축 5, 0]. 출력: 20스텝 청크 (관절 4 + 그리퍼).

## 알려진 문제 (2026-12-07)
- 실물에서 Lens + aim + joint1 잠금으로 지시 물체 쪽으로는 가지만, ACT가 마지막에 내려가 집지 못함(상세: 팀 공유 페이지).
- 그리퍼 혼이 빠르게 열 때 밀려 보정값이 바뀜.
- `real_auto` 기록의 action 도 다음 측정값입니다.

## 체크섬 확인
```bash
cd 1_필수 && sha256sum -c SHA256SUMS   # 2_원본_선택, 3_실행로그도 같은 방식
```

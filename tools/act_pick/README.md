# act_pick — Lens-0 + ACT 자연어 집기 (실물 와플봇 + OpenMANIPULATOR-X)

자연어 명령("종이팩을 집어") → **Lens-0**가 손목 카메라 화면에서 대상 물체를 찾음 → joint1을 물체 쪽으로 조준 →
**ACT**(손 시연으로 학습)가 팔 궤적 생성 → 그리퍼 닫기 → 지나온 경로를 거슬러 운반 자세로 복귀.
모든 팔 명령은 Safety Gate(`/arm_controller/joint_trajectory`)를 거친다.

상태: **시제품 (2026-12-04)**. 서 있는 물체, 로봇 정면 근처에서만 검증. 아래 "결과"와 "알려진 문제"를 먼저 읽을 것.

> **시험은 종이팩(carton)으로 할 것을 권장.** 학습 데이터가 가장 많고(18개) 오프라인 평가·실기 결과가 가장 좋음.
> 페트는 옆 위치에서 실패 사례 있음, 캔은 오프라인 평가에서 "현재 자세 유지"보다 나아지지 않음.

---

## 1. 결과 (2026-12-04, 체크포인트 030000)

### 실기
| 시각 | 명령 | 장면 | 결과 |
|---|---|---|---|
| 10:05 | 종이팩 (Lens 생략) | 종이팩 1개 | 잡음 |
| 10:09 | 종이팩을 집어 | 종이팩 1개 | 잡음 (Lens 3.1 s, 12 반복) |
| 10:15 | 종이팩을 집어 | 종이팩 + 페트 | Lens 정답, 집기 위치 4~5° 빗나가 미끄러짐 |
| 10:30 | 종이팩을 집어 | 종이팩 + 페트 | 잡음 |
| 11:15 | 페트병을 집어 | 종이팩 + 페트(오른쪽) | Lens 정답·조준 −20°, ACT가 정면(종이팩 쪽)으로 되돌아감, 카메라 끊김으로 정지 |

정리: **찾기·구분은 Lens가 해냄. ACT는 정면 위주로 학습돼 옆 물체로 잘 못 감.** 시도 수가 적어 성공률이라 부를 수 없음.

### 오프라인 평가 (평가 에피소드, 10스텝 예측 평균 오차, rad)
| 물체 | ACT 030000 | 현재 자세 유지(기준) | 개선 |
|---|---|---|---|
| 종이팩 ep214 | **0.058** | 0.123 | 53% ↓ |
| 페트 ep112 | 0.078 | 0.147 | 47% ↓ |
| 캔 ep009 | 0.062 | 0.068 | 거의 없음 |

## 2. 구성
```
act_pick/
  act_runner.py        실행기 (ROS 노드, system python). Lens·ACT 서버를 하위 프로세스로 띄움
  act_server.py        ACT 추론 서버 (ACT venv, JSON lines)
  lens_server.py       Lens-0 검출 서버 (Lens venv, NF4 4bit, JSON lines)
  replay_episode.py    녹화한 손 시연을 Gate로 재생 / 접힌 자세 복귀
  pi_rec.py            Pi에서 손 시연 녹화 (joint_states 확인, Enter로 시작·종료, 저장 검증)
  view_cam.py          손목 카메라 창 (compressed 토픽, rqt_image_view 대체)
  cfg/safety_gate_nocollision.yaml   충돌 검사만 끈 Gate 설정 (한계·속도·E-stop 유지)
  cfg/qos_best_effort.yaml           녹화 QoS
  install.sh           추론 환경 설치 (venv 2개 + Lens-0 코드·가중치 + ACT 체크포인트 zip)
  hf/                  Hugging Face 업로드 스크립트, 모델·데이터 설명서
  data_tools/          bag → 에피소드 → LeRobot 데이터셋 변환
  eval/                오프라인 평가, 예측 vs 시연 영상
  docs/issues.md       문제 기록 (I-NNN),  docs/urdf_issues.md  관절 영점·한계 이슈
```

## 3. 준비물

### 하드웨어
- 와플봇 + OpenMANIPULATOR-X, 손목 RealSense D435 (Pi에 연결), Pi 4에서 bringup.
- 추론 PC: NVIDIA GPU **VRAM 5 GB 이상** (실측 Lens 3.9 GB + ACT 0.3 GB), RTX 5060 Laptop 8 GB에서 검증.
- OpenCR 펌웨어 `turtlebot3_manipulation_fast` (usb_to_dxl이면 bringup 실패, I-020).
- 전원은 **배터리**. 충전기 전원에서는 손 시연 중 OpenCR 재시작 (I-024).

### 소프트웨어 (venv 2개 + ROS)
| 용도 | 환경 | 파일 |
|---|---|---|
| 실행기 | ROS 2 Lyrical system python + 이 저장소 install | `act_runner.py`, `pi_rec.py`, `view_cam.py`, `replay_episode.py` |
| ACT | venv, `requirements_act.txt` (lerobot 0.7.0, torch 2.11.0+cu128) | `act_server.py`, `eval/` |
| Lens-0 | venv, `requirements_lens.txt` (transformers 5.4.0, bitsandbytes 0.50.2, torch 2.11.0+cu128) + xiaomi-lens-0 | `lens_server.py` |

venv를 둘로 나눈 이유: ACT venv에서 rclpy를 불러올 수 없어서 실행기(ROS)와 추론(venv)을 프로세스로 분리.

### 모델·데이터 (깃허브에 넣지 않음 → 팀 드라이브)
| 항목 | 파일 | 크기 | sha256 앞 12자리 | 받는 곳 |
|---|---|---|---|---|
| Lens-0 코드 | — | — | — | https://github.com/xiaomi-research/xiaomi-lens-0 (커밋 6d6866c, install.sh가 받음) |
| Lens-0 가중치 (bf16 원본) | — | 8.7 GB | — | https://huggingface.co/xiaomi-research/Xiaomi-Lens-0 (install.sh가 받음, Apache-2.0) |
| ACT 체크포인트 030000 | `act_pick_model_030000.zip` | 206 MB | 91e07284799f | 팀 드라이브 |
| 학습 데이터셋 (LeRobot v3.0, 34 에피소드) | `recycle_v2_train.zip` | 342 MB | c79cc0d0545b | 팀 드라이브 |

- 받은 뒤 확인: `sha256sum <파일>` 결과가 위 값(전체 값은 함께 올린 `SHA256SUMS.txt`)과 같아야 원본과 같은 파일.
- 변환 전 에피소드(1.3 GB)·원본 bag(2.6 GB)은 용량 문제로 공유하지 않음 — 필요하면 담당자에게 요청.
- 영상 배경에 실습실 사람이 찍혀 있어 공유 링크는 팀원만.
- `hf/upload_hf.sh`는 나중에 Hugging Face 조직을 만들 때용(개인 비공개 저장소는 팀원이 받을 수 없음).

### 경로 환경변수 (기본값은 `~/waffle_ex/...`)
| 변수 | 뜻 | 기본값 |
|---|---|---|
| `ACT_PY` | ACT venv python | `~/waffle_ex/act_test/.venv/bin/python` |
| `LENS_ROOT` | Lens 작업 폴더 | `~/waffle_ex/lens0_test` |
| `LENS_PY` | Lens venv python | `$LENS_ROOT/.venv/bin/python` |
| `LENS_REPO` | xiaomi-lens-0 clone | `$LENS_ROOT/xiaomi-lens-0` |
| `LENS_WEIGHTS` | Lens-0 가중치 폴더 | `$LENS_ROOT/weights` |
| `ACT_CKPT` | ACT 체크포인트 폴더 (`--ckpt` 기본값) | `env.bash`가 지정 |
| `ACT_RUNS` | 실행 기록 저장 | `act_pick/act_runs` |
| `RECYCLE_VLA` | 평가용 데이터 루트 | `~/waffle_ex/recycle_vla` |

### 설치 순서 (처음 한 번)
1. **PC·Pi 공통 — 팀 저장소 빌드**: 이 브랜치는 하드웨어 드라이버(그리퍼 전류), Safety Gate, URDF를 바꿨으므로 pull 후 반드시 다시 빌드.
   ```bash
   cd ~/git/PA_lv3_assignment_james && source /opt/ros/lyrical/setup.bash && colcon build --symlink-install
   ```
2. **Pi — 설정 파일 복사** (bringup과 녹화가 이 경로를 씀)
   ```bash
   mkdir -p ~/recycle_cfg ~/recycle_bags && cp tools/act_pick/cfg/safety_gate_nocollision.yaml tools/act_pick/pi_rec.py ~/recycle_cfg/ && cp tools/act_pick/cfg/qos_best_effort.yaml ~/recycle_bags/qos.yaml
   ```
3. **PC — 시스템 패키지**: `sudo apt install python3-opencv ros-lyrical-rosbag2-py ffmpeg` (ffmpeg는 영상 평가용), `uv` 설치(`curl -LsSf https://astral.sh/uv/install.sh | sh`).
4. **PC — 추론 환경 (venv 2개 + Lens-0 코드·가중치)**
   ```bash
   bash tools/act_pick/install.sh
   ```
   - 기본 위치 `~/act_pick_env` (`PREFIX=`로 변경). Python 3.12, torch는 CUDA 12.8 빌드(cu128) 주소에서 받음.
   - `requirements_act.txt`(90줄), `requirements_lens.txt`(85줄)는 검증한 venv를 `uv pip freeze`로 그대로 고정한 목록.
   - Lens-0 코드는 공식 저장소 커밋 6d6866c로 고정, 가중치(약 8.7 GB)는 Hugging Face 공식 저장소에서 받음. 가중치 버전(revision)은 고정 안 됨.
   - 끝나면 매번 `source ~/act_pick_env/env.bash` (실행기가 venv 위치를 이 변수로 찾음).
   - 검증(2026-12-04): 빈 위치에 install.sh 설치 → ACT 서버 같은 입력에서 기존 환경과 출력 차이 0.0, Lens 서버 같은 화면에서 같은 검출(중심 554.56, 262.08). zip 설치 단계로 받은 체크포인트도 출력 차이 0.0. 가중치 다운로드 단계와 로봇 실행은 이 시험에 포함 안 됨.
5. **PC — ACT 체크포인트**: 드라이브에서 `act_pick_model_030000.zip`을 받아 `ACT_ZIP=~/Downloads/act_pick_model_030000.zip bash tools/act_pick/install.sh` (체크섬 확인 후 `~/act_pick_env/act/pretrained_model`에 풀고 `ACT_CKPT`로 지정, 이미 설치된 venv는 다시 만들지 않음). 학습 데이터셋 zip은 재학습할 때 풀어서 `--dataset.root`로 지정.

### Lens-0 양자화 (필수, 자동)
- 받은 가중치는 **bf16 원본(8.7 GB)** → 8 GB GPU에 그대로는 안 올라감.
- `lens_server.py`가 **불러오는 순간 bitsandbytes NF4 4bit로 양자화**(double quant, 계산 bf16). 비전 인코더·마스크 디코더·lm_head는 양자화하지 않음. **별도 변환 단계나 변환된 파일은 없음** — bitsandbytes(0.50.2)와 CUDA GPU만 있으면 됨.
- 결과: Lens VRAM 약 3.9 GB, 검출 1회 약 3~3.5 s (RTX 5060 Laptop). ACT는 양자화 안 함(0.3 GB).
- NF4 대신 NVFP4 양자화는 시도했으나 실패(I-016), CUDA Graph 가속은 이 패키지에 넣지 않음.

## 4. 실행 순서 (실물)

PC 명령은 **이 저장소 루트**(빌드한 워크스페이스)에서 실행. 네트워크: Wi-Fi 자동 탐색이 불안정하므로 **양쪽에 `ROS_STATIC_PEERS`** (Pi에는 PC IP, PC에는 Pi IP). `ROS_DOMAIN_ID=22`.

**① Pi 터미널 A — bringup** (충돌 검사 끈 Gate 설정을 Pi `~/recycle_cfg/`에 복사해 둠)
```bash
cd ~/git/PA_lv3_assignment_james && source /opt/ros/lyrical/setup.bash && source install/setup.bash && export ROS_DOMAIN_ID=22 ROS_STATIC_PEERS=<PC IP> && source tools/robot_env.bash && ros2 launch recycle_bringup robot.launch.py safety_params:=$HOME/recycle_cfg/safety_gate_nocollision.yaml
```
`Configured and activated all` 확인.

**② Pi 터미널 B — 그리퍼 기준값** (그리퍼를 손으로 끝까지 닫은 상태에서. 부팅마다 바뀜, I-025)
```bash
source /opt/ros/lyrical/setup.bash && export ROS_DOMAIN_ID=22 && timeout 5 ros2 topic echo /joint_states --once --field position 2>/dev/null | grep -oE "^array\('d', \[[^,]+" | sed 's/.*\[//'
```

**③ 준비**: 팔은 접힌 시작 자세, 물체(권장: **종이팩**)를 로봇 정면 15~20 cm에 세움.

**④ PC — 카메라 창 (선택)**
```bash
source /opt/ros/lyrical/setup.bash && export ROS_DOMAIN_ID=22 ROS_STATIC_PEERS=<Pi IP> && python3 tools/act_pick/view_cam.py
```

**⑤ PC — dry-run (팔 안 움직임) → 실행**
```bash
source /opt/ros/lyrical/setup.bash && source install/setup.bash && export ROS_DOMAIN_ID=22 ROS_STATIC_PEERS=<Pi IP> && python3 tools/act_pick/act_runner.py --command "종이팩을 집어" --ckpt <pretrained_model 경로>
```
`Lens-0: found`, `cycle 0..2`, `END DRY_RUN` 확인 후 `--gripper-closed <②의 값> --execute`를 붙여 실행.
- 흐름: Lens 검출(약 3 s) → `AIM` 조준 → 그리퍼 열기 → ACT 반복(1 s 단위) → 도착 판정 → 닫기 → `HOLDING`/`EMPTY` 판정 → 운반 자세 [0.774, −1.96, −0.25, 0.918] 복귀.
- 주요 옵션: `--return-to {carry,start,none}`, `--no-lens`, `--no-aim`, `--speed 0.5`, `--vmax 0.4`, `--max-cycles 25`.
- 정지 상태: `HOLD(lens_none|lens_ambiguous|limit|gate_reject|stale_frame)` — 팔은 마지막 명령까지만 감.
- 기록: `act_runs/<시각>/log.jsonl`, `lens_view.jpg`.
- 비상: Ctrl+C, 전원 스위치.

## 5. 데이터 수집 → 학습

1. **손 시연 녹화 (Pi)**: bringup 후 `Configured and activated all`이 **뜬 다음** 토크 끄기. 순서가 바뀌면 컨트롤러가 inactive로 남아 joint_states가 안 나옴.
   ```bash
   source /opt/ros/lyrical/setup.bash && export ROS_DOMAIN_ID=22 && ros2 control set_hardware_component_state TurtleBot3ManipulationSystem inactive && timeout 6 ros2 topic hz /joint_states
   ```
   ```bash
   source /opt/ros/lyrical/setup.bash && export ROS_DOMAIN_ID=22 && python3 ~/recycle_cfg/pi_rec.py carton 세움
   ```
   인자: `<can|pet|carton> <세움|눕힘|찌그러짐>` → `~/recycle_bags/<HHMMSS>_<물체>_<상태>`. (`cfg/qos_best_effort.yaml`을 `~/recycle_bags/qos.yaml`로 복사)
2. **PC로 복사**: rsync로 bag 폴더를 가져옴.
3. **bag → 에피소드**: `python3 data_tools/bag_to_episode.py <bag> --out <ep폴더> --target-class carton --task "종이팩을 집어" --image-topic /camera/color/image_raw/compressed [--start-s --end-s]`
4. **에피소드 → LeRobot**: `python3 data_tools/episodes_to_lerobot.py <ep...> --root <out> --repo-id local/recycle_v2_train --arm-only --zero-gripper-state`
   - `--trim-idle 0.01`: 앞뒤 정지 구간 자르기 (팔이 0.01 rad 미만으로 움직인 프레임).
   - `--joint-offset j1,j2,j3,j4`: 관절 영점을 바꾸기 전에 모은 데이터를 새 영점 기준으로 변환 (값은 `tools/dxl/opencr_dump.sh zero` 의 변화값).
5. **학습** (030000 체크포인트에 쓴 설정):
   ```bash
   lerobot-train --dataset.repo_id=local/recycle_v2_train --dataset.root=<데이터셋> --dataset.image_transforms.enable=true --policy.type=act --policy.chunk_size=20 --policy.n_action_steps=10 --policy.push_to_hub=false --policy.device=cuda --steps=30000 --batch_size=16 --num_workers=4 --save_freq=5000 --log_freq=200 --seed=1 --output_dir=<출력>
   ```
   RTX 5060 Laptop에서 3만 스텝 하룻밤. 마지막 l1 0.041.

모델 입출력: 입력 = 손목 영상 240×320 + 관절 4개(+그리퍼 자리 0) + 물체 종류 one-hot(can/pet/carton), 출력 = 관절 4개 × 20스텝(10 Hz). **그리퍼는 학습하지 않고 규칙으로 처리**(기준값 −0.026 열기, +0.004 닫기, 닫은 뒤 기준값 −0.004보다 작으면 잡음).

데이터 (v2): 손 시연 42개 = 캔 12, 페트 12, 종이팩 18. 학습 34 / 평가 3 / 제외 5. 모두 서 있는 물체, 물체 1개 장면.

## 6. 로봇별 주의 — 다른 로봇에서 그대로 돌리면 안 됨
- **ACT는 관절값을 그대로 입·출력**한다. 로봇마다 관절 영점이 다르면 엉뚱한 자세로 간다.
- 이 모델을 만든 로봇의 영점 차이(ㄱ자 자세 = 이론상 모든 관절 0에서 읽은 값, 2026-12-04, 모터 설정 변경 전):
  joint1 **+0.822**, joint2 **−0.788**, joint3 **−0.764**, joint4 **−0.072** rad. 이 값을 빼면 집는 자세 FK가 URDF와 맞음(높이 0.47 m → 0.095 m). 상세: `docs/urdf_issues.md` 1-1절.
- 팀 결정: 모든 로봇의 모터 영점을 위자드로 통일 예정. **통일 후에는 위 값만큼 데이터 변환 또는 재학습 필요.**
- 이 로봇용 로컬 변경(팀 develop과 다름): joint1 ±π/2, joint2 하한 −2.95, joint3 하한 −1.75, 그리퍼 −0.10~0.15, 그리퍼 전류 파라미터 `dxl_gripper_goal_current`=120, Safety Gate `checks.cpp` 시작 자세 충돌 버그 수정.

## 7. 알려진 문제 (상세 `docs/issues.md`)
| ID | 내용 |
|---|---|
| I-031 | ACT가 조준 방향을 무시하고 정면으로 복귀 → 옆 물체 실패 |
| I-030 | 두 물체 장면에서 집기 위치가 4~5° 빗나감 |
| I-029 | 실행 중 카메라 프레임 끊김 → `HOLD(stale_frame)` |
| I-028 | 관절 영점과 URDF 불일치 (위 6절) |
| I-025 | 그리퍼 기준값이 부팅마다 바뀜 |
| I-022 | Wi-Fi 자동 탐색 불안정 → `ROS_STATIC_PEERS` |
| — | 동작이 1 s 단위로 끊김 (궤적 실행이 끝날 때까지 기다린 뒤 다음 추론). Gate의 stream 모드 등으로 개선 예정 |

## 8. 다음 할 일
학습 계획과 근거 자료: [docs/training_plan.md](docs/training_plan.md). 실기 결과 요약: `python3 eval/summarize_runs.py act_runs`.

1. 누운 물체 시연(길이 방향이 로봇을 향하게 — 손목 회전 관절이 없음), 좌우 위치·방해 물체 시연 추가 → 재학습.
2. joint1은 Lens 조준값 고정 + ACT는 joint2~4만, 또는 닫기 직전 Lens 재확인.
3. 주행으로 물체를 정면에 둔 뒤 집기(주행 프로젝트 연계).
4. 동작 매끄럽게: 대기 단축, 궤적 이어 붙이기 또는 ACT 시간 앙상블.
5. 반복 시험으로 성공률 측정.

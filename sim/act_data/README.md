# ACT 학습 데이터 (시뮬 자동 시연) — 2026-12-04

Isaac 장면 `act_data` 에서 물체·자세·바닥·조명을 매번 바꾸며 계획 기반 시연(최소 저크 궤적)으로 집고,
성공한 것만 `tools/act_pick/data_tools` 에피소드 형식으로 저장한다 → `episodes_to_lerobot.py` 로 변환해 학습.

```bash
# 1) 시뮬 (실물 데이터 수집과 같은 Gate 설정: 접힌 시작 자세에서 나오므로 충돌 근사 검사 끔)
SIM_SAFETY_PARAMS=$PWD/tools/act_pick/cfg/safety_gate_nocollision.yaml \
  sim/run.sh --no-mission --no-build --no-vlm --scenario act_data
# 2) 수집 (다른 터미널, ROS 환경)
export ROS_DOMAIN_ID=99 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
python3 sim/act_data/collect.py --episodes 20 --classes can --postures standing
```

장면 (`sim/recycle_scene.py` 의 `ActData`, 시나리오 `world: act_data`)
- 실물과 같은 제품 에셋 풀(콜라캔·찌그러진 coke 6종·포켓몬 병·초코/말차 종이팩), 안 쓰는 것은 멀리 치움
- `/sim/act_data/reset` (JSON) 으로 배치·바닥 질감(`sim/assets/floor`, 실물 카펫 포함 11종)·조명을 바꾸고 `/sim/act_data/ready` 로 응답
- 컬러 카메라 fx = 실물 D435 (606.4), 손목·그리퍼 어둡게, URDF 끝점 표시 상자 숨김
- 차체 고정(팔 반동에 밀려 물체 좌표가 틀어졌음), 팔 관절 강성 200 (20 이면 끝이 약 2 cm 처짐)
- `/sim/ground_truth/object_poses` 에 자세(쿼터니언)도 발행

시연 (`tools/act_pick/demo_core.py`, 실물 `auto_demo.py` 와 같은 계획)
- 세운 물체: 반지름 방향으로 30° 기울여 접근, 끝점을 축보다 2 cm 깊이(`--tip-advance`, URDF 끝점 = 손가락 끝)
- 누운 물체: 닿는 가장 가파른 각(85~45°). 손목 회전이 없어 긴 축이 반지름 방향 ±35° 일 때만 배치
- 배치 거리 joint1 축에서 0.24~0.30 m (더 멀면 들어 올릴 힘 부족), 시작 자세에서 화면 가운데 근처
- 25% 는 틀린 접근점에 갔다가 고치는 회복 시연, 30% 는 다른 물체 하나를 같이 둠
- 성공 = 들어 올린 뒤 물체 실제 높이 +3 cm. 관절값은 URDF(=papimon) 기준

결과 (2026-12-04): 세운 캔 8/10 (10회).

## 거리 기준 (Isaac 실측, 12-07)

`r` = joint1 축 → 물체 중심 [m]. 로봇 앞면 = joint1 앞 0.169 m (joint1 이 바퀴축 뒤 94 mm + 앞면이 바퀴축 앞 75 mm, 실측)
→ 앞면 → 물체 중심 = r − 0.169. 거리별 성공률은 `python3 sim/act_data/sweep_report.py <수집 run 폴더> [--bin 0.02]`.
- 앞면 → 중심 8 cm 미만: 시작 자세 손목 카메라에 안 보여 배치 안 됨
- 8~11 cm: 시연 성공 60~75 %. 누운 물체는 10~11 cm 에만 배치됨
- 그래서 `collect.py` 기본 `--r-range 0.265,0.285` (앞면 → 중심 약 9.6~11.6 cm), `sim/run.sh --act` 의 정렬 자리도 같은 0.275 m
  (예전 기록: 0.24~0.30 세운 캔 3/3, 0.30~0.35 는 0/11 — 잡아도 1~2 cm 밖에 못 들어 올림)
- 관절 한계: `collect.py` 는 `robot_description` 의 URDF 한계를 쓴다 (`act_runner.LIMITS` 는 실물 pa22 값이라 시작할 때 바꿈)

## 미션에서 ACT 집기 (`sim/run.sh --act`, 2026-12-07 · 12-08 실물 ACT 경로에 맞춤)

```bash
sim/console.sh --headless --scenario p3_round001 --act
명령> 페트병 수거해줘
```
실물 ACT 경로 (`sim/real_act.sh`, `mission_real_manual.yaml` + `mission_real_papimon.yaml`) 와 같이 **VLM 은 Lens-0** 이다:
명령 해석 (Ollama, **CPU**) → 탐지 = Lens-0 (`act_pick_server` detect → `/recycle/objects`, odom) → 대상 선택 = 규칙
(Ollama VLM 확인·선택 끔, region 탐지기·`vlm_verifier` 를 띄우지 않음) → 이동 → 차체 정렬 (물체 중심을 정면 joint1 앞 0.275 m 에, 허용 ±1 cm) → PICK:
`arm_task_server` (`manual_grasp:=true`) 가 운반 자세로 그리퍼를 열고 기다림 → `tools/act_pick/act_handover.py` 가 `/act_pick` 호출
→ `sim/act_bridge/act_pick_server_sim.py` (시작 자세 → Lens-0 → joint1 조준 → 그리퍼 열기 → ACT → 닫기 → 운반 자세)
→ 결과가 `handover_done` 으로 미션에 → 닫기·빈손 판정·수거함·놓기는 미션 그대로. 실패하면 미션 재시도 정책대로.
`--act` 를 빼면 이전과 똑같다 (Gate 설정·미션 파라미터·bringup 인자 모두 그대로).

| 무엇 | 파일 |
|---|---|
| act_pick_server 시뮬레이션 래퍼 | `sim/act_bridge/act_pick_server_sim.py` (`tools/act_pick` 은 고치지 않고 import) |
| act_pick_server 설정 | `sim/config/act_pick_sim.yaml` (덧씌움: 환경 변수 `SIM_ACT_PARAMS=<yaml>`) |
| Safety Gate 설정 | `sim/config/safety_gate_act.yaml` (직접 주면 `SIM_SAFETY_PARAMS`, papimon 시험 설정은 `--papimon-gate`) |
| 미션 파라미터 | `sim/make_mission_params.py --act` (grasp_cell 0.181, 0 · 정렬 허용 0.01 m · IK 검사 끔 · 팔 시간 330 s · VLM 끔 · 실물 ACT 인식 값) |
| 명령 해석 CPU | `sim/say.sh` (run.sh --act 가 만든 `${TMPDIR:-/tmp}/lv3-sim-<사용자>.act` 가 있으면 `SAY_NUM_GPU=0`), `sim/say.py` `SAY_NUM_GPU` |
| 호스트↔컨테이너 중계 | `sim/act_bridge/tcp_serve.py` (호스트) · `tcp_client.py` · `act_py.sh` · `lens_py.sh` (컨테이너) |

papimon 실물 시험과 동일한 팔·그리퍼 Gate 프로필로 비교하려면 다음과 같이 실행한다.

```bash
sim/run.sh --scenario p3_round001 --act --papimon-gate --record
```

이 프로필은 팔·그리퍼의 궤적 검사를 우회한다. 바퀴 제어, E-stop, 미션 heartbeat는 기존 Isaac 설정을 사용한다.

준비물: ACT·Lens 환경 `~/act_pick_env/env.bash` (`ACT_PY`·`LENS_PY`·`ACT_CKPT`, `tools/act_pick/install.sh`). 다른 곳이면 `ACT_ENV=<env.bash>`,
체크포인트만 바꾸려면 `SIM_ACT_CKPT=<pretrained_model>`.
- **직접 설치 (native)**: act_pick_server 가 `ACT_PY`·`LENS_PY` 로 서버를 자식 프로세스로 띄운다 (실물 노트북과 같음).
- **docker (ROS 가 컨테이너, venv 가 호스트)**: run.sh 가 호스트에 `tcp_serve.py --per-client` 두 개 (포트 `SIM_ACT_PORT` 5611 ·
  `SIM_LENS_PORT` 5612) 를 띄우고 컨테이너는 `act_py.sh`·`lens_py.sh` 로 붙는다 (컨테이너 `--network host` 필요). Lens-0 는 사진을 파일
  경로로 받으므로 **호스트와 ROS 컨테이너가 같은 경로로 보는 폴더**를 `sim/sim.local.env` 에 `SIM_ACT_SHARE=<폴더>` 로 적는다
  (작성자 PC: `$HOME/dockerWorkspace/act_sim_runs` — 컨테이너에 `/home/pa3/dockerWorkspace → /dockerWorkspace` 링크). run.sh 가
  시작할 때 파일 하나로 같은 폴더인지 확인한다.

시뮬레이션 래퍼가 실물 act_pick_server 와 다르게 하는 것 (근거는 파일 머리말):
1. 관절 한계 = `robot_description` URDF 한계 (joint2 하한 -2.15, joint3 -0.9425) + joint_offset. `act_runner.LIMITS` 는 실물 pa22 값
   (joint2 -2.95, joint3 -1.75) 이라 래퍼가 시작할 때 바꾼다 (`tools/act_pick` 파일은 그대로)
2. 시작·운반 자세를 URDF 기준 값 (`sim.start_pose_urdf`·`sim.carry_pose_urdf`, collect.py START_POSE) + joint_offset 으로
3. 궤적·그리퍼 대기를 시뮬레이션 시간으로 (Isaac 은 실제 시간의 약 0.68 배 — act_data 장면 `/clock` 실측. 실제 시간으로 기다리면
   앞 궤적이 아직 도는 중에 다음을 보내 Gate 가 "이전 arm 궤적 실행 중" 으로 거부)
4. Lens-0 는 계속 띄워 둔다 (탐지기와 집기가 같이 씀, 실물과 같음). 띄우기 전에 Ollama 에서 GPU 를 쓰는 모델만 내린다 (CPU 해석 모델은 그대로)
5. `act_runner.py` 는 고치지 않았다 (act_pick_server 는 `main()` 을 타지 않아 develop 의 279 줄 시작 로그 버그와 무관)

joint_offset: 시뮬레이션 관절 = URDF 영점이라 시뮬레이션 데이터로 학습한 모델이면 0 (기본). 팀 실물 모델(학습 로봇 = 팀 로봇)로
맞춰 보려면 덧씌움 파일:
```bash
cat > /tmp/act_team.yaml <<'Y'
act_pick_server:
  ros__parameters:
    joint_offset: [0.822, -0.788, -0.764, -0.072]   # papimon 12-04 실측 (학습 로봇 − URDF)
Y
SIM_ACT_PARAMS=/tmp/act_team.yaml sim/console.sh --headless --act
```

### Gate 설정 (`sim/config/safety_gate_act.yaml`)

패키지 기본값에서 `arm.check_collision` 만 false (실물 ACT 와 같은 값 — `tools/act_pick/cfg/safety_gate_nocollision.yaml`, `sim/real_act.sh`).
스트림 모드는 끔. 12-07 에 확인한 것:
- `safety_gate_stream.yaml` (스트림): act_runner `--stream` ACT 는 통과하지만 collect.py 그리퍼 궤적이 "이전 gripper 궤적 실행 중" 으로 거부
- `safety_gate_nocollision.yaml`: 그리퍼는 되지만 act_runner 연속 명령이 "이전 arm 궤적 실행 중" / 첫 점 0.156 s < 0.5 s 로 거부
- act_pick_server 는 스트림이 아니다: 매 주기 점 10 개 궤적을 토픽으로 보내고 (첫 점 ≥ 0.5 s, `timed()`), Gate 판정을 본 뒤 끝날 때까지
  기다린다 (`move_arm`). 스트림 모드면 작은 걸음 궤적이 스트림으로 분류돼 `stream.timeout` 0.5 s 뒤 Gate 가 취소한다.
  → 일반 모드 + 대기를 시뮬레이션 시간으로 (래퍼 3). 12-07 실행에서 미션 팔 명령·ACT 궤적 모두 Gate 거부 0 건 (`robot.log`)

### Lens-0 탐지 (12-08 Isaac 실측)

- 1 장 판정 `gen_s` 중앙 1.81 s (247 장), 사진 간격 포함 약 2.5 s/장 → 종류 셋을 번갈아 종류마다 약 7.6 s 에 한 번
  → `search_dwell_s` 16 (종류마다 2 장, 실물 papimon 10), `reobserve_timeout_s` 30 (10 이면 6 번 중 5 번 2/3 장에서 끊김)
- 폭 상한 `detect.max_width_m` 0.25 (실물 0.15): Isaac 발제 페트병 (길이 0.21 m) 이 옆으로 누우면 폭 0.19 m 로 재져 "wide" 로 버려졌다
- 예: `act_runs/server_*/detect/*_pet.jpg` (초록 = 받음, 빨강 = 버림 + 이유). Lens-0 는 같은 페트병에 종류 프롬프트 셋 모두 "found" 를
  내기도 한다 (물체 지도에 같은 자리 다른 종류 — 실물 papimon 의 `remove_radius_m` 0.15 와 같은 이유)
- Isaac 장면의 빨간 끝점 표시 상자가 손목 카메라에 보인다 (act_data 장면만 숨김)

### 명령 해석 (Ollama CPU, 12-08 `sim/say_bench.py` 18 문장)

| 모델 | 어디서 | 정답 | 중앙 s | 첫 적재 s | GPU |
|---|---|---|---|---|---|
| qwen3-vl:4b-instruct | GPU (12-02 기록) | 18/18 | 1.0 | — | 약 4 GB → Lens-0 와 같이 못 씀 |
| **qwen3-vl:4b-instruct** | **CPU (`SAY_NUM_GPU=0`)** | **18/18** | **7.3** (최대 10.8) | 21 | **0** |
| qwen2.5:1.5b | GPU | 13/18 | 0.35 | 3 | 1.2 GB (7.0 + 1.2 > 8.15) |
| qwen2.5:1.5b | CPU | 12/18 | 1.95 | 6.5 | 0 |

→ `--act` 는 qwen3-vl:4b-instruct 를 CPU 로 (노트북 24 코어 · RAM 30 GB, 약 3.6 GB). Isaac 이 같이 돌 때 첫 명령은 적재 포함 26 s.
1.5b 는 구역·장소를 자주 틀려 되묻는다. 실물 `sim/real_act.sh collect` 처럼 해석 없이 `/mission/collect` 를 바로 보내는 방법도 있지만
자연어 명령이 빠져 쓰지 않았다. **실물 설정·실물 미션은 그대로** (CPU 전환은 sim/say.sh 가 --act 표시 파일을 볼 때만).

### GPU (8 GB, nvidia-smi)

| 상태 | 사용량 |
|---|---|
| 바탕 (Xorg 등) | 약 0.5 GB |
| Isaac 발제 경기장 (headless) + ACT 서버 | 1.9 + 0.3~0.4 → 합계 2.8 GB |
| + Lens-0 (계속 띄움) | 4.2 GB → **합계 6.8~6.9 GB / 8.15 GB** (12-08 `--act` 준비 직후 6811·6868 MiB) |
| + Ollama 명령 해석 | CPU 라 0 |
| (12-07 방식) Ollama 4b 를 GPU 에 | 4.1~4.2 GB — Lens-0 와 같이는 11 GB 넘어 들어가지 않음 |

### 12-07 끝까지 시험 (팀 ACT 모델, joint_offset 0 — 이때는 Ollama VLM 선택·region 탐지기, Lens 는 집을 때만)

`sim/run.sh --scenario p3_round001 --no-mission --no-build --act` → `sim/say.sh -y "페트병 수거해줘"`:
VLM 해석 (8.3 s) → 스캔 → VLM 선택 → 이동 → 재관측·VLM 확인 → 정렬 (cell 오차 0.010 m) → PICK → `/act_pick`
(시작 자세 5.8 s · Lens-0 20.0 s (띄우기 14.2 s 포함) · 조준 2.4 s · 열기 3.1 s · ACT 8 주기 29.9 s · 닫기 3.0 s · 복귀 10.8 s)
→ 빈손 → `handover_done=false` → 미션 Pick 실패 → 재시도. 집기 성공은 기대하지 않음 (팀 모델은 실물 사진으로 학습).
기록: `sim/runs/<시각>/act_handover.jsonl` (단계별 시간), `act_runs/server_*/log.jsonl` (lens 상자·ACT 주기·결과), `pick_*.jpg` (Lens 입력),
`act_pick.log`·`act_bridge_*.log`, Gate 거부는 `grep reject robot.log`.

## 수집·학습·평가 (호스트에 ROS 가 없는 PC, 12-07)

ROS·Isaac 이 컨테이너 (`isaacRosDocker`, `isaac-lab-base`), ACT·Lens 환경이 호스트 (`~/act_pick_env`) 인 경우.
시뮬레이션·수집·평가는 ROS 컨테이너에서, 변환·학습은 호스트에서. 저장소 코드를 고치면 컨테이너 쪽 실행 사본도 갱신:
```bash
tar -C <저장소> -c tools/act_pick tools/analysis sim/act_data sim/act_bridge | docker exec -i isaacRosDocker tar -C /root/act_eval -xf -
```
컨테이너 준비 (한 번): `python3-scipy` (apt), 호스트·컨테이너 같은 경로 폴더 (예: 컨테이너 `/home/pa3/dockerWorkspace → /dockerWorkspace` 링크).

1. 시뮬레이션 (호스트 터미널 1). 수집은 일반 Gate, 평가 (act_runner `--stream`) 는 스트림 Gate.
   **수집을 스트림 모드로 돌리면 그리퍼 닫기가 Gate 에 거부돼 전부 실패한다.** 끌 때 Ctrl-C
   ```bash
   SIM_SAFETY_PARAMS=$PWD/tools/act_pick/cfg/safety_gate_nocollision.yaml sim/run.sh --no-mission --no-build --no-vlm --scenario act_data   # 수집
   SAFETY_STREAM=1 SIM_SAFETY_PARAMS=$PWD/tools/act_pick/cfg/safety_gate_stream.yaml sim/run.sh --no-mission --no-build --no-vlm --scenario act_data   # 평가
   ```
2. 시연 수집 (터미널 2, 컨테이너):
   ```bash
   docker exec -it isaacRosDocker bash -lc 'source /opt/ros/lyrical/setup.bash; source <워크스페이스>/install/setup.bash; export ROS_DOMAIN_ID=99 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST; cd /root/act_eval; python3 sim/act_data/collect.py --episodes 300 --classes can,pet,carton --postures standing,lying --out /home/pa3/dockerWorkspace/act_sim_data'
   ```
   결과: 성공한 에피소드 `<out>/<시각>/epNNNN_<종류>_<자세>/`, 시도별 `log.jsonl`, 끝 줄 `per condition (success / tries)`.
   바꿀 만한 인자: `--r-range`, `--lying-yaw 35`, `--distractors 0.3`, `--recover-prob 0.25`, `--tip-advance`, `--lying-down`
3. LeRobot 변환 (호스트):
   ```bash
   source ~/act_pick_env/env.bash && $ACT_PY tools/act_pick/data_tools/episodes_to_lerobot.py ~/dockerWorkspace/act_sim_data/*/ep* \
     --root ~/act_pick_data/lerobot_sim --repo-id local/recycle_sim --arm-only --zero-gripper-state --trim-idle 0.01
   ```
   실물 데이터와 섞을 때는 실물 에피소드에 `--joint-offset 0.822,-0.788,-0.764,-0.072` (팀 모델 로봇 → URDF). 시뮬레이션 데이터는 0.
4. 학습 (호스트, Isaac·Lens 끄고 — `sim/act_bridge/start_servers.sh stop`):
   ```bash
   source ~/act_pick_env/env.bash && ~/act_pick_env/act/.venv/bin/lerobot-train --dataset.repo_id=local/recycle_sim \
     --dataset.root=$HOME/act_pick_data/lerobot_sim --dataset.image_transforms.enable=true --policy.type=act --policy.chunk_size=20 \
     --policy.n_action_steps=10 --policy.push_to_hub=false --policy.device=cuda --steps=30000 --batch_size=16 --num_workers=4 \
     --save_freq=5000 --log_freq=200 --seed=1 --output_dir=$HOME/act_pick_runs/sim_v1
   ```
   체크포인트 `~/act_pick_runs/sim_v1/checkpoints/<스텝>/pretrained_model` (마지막 = `last`), 3만 스텝 ≈ 하룻밤.
   오프라인 확인: `$ACT_PY tools/act_pick/eval/act_eval_offline.py --ckpt <pretrained_model>`
5. 시뮬레이션 평가 (Lens-0 조준 + ACT, act_runner). 시뮬레이션을 평가용 (1 두 번째) 으로 띄운 뒤
   ```bash
   sim/act_bridge/start_servers.sh ~/act_pick_runs/sim_v1/checkpoints/last/pretrained_model   # 호스트: ACT·Lens 서버 (포트 5601·5602)
   docker exec -d isaacRosDocker bash -lc 'source /opt/ros/lyrical/setup.bash; export ROS_DOMAIN_ID=99 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST; cd /root/act_eval; exec python3 sim/act_data/compress_relay.py > relay.log 2>&1'   # 카메라 압축 중계 (시뮬레이션을 띄울 때마다)
   docker exec -it isaacRosDocker bash -lc 'source /opt/ros/lyrical/setup.bash; source <워크스페이스>/install/setup.bash; export ROS_DOMAIN_ID=99 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST; cd /root/act_eval; export ACT_PY=/root/act_eval/sim/act_bridge/act_py.sh LENS_PY=/root/act_eval/sim/act_bridge/lens_py.sh ACT_RUNS=/home/pa3/dockerWorkspace/act_runs; python3 sim/act_data/collect.py --episodes 30 --classes can,pet,carton --postures standing,lying --out /home/pa3/dockerWorkspace/act_eval --eval-timeout 240 --eval-cmd "python3 tools/act_pick/act_runner.py --command {task} --ckpt /x --execute --gripper-closed -0.009 --gripper-dir -1 --wait-data 20 --stream --stream-traj 1.2 --stream-period 0.2 --stream-step 0.25 --stream-min-dur 0.12 --vmax 1.6 --speed 2.5 --no-think --converge-tol 0.08 --stream-calm 0.3 --lift-z 0.05"'
   ```
   - **주의: 저장소 `tools/act_pick/act_runner.py` 는 develop 버그로 `main()` 279 줄 (`log(event="start", ...)` 가 `st`·로그 파일보다 먼저)
     에서 바로 멈춘다.** 12-07 평가는 이 한 줄을 지운 컨테이너 사본으로 했다. 저장소 수정은 따로 (이 브랜치는 act_runner 를 고치지 않음)
   - 시뮬레이션 데이터만으로 학습한 모델은 `--joint-offset` 없이 (0). 팀 실물 모델이면 `--joint-offset 0.822,-0.788,-0.764,-0.072`
   - `--ckpt /x` 는 자리 채움 (실제 체크포인트는 start_servers.sh 가 씀). 누운 물체만: `--postures lying` + eval-cmd 에 `--lying`
   - **성공 판정은 실행기의 `END DONE(holding)` 이 아니라 `success` (실제 물체가 3 cm 들림)** — 실행기는 시뮬레이션에서 빈손도 잡음으로 판정한 적 있음

결과 보는 곳: 종류·자세별 성공률 = 평가 끝 줄 `per condition` · `<out>/<시각>/log.jsonl` (`success`, `lift_dz`),
회마다 실행기 기록 = `ACT_RUNS/<시각>/log.jsonl` · `lens_view.jpg`, Gate 거부 = `docker exec isaacRosDocker grep reject /root/lv3sim/robot.log`,
서버 로그 = `sim/act_bridge/act_serve.log` · `lens_serve.log`.
반복: 수집 → 변환 → 학습 → 평가 → 실패가 많은 종류·자세를 `--classes`/`--postures` 로 더 수집 → 모든 에피소드로 재학습.

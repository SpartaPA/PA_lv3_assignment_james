# Isaac Sim 시뮬레이션

같은 장면·같은 로봇(upstream 9fbf0c1)·같은 명령으로 모두가 같은 시험을 하도록 만든 실행 도구입니다.
**시뮬레이션 성공은 실물 성공이 아닙니다.** 물리(마찰·그리퍼 접촉)와 센서(잡음 없는 깊이)가 실물과 다릅니다.

## 구성 (docker 없이, 한 PC)

```
Ollama (VLM, sim.env 의 VLM_MODEL · SAY_MODEL) ← 물체 확인 · 장면 질문 (VLM_MODEL), 명령 해석 (SAY_MODEL)
Isaac Sim 6.x (ISAAC_PYTHON)                 sim/recycle_scene.py: 발제 경기장 + 물품 + 로봇, 센서·명령 브리지(upstream sim)
  /sim/ground_truth/*                        평가용 실제 위치 (제어에는 안 씀)
ROS 2 Lyrical (LV3_WS 워크스페이스)
  recycle_bringup robot.launch.py mode:=isaac   컨트롤러 + Safety Gate + 팔 작업
  recycle_bringup navigation.launch.py          Nav2 + 발제 지도
  recycle_perception                            물체 위치·종류 + VLM 확인
  recycle_mission                               미션 (mission_master · mission.launch.py · mission.yaml)
    recycle_perception_master · recycle_control_master · recycle_mission_core   하위 Master 2개 · 공통 라이브러리
```

모두 `ROS_DOMAIN_ID=99`, `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` 로 이 PC 안에서만 통신합니다 (같은 공유기의 팀원과 섞이지 않음).
Isaac Sim 파이썬은 Lyrical rclpy 로 바로 통신합니다 (upstream README 의 Isaac Sim 실행과 같은 방식).

## 처음 한 번

설치는 저장소 README 의 "설치" 대로 (`~/lv3_ws` 에 clone · `colcon build` · `ollama pull`). 로봇 모델·드라이버·Isaac 브리지·VLA 실행기도 저장소 안에 있다.
경로가 다르면 `sim/sim.env` 를 고칩니다. 개인 값만 바꾸려면 같은 변수를 `sim/sim.local.env` 에 적습니다 (git 에 안 올라감).

| 변수 | 기본값 | 뜻 |
|---|---|---|
| `LV3_WS` | `~/lv3_ws` | 워크스페이스 (`install/setup.bash` 가 있는 곳) |
| `ISAAC_PYTHON` | `~/isaacsim6_venv/bin/python` | Isaac Sim 파이썬 (pip venv 의 python 또는 `<설치 경로>/python.sh`) |
| `VLM_MODEL` | `qwen3-vl:4b` | Ollama 모델 이름 (영상을 받는 모델). 실행할 때 `VLM_MODEL=... sim/console.sh` 로도 바꿈 |
| `SAY_MODEL` | `qwen3-vl:4b-instruct` | 자연어 명령 해석 모델 (`sim/say.py`). 비우면 `VLM_MODEL`. `SAY_MODEL=... sim/console.sh` 로도 바꿈 |
| `OLLAMA_URL` | `http://localhost:11434` | Ollama 주소 |
| `VLA_PYTHON` | `~/IsaacLab/.venv/bin/python` | VLA 시험(`sim/vla.sh`)용, torch·transformers 가 있는 파이썬 |
| `TRUTH_HZ` | `1` | 실제 위치 기록(`truth.jsonl`) 주기 [Hz, 시뮬레이션 시간]. 운반 중 물품이 빠지는 순간을 보려면 `10` (파일 10배) |

## 실행

```bash
sim/console.sh                   # Isaac 창 + 자연어 명령 창 (사람이 지시)
sim/console.sh --headless        # 창 없이
sim/console.sh --record          # rosbag 기록 (sim/runs/<시각>/bag) — :끝 으로 끝내야 저장됨
sim/run.sh --scenario p3_round001         # 사람 없이 전부 수거 → 결과 판정 (종료 코드 0 = 전부 성공)
sim/run.sh --scenario p3_round001 --gui   # 같은 것을 창으로
sim/run.sh --scenario p3_round001 --no-mission   # 띄워만 두고 직접 시험 (Ctrl-C 로 정리)
sim/console.sh                   # VLA 시험: 다른 터미널에서 sim/vla.sh (어댑터 경유, 스트림 모드 불필요)
SAFETY_STREAM=1 sim/console.sh   # 예전 직접 모드 sim/vla.sh --direct 용 (Gate 연속 스트림 모드)
TRUTH_HZ=10 sim/console.sh       # 물품 실제 위치를 10 Hz 로 기록 (운반 중 낙하 분석)
VLA_APPROACH=1 sim/console.sh    # 미션에서 VLA 접근 (아래 "미션에서 VLA 접근")
sim/console.sh --headless --act  # 미션 PICK 을 Lens-0 + ACT 로 (아래 "미션에서 ACT 집기")
sim/drop_test.sh                 # (console.sh 를 띄운 뒤 다른 터미널) 지시는 보내지 않음 — 명령 창에서 말로 지시하면
                                 #   운반 중 일부러 떨어뜨리고 감지·바닥 재탐색·다시 집기 과정과 실제 위치 출력. --no-drop: 지켜보기만
```

명령 창 예: `종이팩 수거해줘` · `구역 2 캔 치워줘` · `구역 1로 가` · `앞에 뭐가 보여?` · `멈춰` · `위험해` · `:상태` · `:로그` · `:끝`.
VLM 없이 해석만 시험: `sim/say.sh --dry-run "페트병 수거해줘"` (Ollama 만 있으면 됨).

실물 로봇에 말로 명령: `sim/say_real.sh "<문장>"` (노트북, 로봇 bringup 이 떠 있을 때). 같은 해석·확인 규칙에
ROS 만 로봇 도메인, 장소는 실물 SLAM 지도 좌표, 카메라 질문은 압축 영상. `sim/sim.local.env` 에 개인 값:
`REAL_DOMAIN_ID=<로봇 도메인>` (필수), `REAL_HOST=<로봇>.local` (Wi-Fi 탐색 보조), `REAL_FLIP=0|1` (경기장이 앞뒤 대칭이라
수거함이 지도 반대편이면 1). 이동은 Nav2, 수거는 미션이 로봇에 떠 있어야 한다.

**docker 없는 실행은 작성자 PC 의 docker 실행과 같은 단계를 그대로 옮긴 것으로, 처음부터 끝까지 돌려 본 것은 아직 없습니다.**
막히면 `sim/runs/<시각>/` 의 로그(`run.log`, `scene.log`, `robot.log` …)와 함께 알려 주세요.

### 미션에서 VLA 접근

팔 PICK 직전 (`Pick/MOVE_ARM_TO_PREGRASP`) 에 미션이 VLA 접근 창을 열게 하려면 (docs/mission_spec_v1.md §8-1):

```bash
VLA_APPROACH=1 sim/console.sh    # 1) 연습 회차도 VLA 접근 (평가 회차는 VLA_APPROACH 없이도 항상 VLA)
sim/vla.sh --serve               # 2) 다른 터미널, "준비됨" 이 뜬 뒤. 실행기(원출력만)+어댑터만 띄우고 창은 미션이 연다
# 3) 명령 창에서 지시 (예: 종이팩 수거해줘). 결과: sim/runs/<시각>/<회차>/mission.jsonl 의 "vla_approach" 줄, 같은 폴더 vla.jsonl
```

- 연습 회차에서 VLA 가 실패해도 계산 접근으로 이어 보려면 `ros2 param set /control_master vla_fallback_in_practice true`
  (개입 `vla_fallback` 으로 기록 → 자율 성공 아님). 평가 회차(`:평가`)는 대신하지 않고 사이클 실패 (`Pick/MOVE_ARM_TO_PREGRASP`).
- 평가 회차(`:평가`)는 `VLA_APPROACH` 와 상관없이 VLA 접근을 쓴다. `sim/vla.sh --serve` 가 떠 있지 않으면 회차 시작이 거부된다.
- 창이 닫히면 팔이 멈춘 것을 확인한 뒤(Gate `arm_busy`·관절 속도) 다음 팔 명령을 보낸다. timeout 이면 팔을 관측 자세로 되돌린 뒤 한 번 더.
- GPU 8 GB: vla.sh 가 Ollama 모델을 내리지만 VLM 질문(명령 해석·대상 확인) 때 다시 올라와 VLA 와 겹칠 수 있다 (시험 안 해 봄).

### 수거함을 AprilTag 로 찾기 (`--bin-tags`)

실물처럼 수거함 위치를 미리 주지 않고 손목 카메라로 수거함 뒷벽 태그(30 캔 · 31 페트 · 32 종이팩)를 읽어 찾습니다
(`bin_source: live`, `bin_tags` 노드). 둘러보기에서 못 보면 시나리오 `viewpoint` 로 가서 다시 둘러봅니다.
시뮬레이션 영상은 잡음이 없어 실물보다 멀리서 읽히므로 `tag_max_dist_m`(기본 1.5 m) 보다 먼 태그는 버립니다.

```bash
sim/run.sh --scenario p3_pa3 --bin-tags --no-vlm --gui   # pa3 실물 재현: 수거함 반대쪽을 보고 출발 → 태그 0 개 → 관측 지점
```
태그 관측 기록: `sim/runs/<시각>/bin_tags.log` (30 s 마다 "사진 · 태그 · 수거함별 위치").
시나리오 `"start_known": true` 이면 `robot_start` 를 AMCL 초기 자세로 알려 주어 시작 구역 밖에서도 출발할 수 있습니다.

### 미션에서 ACT 집기 (`--act`)

`sim/console.sh --headless --act` (또는 `sim/run.sh --act ...`): 명령 → VLM 해석 → 탐지 → VLM 선택 → 이동 → 차체 정렬
(물체 중심을 정면 joint1 앞 0.275 m 에) → PICK 을 실물 ACT 경로 (`act_handover.py` → `/act_pick`: 시작 자세 → Lens-0 조준 →
ACT → 닫기 → 운반 자세) 로 하고, 수거함·놓기는 미션 그대로. 발제 경기장 시나리오만. 기본 꺼짐 (끄면 이전과 같음).
준비물 (ACT·Lens 환경, docker 중계), Gate·GPU 설정과 근거: `sim/act_data/README.md` "미션에서 ACT 집기".

### 팔 단독 파지 시험 (`--pick-test`)

인식·이동 오차를 빼고 팔·그리퍼만 본다. 물체를 로봇 옆 파지 위치에 놓고, Isaac 의 실제 위치를 그대로 목표로 PICK 한다.
들어 올렸는지는 그리퍼 값이 아니라 물체의 실제 높이로 판정한다.

```bash
sim/run.sh --pick-test --scenario pick_pet --trials 3            # pick_can / pick_pet / pick_carton
sim/run.sh --pick-test --scenario pick_can --offsets 0,0.005,-0.005   # 손가락 닫힘 방향 오프셋별 허용 오차 측정
```

결과는 `pick_test.jsonl` (시도별 목표·실제 위치·처음 물체가 움직인 동작 단계).

끝나면 `sim/runs/<시각>_<시나리오>/` 에 결과가 남고, 마지막에 요약이 나옵니다.

```
미션 사이클 3개: 성공 2, 실패 1
  #1 can    ok      152.3s
  ...
VLM 판단 3회:
  통과: 요청 can, 답 other, 원출력 {...}
배치 판정 (실제 위치):
  can_1      → can      OK (최종 -1.49, 1.51, 0.03 / 처음 위치에서 3.21 m)
결과: 전부 성공
```

기록 도구 검사 (ROS 없이): `python3 -m pytest -q sim/tests`

종료 코드는 모든 물체가 맞는 수거함에 들어갔을 때만 0 입니다. 수정 후 회귀 확인에 그대로 쓰면 됩니다.

| 파일 | 내용 |
|---|---|
| `summary.txt` | 위 요약 |
| `run.log` | 단계·상태 전이 |
| `<run_id>/mission.jsonl` | 회차 하나 (지시 하나): 회차 시작(지시·조건·설정 지문)·사이클별 단계 시간·결과·사유·개입·회차 끝(결과) |
| `<run_id>/vlm/`, `<run_id>/vlm_log.jsonl` | VLM 에 보낸 입력 영상 (JPEG 그대로, 회차당 200 장까지)·원출력 |
| `<run_id>/say_log.jsonl`, `no_run/` | 명령 해석 기록 (sim/say.py). 회차가 정해지지 않은 해석·회차 밖 개입은 `no_run/` |
| `bag/` | `--record` 일 때 rosbag (run.sh 는 `images:=false` 라 영상 없음). 위 회차 파일들과 한 묶음으로 공유 |
| `mission.log`, `robot.log`, `perception.log` | 노드 로그 (VLM 원출력은 mission.log) |
| `scene.log` | Isaac 로그 |
| `final_objects.txt` | 끝났을 때 물체 실제 위치 |
| `truth.jsonl` | `TRUTH_HZ` 주기(기본 1 초)마다 차체 실제 위치·AMCL 추정·물품 실제 위치·차체 기울기·그리퍼 관절 (`sim/truth_log.py`). 요약의 "AMCL 위치 오차", "바닥에 닿음 (미션 상태)" 이 여기서 나온다 |

## 발제 경기장 (models/arena/ — project3_isaac_assets 원본)

| 시나리오 | 내용 |
|---|---|
| `p3_round001` | 발제 회차 round_001, 장애물 없음 (전체 공정) |
| `p3_round001_bypass` / `_blocking` | 우회 가능 / 공간3 입구를 막는 장애물 (안전 대기 시험) |
| `p3_pick_item1~3` | 팔 단독 시험: 그 바닥 물품을 위에서 집는 자세에서 시작 (누운 물품은 축 = 팔 방향) |

좌표·치수는 에셋 `tools/build_usd.py` 를 직접 읽는다 (`sim/p3_assets.py`). 에셋이 바뀌면 `python3 sim/make_map.py` 로
지도(`ros2/platform/recycle_bringup/maps/project3.*`)와 탐지 영역(`config/project3_arena.yaml`)을 다시 만든다.
새 회차: 에셋 폴더에서 `python tools/draw_round.py --seed N` → 시나리오 JSON 의 `round` 를 바꾼다.

## 시나리오 바꾸기

`sim/scenarios/<이름>.json` 을 복사해 고칩니다 (물체 위치, 수거함 위치·로봇 방향). 물체 모양·색은 `sim/objects.json`.
색을 바꾸면 `ros2/perception/recycle_perception/config/perception.yaml` 의 `sim_color_detector.color_ranges` 도 맞춥니다.

## 시뮬레이션에서만 하는 보정 (실물과 다른 점)

| 항목 | 이유 |
|---|---|
| 카메라 pitch 보정 `SIM_CAMERA_PITCH=auto` | Isaac 에서 차체 기울기가 팔 자세·장면에 따라 다르다 (연습 방 약 8.5°, 발제 경기장 약 0°). 팔 HOME 뒤 실제 자세로 재서 넣는다 |
| 차체 충돌형상 마찰 0 (`--keep-base-friction` 로 끔) | 기운 차체 앞 모서리가 바닥에 끌려 회전 시 바퀴가 미끄러진다. 보정 전 반 바퀴 회전에 오도메트리 yaw 오차 8.4°, 보정 후 284° 회전에 2.3° (측정) |
| `sim_color_detector` | 학습 모델이 없어 색으로 찾는다 (todo.md #3). **실물에서 쓰면 안 됨** |
| 물체 방향 `yaw: auto` | 손목 회전이 없어 위에서 집을 때 물체 축이 팔 방향과 맞아야 한다 (todo.md #4) |
| VLM 판단 적용 범위 | 대상 지정 수거("종이팩 수거해줘")에서는 VLM 이 아니라고 하면 집지 않고 멈춤. 전부 수거(`sim/run.sh`)는 기본 기록만, `--vlm-enforce` 로 적용 |
| 물체 침투 속도 제한·솔버 반복 (`objects.json` physics) | 20 g 물체를 조이면 접촉을 밀어내며 물체가 튕겨 나갔다 (페트 2 m). 제한 후 정상 |
| 그리퍼 관절값 | 그리퍼 최대 힘 제한 뒤로는 물체 폭이 관절값에 나온다 (예: 캔 53 mm → 손가락 간격 62 mm, 빈손 32 mm). arm_task 가 닫은 뒤·들어 올린 뒤·놓기 전에 이 값으로 빈손을 판정한다 |

## 문제 해결

- **긴 실행은 터미널·앱과 분리해서:** 실행하던 터미널(또는 Claude 앱)이 종료되면 그 프로세스 그룹의 시뮬레이션도
  같이 죽는다 (`setsid nohup` 으로도 막히지 않은 경우가 있었다). 사용자 systemd 서비스로 띄운다:
  ```bash
  systemd-run --user --collect --unit lv3-sim --working-directory=$PWD \
    bash -c 'sim/run.sh --scenario p3_round001 > sim/runs/_last.out 2>&1'
  tail -f sim/runs/_last.out          # 중단: systemctl --user stop lv3-sim
  ```

- `Isaac 장면이 준비되지 않음`: 처음 실행은 셰이더 캐시로 수 분 걸릴 수 있다. `scene.log` 확인.
- VRAM 부족: Isaac(약 2.2 GB) + VLM qwen3-vl:4b(약 4.4 GB). 8 GB 에서는 VLA 를 같이 못 올린다. `ollama stop <모델>` 로 내린다.
- 시뮬레이션이 남았을 때: `sim/run.sh` 는 띄운 프로세스 그룹을 `/tmp/lv3sim-<사용자>/*.pgids` 에 적어 두고 다음 실행 때 정리한다.
- 정리가 안 됐을 때: `sim/run.sh` 를 다시 실행하면 이전 프로세스를 먼저 정리한다.

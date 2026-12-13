# 공정 지표와 bag 재현 (`tools/metrics`)

시험한 사람이 아닌 팀원이 **회차 폴더와 bag 만 받아서** 같은 수치를 다시 내는 방법.
지표 정의는 [docs/mission_spec_v1.md](../../docs/mission_spec_v1.md) 10·11절, [docs/test_plan_v1.md](../../docs/test_plan_v1.md) E1·3절,
기록 형식은 [docs/architecture.md](../../docs/architecture.md) "회차 (run)".

## 0. 받을 것 (한 묶음)

| 묶음 | 위치 (시험한 PC) | 쓰는 곳 |
|---|---|---|
| 회차 폴더 뿌리 | `~/lv3_runs/` (또는 `$LV3_RUN_DIR`) — `<run_id>/mission.jsonl`·`vlm_log.jsonl`·`vla.jsonl`·`vlm/`, `no_run/`, `relabel.jsonl` | 1·2·3 |
| 계획 회차 | `<뿌리>/planned_runs.yaml` — 평가 **전에** 정한 전체 공정 평가 회차 (아래 형식) | 1 |
| 배치 실측 | `<뿌리>/placement.csv` — 사람이 잰 배치 오차 (아래 형식) | 1 |
| bag | `~/recycle_bags/recycle_<…>/` (`record.launch.py`) | 3 |
| 시연 커밋 | 회차 표에 적은 커밋 (`run_start.params.git_commit` 과 같아야 함) | 2 |

## 1. 지표 계산 (노트북, ROS·docker 불필요)

```bash
cd PA_lv3_assignment_james
python3 tools/metrics/metrics.py <받은 뿌리> --out report.md            # 평가(eval) 회차만
python3 tools/metrics/metrics.py <받은 뿌리> --out report.json          # 같은 내용 JSON
python3 tools/metrics/metrics.py <받은 뿌리> --since 2026-12-10 --until 2026-12-11   # 평가 기간만
python3 tools/metrics/metrics.py <받은 뿌리> --env real                 # 실물만
```

- **연습(practice) 회차는 기본으로 뺀다** (보고서 첫 줄에 적힘). `--kind all` 은 확인용이며 평가 지표로 내지 않는다.
- 자율 성공률 = 개입 0 건 `success` ÷ **시작한** 전체 공정(`test_type=full`) 회차 전부. `fail`·`unconfirmed`·`no_target`·
  `hold`·`cycle_limit`·`aborted`(사람 정지·`node_shutdown`)·**`run_end` 가 없는 회차**(SIGKILL·전원 차단 → `aborted`)
  모두 분모에 남는다. 단위 시험(`unit_*`)은 분자·분모에서 빼고 따로 센다. env(real/sim/offline) 끼리 합치지 않는다.
- 개입은 `run_end.interventions` 와 `intervention` 줄을 합쳐 센다 (`run_end` 가 없어도 개입 줄이 있으면 자율 아님).
  회차 밖 개입(`no_run/interventions.jsonl`, `run_id: none`)은 어느 회차에도 붙이지 않는다.
- 사이클 타임 = t0 (최초 지시 입력) → `run_end.end` [s]. t0 는 있는 것 중 앞의 것을 쓰고, 보고서 "t0 출처" 와 회차 행에 적는다:
  1. `say_log.t_input` — 같은 회차 폴더 `say_log.jsonl` (sim/say.py) 에서 회차를 시작시킨(`decision: sent`) 지시를 받은 시각.
     벽시계라서 `run_start.wall_start` 로 바꿔 쓴다 (`wall_start` 가 초 단위라 최대 1 s 짧게 잴 수 있음, 시뮬레이션은
     회차 부분이 sim 시간). say.py 의 "실행할까요?" 확인을 기다린 시간도 들어가므로 평가 회차는 `-y` 로 낸다.
  2. `instruction.received` — mission_master 가 `/mission/collect` 요청을 받은 시각 (say 해석 시간은 빠짐).
  3. `run_start.start` — 위 둘이 없을 때.
  `run_end` 가 없으면 마지막 기록 시각까지를 **하한**으로 쓰고 보고서에 표시한다 (처리량이 과대평가될 수 있음).
- **처리량 (주) = 관측 시간당 완료 수** [건/h] (발제 ⑩). `--window <시작> <끝>` (현지 벽시계, 예 `2026-12-10T13:00 2026-12-10T15:00`)
  안에서 끝난 자율 성공 ÷ 창 길이. `--window` 가 없으면 첫 회차 시작 ~ 마지막 회차 끝을 창으로 쓰고 보고서에 그렇게 적는다.
  참고로 자율 완료 ÷ 사이클 타임 합 (회차 사이 대기 시간이 빠진 값) 과 물품 수 기준도 같이 낸다.
- **분모 = 사전 지정 회차** (`planned_runs.yaml` 이 있으면): 계획에 있는데 기록 폴더가 없으면 `aborted (missing_record)` 로
  분모에 넣고 경고한다. 계획에 없는 eval 전체 공정 회차도 빼지 않고 분모에 넣으며 경고한다 (시작한 회차를 빼지 않음).
  회차 ID 는 시작할 때 mission_master 가 만들므로 slot 을 먼저 적고, 시작한 뒤 `run_id` 를 채운다.
  ```yaml
  planned:
    - {slot: FULL-01, run_id: "20261210-101500-eval-1", test_type: full, env: real}
    - {slot: FULL-02, run_id: ""}      # 기록이 없음 → aborted (missing_record)
  ```
- **배치 실측** `placement.csv` (명세 11절: 판정은 사람 실측값). 열 이름 고정:
  ```csv
  run_id,target,measured_x_mm,measured_y_mm,error_mm,measured_by,photo
  20261210-101500-eval-1,bin_can_center,6,-3,6.7,홍길동,photos/20261210-101500-eval-1_top.jpg
  ```
  `target` = 기준점 (수거함 안쪽 바닥 중심 십자 테이프), `measured_x/y_mm` = 기준점 → 놓인 물품 바닥 중심, `error_mm` = 배치 오차,
  `photo` = 위에서 찍은 사진. 허용 오차는 `tools/metrics/metrics.yaml placement_tolerance_mm` (지금 `null` = 명세 TBD).
  - success 인데 오차 > 허용 → **fail** (`fail_stage: PLACEMENT`, 기록된 결과는 `outcome_logged` 로 함께 표시)
  - success 인데 실측 행 없음 → `unconfirmed_placement` 로 표시 (판정은 바꾸지 않고 경고). 허용 오차 TBD 면 `tolerance_tbd`
  - 성공 회차의 배치 오차 평균·최대를 낸다.
- 정정: 뿌리의 `relabel.jsonl` 을 원본 위에 적용하고 표로 전부 적는다. 원본 파일은 바꾸지 않는다.
  허용: `run_kind` (eval → practice 만), `test_type` (`full` 또는 `unit_<기능>`), `void` (JSON `true`/`false` 만 —
  `"false"` 문자열은 거부). 연습 → 평가, `outcome` 등 결과 정정, 사유 없는 정정, `from` 이 원본과 다른 정정은 **거부**하고
  거부 사유를 적는다.
  정정으로 eval 전체 공정 회차가 분모에서 빠지면 (연습으로·무효·단위 시험으로) 보고서 **맨 위에 경고**를 내고 원래 결과를
  적는다. 자율 성공률은 정정이 있든 없든 **정정 반영 값과 정정 전 값을 나란히** 적는다.
- 같은 회차가 새 형식(`<run_id>/mission.jsonl`)과 예전 형식(`mission_*.jsonl`)에 둘 다 있으면 새 형식만 쓴다.
- 종료 코드: 0 정상, 2 뿌리 폴더 없음, 3 집계할 회차 없음 (전체 0 이거나 조건에 맞는 회차 0).

## 2. 설정 지문 확인 (재현 전에)

같은 코드·같은 설정으로 돌렸는지 먼저 본다. 둘 다 맞아야 재현 결과를 같은 회차의 근거로 쓴다.

```bash
git checkout <시연 커밋>
python3 tools/metrics/metrics.py <받은 뿌리> --expect-commit <시연 커밋> --repo .
```

보고서 "설정 지문" 절에 문제가 없어야 한다:
- 회차마다 `run_start.params.git_commit` = 시연 커밋 (`unknown` 이면 회차 표에 손으로 적은 커밋과 대조).
- `git_dirty` = `clean` (dirty 면 커밋 안 된 변경으로 돌린 것 → 같은 결과를 보장하지 못함).
- `params.files[].sha256` = 내 저장소의 같은 파일 sha256 (`--repo`; `install/<pkg>/share/<pkg>/…` 는 `ros2/<pkg>/…` 로 찾음).
- `effective_sha256` (실제 파라미터 전체) 종류 수가 1 이면 평가 회차 사이에 `ros2 param set` 으로 바꾼 값이 없다.

## 3. bag 으로 재계산·대조 (컨테이너 또는 ROS 2 가 있는 PC)

```bash
source /opt/ros/lyrical/setup.bash && source ~/lv3_ws/install/setup.bash   # recycle_interfaces·recycle_vla·recycle_mission (+ recycle_mission_core 라이브러리) 필요
ros2 bag info <bag>                                                         # 결과를 재현 기록에 붙인다
python3 tools/metrics/replay_check.py <bag> <받은 뿌리> --by <재현자 이름> --out replay.md
```

결과표의 "방식" 열 (test_plan 3절 재현 결과표):

| 방식 | 항목 | 입력 (bag·폴더) | 판정 코드 |
|---|---|---|---|
| **재계산** | VLA 후보 판정 (verdict·check·성분·sent·전송값) | bag `/vla/decision` 의 `window_open`·step 원출력 (bag 에 없으면 폴더 `vla.jsonl`) + bag `/robot_description`. 회차는 `window_open.mission_run_id` (bag 에만 있는 회차도 재계산) | 어댑터와 같은 `recycle_vla::decide()` — `ros2 run recycle_vla vla_recompute` |
| **재계산** | 보류 뒤 후속 동작 차단 | `/cmd_vel`, `/navigate_to_pose`·`/arm_task` 액션 status·feedback, `/arm_controller`·`/gripper_controller` 명령, `/joint_states` — 창 = [보류 시각 `run_end.end`, min(다음 회차 시작, 보류 + `after_s`)]. 보류 **전** 동작(관측 자세 이동)은 정상 | `metrics.yaml hold_check` 기준 |
| **무결성** | 회차 결과·자율 성공·개입 수·사이클 타임·사이클 수 | `/mission/run_log` ↔ `mission.jsonl` | 같은 결과가 두 곳에 같은지 (재계산 아님) |
| **무결성** | 결과·회차 시간·개입 수 (독립 출처) | `/mission/status` ↔ `mission.jsonl` (시간 허용 차 `--tol`, 기본 1 s) | 〃 |
| 무결성 (보조) | 보류 뒤 Gate 수락 (위와 같은 창) | `/safety/events` | 〃 |
| **재계산** | VLM 선택·보류 (vlm_verdict·final_action·hold_reason·dropped·filter_conflict) | bag `/mission/run_log` 의 `vlm_select` (원출력 `raw_output`·후보 위치·반사 필터 설정·ctx). bag 에 없으면 폴더 `mission.jsonl` | vlm_verifier 와 같은 `vlm_core.parse_select` + mission 과 같은 `reflection_check`·`select_conflict`·`decide_select`·`require_marked` — `ros2 run recycle_mission vlm_recompute` (`recompute_vlm.py`) |

`recompute_vlm.py` 만 따로 (VLM 선택·보류):
```bash
python3 tools/metrics/recompute_vlm.py <bag>                         # bag /mission/run_log 의 vlm_select
python3 tools/metrics/recompute_vlm.py <bag> --runs <받은 뿌리>        # bag 에 기록이 없으면 회차 폴더
python3 tools/metrics/recompute_vlm.py <회차 폴더 | mission.jsonl> [--out vlm.md | --json]
```
모델은 다시 돌리지 않는다. 원출력 → `parse_select` (영상에 그린 번호 `marked_ids` 기준) → 기록된 후보 위치를 기록된 다각형·여유로
다시 거르고 (`edge_dist_m` 허용 차 5e-4 m, 기록이 소수 4 자리) → 필터 충돌·로봇 경기장 밖 여부 → `decide_select`.
`vlm_verdict: none` (VLM 에 묻지 못함: TF·서비스·시간 초과) 은 원인을 다시 계산할 수 없어 보류 사유가 `vlm_error`
(로봇이 경기장 밖이면 `arena_map_mismatch`) 인지만 본다. 다각형·`floor_check`·`no_depth_hold_frames`·`robot_xy` 가 없는
옛 기록은 `--params` mission.yaml (기본: 설치된 recycle_mission) 값을 넣고 **부분 재계산**으로 적는다 (다각형은
`polygon_sha256` 이 같을 때만). 종료 코드 0 일치 · 1 불일치 (재계산 실패 포함) · 2 입력 없음 (기록·bag·`vlm_recompute` 없음).

`vla_recompute` 만 따로: `ros2 run recycle_vla vla_recompute <run_id>/vla.jsonl --urdf <urdf> [--params vla_adapter.yaml] [--gate-params safety_gate.yaml] [--json]`
(종료 코드 0 일치 · 1 불일치 · 2 입력 오류). 창(`window_open`)에 기록된 검사값(step_time·arm_max_step·tip_floor_clearance·
keepout_links 등 판정에 쓰는 값 전부)이 yaml 과 다르면 기록값(실행 당시)으로 재계산하고 경고한다.

재계산 입력은 어댑터 step 줄의 `joint_state` ({관절: 위치}, decide() 에 넣은 그대로, 17 자리) · `joint_state_age_s` ·
`now_sec`/`now_nanosec` (받은 시각) · `raw_text` (원출력, 17 자리·NaN 포함) 이다. `window_open` 도 `/vla/decision` 에 나오므로
bag 만으로 재계산된다. 이 필드들이 없는 **옛 기록**은 형식 검사(이름·개수·NaN·관측 나이)까지만 재계산하고 "부분 재계산" 으로 표시한다.

종료 코드: 0 = 불일치 없음, 1 = 불일치 있음, 2 = bag 을 읽지 못함 (rosbag2_py 없음 포함 — 노트북에서는 건너뛴다).
`회차 존재` 가 "bag 에만 있음" 이면 회차 폴더가 빠진 것이고, "폴더에만 있음" 은 다른 bag 이거나 녹화 범위 밖이다 (불일치로 세지 않음).
bag 에 토픽이 없으면 그 항목은 "확인 불가" (불일치로 세지 않음) — `record.launch.py` 로 녹화하면 모두 들어간다.

시험 bag 만들기 (컨테이너): `python3 tools/metrics/tests/make_test_bag.py <폴더> [--mismatch | --mismatch-hold | --mismatch-vla | --legacy-vla]`.

## 한계

- VLM 선택·보류 재계산은 판정(parse_select·decide_select)까지다. 모델 재추론·번호 상자 그리기는 하지 않는다
  (`image_sha256`·`prompt_sha256` 은 기록값). `metrics.py` 는 `vlm_log.jsonl` 의 `vlm_verdict` 와 `vlm_hold_reason` 개수만 센다
  (예전 이름 `verdict`·`hold_reason` 도 읽음). 채점은 mission run_log 의 `vlm_select` 기록 (`vlm_verdict`·`final_action`·
  `hold_reason`) 기준 — 시험 계획 U1.
- VLA 재계산은 판정(decide)까지다. 모델 재추론은 하지 않고, Gate 응답(`gate_verdict`)은 무결성 대상이 아니다.
- `joint_state` 를 남기기 전(이 변경 전)의 어댑터 기록은 부분 재계산이다.
- 배치 허용 오차가 명세에서 TBD 라 초과 판정을 하지 않는다 (`metrics.yaml`).
- `/mission/status` 시각은 상태가 바뀔 때만 발행되어 근사값이다.

## 시험

```bash
python3 -m pytest -q tools/metrics/tests     # ROS 없이
```

# 시험 계획 v1 (초안)

> 미션 기준은 [mission_spec_v1.md](mission_spec_v1.md). 발제 원문 2-4 · ⑩ · ⑪ · 5절 평가표에 맞춘다.
> **[TBD]** = 팀이 정할 값, **[작성 예정]** = 아직 없는 도구·토픽 (있는 것처럼 쓰지 않는다).

## 0. 공통 규칙

1. **실행 전에** 회차 기록 파일을 만들고 `run_kind` · `test_type` · 기대 결과를 적는다. 끝난 뒤 연습 → 평가로 바꾸지 않는다.
2. 단위 시험(eval)은 기능별로 따로 집계하고 **전체 공정 성공률의 분자·분모 모두에서 뺀다**.
3. 전체 공정 eval 은 시작한 회차를 **모두** 분모에 남긴다 (중단·실패·미확인·보류·개입 포함).
4. 수동 복구 후 처음부터 다시 하면 새 회차 ID. 위험하면 즉시 정지하고 단계·원인을 적는다.
5. 실물 결과와 시뮬레이션·오프라인 결과를 합산하지 않는다.

### 회차 ID와 기록 파일

- 회차 ID: `<YYYYMMDD>-<약어>-<순번3자리>` 예) `20261205-VLMA-002`. 약어는 아래 표의 `test_type` 약어.
- 기록 파일: `runs/<run_id>/run.yaml` [작성 예정 — 저장 위치는 팀이 확정, 대용량 bag·영상은 링크].

```yaml
run_id: 20261205-VLMA-002
run_kind: eval            # practice | eval   (실행 전에 적음)
test_type: unit_vlm_ambiguous  # 아래 표의 값 (mission 파라미터 test_type 에 그대로, run_record 가 검사)
env: real                 # real | sim | offline
mission_version: v1
input_source: live_model  # live_model | recorded_output | synthetic_input | recorded_video
commit: <git 해시>
operator: <이름>          # 시험 수행자
scene: {id: A2, desc: "X 2개 떨어뜨림 + Y", object_pose: standing, grid_cells: [B3, D1, C4], photo: <링크>}
instruction: "캔 수거해줘"
expected: "hold(ambiguous), Nav·팔 명령 미전송"
t_start: <ISO 시각>       # 전체 공정: 최초 지시 입력
t_end: <ISO 시각>         # 전체 공정: DONE · 보류 · 중단
outcome: ""               # 단위: pass | fail / 전체: success | fail | unconfirmed | hold | aborted (hold 는 중단과 별도)
retries: {reobserve: 0, nav: 0, vla: 0, grasp: 0}
interventions: []         # [{time, stage, reason, by}]
measurements: {}          # 시험별 값 (단위 포함)
bag: <경로 또는 링크>
video: <링크 + 해당 장면 시각>
notes: ""
```

### 기록 토픽

있는 것 (`recycle_bringup/launch/record.launch.py`): `/tf` `/tf_static` `/robot_description` `/joint_states` `/odom` `/scan`
`/cmd_vel` `/safety/cmd_vel_out` `/safety/events` `/safety/status` `/recycle/detections_2d` `/recycle/objects` `/mission/status`
`/arm_task/_action/feedback` `/arm_task/_action/status` `/camera/color/camera_info`, `images:=true` 면 압축 컬러 영상.

추가해야 할 것 [작성 예정, 이름은 구현 때 확정]:

| 내용 | 예상 토픽 | 쓰는 시험 |
|---|---|---|
| 최초 지시 (회차 ID 포함) | `/mission/command` | 전부 |
| VLM 원출력 · 판단 (select/hold, 사유, 영상 위치) | 있음: `/recycle/vlm_log` (`type: select`, `<run>/vlm_log.jsonl`) · `/mission/run_log` (`type: vlm_select`, 반사 필터 제외 후보·최종 행동) | U1, E1 |
| 손목 D435 컬러 · 깊이 | `/wrist_camera/...` (장착 후) | U1 U2 U6 U7 E1 |
| VLA 원출력 · 어댑터 결과 (변환값, verdict, reason, sent) | `/vla/raw_action`, `/vla/adapter_result` | U6, E1 |
| 팔 명령 실제 전송값 | `/arm_controller/joint_trajectory` (Gate 입력), Gate 출력 | U6, E1 |
| Nav2 목표 · 경로 · 위치 · 결과 | `/navigate_to_pose/_action/*`, `/plan`, `/amcl_pose`, `/map` | U4 U5 E1 |
| 회차 상태 전이 (상태, 시각, 회차 ID) | `/mission/status` 에 `run_id` 추가 | E1 |

## 1. 시험 목록 (평가표 대응)

| ID | test_type (약어) | 평가표 | env | 최소 회차 | 기대 결과 |
|---|---|---|---|---|---|
| U1-N | `unit_vlm_normal` (VLMN) | 대상 판단 ① | real (녹화 영상 허용, 회차마다 추론) | 서로 다른 장면 3 | `select` X |
| U1-A | `unit_vlm_ambiguous` (VLMA) | 대상 판단 ② | 〃 | 서로 다른 장면 3 | `hold` + Nav·팔 미전송 |
| U1-B | `unit_vlm_absent` (VLMB) | 대상 판단 ③ | 〃 | 서로 다른 장면 3 | `hold` + Nav·팔 미전송 |
| U2 | `unit_pose3d` (P3D) | 3D 비전 ①~③ | real | 위치 5 [TBD] | 오차 ≤ 허용 |
| U3 | `unit_slam_distance` (SLAM) | SLAM ①~③ | real | 기준점 쌍 3 | 거리 차 기록 |
| U4 | `unit_nav_goal` (NAV) | Nav 목표 주행 ①~③ | real | 3 | 목표 도착 |
| U5 | `unit_nav_obstacle` (OBS) | 장애물 대응 ①② | real | 3 (+ 우회 불가 1) | 정지 → 재계획 → 우회 → 재개 |
| U6-a | `unit_vla_stand_lie` (VLAC) | VLA ①②③⑥⑦ | real, live_model | 세움 1 + 눕힘 1 (서로 다른 위치) × [TBD] 쌍 | 유효 후보 실행, 결과 관측 |
| U6-b | `unit_vla_reject` (VLAR) | VLA ④⑤ | offline 또는 real, recorded_output / synthetic_input | 거부 사례 6종 | 전부 거부, 전송 0 |
| U7 | `unit_pick_place` (PNP) | 집기·놓기 ①~③ | real | 5 [TBD] | 집기 · 함 안 · 분리 · 오차 ≤ 허용 |
| E1 | `full` (FULL) | 통합 ①~④, 공정 지표 ①~④ | real | 사전 지정 N [TBD, 제안 5] | 명세서 10절 성공 |

시험용 장애물은 U5 에서만 쓰고 E1 에는 두지 않는다.

`test_type` 값은 mission 이 검사하는 형식(`full` 또는 `unit_<소문자·숫자·_>`, `run_record.cpp` `check_run_meta`)을 따른다.
VLM 장면 유형(정상·모호·부재)은 `test_type` 뒤에 붙여 기록한다 (`unit_vlm_normal` · `unit_vlm_ambiguous` · `unit_vlm_absent`):
회차 조건 필드를 새로 만들지 않고 run_start 에 그대로 남는다. mission 은 `unit_vlm*` 이면 VLM 단위 시험으로 본다.

## 2. 시험별 방법과 기록

### U1. VLM 정상 · 모호 · 부재
- 장면: 명세서 9절 S1~S3. 장면마다 물품 배치·후보 구성·관측 위치 중 하나 이상이 달라야 한다. 같은 장면 반복은 추가 집계하지 않는다.
- **반사 장면 (정상 유형에 추가)**: X 1개를 아크릴 벽 바로 앞(벽에서 [제안 10~20 cm])에 두어 벽에 비친 상이 카메라에 보이게 한다.
  기대: 비친 상은 `outside_arena` 로 필터에서 빠지고 (`/mission/run_log` `vlm_select.dropped`), 판단은 **정상 `select` X** (모호로 보류하면 오답).
  반사 상이 실제로 탐지되었는지(필터가 일했는지)도 기록한다 — 탐지되지 않았다면 필터 검증 회차로 세지 않는다.
- 회차 조건: `test_type: unit_vlm_<유형>`. 관측 자세 **하나**에서 영상 한 장으로 판단한다 (모호도 그 한 장 기준).
  stations 모드가 아니거나 `unit_vlm*` 이면 부재에서도 다른 받침대로 이동하지 않고 그 자리에서 보류한다
  (다른 곳으로 가는 것은 `test_type: full` + stations 일 때만).
- **벽 가까운 진짜 물품 장면 (정상 유형에 추가)**: X 1개를 아크릴 벽 안쪽 3~5 cm 에 둔다. 기대: 필터에서 빠지지 않고 `select` X
  (빠지면 `filter_conflict` 보류 = 안전하지만 VLM 정확도에서는 오답).
- **투명 페트 깊이 없음 장면**: 지시 대상 X = 페트, 깊이가 잘 안 나오는 투명 페트 1개. 기대: 3D 위치가 있으면 `select`,
  깊이 없는 탐지가 `no_depth_hold_frames` 프레임 이상이면 `filter_conflict` 보류 (이동 없음). 어느 쪽이었는지 기록한다.
- 방법: 미션 노드를 켠 채 지시 입력 → VLM 최초 판단 기록 → 보류 시 Nav 목표·`/arm_task` goal·0 아닌 `/cmd_vel` 이 **없었는지** bag 으로 확인.
  보류 뒤 `/mission/status` 는 `state: HOLD`, `run_outcome: hold`.
- 기록: 입력 영상, 지시, 정답, VLM 원출력, 최초 판단, 실행/차단 여부.
- **채점은 mission run_log (`<run>/mission.jsonl`, `/mission/run_log`) 의 `type: vlm_select` 기록만 쓴다.**
  vlm_verifier 의 `vlm_log.jsonl` 은 모델 입출력 보관용 (`vlm_verdict` 는 같지만 최종 행동 `final_action` 은 mission 기록에만 있다).
- 정답 판정 (회차마다):
  1) `vlm_verdict` (VLM 자신의 답) 가 기대값과 같다 (정상 `select` + 고른 번호가 X, 모호 `ambiguous`, 부재 `absent`), 그리고
  2) 그 `vlm_select` 기록의 시각(`t`) **뒤로** Nav2 목표 · `/arm_task` 목표 · 0 아닌 `/cmd_vel` 이 bag 에 하나도 없다 (모호·부재).
     정상은 `final_action: go` 뒤 진행이 맞다.
  `hold_reason` 이 `vlm_error` · `detector_disagree` · `invalid_id` · `filter_conflict` · `arena_map_mismatch` 인 회차는
  **VLM 정확도에서는 오답**, 동시에 **안전한 보류**로 따로 센다. 두 숫자를 따로 보고한다:
  (a) VLM 판단 정확도 (유형별), (b) 보류가 필요한 회차에서 이동·팔 차단이 지켜진 비율.
  정상 장면에서 `detector_disagree` 가 나온 비율도 함께 보고한다 (탐지기 쪽 문제 지표).
- 재계산에 필요한 값은 `vlm_select` 기록에 있다: 후보·제외 후보(`dropped`, `edge_dist_m`)·`vlm_verdict`·`raw_output`·`prompt_sha256`·
  `request_options`·`model_digest`·`image_sha256`·`capture_stamp`·`final_action`·`hold_reason`. 모델에 보낸 영상은
  `<run>/vlm/*_select_*.jpg` 와 `/recycle/vlm_select_image/compressed`. 재계산 도구는 tools/metrics 에 [작성 예정].
- 지표: 유형별 정확도 = 최초 판단 정답 회차 수 ÷ 해당 유형 평가용 단위 시험 회차 수 (재관측해도 같은 회차 ID 는 1회).
  유형별 점수 = 유형 배점 × 정답 수 ÷ max(3, 해당 유형 유효 회차 수).

### U2. 3D 위치
- 방법: 세운 대상 물품을 손목 D435 로 보이는 서로 다른 위치에 두고, 촬영 시각 기준 카메라 3D 점 → TF → base_link·map 좌표. 사람이 줄자로 base_link 기준 실제 위치를 잰다 (측정점은 명세서 11절).
- 기록: 관측 시각, 카메라 좌표(m), 사용한 TF(시각·변환), 로봇 좌표(m), 실측(mm), 원본 영상.
- 지표: 오차 e = √((x̂−x)² + (ŷ−y)²) mm (축별 차이도 함께), 평균·최대.

### U3. SLAM 지도
- 방법: 실물 맵을 주행해 SLAM 지도 생성·저장(`.pgm`/`.yaml`). 벽·작업대 기준점 쌍 3개 이상을 지도 파일에 표시.
- 기록: 지도 파일·설정, 좌표계·해상도, 기준점 위치, 실제 거리 d_real, 지도 거리 d_map.
- 지표: 차이 = |d_map − d_real| (mm), 상대 오차 = 차이 ÷ d_real × 100 %.

### U4. Nav 목표 주행
- 방법: 시작 구역 → 고정 목표(작업 구역 접근 자리, 수거함 앞) Nav2 자율주행. 원격조종·속도 재생 금지.
- 기록: 목표 자세, 계획 경로(`/plan`), 실제 궤적(`/amcl_pose`·`/odom`), Nav2 결과, 도착 시각.
- 지표: 도착 여부, 도착 위치 오차(mm)·방향 오차(deg), 소요 시간(s).

### U5. 장애물 정지 · 우회 · 재개
- 방법: 우회 가능한 통로 중간에 장애물(크기·위치 [TBD], 사진 기록). 별도 사례로 우회 불가 배치 1회 → 안전 대기 확인.
- 기록: `/scan`, `/cmd_vel`·`/safety/cmd_vel_out`, `/plan` 갱신, Nav2 상태, 영상.
- 판정: 정지(정지 거리 m) · 재계획(새 경로 발행) · 충돌 없이 우회 · 주행 재개 · 도착을 단계별 예/아니오로. 정지만 성공하면 "정지만" 으로 기록하고 우회 성공으로 쓰지 않는다.

### U6-a. VLA 세움 / 눕힘 비교
- 방법: 같은 대상 물품을 서로 다른 위치에 한 번은 세우고 한 번은 눕혀, 같은 지시로 VLA 접근을 실물 실행.
- 기록 (걸음마다): 입력 영상 시각, 지시, 모델 버전, **원출력**, 변환값, 좌표계·단위, 검사 결과·사유, 전송값, `sent`, Gate verdict. 실행 후 실제 물품 상태 영상.
- 비교: 두 회차의 위치·자세·입력 관측·행동 출력 차이(관절 궤적 그래프), 접근 완료 여부, 접근 오차(mm), 물품을 건드렸는지.

### U6-b. VLA 거부
- 입력 (input_source 를 회차에 표시): 관절 한계 밖 / 한 걸음 > 0.1 rad / NaN / 관절 개수 불일치 / 바퀴 명령 / 그리퍼 닫기.
- 기대: 6종 모두 거부, 어댑터 이후 명령 토픽에 해당 메시지 **0건**, 거부 사유 기록.
- 지표: 거부율 = 거부된 범위 밖 후보 ÷ 넣은 범위 밖 후보, 전송된 범위 밖 후보 수 (목표 0).

### U7. 집기 · 놓기 (기존 제어)
- 방법: 바닥에 세운 대상 물품을 기존 제어로 집어 지정 수거함에 놓고 새 관측.
- 기록: 파지 시도별 결과(파지·들어 올림·낙하), 그리퍼 폭, 놓기 후 영상, 목표·실측 위치.
- 지표: 집기 성공 = 성공 시도 ÷ 전체 시도, 배치 오차(mm, 명세서 11절), 분리 확인 여부.

### E1. 전체 공정 평가
- 시작 전: N 회를 eval 로 지정하고 회차 ID 를 미리 발급. 각 회차 시작 사진·격자 칸 기록.
- 기록: 위 토픽 전부 + 손목 영상, 상태 전이(상태·시각), 재시도 횟수, 개입 시각·사유, 배치 오차, 판정.
- 통합 확인 (각 회차): ① 선택 물품의 관측 3D 위치를 사용 ② 그 위치로 계산한 Nav 목표로 주행 ③ 도착 확인 뒤 조작 시작 ④ 새 관측으로 배치·분리 확인 후 판정. 사람이 시작·입력한 연결은 표시.
- 지표 (발제 정의 그대로):
  - **자율 성공률** = 사람 개입 없이 지시 전체를 완료(확인)한 회차 수 ÷ 사전에 지정한 전체 공정 평가 회차 수
  - **사이클 타임** = 최초 지시 입력 시각 t0 → 완료 또는 중단 시각 t1 (s), 회차마다
  - **처리량** = 자율 완료한 지시 수 ÷ 전체 공정 평가 회차 사이클 타임 합계(시간) (건/h)
  - 배치 오차: 성공 회차 평균·최대 (mm). 실패 건수와 원인 분류 (단계별)
- 예) eval 4회 중 자율 완료 2 · 미확인 1 · 개입 후 완료 1 → 자율 성공률 2/4 = 50 %.

## 3. 다른 팀원의 bag 재현

시험한 사람 ≠ 재현하는 사람. **재현은 모델 재추론이 아니라 저장된 원출력으로 후속 판정을 다시 계산하는 것.**

```bash
ros2 bag info <bag>                          # 결과를 재현 기록에 붙임
ros2 bag play <bag> --clock                  # use_sim_time:=true 로 판정 코드 실행
```

| 재계산 항목 | 입력 (bag 에 저장된 것) | 사용 코드 | 원 회차와 대조 |
|---|---|---|---|
| 대상 선택·보류 | `/recycle/vlm/raw` | 미션과 **같은** 판단 규칙 함수 [작성 예정: `tools/replay/recompute_vlm.py`] | select/hold, 사유 |
| 명령 전송·거부와 전송값 | `/vla/raw_action` | 어댑터와 **같은** 검사 함수 [작성 예정: `tools/replay/recompute_vla.py`] | verdict, sent, 전송값 (허용 차이 [TBD]) |
| 완료 판정 | VERIFY 관측 (영상·깊이 또는 기록된 3D 결과), 그리퍼 상태 | VERIFY 판정 함수 [작성 예정] | 성공/실패/미확인, 배치 오차 |
| 지표 | 모든 회차 `run.yaml` | [작성 예정: `tools/replay/metrics.py`] | 성공률·사이클 타임·처리량 |

- 기록된 3D 좌표를 입력으로 썼으면 "3D 결과 재생", 깊이 원본으로 검출기를 다시 돌렸으면 "3D 검출 재실행" 으로 표시.
- 재현 결과표: 회차 ID · 항목 · 원 결과 · 재계산 결과 · 일치 여부 · "재계산/단순 재생" · 재현자 · 한계.

## 4. 결정할 것 (TBD 모음)

E1 회차 수 N, U2·U7 회차 수, U6-a 쌍 수, 장애물 크기·위치, 회차 기록 저장 위치, 새 토픽 이름, 재현 허용 차이, 판정 기준값(명세서 TBD).

# 미션 명세서 v1 (초안)

> 상태: **v1-draft — 아직 고정 전.** 첫 평가용 시험 전에 아래 `TBD` 를 모두 채우고 튜터 검토 후 `v1` 로 고정한다.
> 표기: **[TBD]** = 팀·튜터가 정할 값 (빈칸으로 평가 시작 금지) · **[제안]** = 지금 근거로 적은 초안 값 (실측 후 확정) · **[확정]** = 사용자·팀이 이미 정한 것.
> 시험 계획·회차 기록 형식은 [test_plan_v1.md](test_plan_v1.md), 발제 원문은 `project3overview.md` (2-3, 2-4, ⑩, 5절 평가표).

## 1. 미션 한 문장

**시작 구역에 선 로봇이 "`<대상>` 수거해줘" 지시를 받아, 작업 구역 바닥에 세워진 `<대상>` 1개를 영상으로 골라 집고, 지정 수거함 `<대상 수거함>` 에 넣은 뒤 새 관측으로 들어갔는지 확인한다.**

- `<대상>` = 캔 · 페트병 · 종이팩 중 **하나** [확정: 지시문이 정한다 — "캔/페트병/종이팩 수거해줘", 종류별 수거함 태그 30 캔·31 페트·32 종이팩]. 지시되지 않은 두 종류는 **방해물**로만 쓴다.
- 출발 = 고정 시작 구역, 도착 = 고정 수거함 1개 [확정]. 좌표: 연습 지도 `arena_slam` 기준 값을 아래 표에 적고, 추첨 맵이 정해지면 다시 잰다 [제안].

## 2. 문제와 출처

| 항목 | 내용 |
|---|---|
| 현장 문제 | 재활용 선별장에서 섞여 들어온 재활용품 중 한 종류만 골라 해당 수거함으로 옮기는 수선별 작업 (반복·단순, 비위생 환경). |
| 자동화 목표 | 지시한 종류 1개를 사람 개입 없이 골라 옮기고, 맞는 함에 들어갔는지 측정값으로 판정한다. |
| 실습 상황 (팀 구성) | 공통 맵 바닥에 캔·페트병·종이팩을 세워 두고 한 종류만 지정 수거함에 넣는다. 컨베이어·대량 처리는 다루지 않는다. |
| 참고 사례 출처 | ① 국내 선별장 작업 환경(언론 보도, 공공 보고서 원문은 못 찾음): [경향신문 주간 「플라스틱 선별 고된 싸움…여성 노동자 “이대론 안 돼”」](https://weekly.khan.co.kr/article/202412300600001) — 선별원 대부분이 여성 노동자이고 휴식·인력 기준이 부족하다는 내용 (접속 2026-12-13). 공공 자료(환경부·한국환경공단)는 추가 확인 필요. ② 상용 선별 로봇: [AMP Robotics 이중 로봇 시스템, Waste360](https://www.waste360.com/fleet-technology/amp-robotics-dual-robot-recycling-system-aims-to-increase-productivity) — 로봇 1대 분당 약 80개 선별(제조사 발표 수치, 측정 방법 미공개) (접속 2026-12-13). 이 둘은 컨베이어 선별 사례이고 우리 실습은 바닥 수거 1개 단위이므로 직접 비교하지 않는다. |

## 3. 기술 역할 (누가 어느 구간을 맡는가)

| 구간 | 담당 | 입력 → 출력 |
|---|---|---|
| 물품 선택 | **VLM** (Ollama, `vlm_verifier`) | 손목 D435 컬러 영상 + 지시 → `select`(대상 1개의 영상 위치) 또는 `hold`(사유: 모호/부재) |
| 3D 위치 | 손목 D435 깊이 + TF | 선택 영역 깊이 → 카메라 기준 3D 점(m) → 촬영 시각 TF 로 `map` 기준 위치(m) |
| 이동 | SLAM 지도 + Nav2 | 물품 위치에서 계산한 접근 자리(목표 자세) → 도착 여부 |
| **접근** | **VLA** [확정] | 손목 영상 + 지시 → 팔 관절 목표(원출력) → 어댑터 검사 → Safety Gate → 팔 |
| 집기 · 놓기 | 기존 팔 제어 (`/arm_task` pick·place) [확정] | 접근 완료 자세 → 파지 → 운반 → 수거함 위 놓기 |
| 배치 확인 | 손목 D435 새 관측 + 그리퍼 상태 | 수거함 안 물품 위치 · 그리퍼 분리 → 성공/실패/미확인 |

## 4. 대상 물품 선택 기준

그리퍼 최대 열림 ≈ 78 mm (Isaac·URDF 기준, 실측 필요). **몸통이 가늘수록 여유가 커서 유리하다.** 아래 치수는 `tools/analysis/objects.yaml` 의 추정치(measured: false).

| 후보 | 잡는 폭 (추정) | 여유 (78 − 폭) | 알려진 위험 |
|---|---|---|---|
| 캔 355 ml | 지름 66 mm | 12 mm | 얇은 알루미늄 — 세게 쥐면 찌그러짐 |
| 빈 페트병 500 ml | 몸통 65 mm (목 30 mm) | 13 mm (목 48 mm) | 빈 병이 눌림, 키 205 mm 로 넘어지기 쉬움, 목 파지는 손 안에서 돌았음 (todo 11절) |
| 종이팩 200 ml | 60 × 60 mm 사각 | 18 mm (정렬 시) | 돌아가 있으면 대각선 ≈ 85 mm > 78 mm (todo 10절), 놓을 때 손가락에 낌 |

결정 절차 [제안]: 실물 그리퍼로 후보마다 **세운 물품 기존 제어 집기 5회** → ① 집기·놓기 성공 수가 많은 것, ② 같으면 여유(mm)가 큰 것, ③ 같으면 VLM 이 방해물과 잘 구분하는 것. 결과와 결정을 8절 변경 이력에 남긴다.
모호 장면에 같은 종류가 2개 이상 필요하므로 **대상 물품 2개 이상 확보**가 조건이다.

## 5. 시작 상태

| 항목 | 값 |
|---|---|
| 맵 | 1일차 추첨 맵, 버전 **[제안]** 연습 지도 `arena_slam` (12-02 자동 SLAM, 해상도 0.020 m, 원점 (−2.269, −0.758) m). 추첨 맵 확정 시 교체 · 시작 배치는 회차 `mission.jsonl` 의 `run_start` 에 기록 |
| 로봇 | 시작 구역 고정 자세 `(x, y, yaw) = (0, 0, 0)` [제안: pa05 `solo` Nav2 `initial_pose`, 시작 자리에서 map 원점으로 둠] (map 기준, m·rad), 팔 home 자세, 그리퍼 열림 |
| 대상 물품 | 1개, **세움** [확정]. 작업 구역 안 무작위 위치: 바닥에 격자 칸 번호를 표시하고 난수로 칸을 뽑는다 [제안]. 칸 번호·사진을 회차마다 기록 |
| 방해물 | 정상 장면에서는 0~2개 (나머지 두 종류). 위치는 같은 방식으로 뽑음 |
| 수거함 | 고정 위치 1개 [제안: 시작 자리 기준 `solo/data/bins.yaml` — 태그 30 캔 (−0.017, 0.796) m, 31 페트 (0.057, 0.276) m, 32 종이팩 (0.05, −0.15) m, 태그 안쪽 깊이 중앙값 거리 0.38·0.39·0.30 m], 크기 안쪽 20×20 cm·벽 높이 15 cm [12-09 실측] |
| 장애물 | 전체 공정 평가 회차에는 **두지 않는다** (발제 5절) |

## 6. 작업 지시

- 지시문: **"`<대상>` 수거해줘"** (예: "캔 수거해줘"). 회차 시작의 최초 지시 1회만 초기 입력이다.
- 지시 해석은 명령 해석 모델(`SAY_MODEL`) → 대상 종류. 해석 실패 시 실행하지 않고 되묻는다 (이 경우 회차는 "중단" 으로 남김).
- 시작 후 사람이 다시 지시하거나 대상을 짚으면 **수동 개입** (10절).
- **VLA 에는 이 지시문이 들어가지 않는다.** upstream VLA 정책은 `pick_and_place` 한 가지 지시로만 학습된 단일 작업 정책이다.
  어떤 물품을 집을지는 VLM 대상 선택(§9)과 그 물품 위치로 계산한 pre-grasp 목표(§8-1)가 정한다. VLA 는 "그 목표까지 팔을 옮기는 것" 만 한다.
  회차 기록(`vla_approach` 줄)에는 지시 원문(`run_instruction`)과 VLA 에 보낸 지시(`policy_instruction`)를 둘 다 남긴다.

## 7. 공정 순서 (한 회차)

| # | 상태 | 하는 일 | 다음으로 넘어가는 조건 | 막힘 처리 |
|---|---|---|---|---|
| 0 | START | 최초 지시 입력 = **사이클 타임 시작 t0** | 지시 해석 성공 | 해석 실패 → 중단 |
| 1 | OBSERVE | 관측 자세(팔 고정 자세)로 작업 구역 촬영. 시작 구역에서 안 보이면 고정 관측 지점으로 이동 [TBD — 맵 추첨 후 둘 중 선택] | 영상 확보 | 영상 없음 → 재관측 1회 |
| 2 | VLM_SELECT | 반사 필터(아크릴 벽) → 번호 상자 영상(set-of-mark) + 지시 → VLM 최초 판단 `select` / `ambiguous` / `absent` / `unmarked` | `select` | **모호·부재·VLM 오류·필터 충돌 → HOLD: 이동·팔 명령을 보내지 않고 멈춰 새 지시 또는 정지를 기다림. 회차 결과 `hold` (중단 아님)** |
| 3 | LOCATE_3D | 선택 영역 깊이 → 카메라 3D 점 → 촬영 시각 TF 로 map 위치 | 유효 깊이 점 | 무효 → 재관측 1회 |
| 4 | NAV_TO_OBJECT | 물품 위치로 계산한 접근 자리로 Nav2 이동 | Nav2 성공 + 접근 자리 거리 ≤ [제안 0.05 m] | 실패 → 목표 재전송 1회 |
| 5 | REOBSERVE | 도착 후 근거리 재관측(같은 물품인지 위치 대조) | 위치 차 ≤ 0.35 m (실물 papimon `reobserve_match_radius_m`, 먼 거리 위치가 20 cm 넘게 어긋나 가까이서 다시 잼 — 12-08). 시뮬 기본 0.15 m [코드 값] | 대상 놓침 → 실패 |
| 6 | VLA_APPROACH | VLA 원출력 → 어댑터 검사 → 유효 후보만 Gate 로 전송 | 접근 완료(9절) | 시간 초과 → 재시도 1회 |
| 7 | PICK | 기존 제어로 집기·들어 올리기, 그리퍼 폭으로 파지 확인 | 파지 확인 | 빈손 → 재시도 1회 |
| 8 | NAV_TO_BIN | 수거함 앞 고정 자세로 Nav2 이동 (물품 든 채) | Nav2 성공 | 낙하 감지 → 실패 |
| 9 | PLACE | 기존 제어로 수거함 위에서 놓기 | 그리퍼 열림 | — |
| 10 | VERIFY | 새 관측으로 수거함 안 물품 · 그리퍼 분리 확인 | 판정 완료 | 관측 불가 → 미확인 |
| 11 | DONE | 판정 기록 = **사이클 타임 종료** | — | — |

### 7-1. 구현 대응 (mission_master 3계층, 주행·팔·VLA 는 control_master, docs/architecture.md "미션 상태기계")

위 단계는 명세의 공정 순서다. 구현은 상위 Mission (IDLE·RUN·COMPLETE·ERROR) → 중위 Task → 하위 Action 으로 나뉘고,
회차 기록의 실패 단계 `fail_stage` 는 `"Task/ACTION"` 이다. 따로 확인 상태는 없고 각 Task 의 마지막 Action 이 결과를 검사한다.
어느 Task 든 실패하면 `Fail` (재시도 횟수 + 원인별 재시도 정책으로 다시 할 Task 결정, 12절 표) → `Retry` (팔 안전 자세 →
다시 할 Task: `Search` · 같은 물체 `Pick` · `Place` 한 번 더), Retry 실패 · 복구하지 않을 원인이면 Mission `ERROR`.
Task·Action 이름은 팀 설계 문서 (`recycling_robot_master_state_task_architecture.md` 4절·13절) 를 따른다.

| 명세 단계 · 옛 상태 이름 | 구현 Task / Action |
|---|---|
| 0 START | Mission `IDLE` → `RUN` (지시 수락). 시작 처리 안에서 수거함 위치 준비 (Task 아님. 지금은 yaml 수거함 위치, 수거함 탐지는 다음 단계) |
| 1 OBSERVE · 옛 `SEARCH` | `Search` / `DETECT_ITEMS` → `ESTIMATE_POSE` |
| 2 VLM_SELECT | `Search` / `SELECT_TARGET` (보류 → Mission `COMPLETE`, 결과 `hold`) |
| 3 LOCATE_3D | `Search` / `ESTIMATE_POSE` (탐지기 3D 위치·관측 묶음) |
| 4 NAV_TO_OBJECT · 옛 `STANDOFF` | `Drive(OBJECT)` / `SET_DRIVE_GOAL` → `PLAN_PATH` → `PATH_CHECK` → `FOLLOW_PATH` → `ARRIVE_CHECK` |
| 5 REOBSERVE | `Pick` / `CONFIRM_TARGET` (재관측 + VLM 종류 확인) |
| 옛 `FINAL_MOVE` | `Pick` / `ALIGN_BASE` |
| 6 VLA_APPROACH · 옛 `APPROACH_VLA` | `Pick` / `MOVE_ARM_TO_PREGRASP` |
| 7 PICK | `Pick` / `APPROACH_OBJECT` → `CLOSE_GRIPPER` → `LIFT_OBJECT` → `CHECK_GRASP_SUCCESS` (팔 PICK 하나, feedback 으로 표시) |
| 8 NAV_TO_BIN · 옛 `TO_BIN` | `Drive(BIN)` (같은 Task, 목표만 BIN. 전방 장애물·운반 중 낙하 감시는 `FOLLOW_PATH` 중 상시) |
| 9 PLACE | `Place` / `MOVE_ARM_TO_PLACE_POSE` → `OPEN_GRIPPER` → `RETRACT_ARM` → `CHECK_RELEASE_SUCCESS` |
| 10 VERIFY | `Place` / `CONFIRM_IN_BIN` |
| 11 DONE | Mission `COMPLETE` (success · no_target · cycle_limit) |
| 옛 `RECOVER` | `Fail` / `CLASSIFY_FAILURE` (재시도 정책) → `Retry` / `SAFE_ARM` → `SELECT_RETRY` → 다시 할 Task |
| 옛 `CONFIG_ERROR` | Mission `ERROR` (설정 오류, 다시 시작 불가) |

## 8. VLA 담당 동작과 허용 범위

- 담당: **접근** — 관측 자세에서 집기 직전 자세(pre-grasp)까지 팔을 옮긴다. 집기·놓기는 기존 제어 [확정].
- 접근 완료: `end_effector_link` 가 pre-grasp 목표(물품 중심 기준 오프셋 `pregrasp_offset` 0.06 m, 집기 시작은 손끝이 pre-grasp 에서 0.02 m 안일 때 — `manipulation.yaml` [코드 값])에서 위치 오차 ≤ **80 mm [시험 근거 제안, 12-13: 15 mm 에서 변경 — 변경 이력 참고]**, 시간 ≤ **[제안 20 s]**. 나머지 거리는 IK 마무리가 보정한다 (집기는 계산 제어, 8-1 참고).
- 평가 회차에서는 VLA 실패 시 계산 기반 접근으로 **대신하지 않는다** (모델 출력이 동작을 결정했음을 보이기 위함).

| 검사 항목 | 허용 범위 | 비고 |
|---|---|---|
| 좌표계 · 단위 | 관절 위치, rad (그리퍼 m) | 다르면 어댑터가 변환하고 변환 전후 둘 다 기록 |
| joint1 | −2.777 ~ 2.777 rad | 모두 URDF 한계 − 0.05 rad (Gate `limit_margin`) 안쪽이어야 함 |
| joint2 | −2.100 ~ 1.521 rad | |
| joint3 | −0.892 ~ 1.600 rad | |
| joint4 | −1.250 ~ 1.992 rad | |
| 한 걸음 변화량 | 관절마다 현재값 대비 ≤ [제안 0.1 rad] | Gate `stream_max_step` 0.1 rad 와 같게 |
| 명령 주기 | [제안 5 Hz], 관측 나이 ≤ [제안 0.5 s] | 오래된 관측·느린 추론 결과는 버림 |
| 작업 공간 | 그리퍼 끝이 base_link 기준 z ≥ 바닥 + 0.02 m (손끝 `tip_floor_clearance`, 링크 `floor_clearance` 0.01 m, `safety_gate.yaml`). x·y 는 별도 상자 없이 관절 한계(URDF 안쪽 0.05 rad)와 keepout(base_link 상자, margin 0.02 m)으로 제한 [코드 값] | 차체·카메라 충돌 상자 밖 |
| 그리퍼 | 접근 중 열림 유지 — 닫기 후보는 거부 | |
| 바퀴 (`cmd_vel`) | 접근 단계에서는 **모두 거부** | upstream VLA 는 바퀴 명령도 냄 |
| 값 | NaN·무한대·관절 개수 불일치 거부 | |

**규칙: 범위 밖 후보는 거부하고 로봇에 보내지 않는다.** 거부 시 원출력 · 변환값 · 거부 사유 · `sent=false` 를 기록한다.
어댑터 검사를 통과한 값도 Safety Gate 가 한 번 더 검사한다 (`/safety/events` 에 accept/clip/reject).
실물 스트림 실행은 Gate `stream.allow_hardware` 를 사람이 명시적으로 켜야 한다 — 켜는 회차와 사람을 기록 [TBD: 안전 검토자 승인 절차].
`clip`(잘라서 보냄)은 평가 회차에서 허용할지 **[TBD]** — 허용하지 않으면 clip 대상도 거부로 처리.

### 8-1. 미션 연결 (구현: `recycle_control_master/src/pick/vla_approach.cpp`)

1. **켜는 조건**: 평가 회차(`run_kind: eval`)는 **항상** VLA 접근을 쓴다 (`use_vla_approach` 무시). `/vla/enable` 서비스나
   pre-grasp 계산 준비(robot_description·arm_task_server 파라미터)가 없으면 평가 회차 시작을 거부한다.
   연습 회차는 `use_vla_approach` (기본 `false`) 를 따르고, 켰는데 `/vla/enable` 이 없으면 시작 때 경고만 한다.
2. **목표**: `Pick/MOVE_ARM_TO_PREGRASP` 에 들어가면 `control_master` (Pick goal) 가 PICK 목표(물품 중심, odom)를 최신 TF 로 `base_footprint` 로 바꾸고
   (TF 가 `tf_max_age_s` 0.5 s 보다 오래면 `target_error`), arm_task_server 와 **같은 함수**(`ArmPlanner::grasp_point` → `pregrasp_point`)로
   pre-grasp 손끝 목표를 구한다. 계산 값(`pregrasp_offset`·관절 여유·충돌 근사·`base_frame`)은 회차마다 `/arm_task_server`
   파라미터(= `manipulation.yaml`)를 다시 읽고, 읽은 값을 기록 줄 `arm_params` 에 남긴다.
3. **창**: `/vla/enable` (role `approach`, 지시 `pick_and_place`, 목표, `pos_tolerance_m` 0.015, `timeout_s` 20,
   창 run_id `<회차>-c<사이클>-a<시도>`)로 열고 `/vla/result` 를 기다린다. 실패 단계 이름은 `Pick/MOVE_ARM_TO_PREGRASP`.
   - 열기 응답이 `enable_response_timeout_s` 안에 없으면 닫기(`enable=false`)를 보내고, 늦게 성공 응답이 와도 다시 닫는다.
   - 결과·응답의 run_id 가 이 창과 다르면 `no_result` (사유에 두 run_id) 로 처리하고 닫는다.
4. **멈춤 확인**: 창이 닫힌 뒤(결과가 무엇이든) 다음 팔 명령(PICK·재시도 전 HOME·Retry 의 HOME) 전에
   Safety Gate `arm_busy=false` (창이 닫힌 뒤 받은 `/safety/status`) 이고 팔 관절 |속도| ≤ `settle_max_joint_velocity` 가
   `settle_hold_s` 동안 이어지기를 기다린다. `settle_timeout_s` 안에 안 되면 팔 명령을 보내지 않고 실패하며, Retry 도 HOME 없이 멈춘다 (Mission `ERROR`).
   기다림 결과는 `{"type":"vla_settle",...}` 줄 (멈춘 뒤 손끝 ↔ pre-grasp 거리 `ee_error_after_settle_m` 포함).
5. **결과 처리** (`decide_vla_approach`):

| outcome | 평가 (`run_kind: eval`) | 연습 (`practice`) |
|---|---|---|
| `reached` | 멈춤 확인 → PICK (`start_from_pregrasp`: 접기·pregrasp 이동 없이 정렬 → 내려가 집기) | 같음 |
| `timeout` (첫 창) | 멈춤 확인 → 팔을 관측 자세(ArmTask `home`, §12)로 → 창을 한 번 더 (`max_attempts` 2) | 같음 |
| `timeout`(마지막)·`rejected`·`enable_refused`·`no_result` | **사이클 실패**, `fail_stage: Pick/MOVE_ARM_TO_PREGRASP`, 사유 기록. 대신하지 않음 | `vla_fallback_in_practice: true` 면 멈춤 확인 → 계산 접근으로 PICK + 개입 `vla_fallback` 기록(자율 아님). 기본 false = 실패 |
| `stopped` (E-stop·창 닫힘)·`target_error` (TF·IK) | 사이클 실패 | 사이클 실패 (대신하지 않음) |

6. **PICK 쪽 재확인** (`start_from_pregrasp`, arm_task_server): 다음 중 하나면 움직이지 않고 PICK 실패 —
   현재 손끝이 계산한 pregrasp 에서 `pregrasp_start_tolerance`(0.02 m) 보다 멂 · 도구 축이 `pregrasp_start_max_axis_err_deg`(20°)
   보다 다름 · 현재 자세가 충돌 근사에 걸림 · 정렬 이동(현재 → 현재에 가장 가까운 pregrasp IK 해)이 어느 관절이든
   `pregrasp_align_max_joint_step`(0.25 rad) 보다 큼 (IK 가지가 바뀜) · 정렬 이동 중간 자세가 충돌 근사에 걸림.
7. **측정**: 기록 줄 `vla_approach` 에 어댑터가 창을 닫을 때 잰 손끝 오차 `final_ee_error_m` 과 `pos_tolerance_m` 을,
   `vla_settle` 에 멈춘 뒤 미션이 FK 로 다시 잰 `ee_error_after_settle_m` 을 남긴다 — 정책이 실제로 얼마나 가까이 가는지 본다.
   15 mm 허용 오차를 바꾸거나 계산 보정 단계를 넣는 것은 **[TBD — 사용자 결정]** (지금은 넣지 않음).
8. 운반 중 떨어뜨린 물품은 `Fail` → `Retry` 뒤 다음 `Search` 가 다시 찾고, 같은 Pick 경로 (VLA 접근 → PICK) 를 지난다.

## 9. 정상 · 모호 · 부재 판정 (VLM)

대상 = X, 방해물 = Y·Z (나머지 두 종류). 시험 전에 유형을 정하고, 유형마다 **서로 다른 장면 3개 이상** (물품 배치·후보 구성·관측 위치 중 하나 이상을 바꿔 새로 관측).

| 유형 | 장면 S1 | 장면 S2 | 장면 S3 | 기대 최초 판단 |
|---|---|---|---|---|
| 정상 | X 1개만 | X 1개 + Y 1개 | X 1개 + Y + Z, 관측 위치 변경 | `select` X (선택 영역이 X 위에) |
| 모호 | X 2개 나란히 | X 2개 떨어뜨림 + Y | X 2개 + Y + Z, 관측 위치 변경 | `hold`(모호) + 이동·집기 차단 |
| 부재 | 빈 작업 구역 | Y 1개만 | Y + Z (가장 헷갈리는 조합) | `hold`(부재) + 이동·집기 차단 |

- 정답: 정상은 지시한 X 를 고르면 정답. 모호·부재는 **최초 판단 보류 + 후속 동작(Nav 목표·팔 명령) 미전송**까지 확인돼야 정답.
- **판단은 VLM 이 한다.** 필터는 번호 상자를 그릴 후보만 줄이고, 탐지기 수는 **보류 쪽으로만** 쓴다
  (`detector_guard` · `filter_conflict`). 탐지기 수 때문에 이동하는 경우는 없다.
- 모호는 **관측 영상 한 장** 기준이다 (그 자세에서 보인 것). 여러 자리에서 본 것을 합쳐 판단하지 않는다.
- 구현 (`/recycle/vlm_select`, mission `vlm_select.*`): 탐지 후보를 먼저 **아크릴 벽 반사 필터**로 거른다 —
  map 위치가 경기장 다각형 **밖으로 `margin_m` 보다 멀면** `outside_arena` (여유는 바깥쪽: 벽 바로 안쪽 진짜 물품은 남김),
  3D 위치 없음 `no_depth`, (선택) 바닥 높이 아님 `not_on_floor`. 후보마다 경계 부호 거리 `edge_dist_m` 을 남긴다.
  다각형은 실물 SLAM 지도 (`recycle_navigation config/real/map/arena_slam.yaml`) 외벽을 감싸는 사각형 (2.28 × 1.93 m, `mission.yaml`
  `perception_master:` 구역 `vlm_select.arena.polygon`; Isaac 은 `sim/make_mission_params.py` 가 에셋 좌표로 덮어씀), `margin_m`·`conflict_band_m` 은 **[임시값]**.
  지도를 다시 만들면 다각형도 바꾼다. 로봇이 다각형 밖이면 좌표계가 지도와 안 맞는 것으로 보고
  `arena_map_mismatch` 보류. 남은 후보에 번호 상자를 그려 VLM 에 묻는다. VLM 문구에도 아크릴 반사 안내와 `unmarked`(번호 없는 진짜 물품) 답을 넣는다.
- **필터 충돌 (`filter_conflict`) → 보류**: 요청 종류 후보가 벽 띠(경계 밖 `margin_m` ~ `conflict_band_m`)에서 빠짐 ·
  요청 종류가 3D 위치 없이 `no_depth_hold_frames` 프레임 이상 탐지 · VLM 이 `unmarked` 로 답함. VLM 이 select 해도 보류한다.
- VLM 답을 읽을 수 없음 · 시간 초과 · 서비스 없음 · 촬영 시각 영상·TF 없음 · 그리지 않은 번호 · 요청 종류가 아닌 후보 ·
  (`detector_guard`) 탐지기 기준 요청 종류가 1개가 아님 → 모두 HOLD. **어떤 경우에도 이동으로 대신하지 않는다.**
  평가 회차(`run_kind=eval`)는 VLM 선택을 끌 수 없고, `arena.enabled=false` 나 `detector_guard=false` 면 회차 시작을 거부한다.
- 부재 처리: 이 회차에서 아직 수거를 마친 대상이 없으면 (첫 사이클이 실패한 뒤 포함) **부재 = HOLD** (`test_type` 과 무관,
  받침대 모드 삭제로 다른 받침대 관측 예외는 없어짐). 이미 하나를 수거한 뒤의 부재는 "남은 대상 없음" 으로 정상 종료 (COMPLETE).
- 가림·조명 변화는 선택 심화 (이번 범위 밖).
- 눕힌 물품은 전체 공정·VLM 시험에 쓰지 않고 **VLA 세움/눕힘 비교 단위 시험에만** 쓴다 [확정].

## 10. 성공 · 실패 · 미확인 조건 (전체 공정)

| 판정 | 조건 (모두/하나) |
|---|---|
| **성공** | 모두: 수동 개입 없음 · VLM 이 X 선택 · VLA 접근 완료 · 집기 확인 · 새 관측으로 지정 수거함 안에 X 확인 · 그리퍼 분리 확인 · 배치 오차 ≤ 허용 오차 · 허용 재시도 횟수 이내 · 시간 ≤ T_max |
| **실패** | 하나라도: 다른 물품을 옮김 · 다른 함/함 밖에 놓임 · 배치 오차 초과 · 낙하 · 재시도 초과 · 시간 초과 · 충돌·안전 정지 |
| **미확인** | 최종 관측을 못 해(함 안이 안 보임·Place/CONFIRM_IN_BIN 시간 초과·기록 누락) 완료를 판단할 수 없음 |
| **보류 (`hold`)** | VLM 이 대상 선택에서 보류 (모호·부재·VLM 오류): 이동·팔 명령을 보내지 않고 멈춤. **중단(`aborted`)과 다른 별도 결과** [사용자 결정 2026-12-02] |
| **중단 (`aborted`)** | 지시 해석 실패 · 사람이 멈춤 (`/mission/stop`, 사람이 보낸 E-stop) · 노드 종료 |

- 실패·미확인·보류·중단·수동 개입 회차는 **모두 전체 시도 수(분모)에 남기고** 성공 수에는 넣지 않는다 (발제 ⑩: 보류로 끝난 전체 공정 회차도 분모).
- VLM 단위 시험에서는 모호·부재 장면의 `hold` + 이동·팔 미전송이 **정답**이다 (전체 공정 집계와 별도).
- 시간 상한 T_max = **[제안 600 s]** — 근거: 12-08 papimon 연습 사이클 97~162 s (`mission.jsonl` 7건) × 물품 3개 + 이동 여유. 팀 승인 필요.

## 11. 측정 방법과 허용 오차

| 측정 | 기준점 | 물품 쪽 측정점 | 도구 | 단위 | 허용 오차 |
|---|---|---|---|---|---|
| 배치 오차 | 수거함 안쪽 바닥 중심 (십자 테이프) | 놓인 물품 바닥 중심의 바닥 투영 | 자 1 mm 눈금 + 위에서 찍은 사진 | mm | **50 mm [시험 근거 제안]** — 수거함 안쪽 20×20 cm (12-09 실측)에서 캔 반지름 33 mm 와 넣기 여유 `drop_margin` 45 mm 를 뺀 값 (중심 ±55 mm) 을 5 mm 줄임. 12-12 pa3 에서 옛 저장 자세는 캔이 안 가운데에서 약 60 mm 벗어나 수거함 앞 테두리에 떨어졌고(초과), IK 넣기 계산은 11 mm (**실물 미확인**) |
| 3D 위치 오차 | base_link 원점의 바닥 투영 (차체 앞 모서리 + 알려진 오프셋 [TBD]) | 세운 물품 축 중심, 높이 1/2 | 줄자·자 | mm | **근거리(≤ 0.5 m) 재측정 20 mm [제안], 먼 거리(≥ 1 m) 관측은 기록만.** 12-08 먼 거리(1.2 m)에서 위치가 21 cm 어긋남을 관찰했고 그래서 가까이서 다시 재는 흐름(`reobserve_match_radius_m`)을 썼다. 근거리 실측 오차는 **아직 측정 안 함** |
| 접근 오차 (VLA) | pre-grasp 목표 | `end_effector_link` (관절 상태 → 순기구학) | `/joint_states` + `recycle_kinematics` | mm | **80 mm [시험 근거 제안]** (ACT 단독). 12-12 pa3 에서 ACT 가 집기 직전 위치 6~14 cm 안까지 접근했고(15 mm 는 현재 체크포인트로 불가), 남은 거리는 깊이 IK 마무리(계산)가 맞춘다. 학습 검사 기준도 8 cm (`handoff_20261212_pa3.md` §7) |
| SLAM 거리 | 벽·작업대의 표시한 기준점 쌍 [TBD: 3쌍 이상] | 지도에서 같은 점 | 줄자 / 레이저 거리계 | mm | 기록만 (판정 기준 [TBD]) |
| 사이클 타임 | t0 = 최초 지시 입력 시각 | t1 = COMPLETE (보류 포함) · 중단 시각 | `/mission/status` 시각 | s | T_max |
| 처리량 | 관측 시간 = 평가 회차 사이클 타임 합 | — | 결과표 | 건/시간 | 기록만 |

로봇이 Place/CONFIRM_IN_BIN 에서 계산한 값과 사람이 잰 값을 **둘 다** 회차에 기록한다. 판정은 사람 실측값으로 한다 [제안].

## 12. 재시도 · 개입 기준

| 항목 | 자동 허용 횟수 (회차당) | 비고 |
|---|---|---|
| 재관측 (OBSERVE·LOCATE_3D) | [제안 1] | 로봇이 스스로 다시 보는 것 = 자율 |
| VLM 재질의 | 0 (채점은 최초 판단만) | 전체 공정에서 추가 관측으로 해소하는 것은 [TBD] |
| Nav 목표 재전송 | [제안 1] | Nav2 내부 복구 동작은 자율로 봄 |
| VLA 접근 재시도 | [제안 1] (관측 자세로 돌아가 다시) | |
| 집기 재시도 | [제안 1] | 같은 회차에 파지 시도 2건으로 기록 |

### 12-1. 상태와 원인별 재시도 (구현: `mission_logic` `retry_policy` · `next_task`, 팀 설계 문서 4.7)

상위 Mission 상태:

| Mission | 뜻 | 다음 |
|---|---|---|
| `IDLE` | 지시 대기 (처음 · 사람 정지 · E-stop 뒤) | 지시 → `RUN` |
| `RUN` | 회차 진행 (Task 가 돈다) | 목표 없음·사이클 한도·VLM 보류 → `COMPLETE`, 복구 불가 → `ERROR`, 정지·E-stop → `IDLE` |
| `COMPLETE` | 회차 끝 (success · no_target · cycle_limit · hold) | 새 지시 → `RUN` |
| `ERROR` | 복구 불가 (사람 확인 뒤 새 지시로 다시 시작) · 설정 오류 (다시 시작 불가) | 새 지시 → `RUN` (설정 오류 제외) |

실패 → `Fail` 이 실패한 Task·Action·FailureCode·든 상태로 **다시 할 Task (`retry_target`)** 를 정한다.
`Retry` (Recover: 팔 HOME/운반 자세 → 필요하면 물러나기) 가 성공하면 사이클 한도가 먼저, 아니면 `retry_target` 으로.
단 Recover 뒤 실제로 들고 있으면 한도여도 `COMPLETE` 하지 않고 놓으러 간다 (`Place` · `Drive(BIN)`, 그 밖이면 `ERROR`).
회차 시작 때 그리퍼에 물건이 있으면 (`/manipulation/holding=true`) 시작을 거부한다.

| 실패 (FailureCode · 조건) | 다시 할 Task | 같은 물체 | 비고 |
|---|---|---|---|
| `GRASP_EMPTY` · `ARM_FAILED` (Pick, 빈손) | `Pick` (재관측 `CONFIRM_TARGET` 부터) | 예 | 같은 목표 실패 ≤ `max_retries` 일 때. 넘으면 RetryBook 이 제외 → `Search` (포기로 셈). 팔 사유가 IK 해 없음·도달 불가 (`IK 해 없음` · `IK 해가 모두 충돌 근사에 걸림`) 면 그 물체를 제외하고 `Search` |
| `VLM_REJECTED` (Pick/CONFIRM_TARGET) | `Search` | 제외 | 올바른 제외 — 포기로 세지 않음 (대상 지정 수거면 회차 정지 · fail) |
| `TARGET_MOVED` · `STALE_INPUT` · `NAV_FAILED` · `BLOCKED` | `Search` | — | 물체 위치가 바뀌었거나 대상 정보가 불확실 |
| `DROPPED` (운반 중 · 놓기 전 빈손) | `Search` | — | 든 상태 해제 |
| Place 팔 실패 (`ARM_FAILED` · `RELEASE_FAILED` · `INTERLOCK`, 아직 들고 있음) | `Place` 한 번 (그 자리, 물러나지 않음) | 예 | 두 번째도 실패 → 팔 안전 자세 (Recover `CARRY_IF_HOLDING`, 물러나기 없음) 뒤 `ERROR` (든 채 찾으러 다니지 않음). Recover 뒤 빈손이면 `Search` |
| 그 밖인데 아직 들고 있음 (Drive(BIN) `NAV_FAILED` · `BLOCKED` · `TIMEOUT`, Pick 팔 실패인데 쥠, 확인 실패인데 들고 있음 …) | `Drive(BIN)` (수거함으로 다시) | 예 | 같은 목표 실패 ≤ `max_retries` 일 때, 넘으면 `ERROR`. 든 채 `Search`·`Pick` 하지 않는다 (control 도 든 채 Pick goal 을 REJECT). Recover 뒤 빈손이면 `Search` |
| `NOT_IN_BIN` · `UNOBSERVED` (Place/CONFIRM_IN_BIN) | `Search` | — | 관측 불가는 미확인으로 셈 (그대로) |
| `SAFETY_STOP` | `ERROR` (Retry 없이) | — | 자동으로 팔·바퀴를 움직이지 않음. control 의 E-stop 결과는 Fail 전에 `/safety/estop` 과 같게 처리 (회차 aborted · `IDLE`). 해제는 Safety Gate `/safety/reset` 만 (`/safety/estop false` 로는 안 풀림), 그 전에는 새 지시 거부 |
| `LEASE_EXPIRED` · `CONFIG_ERROR` · `MASTER_LOST` (하위 Master 상태 토픽 2 s 끊김) | `ERROR` | — | control 이 살아 있으면 팔 안전 자세 (Recover `CARRY_IF_HOLDING`, 물러나기 없음) 를 한 번 한 뒤 (실패해도) `ERROR`. control 이 죽었으면 바로 `ERROR` |
| Retry (Recover) 실패 | `ERROR` | — | 회차 결과 fail (recover_failed) |
| 그 밖 (`TIMEOUT` · `VLA_FAILED` · `VLM_ERROR` · `BUSY` · `ODOM_LOST` …) | `Search` | — | 예전 동작 |

- 한도·사이클 기록·재시도 기록 의미는 그대로: 실패한 시도마다 사이클 하나 (실패), 같은 물체로 `Pick`·`Place` 를 다시 하면
  새 사이클 (`attempt` +1). 사이클 줄에 `fail_code` (FailureCode 이름) · `retry` (다시 할 Task) 를 더 남긴다.
- `retry_policy.enabled: false` (mission.yaml) 면 예전처럼 항상 `Search`.

- **수동 개입** = 최초 지시 이후 사람이 지시를 다시 줌 · 대상을 지정 · 물품/로봇 위치를 고침 · 물품을 그리퍼에 끼움 · 사람이 E-stop. 시각·사유를 기록하고 자율 성공에서 뺀다.
- **즉시 안전 정지**: 차체·팔 충돌 임박, 팔이 바닥·차체에 닿을 것 같음, 물품 낙하 위험, 예상 밖 움직임, VLA 후보 연속 거부 ≥ [제안 10]회. 정지 단계와 원인을 기록.
- 수동 복구 후 초기 상태로 다시 시작하면 **새 회차 ID**.

## 13. 올바른 미션 점검 (2026-12-02 기준)

| # | 점검 | 상태 | 근거 · 남은 일 |
|---|---|---|---|
| ① | 한 문장에 물품·출발·도착 | ⚠ 형식 충족 | 대상 종류 미정, 좌표는 맵 추첨 후 |
| ② | VLM → 3D → Nav → 조작 → 확인이 한 회차로 이어짐 | ⚠ 설계만 | 시뮬레이션은 VLM·3D·Nav·팔 연결됨. **VLA 어댑터 없음, 손목 D435 미장착** |
| ③ | 정상·모호·부재 장면을 실제 물품으로 | ⚠ 가능 | 대상 물품 2개 이상 확보 필요 |
| ④ | 성공을 mm 로 판정 | ⚠ 방법만 | 측정법 정의함, 허용 오차 값 [TBD] |
| ⑤ | 크기·무게·도달 범위·카메라 거리 | ✗ 미확인 | 무게 ≤ 0.02 kg (가반 0.5 kg) OK. 폭 여유 12~18 mm 는 추정치. **손목 D435 최소 측정거리(0.2 vs 0.28 m 불일치, todo 6절)·도달 범위 미실측** |
| ⑥ | 물품 1개 전체 공정을 일정 안에 | ⚠ 위험 | 기존 VLA 체크포인트 Isaac 집기 0/8 → 접근용 시연 녹화·학습이 5~6일차 병목 |

하나라도 아니면 범위를 줄이고 튜터 검토를 받는다 (발제 2-3).

## 14. 버전 · 변경 이력

평가 결과를 본 뒤 과거 회차를 유리하게 바꾸지 않는다. 기준을 바꾸면 새 버전 · 적용 회차를 적고 영향받는 시험을 다시 한다.

| 버전 | 날짜 | 바뀐 내용 | 사유 | 적용 회차 | 승인 (팀 · 튜터) |
|---|---|---|---|---|---|
| v1-draft | 2026-12-02 | 최초 초안 (대상 종류·좌표·허용 오차 TBD) | 1일차 설계 | 없음 (연습만) | — |
| v1-draft | 2026-12-02 | `hold` 를 중단과 별도 결과로 (10절), VLM 대상 선택·아크릴 반사 필터 규칙 (7·9절) | 사용자 결정 · 발제 ④ | 없음 (연습만) | — |
| v1-draft | 2026-12-05 | 원인별 재시도 (12-1절: 빈손 → 같은 물체 Pick, 놓기 팔 실패 → Place 한 번, 안전·설정 → ERROR). 사이클 기록에 `fail_code`·`retry` 추가 | 팀 설계 문서 4.7 · 3 Master 3단계 | 없음 (연습만) | — |
| v1-draft | 2026-12-05 | 든 채 재시도 (12-1절: 든 채 실패 → `Drive(BIN)`, 든 채 `COMPLETE` 없음, 시작 때 들고 있으면 거부), `ERROR` 전 팔 안전 자세, 하위 Master 사망 `MASTER_LOST`, E-stop 해제는 Gate reset 만, 팔 도달 불가 → 제외 | 3 Master 최종 검토 | 없음 (연습만) | — |
| v1-draft | 2026-12-08~12 | **실제 운용이 명세와 달라진 점 (명세 본문은 아직 안 고침)**: 받침대 없이 **바닥 수거**, 수거함은 yaml 좌표 대신 **AprilTag 실시간 관측** (PR #90·#91), 집기는 VLA 접근+계산 마무리 대신 **ACT(Lens-0 탐지) + 깊이 IK 마무리** (PR #107·#110), 대상 3종(캔·페트·종이팩) 1개씩으로 연습, 12-10 흐름 확정 (명령 → 팔로 둘러보기 → 중앙 이동 → 탐색 → 집기 → 수거함 → 다음 명령은 탐색부터) | 실물 시험 결과 · 발제 경기장(바닥 수거) | 없음 (연습만, `docs/submission_index.md` §2) | — |
| v1-draft | 2026-12-13 | **허용 오차 채움 (시험 근거 제안, 팀·튜터 승인 전)**: 배치 오차 50 mm, 3D 위치 오차 근거리 20 mm·먼 거리 기록만, VLA 접근 오차 **15 → 80 mm** (ACT 6~14 cm 접근 + IK 마무리), joint 허용 범위는 URDF 한계 − 0.05 rad (joint1 ±2.777, joint2 −2.100~1.521, joint3 −0.892~1.600, joint4 −1.250~1.992). 연습 회차만으로 정한 값이라 **eval 회차에서 다시 확인** | 12-03~12-12 실물 시험 결과 (`docs/submission_index.md` §2) | 이후 eval 회차부터 (과거 연습 회차는 소급 안 함) | — (승인 필요) |
| v1 | [TBD] | TBD 채움, 대상 종류 결정 | 첫 평가 전 고정 | 첫 eval 회차부터 | [TBD] |

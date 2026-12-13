# 제출 자료 색인과 현황 (2026-12-13 기준)

발제 2-6절·6절의 제출 목록에 맞춰, 어떤 파일이 어느 항목의 근거인지와 현재 상태를 적은 문서입니다.
**없는 시험은 "미수행" 으로 적었습니다.** 시험·재시도 기록은 개인별이 아니라 **팀이 함께 한 것**이라 이 문서에 한 번만 쓰고,
`contributions.md` 는 여기 회차를 링크합니다.

## 0. 먼저 알아둘 것

| 항목 | 현재 |
|---|---|
| 제출 브랜치 | develop → main 병합 완료 (PR #159, #161). 12-13 마지막 병합 시점의 main = `e988ae7` |
| 열린 PR | #137·#140 (papimon), #151·#155·#157 (solo·lv3) — `gh pr list --state open` 으로 재확인. 마감 전에 병합 또는 닫기 결정 필요 |
| 시연 커밋 번호 | **코드 기준 `e988ae7`** (`e73f08a` 와 `ros2/ sim/ tools/ learning/ solo/` diff 없음, 그 뒤는 문서만). 이 문서를 고친 커밋은 문서 변경이라 코드 기준 번호는 그대로. 영상·로그·bag 에는 이 번호를 남김 |
| 평가(eval) 회차 | 12-12 까지 **전부 연습(practice)** — 평가 지표(성공률·사이클 타임·처리량)로 집계할 수 없음 |
| 로봇 | papimon(PC pa27), pa3, pa05 — 로봇마다 PC·도메인이 다르다 (12-12 인계 문서 3절) |

날짜·시간별 전체 흐름: [team_timeline.md](team_timeline.md) (노션 일지·회의록·PR 병합 시각 기준).

## 1. 제출 목록 ↔ 근거 파일

| 발제 제출 자료 | 근거 파일 | 상태 |
|---|---|---|
| 팀 후보 도면·선정 도면, 경기장 사진 | `models/arena/README.md`, `docs/img/` | 도면: 12-02 자동 SLAM 지도 `models/arena/maps/auto_slam-20261202-211815`, 구성·벽판 수량은 `models/arena/README.md` ([자동 SLAM](https://app.notion.com/p/ff6f69e3560782baa68981105ffa9df4)). 시작 사진은 노션에 없음 |
| 미션 명세서·변경 이력 | `docs/mission_spec_v1.md` (끝의 변경 이력) | v1-draft. 허용 오차·시작 좌표 등 TBD 남음 (§4) |
| 회차별 시작 배치 | 회차 폴더 `~/lv3_runs/<회차>/` | 시작 배치는 회차 `mission.jsonl` 의 `run_start` 에 기록 (사진 없음) |
| 시스템 구조도·공정 상태도 | `docs/architecture.md`, `docs/mission_spec_v1.md` 7·7-1절 | 있음. Lens 공유·ACT 상주 반영은 §3 참고 |
| 좌표계·지도·설정 파일 | `ros2/platform/recycle_bringup/config/`, `ros2/control/recycle_navigation/config/`, `docs/navigation_notes.md` | 있음. 3° 기울어진 지도 교체 남음 (12-09) |
| 실행 코드·README | `README.md`, `docs/team_guide.md`, `docs/real_robot_test.md`, `docs/handoff_20261212_pa3.md` | README 의 실물 현황 문구 갱신 필요 (§5) |
| 대상 판단 단위 시험표 (정상·모호·부재) | `docs/test_plan_v1.md` | 모델 비교 결과(사진 3장·5케이스·10회, 정상 select·부재 hold)는 팀 노션 "VLA model 결정"([노션](https://app.notion.com/p/fdbf69e356078340b087014aec40c70a)) 에 있음 — 한지훈 gemma 4 e4b: GPU·thinking 켬 10/10, 6.4 s / 김상화 qwen3.5:4b: GPU·thinking 켬 10/10, 8.2 s. **모호 장면(후보 2개 이상) 시험 결과 없음**, 실물 회차 기록 아님 (12-08 연습 회차는 VLM 대상 선택이 꺼져 있었음). 구현은 있음: pa05 `solo/` 가 부재·모호 보류와 `mission.jsonl` 기록 (`solo/README.md` "지시·VLM 보류·회차 기록"), pa3 `HOLD_AMBIG`. 정상·모호·부재 장면별 회차 기록은 **[작성 예정]** |
| 3D 위치 측정 | — | 노션에 오차 측정 기록 없음 ([팀 노션](https://app.notion.com/p/c8bf69e356078337821781f7993d7c0d)). 1.2 m 에서 21 cm 차이를 관찰했으나(12-08) 실측 대비 값 아님. 실측값 **[팀 제공 대기]** |
| SLAM 실측 비교 | [노션 자동 SLAM](https://app.notion.com/p/ff6f69e3560782baa68981105ffa9df4) · [준비](https://app.notion.com/p/1ebf69e35607823d8c0d81511d4a6b62) · [Nav2 자율주행](https://app.notion.com/p/58bf69e3560783bbbdcd81c3cfb39a47) · `ros2/control/recycle_navigation/config/real/map/arena_slam.yaml` (해상도 0.020 m) | 팀 확인: 실제 오차 최대 1 cm, 현재 사용 지도와 동일. 기준점 쌍별 실측값·측정 위치 **[팀 제공 대기]** |
| 목표 주행·장애물 대응 | `tools/nav_test`, `docs/nav2_commands.md` | 러너·도구는 있음. 정지→우회→재개 **실물 단위 시험 결과 없음** |
| VLA 실행·거부 로그 | `docs/vla_interface.md`, `/safety/events`, ACT 서버 `log.jsonl` | 로그 구조는 있음. 세움/눕힘 비교 회차 정리 **없음** (§2 눕힘 성공 0) |
| 전체 공정 결과표 | §2 | 연습 회차만. 평가 회차 **없음** |
| bag·재생 방법·재현 결과표 | `tools/metrics/README.md`, Pi `~/bags/`, 회차별 bag | **다른 팀원의 재계산 결과 없음** |
| 개인 기여 | `contributions.md` | 팀원별 섹션 작성됨. 코드 리뷰는 구두로 하고 확인 후 병합 (GitHub 리뷰 기록은 거의 없음), 구두 리뷰 일시는 회의일(12-01~12-04, 12-07~12-10) |

## 2. 팀 공동 시험·재시도 기록 (실물, 모두 연습)

| 날짜 | 로봇·환경 | 한 일 | 결과 | 원본 |
|---|---|---|---|---|
| 12-03 | Pi (Waffle Pi + OMX) | 회전·직진 보정, 실측 | 정지 ICP 잡음 0.2~3 mm, 보정값 반영 | `docs/real_robot_report_20261203.md`, PR #22 #27 #28 |
| 12-04 | 실기 (act_pick) | Lens-0 + ACT 종이팩·페트 집기 | 종이팩 3/4 집기, 페트(옆 위치) 실패 | `tools/act_pick/README.md` §1 |
| 12-08 | papimon, 3종 1개씩 | 전체 공정 연습 39회 | success 1 · fail 9 · no_target 2 · aborted 27. 종이팩 투입 1회 완료, 캔 집기 성공 | `docs/real_robot_report_20261208.md` §6 |
| 12-08 | 같은 날 팀 다른 집계 (로그 폴더 `~/lv3_logs`) | 13회 | 실패 7 · 대상 못 찾음 4 · 중단 2 (집기 단계 도달 0) | 개인 일지. **집계 기준이 달라 12-08 보고서 39회와 합산하지 않음** |
| 12-09 | papimon, 물체 6개 + 타 팀 로봇 | 전체 공정 연습 | 캔 집기 1회 성공(12:21), 수거함 투입 실패 | `docs/real_robot_report_20261209.md` |
| 12-09 | 실물 주행 시험 10회 | 라이다 자기 부품·Wi-Fi 지연·Pi CPU 원인 수정 | 원인별 수정 (브랜치 `sim/pa3-bin-tags`, `feat/pa3-pi-load`, PR 없음) | 개인 일지 |
| 12-10 | 실물 + 시뮬 58회 | Pi 부하로 heartbeat 끊김 → Gate 가 복구 자세 거부 확인 | 수정 후 단위 시험 55개 통과 | 개인 일지, PR #121~#126 |
| 12-11 | papimon | 주행·AMCL·관측·집기 수정 후 시험 | 항목별 ✅/🔧 는 `docs/work_summary_20261211.md`. 같은 날 회차 192506 에서 집기 직전 재판정 4회 포기 | `docs/work_summary_20261211.md`, `docs/debug_guide_papimon.md` |
| 12-12 | pa3 | "캔 버려줘" 전체 | 14:51 캔 1개 집기 성공 → can 수거함 앞 운반. **넣기는 수거함 앞에서 떨어짐** | `docs/handoff_20261212_pa3.md` §5·6 |
| 12-08 | pa05 (`solo/`, 개인 미션) | 바닥 수거 연습 | 원인만 기록 (성공·실패 횟수 **없음**): 장애물이 많아 AMCL 이 틀린 자리를 고름(맞는 자리 42 %, 37 cm 틀린 자리 51 %), 후진 주행이 안쪽 벽에 닿음, 상자 사이에 끼어 목표마다 60 초 대기 → 위치 보정·전진 선호·탈출 동작 추가 | `solo/README.md` (12-08 표기 부분), PR #136 |
| 12-12 | pa3, ACT 데이터 수집 | 무인 수집 | `DONE(placed)` 12개 (캔 7·페트 4·종이팩 1, 전부 세움). **누운 물체 성공 0** | `docs/handoff_20261212_pa3.md` §8 |

### 재시도·실패 원인 (팀 전체, 로봇 공통)

| 증상 | 원인 | 조치 | 확인 |
|---|---|---|---|
| 물체 앞 "전방 장애물" 정지, 직진 중 벽 접촉 | 직선 접근이 벽에 걸림 / 회전은 장애물 확인 없음 | Nav2 경로, 몸통 크기 하나로 검사 | 12-08 됨, 12-09 부분 |
| 재확인 0/2 | 먼 거리 위치 오차 21 cm > 인정 반경 15 cm | 인정 반경 0.35 m | 12-08 됨 |
| 라이다-지도 일치 99%→79% | 주행 뒤 AMCL 어긋남 | AMCL 갱신 조건, `amcl_refine` | 12-11 bag 재생 81~93%→95~99%, 실물 시험 전 |
| 수거함 앞 48 cm 에서 3분 속도 0 | **원인 미확인** | 재발 때 Nav2 녹화 | 미확인 |
| 우유팩 앞에서 안 보임 | **원인 미확인** (위치 일치 98 %) | — | 미확인 |
| 넣을 때 수거함 앞에서 떨어짐 | `drop_near` 자세가 캔을 로봇 앞 0.19 m 에 떨어뜨림 | IK 로 넣기 자세 계산 (`drop_ik`) | **실물 미확인** |
| ACT 가 캔 쪽으로 접근 못 함 | 정면 위주 학습 | pa3 데이터 추가 수집·이어 학습 | 미확인 (발제 VLA 항목 위험) |
| 누운 물체 집기 실패 | 손가락이 물체를 가려 높이 2 cm 로 잘못 재짐(실제 약 6 cm) — 추정 | `--dry` 로 인식부터 확인 | 미확정 |
| 팔 모터 `There is no status packet!` | 배터리 전압 의심 | 충전 후 실행 | 12-08·12-11 재발 |

## 3. 구조 문서 갱신이 필요한 곳 (`docs/architecture.md`)
- Lens-0 서버 하나를 탐지(Search)와 집기가 **공유** (PR #111), ACT 서버 **상주** — 노드 표에 `act_pick_server`(노트북) 추가 필요.
- 로봇별 구성이 다르다: papimon = `mission_*` 3 Master + ACT, pa3·pa05 = `solo/` 미션 (Pi 는 드라이버만, Nav2 는 노트북 컨테이너).

## 4. mission_spec_v1.md 에서 아직 TBD 인 것 (팀 결정 필요)
대상 물품 종류 확정, 시작·수거함 좌표(수거함은 AprilTag 실시간 관측으로 대체 중), 배치 허용 오차, 재시도 한도(`success_allowed_retries`),
VLA 접근 허용 오차(15 mm 유지 / 30~50 mm), 관절 허용 범위, 3D 위치 허용 오차(제안 20 mm), 참고 사례 출처 2건.

## 5. 남은 일 요약
1. develop → main 병합, 시연 커밋 번호 기록
2. 열린 PR 정리
3. §4 TBD 결정 후 명세 v1 고정 (변경 이력에 날짜·적용 회차 기록)
4. 가능하면 평가 회차 몇 개와 bag 재현(다른 팀원 재계산) 1건
5. README 의 "실물 로봇은 미시험", "받침대" 문구 갱신
6. 각 팀원 `contributions.md` 섹션 작성, 링크 접근 확인

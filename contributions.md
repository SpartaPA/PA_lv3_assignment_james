# 개인 기여 기록 (contributions.md)

## 작성 방법

- 팀원마다 아래 틀을 하나씩 복사해 채운다. **링크로 근거를 연결**한다 (Issue·PR·리뷰 댓글·회차 ID·영상·bag).
- 단순 작업 목록이 아니라 "본인이 구현했다 / 직접 시험했다 / 남의 코드를 검토했다 / 설명할 수 있다" 를 보여 줄 근거를 적는다.
- 같은 Issue 의 구현자와 검토자는 다른 사람이어야 한다. 작업이 끝나면 역할을 바꿔 전원이 구현과 리뷰를 해 본다.
- 회차 ID 는 [docs/test_plan_v1.md](docs/test_plan_v1.md) 형식 (`<YYYYMMDD>-<약어>-<순번>`). 연습(practice)·평가(eval)를 꼭 표시한다.
- 비밀번호·API 키·토큰·불필요한 개인정보는 적지 않는다.
- 마감 전에 모든 링크가 평가자에게 열리는지 확인한다.

---

## 공동 수행 (팀 전체)

이 프로젝트의 **실험·재시도·시험·문서는 팀 전원이 함께 했다.** 팀원 (역할은 팀 노션 "역할 분담" 기준, GitHub 계정):

| 이름 | GitHub | 역할 (팀 노션) |
|---|---|---|
| 권형중 (팀장) | JuneKunst | 실물 구현·테스트, Git 저장소 |
| 이창엽 | developlcy-oss | 노드·코드 구성, 시뮬레이션 |
| 한지훈 | polarnight1212 | VLM·VLA 구성 |
| 김상화 | SangHwaKim09 | 실물 구현·테스트, 마스코트 |
| 공통 | — | 소프트웨어 제어, 하드웨어 제어 |

- 이름과 GitHub 계정의 대응은 팀 노션 팀원 소개 DB 의 "GitHub 주소" 칸이 비어 있어 팀 확인으로 정했다.
- 시험 회차·실패 분석·재시도 기록은 팀 공동 기록이라 [docs/submission_index.md](docs/submission_index.md) §2 에 한 번만 쓰고, 아래 각 섹션은 그 회차를 가리킨다.
- 아래 PR 표의 작성자는 GitHub 기록 그대로다 (평가자가 PR 작성자를 확인하므로 다른 계정으로 바꿔 적지 않는다). 같은 PR 의 코드 검토·실물 시험·원인 분석은 함께 했다.
- **코드 리뷰는 팀이 구두로 했다.** 병합된 PR 은 작성자가 아닌 팀원이 구두로 코드를 검토하고 동작을 확인한 뒤 병합했다. GitHub 의 리뷰·댓글 기록은 일부(#59·#60 승인, #47·#74~#79 댓글)뿐이라, 아래 "다른 팀원 PR 리뷰" 표에는 GitHub 에 남은 것만 링크하고 나머지는 이 문장으로 갈음한다. 구두 리뷰의 일시·참여자·지적 내용은 **[작성 예정 — 작성자 확인 후 기입]**.
- 열린 PR (#137·#140·#151·#155·#157) 은 아직 병합·리뷰 전이다.

---

## 팀원: 권형중 (GitHub: JuneKunst)

> 아래 PR 은 모두 `gh pr list --author JuneKunst` 로 확인한 머지 완료 건. 미머지: [#137](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/137) (팔 둘러보기 속도 1.0 rad/s, 열림).

### 1. 담당 Issue
이 저장소에는 GitHub Issue 가 없다 (`gh issue list` 0건). 작업 단위는 PR 이고, 아래 영역이 담당이다.
| 영역 | 역할 | 상태 |
|---|---|---|
| 실물 주행 보정 (회전·직진·odom) + Nav2 실물 주행 | 구현·실측 | 완료 (#22 #26 #27 #32) |
| 로봇 하드웨어 설정 (Dynamixel 기준, bringup, URDF, 부저) | 구현 | 완료 |
| ACT 집기 데이터·학습·미션 연결 (papimon) | 구현·시험 | 집기 성공, 수거함 투입은 1회 (12-08) |
| papimon 실물 시험·기록 | 시험·기록 | 12-08·12-09 보고서 |

### 2. 본인이 작성한 PR (구현)
| PR | 바꾼 것 (코드 위치) | 동작 확인 방법과 결과 |
|---|---|---|
| [#15](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/15) | 팀 손목 D435 URDF 적용, 로봇 패키지 저장소 내재화 | 빌드 확인 (PR 본문) |
| [#21](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/21) | 휴식 자세에서 바로 기동 (startup_recover 끔, 관절·그리퍼 한계 확장) | 실물 기동 확인 (PR 본문) |
| [#22](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/22) | 제자리 회전 보정 (LiDAR ICP 기준 IMU 자이로·회전 중심 실측) `tools/measure/` | `docs/rotation_calibration.md`, 12-03 보고서 |
| [#26](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/26) | Nav2 실물 주행: Wi-Fi 중계, 자동 위치 찾기, RViz 경로·MPPI 표시 (`recycle_navigation`) | `docs/navigation_notes.md`, `docs/nav2_commands.md` |
| [#27](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/27) | 직진 보정 (엔코더 거리·휨·정지 거리 실측, odom 배율) `docs/linear_calibration.md` | 12-03 보고서 (정지 ICP 잡음 0.2~3 mm) |
| [#32](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/32) | 주행 가속 빈손 1.5·운반 0.5, odom 맞춤 보정 | 12-03 보고서 |
| [#36](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/36) | 그리퍼 링크 상태 노드 C++ 이식 | PR 본문 |
| [#37](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/37) | 예전 launch 정리 — 로봇 진입점을 `recycle_bringup` 하나로 | PR 본문 |
| [#42](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/42) | turtlebot3 패키지 정리: bringup 합치기, `recycle_description`·`recycle_hardware` 이름 변경 | PR 본문 |
| [#46](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/46) | Dynamixel 설정 비교·통일 도구 (팀원 로봇 4대) | `docs/dxl_standard.md` |
| [#48](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/48) | `tools/dxl` 후속: U2D2 없이 한 번에 읽기 (`opencr_dump.sh`) | `docs/dxl_standard.md` |
| [#49](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/49) | 모터 설정 팀 기준표 + setup 한 번에 맞추기 + 빌드 때 확인 | `docs/dxl_standard.md` |
| [#52](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/52) | ACT 학습 계획, 영점 변환, 정지 구간 자르기 | `tools/act_pick` |
| [#55](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/55) | Safety Gate 스트림 여러 점 궤적 + 실물 스트림·팔 모터 프로파일 launch 인자 | Gate 단위 시험 (PR 본문) |
| [#56](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/56) | papimon 실행 옵션, 끊김 없는 스트림 접근, 실물 자동 시연기 | PR 본문 |
| [#57](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/57) | ACT 학습 데이터 장면 + 자동 시연 수집기 (Isaac) | PR 본문 |
| [#63](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/63) | ACT 접근 + IK 마무리 하이브리드, 실물 자동 시연기 확장 | PR 본문 |
| [#64](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/64) | ACT 수집기에 눕힌 물체·정책 평가 모드, 시뮬 카메라 압축 중계 (#66 같은 제목으로 다시 올림) | PR 본문 |
| [#65](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/65) | LeRobot 변환: 도착 후 유지 프레임·state 잡음·복제 (#67 다시 올림) | PR 본문 |
| [#68](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/68) | Release 빌드 링크 실패 수정 (`drive_server` 에 `tf2_geometry_msgs`) | 빌드 확인 |
| [#69](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/69) | 액션 결과를 OpenCR 부저로 (`/recycle/buzzer`), #70 부저 차례로 울리기 | 실물 확인 |
| [#71](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/71) | 물체 지도 (ObjectMap): map 좌표로 기억·확정·지움, 종류별 등록 부저 | 단위 시험 (PR 본문) |
| [#72](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/72) | 12-07 PR 정리와 실물 시험 명령어, #81 pa22 집기 시리즈 병합 기록 | `docs/` |
| [#73](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/73) | papimon 실물 미션을 ACT 집기로 + 지연·흐름 감시 | 12-07~08 실물 |
| [#82](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/82) | Foxglove 브리지 launch 옵션 + 공용 레이아웃 | `docs/foxglove.md` |
| [#85](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/85) | 집고 떠나면 그 자리 물체 지도 점을 종류 상관없이 지움 | 단위 시험 |
| [#86](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/86) | bag 에 하드웨어 상태값(배터리 전압 등) 기록 | bag 확인 |
| [#87](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/87) | 탐색 빠르게 (각도마다 6 s, 재관측 대기 10 s 등) | 12-08 §4 둘러보기 시간 |
| [#88](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/88) | ACT 모델(real_v5)을 설정 파일로 선택 | PR 본문 |
| [#91](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/91) | 수거함 위치를 AprilTag 실시간 관측으로 (#90 다시 올림) | 12-09 보고서 (태그 3개 확인) |
| [#92](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/92) | `scan_items` 가 뜨자마자 죽던 것 (rclpy `Node.clients` 이름 충돌) | 실물 기동 |
| [#93](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/93) | 미션 시작 전 준비 확인 + Cyclone 고정 피어 탐색 한도, #99 피어 주소 5 s 재탐색 | 실물 연결 확인 |
| [#94](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/94) | 물체 앞 odom 직선이 다른 바닥 물체를 비켜 감 | PR 본문 |
| [#96](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/96) | 집기 흐름 단순화 (재관측 건너뜀, 그리퍼 0.012) | 12-08 보고서 |
| [#98](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/98) | 물체로 갈 때 바닥 보는 팔 자세 + 이동 중 탐지로 목표 고침 | 12-08 보고서 |
| [#100](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/100) | ALIGN_BASE 가 집을 물체를 전방 장애물로 보지 않게 | 12-08 보고서 §5 |
| [#101](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/101) | 수거함 자리의 탐지는 물체로 안 본다 | 12-08 보고서 §5 |
| [#102](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/102) | 수거함에 넣은 뒤 다음 기억 대상 쪽으로 팔을 돌려 다시 봄 | PR 본문 |
| [#106](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/106) | papimon 탐색 각도·팔 자세 최적화, 3종 탐지, 집기 전 재관측 | 12-08 보고서 |
| [#109](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/109) | 컬러 압축 영상 JPEG 품질 60 고정 | 12-08 §4 (46 KB/프레임, 15.6 fps, 손실 0 %) |
| [#110](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/110) | 로봇별 설정으로 팀 집기 코드(#107)를 미션에 연결 | 12-08 §4 (`DONE(holding)` 종이팩·캔) |
| [#111](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/111) | 한 번 질문으로 모든 물체 찾고 상자별 분류, Lens 공유 | 12-08 §4 (36.5 s → 8.9 s) |
| [#112](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/112) | 물체 접근에 Nav2, 실측 footprint, 회전 복구 제거, 후진 때 뒤쪽 라이다 확인 | 12-08 §5 |
| [#113](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/113) | perception 설정 응답 유실 시 3 s 뒤 재요청 | 12-08 §5 |
| [#114](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/114) | 12-08 실물 시험에 쓴 미션·속도 설정 (config) | 12-08 보고서 |
| [#115](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/115) | 벽 검사 통일, 주행 멈춤 수정, 수거함 먼저 관측 | 12-09 보고서 |
| [#117](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/117) | real_v7c 자동 사용 + env_3d 카메라 pitch 보정 | PR 본문 |
| [#118](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/118) | papimon 실물 미션 변경을 ACT 시뮬레이션에 반영, #119 Safety Gate 시험 프로필 | 시뮬레이션 |
| [#120](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/120) | papimon 벽·라이다 inflation 5 cm 로 조정 | 12-09 보고서 (계산 3/3 성공) |

### 3. 직접 시험한 회차
실험·재시도는 **팀이 함께 한 것**이라 전체 표는 [docs/submission_index.md](docs/submission_index.md) §2 에 있고, 여기는 본인이 직접 수행·분석한 회차만 적는다. 모든 회차가 **연습(practice)** 이라 평가 지표에 넣지 않는다. 원본은 pa27 `~/lv3_runs/<회차>/` (`mission.jsonl`, `run.yaml`), 영상·bag 링크는 아직 연결 전 → **[작성 예정]**.
| 회차 ID | run_kind | test_type | env | 실행 전 기대 결과 | 실제 결과 | 영상 · bag 링크 |
|---|---|---|---|---|---|---|
| 20261208-212453-practice-1 | practice | 전체 공정 (대상 1개) | real | 대상 1개 수거함 투입 | success, 222 s, 1 사이클 | [작성 예정] |
| 20261208-143915 ~ 20261208-214831 (39회, 목록은 [12-08 보고서](docs/real_robot_report_20261208.md) §6) | practice | 전체 공정 | real | 3종 수거 | success 1 · fail 9 · no_target 2 · aborted 27 | [작성 예정] |
| 20261209 (12:21 캔 집기 등) | practice | 전체 공정 | real | 물체 6개 수거 | 캔 집기 1회 성공, 수거함 투입 미성공 | [작성 예정] |
| 20261211 papimon (회차 192506 등) | practice | 전체 공정 | real | 3종 수거 | 주행·AMCL·관측 수정 후 시험. 집기 직전 재판정(`wrong_class`)으로 같은 회차에서 4번 포기 → `--trust-lens` 적용. 항목별 상태는 [work_summary_20261211](docs/work_summary_20261211.md) | [작성 예정] |
| 20261203 보정 회차 | practice | 회전·직진 보정 (`tools/measure`) | real | 보정값 산출 | [12-03 보고서](docs/real_robot_report_20261203.md) | Pi `~/lv3_runs/` |

### 4. 다른 팀원 PR 리뷰
| PR (작성자) | 검토한 코드와 변경 목적 | 남긴 의견 또는 직접 검증 결과 | 반영 확인 |
|---|---|---|---|
| [#59](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/59) (developlcy-oss) | Mission/Perception/Control 3 master 분리 | 승인. "변경량이 방대해 실물로 돌려봐야 한다" → 이후 12-08 실물 시험으로 확인 | [작성 예정] 리뷰 댓글 링크 |
| [#60](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/60) (developlcy-oss) | 패키지를 역할별 묶음 폴더로 이동 | 승인, 실물 테스트 예고 | [작성 예정] |
| [#47](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/47#issuecomment-7403307751) (polarnight1212) | Lens-0 + ACT 자연어 집기 | 댓글만 (내용 없음) — 약함 | |
| [#74~#79](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/79#issuecomment-7471268612) (polarnight1212) | pa22 집기 시리즈 | #77 `act_server.py` 중복 제거(diff 0), #78 `pick.sh` 동시 실행 차단, #79 README 팀 운영 규칙 — 직접 수정 push | #80 에서 develop 반영 |

GitHub 승인 (#59·#60) 외에, 병합된 PR 은 팀원이 **구두로 리뷰·확인한 뒤 병합**했다 (상단 "공동 수행"). 일시·참여자·지적 내용 **[작성 예정]**.

### 5. bag 재현 (다른 팀원 기록)
**[작성 예정]** — 아직 다른 팀원의 bag 을 재생해 재계산한 기록이 없다. 도구는 `tools/metrics` ([#11](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/11)), `recompute_vlm.py` 가 있다. 팀원 bag 하나를 받아 해야 함.

### 6. 시스템 설명 근거
- 담당 기능: papimon 실물 미션의 **주행(Nav2)·ACT 집기 연결·수거함 관측**
- 받는 입력: `/recycle/detections_2d`·`/recycle/objects` (물체 map 좌표, m), `/scan`, `/odom`, 수거함 AprilTag (`bin_source: live`), 손목 D435 컬러·깊이
- 내보내는 출력: Nav2 목표 (map, m·rad) → `/cmd_vel` (Safety Gate 경유), 팔 관절 궤적 (Gate 경유), `/recycle/buzzer`
- 실제 회차 하나로 설명: `20261208-212453-practice-1` — 둘러보기 → 후보 등록 (ObjectMap #71) → 대상 선택 → Nav2 로 물체 앞 (#112) → 정렬 → ACT 집기 + 깊이 IK 마무리 (#110) → 수거함 주행 → 놓기 → 다음 대상 없음으로 종료 (222 s, 1 사이클). **[작성 예정] 단계별 시각·토픽 값은 `mission.jsonl` 을 열어 채울 것** (이 저장소에 원본이 없어 지금 쓰지 않음)
- 한계: 수거함에 넣는 단계는 12-09 에도 안정적이지 않았다. 수거함 앞 48 cm 에서 3분간 속도 0 (원인 미확인), 우유팩 앞에서 안 보임 (원인 미확인). 3D 위치는 1.2 m 에서 21 cm 차이를 봤으나 실측 대비 오차는 측정하지 않았다.

---

## 팀원: 김상화 (GitHub: SangHwaKim09)

> 역할 (팀 노션): 실물 구현·테스트, 마스코트. 담당 로봇 pa05, `solo/` 미션. 실험·재시도는 팀 공동 기록 (상단 "공동 수행").

### 1. 담당 Issue
저장소에 GitHub Issue 가 없다. 담당 영역으로 대신한다.
| 영역 | 역할 | 상태 |
|---|---|---|
| SLAM 지도·Nav2 자율주행 (arena 맵, 실행 방법) | 구현·문서 | 완료 ([#18](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/18), [#23](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/23), [#25](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/25)) |
| pa05 실물 미션 (수동 집기, 전체 스캔, 팔 둘러보기, 바닥 물품 피하기) | 구현·시험 | 완료 ([#62](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/62)) |
| 수거함 둘레 넣기 (`bin_path_method: around`) | 구현 | 완료 ([#95](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/95)) |
| `solo/` 개인 미션 (스캔·Lens 판단·Nav2·맞춤·ACT 집기·넣기) | 구현·시험 | 진행 ([#136](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/136), [#139](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/139), [#143](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/143), [#144](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/144), [#145](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/145), [#147](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/147), [#148](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/148)) |
| 스캔 시간 단축·Foxglove·실행 스크립트 | 구현 | 완료 ([#135](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/135), [#138](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/138)), 열림 ([#151](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/151), [#155](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/155)) |

### 2. 본인이 작성한 PR (구현)
| PR | 바꾼 것 | 동작 확인 |
|---|---|---|
| [#18](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/18) | SLAM 으로 만든 자율주행용 arena 지도 | `config/.../arena` 지도 |
| [#23](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/23), [#25](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/25) | Nav2 기반 자율주행 part, 실행 방법 정리 | `docs/nav2_commands.md` |
| [#62](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/62) | pa05 수동 집기 연습, 전체 스캔, 팔 둘러보기 탐색, 바닥 물품 피하기 | 실물 pa05 (PR 본문) |
| [#95](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/95) | 수거함 둘레 여러 자리 시도 + joint1 을 수거함 쪽으로 돌려 넣기 | 12-08 보고서 §5 (바깥쪽 자리 제외 등과 연결) |
| [#135](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/135), [#138](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/138) | 실물 전체 스캔 시간 단축, Foxglove 실행 스크립트, 둘러보기 팔 속도 0.9 rad/s, 팀원 노트북 체크리스트 | `docs/foxglove.md` |
| [#136](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/136), [#139](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/139) | pa05 개인 수거 미션을 `solo/` 에 추가, pa05 URDF·넣기 자리·Nav2 inflation | `solo/README.md` |
| [#143](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/143), [#144](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/144) | 수거함 지도·스캔 30°·재스캔 방향·집기 직전 종류 재확인, 누운 물체 파지 범위·`stop` 자동 닫기 | `solo/README.md` |
| [#145](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/145), [#147](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/147), [#148](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/148) | ACT 집기 실패 뒤처리(종류 바로잡기·이유별 재시도), 누운 물체 측정 보완·종이팩 당기기 제외, 넣은 뒤 갇히면 떼고 출발·수거함 좌표 고정 | `solo/README.md` |
| [#151](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/151), [#155](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/155) (열림) | pa05 solo 수정 합침, `stop` 끝에 FastDDS 공유메모리 정리 | 병합 전 |

### 3. 직접 시험한 회차
팀 전체 표는 [docs/submission_index.md](docs/submission_index.md) §2. 모두 연습(practice).
| 회차 ID | run_kind | test_type | env | 실행 전 기대 결과 | 실제 결과 | 영상 · bag 링크 |
|---|---|---|---|---|---|---|
| 20261208 pa05 연습 | practice | 전체 공정 (`solo/`) | real | 바닥 물체 수거 | 횟수 기록 없음. 원인: 장애물이 많아 AMCL 이 틀린 자리 선택 (맞는 자리 42 %, 틀린 자리 51 %), 후진이 벽에 닿음, 상자 사이 60 초 대기 → 위치 보정·전진 선호·탈출 동작 추가 (`solo/README.md`) | [작성 예정] |
| `solo/data/runs/<회차 ID>/` | practice | VLM 보류·회차 기록 (부재·모호) | real | 보류 시 이동·팔 미전송 | 구현됨, **시험 결과 기록 없음** | [작성 예정] |

### 4. 다른 팀원 PR 리뷰
GitHub 에 남은 리뷰·댓글 기록은 없다 (`reviewed-by`·`commenter` 검색 0건). 병합된 PR 은 팀원이 **구두로 리뷰·확인한 뒤 병합**했다 (상단 "공동 수행"). 일시·참여자·지적 내용 **[작성 예정]**

### 5. bag 재현 (다른 팀원 기록)
**[작성 예정]** — 다른 팀원 bag 을 재생해 재계산한 기록 없음.

### 6. 시스템 설명 근거
- 담당 기능: pa05 `solo/` 미션 (스캔 → 대상 판단 → 주행 → 맞춤 → 집기 → 넣기)와 Nav2·지도
- 받는 입력: `/scan`, `/amcl_pose`, 손목 D435 컬러·깊이, Lens-0 탐지 `/recycle/objects`, 수거함 AprilTag
- 내보내는 출력: Nav2 목표 (map, m·rad), `/cmd_vel`, 팔 관절 궤적, `/solo/object` (물체 위치·긴 축·높이, base_footprint 기준)
- 회차 하나로 설명: **[작성 예정]** — `solo/data/runs/<회차 ID>/mission.jsonl` (`run_start` → `vlm_select` → `vlm_verdict` → `cycle` → `run_end`) 을 열어 단계별 값을 채울 것. 단계 흐름 자체는 `solo/README.md` 에 있다 (스캔 → item 앞 0.38 m 로 Nav2 → 맞춤 → ACT 집기 → 수거함 넣기, 같은 자리 2 번 실패하면 건너뜀)
- 한계: 12-08 이후 성공·실패 횟수를 모은 표가 없다. 누운 물체는 측정 보완 중 (#144 #147), 수거함 투입의 안정성은 실물 확인 부족.

---

## 팀원: 이창엽 (GitHub: developlcy-oss)

> 역할 (팀 노션): 노드·코드 구성, 시뮬레이션. 담당 로봇 pa3, 안전·미션·VLM/VLA 어댑터·시험 도구. 실험·재시도는 팀 공동 기록 (상단 "공동 수행").

### 1. 담당 Issue
저장소에 GitHub Issue 가 없다. 담당 영역으로 대신한다.
| 영역 | 역할 | 상태 |
|---|---|---|
| 프로젝트 초기 코드·Isaac 시뮬 ([#1](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/1), [#3](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/3), [#4](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/4), [#20](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/20), [#103](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/103), [#104](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/104), [#108](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/108)) | 구현 | 완료 |
| Safety Gate (충돌·heartbeat·속도 상한) ([#7](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/7), [#33](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/33), [#38](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/38), [#123](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/123)) | 구현 | 완료 |
| 미션 구조 (3계층 FSM, 3 Master, 패키지 묶음) ([#54](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/54), [#59](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/59), [#60](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/60), [#61](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/61)) | 구현 | 완료 |
| VLM 대상 선택·보류, VLA 어댑터·접근 ([#9](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/9), [#12](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/12), [#14](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/14), [#29](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/29), [#31](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/31), [#41](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/41), [#43](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/43), [#44](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/44), [#45](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/45)) | 구현 | 완료 |
| 회차 기록·지표·bag 재현·Nav 장애물 시험 도구 ([#8](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/8), [#10](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/10), [#11](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/11), [#35](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/35), [#40](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/40)) | 구현 | 도구 완료, 평가 회차 미수행 |
| 문서 (발제·명세·시험 계획·todo) ([#5](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/5), [#6](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/6), [#16](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/16), [#17](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/17), [#28](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/28), [#34](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/34)) | 문서 | 완료 |
| 12-10 미션 흐름 수정 ([#121](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/121), [#122](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/122), [#124](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/124), [#125](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/125), [#126](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/126), [#127](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/127), [#128](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/128), [#129](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/129), [#130](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/130), [#131](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/131), [#132](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/132), [#134](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/134)) | 구현 | 병합 |
| pa3 실물 통합·ACT 수집 ([#141](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/141), [#142](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/142), [#146](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/146), [#149](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/149), [#150](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/150), [#152](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/152), [#153](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/153), [#154](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/154)) | 구현·시험 | 진행, 열림 ([#157](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/157)) |

### 2. 본인이 작성한 PR (구현)
| PR | 바꾼 것 | 동작 확인 |
|---|---|---|
| [#1](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/1), [#3](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/3), [#4](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/4) | ROS 2 패키지·Isaac 시뮬·팀 공유 문서, 떨어뜨림 감지·바닥 다시 집기, 명령 해석 모델 분리 | Isaac 시뮬 (PR 본문) |
| [#7](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/7), [#33](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/33), [#38](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/38), [#123](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/123) | Safety Gate: 바닥·keepout 충돌(손가락 두 단 윤곽), 손목 D435·브라켓 충돌, 평가 회차 heartbeat 필수, 팔 속도 상한 1.2 | Gate 단위 시험 |
| [#8](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/8), [#11](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/11), [#31](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/31), [#40](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/40) | 회차 기록(run_id·결과·개입·설정 지문), 지표·bag 재현 도구, VLM 판정 재계산 | `tools/metrics/tests` |
| [#10](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/10), [#35](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/35) | Nav 장애물 단위 시험(정지→재계획→우회·재개) 러너·판정, 실물 SLAM 지도 기본화 | `tools/nav_test` 단위 시험, **실물 결과 없음** |
| [#9](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/9), [#14](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/14), [#29](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/29), [#41](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/41), [#43](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/43), [#44](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/44), [#45](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/45) | VLA 어댑터(접근 판정·거부 기록·Gate 경유), 미션 연결, 입출력 규격, 압축 영상 | 어댑터 단위 시험, Isaac (PR 본문) |
| [#12](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/12), [#50](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/50), [#105](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/105), [#124](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/124) | VLM 대상 선택·보류(정상·모호·부재), 아크릴 반사 필터, 노드 종료 버그, 누운 페트 분류 프롬프트 | 12-08 §5, PR 본문 |
| [#54](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/54), [#59](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/59), [#60](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/60) | 미션 3계층 FSM, 3 Master 분리·안전 R1~R11, 패키지 묶음 폴더 | 모의 시험(잡음·빈손), 단위 시험 46개 |
| [#28](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/28), [#30](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/30), [#83](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/83) | 12-03 실측(손목 D435·그리퍼·물품·LiDAR·바퀴), 빈손 판정, 수거함 태그 실측 | `docs/real_robot_report_20261203.md` |
| [#53](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/53), [#61](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/61) | 바닥 영역 탐지(후보 0개 해결), 실물 한 줄 실행 `pi_all`·`laptop_all` | 실물 (PR 본문) |
| [#103](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/103), [#104](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/104), [#108](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/108) | Isaac 발제 경기장 정리, 시뮬 VLM→미션→ACT 집기 | 시뮬레이션 전용 |
| [#121](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/121), [#122](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/122), [#125](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/125), [#126](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/126), [#127](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/127), [#128](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/128) | D435 리셋, 정밀 이동·그리퍼 속도, 탐지 사진 저장, 회전 버그, 누운 물체 중심, ALIGN 후진 | 12-10 단위 시험 55개, 시뮬 58회 |
| [#129](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/129), [#130](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/130), [#131](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/131), [#132](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/132), [#134](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/134) | 중앙 관측 자리, 물체 지도 Nav2 장애물, 경기장 밖 탐지 제외, 재시도 근처 다시 보기, 한 방향 스캔 | PR 본문 |
| [#141](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/141), [#142](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/142), [#146](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/146), [#149](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/149), [#150](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/150), [#152](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/152), [#153](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/153), [#154](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/154) | pa3 실물 통합·무인 ACT 수집, 넣기 IK, OpenCR 연속 실패만 ERROR, 재스캔·맞춤, 누운 투명 페트 | 12-12 pa3 (아래) |

### 3. 직접 시험한 회차
팀 전체 표는 [docs/submission_index.md](docs/submission_index.md) §2. 모두 연습(practice).
| 회차 ID | run_kind | test_type | env | 실행 전 기대 결과 | 실제 결과 | 영상 · bag 링크 |
|---|---|---|---|---|---|---|
| 20261208 (`~/lv3_logs`) | practice | 전체 공정 | real | 3종 수거 | 13회: 실패 7·대상 못 찾음 4·중단 2, 집기 단계 도달 0 (개인 집계, 12-08 보고서 39회와 기준 다름) | [작성 예정] |
| 20261209 (실물 주행 10회) | practice | 주행·준비 | real | 출발·주행 지속 | 원인 수정: 라이다 자기 부품, Wi-Fi 지연, Pi CPU (브랜치 `sim/pa3-bin-tags`·`feat/pa3-pi-load`, PR 없음) | [작성 예정] |
| 20261210 | practice | 준비·주행 | real | 시작 | Pi 부하 10.9 → heartbeat 끊김 → Gate 가 복구 자세 거부 | [작성 예정] |
| 20261212-14:51 (pa3) | practice | 전체 (지시 "캔 버려줘") | real | 캔 수거 | 캔 집기 성공 → can 수거함 앞 운반, 넣기는 앞에서 떨어짐 (IK 수정, 실물 미확인) | [작성 예정] |
| 20261212 (pa3 수집) | practice | ACT 데이터 수집 | real | 학습 데이터 | `DONE(placed)` 12개 (캔 7·페트 4·종이팩 1, 전부 세움), 누운 물체 성공 0 | [작성 예정] |

### 4. 다른 팀원 PR 리뷰
GitHub 에 남은 리뷰·댓글 기록은 없다 (`reviewed-by`·`commenter` 검색 0건). 병합된 PR 은 팀원이 **구두로 리뷰·확인한 뒤 병합**했다 (상단 "공동 수행"). 일시·참여자·지적 내용 **[작성 예정]**
12-04 팀 코드 리뷰(검증 2·안전 2·반론 1명으로 나눠 문제 13건 정리, PR #51 로 반영)는 팀 공동 활동이다 (개인 일지 기록, 링크 없음).

### 5. bag 재현 (다른 팀원 기록)
**[작성 예정]** — 도구(`tools/metrics/replay_check.py`, `recompute_vlm.py`)는 있으나 다른 팀원 bag 을 재생해 대조한 기록 없음.

### 6. 시스템 설명 근거
- 담당 기능: Safety Gate, 미션 3 Master, VLM 대상 선택·보류, VLA 어댑터, 회차 기록·지표
- 받는 입력: 지시 문장(`/mission/collect`), `/recycle/objects`·`/recycle/detections_2d`, 손목 카메라 영상, `/joint_states`
- 내보내는 출력: `/cmd_vel`·팔 궤적 (**Gate 를 거쳐서만**), `/safety/events` (accept/clip/reject/stop), `<run_id>/mission.jsonl`, `vlm_log.jsonl`
- 회차 하나로 설명: 12-12 14:51 pa3 회차 — Lens-0 가 스캔 사진에서 캔 판단 → Nav2 로 대상 앞 → 깊이 맞춤(목표와 1~6 mm) → ACT 접근 + IK 마무리 → 닫기·들기 → 수거함 앞까지 운반 (`docs/handoff_20261212_pa3.md` §2·5). **[작성 예정] 단계별 시각·토픽 값은 `~/lv3_logs/console/*_solo_cmd.log` 와 `tools/act_pick/act_runs/server_*/log.jsonl` 에서 채울 것**
- 한계: 평가(eval) 회차·3D 위치 오차·SLAM 실측 비교·VLM 모호/부재 시험·장애물 우회 실물 시험 미수행. 누운 물체 성공 0, 넣기 IK 는 실물 미확인.

---

## 팀원: 한지훈 (GitHub: polarnight1212)

> 역할 (팀 노션): VLM·VLA 구성. 담당 로봇 pa22, ACT 집기(`tools/act_pick`, `tools/act_pick_pa22`). 실험·재시도는 팀 공동 기록 (상단 "공동 수행").

### 1. 담당 Issue
저장소에 GitHub Issue 가 없다. 담당 영역으로 대신한다.
| 영역 | 역할 | 상태 |
|---|---|---|
| Lens-0 + ACT 자연어 집기 실행기 ([#47](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/47)) | 구현·시험 | 완료 |
| pa22 집기 시리즈: 바닥 보호·Lens 서버·실행 기록·ACT 서버·실행 스크립트 ([#74](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/74), [#75](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/75), [#76](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/76), [#77](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/77), [#78](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/78), [#79](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/79)) | 구현·문서 | 완료 |
| 깊이 3D IK 마무리·자동 세움/누움 ([#107](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/107)), real_v7c 9D ([#116](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/116)), Lens CUDA Graph ([#133](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/133)) | 구현 | 완료 |

### 2. 본인이 작성한 PR (구현)
| PR | 바꾼 것 | 동작 확인 |
|---|---|---|
| [#47](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/47) | Lens-0 + ACT 자연어 집기 실행기와 우리 로봇용 설정 | 12-04 실기 (`tools/act_pick/README.md` §1) |
| [#74](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/74), [#75](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/75), [#76](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/76), [#77](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/77), [#78](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/78), [#79](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/79) | pa22 집기 1/6~6/6: 바닥 보호·그리퍼 보정·재생, Lens-0 서버·마스크 중심축, 실행 기록·성공 라벨, ACT 서버·집기 실행기(조준·잠금·탐색·스트림), `pick.sh`·`pickd`·`pickloop`, README·데이터셋 | 12-07 정리 ([#80](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/80), [#81](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/81)) |
| [#107](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/107) | 깊이 3D IK 마무리, 자동 세움/누움, 근거리 우선, 고속 스트리밍 통합 | 12-08 §4 (`DONE(holding)` 종이팩·캔) |
| [#116](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/116) | real_v7c 9D env_3d 지원, 마스크 모양 파지 확인 | PR 본문 |
| [#133](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/133) | Lens 서버 CUDA Graph 옵션, 퓨전 커널 설치 | PR 본문 |

### 3. 직접 시험한 회차
팀 전체 표는 [docs/submission_index.md](docs/submission_index.md) §2. 모두 연습(practice).
| 회차 ID | run_kind | test_type | env | 실행 전 기대 결과 | 실제 결과 | 영상 · bag 링크 |
|---|---|---|---|---|---|---|
| 20261204 실기 5회 (10:05~11:15) | practice | ACT 집기 (Lens-0 + ACT) | real | 지시한 물체 집기 | 종이팩 3/4 집기(1회는 위치 4~5° 빗나가 미끄러짐), 페트(오른쪽) 실패: Lens 정답·조준 −20° 이나 ACT 가 정면으로 되돌아감. 시도 수가 적어 성공률 아님 | [작성 예정] |
| 오프라인 평가 (ACT 030000) | practice | 오프라인 | offline | 현재 자세 유지보다 낮은 오차 | 종이팩 0.058 vs 0.123 rad (53 %↓), 페트 0.078 vs 0.147 (47 %↓), 캔 0.062 vs 0.068 (거의 없음) | `tools/act_pick/eval/` |
| pa22 데이터 | — | 학습 데이터 | real | 세 종류 균형 | 캔 27·페트 30·종이팩 32 (89 에피소드, `handoff_20261212_pa3.md` §7) | Drive 데이터셋 |

### 4. 다른 팀원 PR 리뷰
GitHub 에 남은 리뷰·댓글 기록은 없다 (`reviewed-by`·`commenter` 검색 0건). 병합된 PR 은 팀원이 **구두로 리뷰·확인한 뒤 병합**했다 (상단 "공동 수행"). 일시·참여자·지적 내용 **[작성 예정]**

### 5. bag 재현 (다른 팀원 기록)
**[작성 예정]** — 다른 팀원 기록을 재생해 재계산한 기록 없음.

### 6. 시스템 설명 근거
- 담당 기능: Lens-0 탐지 + ACT 집기 (`act_pick_pa22`, 팀 `act_pick_server` 로 미션에 연결)
- 받는 입력: 손목 D435 컬러·깊이 (compressed 토픽), 자연어 대상 ("종이팩을 집어"), 관절 상태
- 내보내는 출력: 팔·그리퍼 궤적 (`/arm_controller/joint_trajectory`, Safety Gate 경유), 실행 기록 `log.jsonl`, 성공 라벨
- 회차 하나로 설명: 12-04 10:09 "종이팩을 집어" — Lens-0 가 화면에서 종이팩 박스 판단 (3.1 s, 12 반복) → joint1 조준 → ACT 가 팔 궤적 생성 → 그리퍼 닫기 → 지나온 경로를 거슬러 운반 자세 복귀 → 집기 성공 (`tools/act_pick/README.md`). **[작성 예정] 12-08 `DONE(holding)` 회차(20:56 종이팩·21:00 캔)의 단계별 값은 `act_runs/server_*/log.jsonl` 로**
- 한계: ACT 는 정면 위주로 학습돼 옆 물체로 잘 못 감 (12-04), 캔은 오프라인 평가에서 개선 거의 없음, 누운 물체는 pa3 수집에서 성공 0.

---

## (빈 틀) 팀원: <이름> (GitHub: <아이디>)

### 1. 담당 Issue
| Issue | 제목 | 역할 (구현/검토/시험/기록) | 상태 |
|---|---|---|---|
| #<번호> | | | |

### 2. 본인이 작성한 PR (구현)
| PR | 바꾼 것 (코드 위치) | 동작 확인 방법과 결과 (회차 ID·로그 링크) |
|---|---|---|
| #<번호> | | |

### 3. 직접 시험한 회차
| 회차 ID | run_kind | test_type | env | 실행 전 기대 결과 | 실제 결과 | 영상 · bag 링크 |
|---|---|---|---|---|---|---|
| | practice / eval | | real / sim / offline | | | |

### 4. 다른 팀원 PR 리뷰
| PR (작성자) | 검토한 코드와 변경 목적 | 남긴 의견 (코드 위치·동작 조건) 또는 직접 검증 결과 | 반영 확인 |
|---|---|---|---|
| #<번호> (<이름>) | | <리뷰 댓글 링크> | |

### 5. bag 재현 (다른 팀원 기록)
| 원 회차 ID (시험자) | 재계산한 항목 | 원 결과와 일치 여부 | 재현 기록 링크 |
|---|---|---|---|
| | 선택·보류 / 전송·거부·전송값 / 완료 판정 | | |

### 6. 시스템 설명 근거
- 담당 기능: <예: VLA 어댑터>
- 받는 입력: <토픽·메시지·단위·좌표계>
- 내보내는 출력: <토픽·메시지·단위·좌표계>
- 실제 회차 하나로 설명: 회차 ID `<...>` — 앞 단계에서 받은 정보 → 내 기능이 한 일 → 다음 단계로 이어진 동작
- 한계: 어느 단계에서 무엇을 확인하지 못했는지

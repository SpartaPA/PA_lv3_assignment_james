# 개인 기여 기록 (contributions.md)

## 작성 방법

- 팀원마다 아래 틀을 하나씩 복사해 채운다. **링크로 근거를 연결**한다 (Issue·PR·리뷰 댓글·회차 ID·영상·bag).
- 단순 작업 목록이 아니라 "본인이 구현했다 / 직접 시험했다 / 남의 코드를 검토했다 / 설명할 수 있다" 를 보여 줄 근거를 적는다.
- 같은 Issue 의 구현자와 검토자는 다른 사람이어야 한다. 작업이 끝나면 역할을 바꿔 전원이 구현과 리뷰를 해 본다.
- 회차 ID 는 [docs/test_plan_v1.md](docs/test_plan_v1.md) 형식 (`<YYYYMMDD>-<약어>-<순번>`). 연습(practice)·평가(eval)를 꼭 표시한다.
- 비밀번호·API 키·토큰·불필요한 개인정보는 적지 않는다.
- 마감 전에 모든 링크가 평가자에게 열리는지 확인한다.

---

## 팀원: <이름 입력> (GitHub: JuneKunst)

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
| 20261203 보정 회차 | practice | 회전·직진 보정 (`tools/measure`) | real | 보정값 산출 | [12-03 보고서](docs/real_robot_report_20261203.md) | Pi `~/lv3_runs/` |

### 4. 다른 팀원 PR 리뷰
| PR (작성자) | 검토한 코드와 변경 목적 | 남긴 의견 또는 직접 검증 결과 | 반영 확인 |
|---|---|---|---|
| [#59](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/59) (developlcy-oss) | Mission/Perception/Control 3 master 분리 | 승인. "변경량이 방대해 실물로 돌려봐야 한다" → 이후 12-08 실물 시험으로 확인 | [작성 예정] 리뷰 댓글 링크 |
| [#60](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/60) (developlcy-oss) | 패키지를 역할별 묶음 폴더로 이동 | 승인, 실물 테스트 예고 | [작성 예정] |
| [#47](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/47#issuecomment-7403307751) (polarnight1212) | Lens-0 + ACT 자연어 집기 | 댓글만 (내용 없음) — 약함 | |
| [#74~#79](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/79#issuecomment-7471268612) (polarnight1212) | pa22 집기 시리즈 | #77 `act_server.py` 중복 제거(diff 0), #78 `pick.sh` 동시 실행 차단, #79 README 팀 운영 규칙 — 직접 수정 push | #80 에서 develop 반영 |

### 5. bag 재현 (다른 팀원 기록)
**[작성 예정]** — 아직 다른 팀원의 bag 을 재생해 재계산한 기록이 없다. 도구는 `tools/metrics` ([#11](https://github.com/SpartaPA/PA_lv3_assignment_james/pull/11)), `recompute_vlm.py` 가 있다. 팀원 bag 하나를 받아 해야 함.

### 6. 시스템 설명 근거
- 담당 기능: papimon 실물 미션의 **주행(Nav2)·ACT 집기 연결·수거함 관측**
- 받는 입력: `/recycle/detections_2d`·`/recycle/objects` (물체 map 좌표, m), `/scan`, `/odom`, 수거함 AprilTag (`bin_source: live`), 손목 D435 컬러·깊이
- 내보내는 출력: Nav2 목표 (map, m·rad) → `/cmd_vel` (Safety Gate 경유), 팔 관절 궤적 (Gate 경유), `/recycle/buzzer`
- 실제 회차 하나로 설명: `20261208-212453-practice-1` — 둘러보기 → 후보 등록 (ObjectMap #71) → 대상 선택 → Nav2 로 물체 앞 (#112) → 정렬 → ACT 집기 + 깊이 IK 마무리 (#110) → 수거함 주행 → 놓기 → 다음 대상 없음으로 종료 (222 s, 1 사이클). **[작성 예정] 단계별 시각·토픽 값은 `mission.jsonl` 을 열어 채울 것** (이 저장소에 원본이 없어 지금 쓰지 않음)
- 한계: 수거함에 넣는 단계는 12-09 에도 안정적이지 않았다. 수거함 앞 48 cm 에서 3분간 속도 0 (원인 미확인), 우유팩 앞에서 안 보임 (원인 미확인). 3D 위치는 1.2 m 에서 21 cm 차이를 봤으나 실측 대비 오차는 측정하지 않았다.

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

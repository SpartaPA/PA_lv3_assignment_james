# 실물 미션 시험 정리 (2026-12-08, papimon)

발제(`project3overview.md`) 5장 요구사항 평가표 기준으로 정리한 기록입니다. **모든 회차가 연습(practice)이라 평가 지표에 넣을 수 없습니다** (발제 2-4).

## 1. 환경

| 항목 | 값 |
|---|---|
| 로봇 | papimon (TurtleBot3 Waffle + OpenManipulator-X, 손목 D435), Raspberry Pi |
| PC | pa27 (RTX 8 GB): 인식(Lens-0)·미션·Nav2·집기(ACT) |
| 네트워크 | KANT_15F, ROS_DOMAIN_ID 27 (Nav2 31) |
| 대상 | 캔 1, 종이팩 1, 페트병 1 (바닥) |
| 코드 | develop, PR #107 + #109~#114 |

## 2. 한 회차의 흐름

둘러보기(팔 회전) → 후보 등록 → 대상 선택 → Nav2 로 물체 앞 → 재확인 → 차체 정렬 → 집기(ACT + 깊이 IK 마무리) → 수거함 주행 → 놓기 → 놓였는지 확인 → 다음 대상.
실패하면 팔 안전 자세 뒤 재시도. 상세: `docs/architecture.md`, `docs/mission_spec_v1.md` 7장.

## 3. 평가표 대응 현황

| No. | 요구사항 | 12-08 상태 | 남은 증빙 |
|---|---|---|---|
| 1 | 맵·미션 설계 | 대상 3종 1개씩으로 시험. 명세서 갱신 안 함 | 도면 버전, 시작 사진, 명세 변경 이력 |
| 2 | 시스템 설계 | 흐름·구조 동작 | 구조도에 Lens 공유·ACT 상주 반영 |
| 3 | 대상 판단 (정상·모호·부재) | **시험 안 함.** 연습 회차는 VLM 대상 선택이 꺼져 있었음 | 유형별 3장면 이상, 보류 시 차단 기록 |
| 4 | 3D 위치 | 관측 위치를 로봇 좌표로 사용. 1.2 m 에서 21 cm 차이 관찰 | **실측 대비 오차 측정 없음** |
| 5 | SLAM·Nav | 저장 지도 + Nav2 주행 | 지도 실측 오차, 장애물 정지·우회·재개 시험 |
| 6 | VLA 행동 실행 | ACT 로 종이팩·캔 집기 | 세움/눕힘 비교, 원출력·전송값, 범위 밖 거부 |
| 7 | 집기·놓기 | 종이팩 집기→수거함 투입 1회 완료, 캔 집기 성공 | 페트병, 배치 오차, 영상 |
| 8 | 공정 통합 | 1개 대상 자율 완주 1회 (212453) | 3종 한 회차 완주 |
| 9 | 지표·실패 분석 | 실패 분석 있음 (5장) | 평가 회차로 성공률·사이클 타임·처리량 |
| 10 | 재현·제출 | Pi 에 bag (`~/bags/drive_*`) | 다른 팀원 재생·대조, main 반영, 개인 기여 |

## 4. 실험과 측정

| 실험 | 조건 | 결과 |
|---|---|---|
| 영상 압축과 네트워크 | JPEG 95 → 60 | 95: 탐지를 켜면 망 붕괴. 60: 46 KB/프레임, 15.6 fps, 구독자당 0.74 MB/s, 손실 0 % |
| 무선망 비교 | PA_Group2 / KANT_15F | PA_Group2 불안정 → KANT_15F 사용 |
| VLM 질의 방식 | 실물 사진 8장 | 종류별 3회+검증 36.5 s → 한 번 찾기+분류 8.9 s |
| 둘러보기 시간 | 각도당 2장 → 1장 | 53~85 s → 약 25 s |
| 단계별 시간 (변경 전, 약 57분) | 감시 로그 | 둘러보기 58 %, 팔 준비·집기 11 %, 재시도 9 %, 주행 8 % |
| 집기 연결 | 팀 코드(#107) + 로봇별 설정 | `stream_disabled` → 그리퍼 한계 초과 → 해결 후 `DONE(holding)` (20:56 종이팩, 21:00 캔) |
| 그리퍼 | 닫기 목표 | -0.018 은 한계(-0.015) 밖 → -0.011 기준, span 0.030 |
| 수거함 태그 | 전체 스캔 | 캔·페트병 판독, 종이팩은 21:21·21:4x 스캔에서 못 읽음 (벽 가림) |

## 5. 실패 원인과 조치

| 증상 | 확인한 원인 | 조치 | 실물 재확인 |
|---|---|---|---|
| 물체 앞 "전방 장애물" 정지 | 직선 접근이 옆 벽에 걸림 | Nav2 경로 | 됨 |
| 재확인 0/2 | 먼 거리 위치 오차 21 cm > 인정 반경 15 cm | 0.35 m | 됨 |
| 페트병 미인식 | self 마스크가 화면 오른쪽 아래를 버림, `sliver`·`wide` 규칙 | 마스크 축소 | 안 됨 |
| 정렬 후 "사람이 거부" | 설정 조회 2 s 초과를 꺼짐으로 판단 (문구도 부정확) | 5 s 3회 | 안 됨 |
| `Start occupied` | 집은 자리의 물품 점이 로봇 밑에 남음 | 물품 층 footprint clearing | 안 됨 |
| 수거함을 밀침 | Nav2 제자리 회전 복구 | 회전·후진 복구 제거 | 안 됨 |
| 뒷벽을 밀침 | 후진 중에도 앞쪽만 감시 | 후진 때 뒤 감시 (정후방은 자기 부품에 가림) | 안 됨 |
| 벽 쪽 수거함 자리 선택 | 자리 선택이 벽을 안 봄 | 바깥쪽 자리 제외 | 안 됨 |
| 바퀴가 수거함에 걸림 | 수거함이 costmap 에 없음, 비스듬한 접근 | 미해결 | - |
| 남은 물체가 있는데 종료 | 벽에 가려 한 자리에서 안 보임 | 미해결 (관측 지점 이동 필요) | - |
| 미션 시작 거절 | perception 설정 응답 유실 | 재요청 (한 번 더 재발) | 부분 |
| 팔·바퀴 멈춤, odom 끊김 | 배터리 방전 2회, 모터 쓰기 오류 | 배터리 교체 | - |

## 6. 회차 목록 (39회)

success 1 · fail 9 · no_target 2 · aborted 27. aborted 는 대부분 문제를 보고 사람이 정지한 것입니다. 원본: pa27 `~/lv3_runs/<회차>/mission.jsonl`.

| 회차 | 결과 | 시간(s) | 사이클 | 끝난 단계·사유 |
|---|---|---|---|---|
| 20261208-143915-practice-1 | aborted | 14 | 0 | Search/DETECT_ITEMS 사람이 정지 |
| 20261208-143952-practice-2 | aborted | 54 | 0 | Search/SELECT_TARGET 사람이 정지 |
| 20261208-145026-practice-1 | aborted | 59 | 0 | Search/SELECT_TARGET 사람이 정지 |
| 20261208-145151-practice-2 | aborted | 103 | 1 | Search/DETECT_ITEMS 사람이 정지 |
| 20261208-145710-practice-1 | aborted | 367 | 3 | Search/DETECT_ITEMS 사람이 정지 |
| 20261208-150404-practice-1 | aborted | 87 | 0 | Search/SELECT_TARGET 사람이 정지 |
| 20261208-152419-practice-1 | aborted | 60 | 0 | Search/SELECT_TARGET 사람이 정지 |
| 20261208-152701-practice-1 | aborted | 61 | 0 | Search/SELECT_TARGET 사람이 정지 |
| 20261208-152905-practice-1 | aborted | 64 | 0 | Search/SELECT_TARGET 사람이 정지 |
| 20261208-155444-practice-1 | aborted | 324 | 5 | Drive/FOLLOW_PATH 사람이 정지 |
| 20261208-160128-practice-1 | fail | 208 | 1 | Pick/CONFIRM_TARGET 목표 없음 |
| 20261208-161422-practice-1 | aborted | 189 | 3 | Drive/FOLLOW_PATH 사람이 정지 |
| 20261208-162511-practice-1 | fail | 200 | 1 | Search/DETECT_ITEMS Retry 실패: 인터록: 차체가 10.0 s 안에 멈추지 않음 (정지 95.07 s < 0.50 s) |
| 20261208-164847-practice-1 | aborted | 147 | 2 | Pick/CONFIRM_TARGET 사람이 정지 |
| 20261208-165432-practice-1 | aborted | 213 | 2 | Retry/SELECT_RETRY 사람이 정지 |
| 20261208-170116-practice-1 | aborted | 118 | 1 | Retry/SELECT_RETRY 사람이 정지 |
| 20261208-171058-practice-1 | aborted | 118 | 1 | Retry/SELECT_RETRY 사람이 정지 |
| 20261208-174605-practice-1 | fail | 216 | 1 | Drive/FOLLOW_PATH 목표 없음 |
| 20261208-175356-practice-1 | aborted | 194 | 1 | Search/DETECT_ITEMS 사람이 정지 |
| 20261208-193853-practice-1 | aborted | 139 | 2 | Pick/CONFIRM_TARGET 사람이 정지 |
| 20261208-194843-practice-1 | fail | 46 | 0 | Search/DETECT_ITEMS Retry 실패: 인터록: 차체가 10.0 s 안에 멈추지 않음 (정지 106.93 s < 0.50 s) |
| 20261208-200643-practice-1 | aborted | 168 | 2 | Search/DETECT_ITEMS 사람이 정지 |
| 20261208-201311-practice-1 | aborted | 473 | 4 | Pick/MOVE_ARM_TO_PREGRASP 사람이 정지 |
| 20261208-202622-practice-1 | aborted | 155 | 1 | Retry/SELECT_RETRY 사람이 정지 |
| 20261208-202940-practice-2 | aborted | 40 | 0 | Search/DETECT_ITEMS 사람이 정지 |
| 20261208-203032-practice-3 | aborted | 244 | 2 | Pick/CONFIRM_TARGET 사람이 정지 |
| 20261208-203451-practice-4 | aborted | 161 | 1 | Pick/MOVE_ARM_TO_PREGRASP 사람이 정지 |
| 20261208-204157-practice-1 | fail | 159 | 4 | Drive/FOLLOW_PATH 목표 없음 |
| 20261208-204738-practice-1 | no_target | 25 | 0 | 목표 없음 |
| 20261208-205046-practice-1 | fail | 55 | 1 | Pick/ALIGN_BASE Retry 실패: 인터록: 차체가 10.0 s 안에 멈추지 않음 (정지 0.00 s < 0.50 s) |
| 20261208-205558-practice-1 | fail | 270 | 5 | Drive/FOLLOW_PATH 복구 안 함 (NAV_FAILED) — 팔 안전 자세 뒤: Drive/FOLLOW_PATH: 수거함 둘레 4 |
| 20261208-210312-practice-2 | aborted | 42 | 1 | Retry/SELECT_RETRY 사람이 정지 |
| 20261208-211249-practice-1 | fail | 154 | 3 | Pick/CONFIRM_TARGET 목표 없음 |
| 20261208-211650-practice-1 | no_target | 25 | 0 | 목표 없음 |
| 20261208-211822-practice-2 | aborted | 99 | 1 | Retry/SELECT_RETRY 사람이 정지 |
| 20261208-212453-practice-1 | success | 222 | 1 | 목표 없음 |
| 20261208-213353-practice-1 | aborted | 216 | 1 | Drive/FOLLOW_PATH 사람이 정지 |
| 20261208-214810-practice-1 | aborted | 10 | 0 | Search/DETECT_ITEMS 사람이 정지 |
| 20261208-214831-practice-2 | fail | 143 | 2 | Pick/CONFIRM_TARGET Retry 실패: 물러나기 실패: odom 끊김 (마지막 수신 0.53 s 전) |

## 7. 다음 순서

1. 수거함을 장애물로 등록하고 정면 접근만 허용
2. 후보가 없으면 다른 관측 지점으로 이동
3. 5장의 "안 됨" 항목 실물 확인
4. 평가 회차 전에 명세서의 허용 오차·재시도 한도 고정, VLM 정상·모호·부재 시험

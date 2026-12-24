# 보관 안내 (아카이브)

기준일 2026-12-14, 기준 커밋 `6810473` (`main`, 12-14 19:53 KST, PR #182 병합). 이 파일은 제출이 끝난 뒤 저장소를 나중에 열어 보는 사람을 위한 안내다. 제출 항목별 링크는 [project3/README.md](README.md), 항목별 근거는 [docs/submission_index.md](../docs/submission_index.md)에 있다.

## 한눈에

- 프로젝트: 말로 지시하면 바닥의 캔·페트병·종이팩을 찾아 집어 종류별 수거함에 넣는 로봇 (TurtleBot3 Waffle + OpenManipulator-X, ROS 2 Lyrical).
- 팀: 권형중, 김상화, 이창엽, 한지훈. 개인별 기여는 [contributions.md](../contributions.md).
- 결과 (기록 원문은 [docs/real_results_20261211_14.md](../docs/real_results_20261211_14.md)): 12-11~12-14 pa3에서 전체 공정 연습 136 회차, 3 개 완주 후 홈 복귀 4 회(12-14 00:42, 07:06, 07:55 제출 회차, 08:32). 평가(eval) 회차는 없고 모두 연습 회차다.
- 한계: [KNOWN_ISSUES.md](../KNOWN_ISSUES.md).

## 어디에 무엇이 있나

| 찾는 것 | 위치 |
|---|---|
| 제출 목록과 근거 파일의 연결 | `docs/submission_index.md` |
| 미션 명세와 변경 이력 | `docs/mission_spec_v1.md` |
| 시험 계획과 결과 | `docs/test_plan_v1.md`, `docs/real_results_20261211_14.md` |
| 실물 시험 보고 | `docs/real_robot_report_20261203.md`, `..._20261208.md`, `..._20261209.md` |
| 구조와 설계 | `docs/architecture.md`, `docs/overview2.html` |
| 실행과 정지 방법 | `README.md`, `docs/team_guide.md`, `docs/real_robot_test.md` |
| 날짜별 진행 | `docs/team_timeline.md` |
| 회차 기록 (12-14 07:55) | `docs/runs/20261214_0755_success/` |
| 코드 | `ros2/` (패키지), `sim/`, `learning/`, `solo/` (pa05·pa3 개인 미션), `tools/` |

처음 읽는다면 `README.md` → `docs/submission_index.md` → `docs/real_results_20261211_14.md` → `KNOWN_ISSUES.md` 순서를 권한다.

## 저장소 밖에 있는 것

| 자료 | 위치 | 주의 |
|---|---|---|
| 12-14 07:55 제출 회차 영상·rosbag | 네이버 MYBOX 링크 (`docs/real_results_20261211_14.md` 10행) | 외부 서비스라 링크가 사라질 수 있다. 파일을 따로 보관해 둘 것 |
| 팀 노션 | `project3/README.md`에 적힌 링크 | 원본은 teamsparta 워크스페이스, 접근 권한이 필요하다 |
| 12-08 rosbag, papimon 연습 12 회차 기록 | 권형중 PC `~/archive/PA_lv3_20261214/` (스냅샷, 이력 번들, 해시 목록과 함께) | 개인 PC 보관본 |
| 12-11~12-14 pa3 노트북의 회차 기록과 콘솔 로그 | pa3 노트북 | 저장소에 없다. 이창엽의 노트북에서 따로 보관해야 한다 |

## 기준 커밋 주의

`docs/submission_index.md`는 시연 코드 기준을 `e988ae7`이라고 적었고 "그 뒤는 문서만"이라고 설명한다. 이후 코드가 바뀌었다.

| 커밋 | 시각 (KST) | 내용 |
|---|---|---|
| `e988ae7` | 12-13 | 색인이 적은 코드 기준 |
| `8c14962` | 12-14 02:55 | 07:55 이전에 코드(`ros2 sim tools learning solo`)를 바꾼 마지막 커밋 |
| (제출 회차) | 12-14 07:55 | 로봇이 돌린 커밋은 저장소만으로 알 수 없다 |
| `0d817b8` | 12-14 14:16 | 07:55 이후에 커밋된 `solo` 수정 |

`e988ae7`과 `main` 사이의 코드 변경은 38개 파일이다. 제출 회차가 어느 커밋으로 돌았는지는 pa3 노트북에서 `git rev-parse HEAD`로 확인해 이 표에 적어야 한다.

## 정리하지 않고 남긴 것

저장소 이동·삭제는 제출 문서의 경로 링크를 깨뜨릴 수 있어 하지 않았다.

- 열린 PR 3개: #137(papimon 팔 속도), #151(pa05 solo 병합), #155(FastDDS 공유메모리 정리). 닫거나 병합할지 팀이 정한다.
- 추적 중인 빌드 산출물: `ros2/platform/firmware/opencr_fw/build_u2d/`(약 7 MB, `.map` 6 MB), `tools/act_pick/wheels/*.whl`(34 MB). 펌웨어 바이너리와 설치용 wheel은 의도된 것일 수 있어 지우지 않았다.
- `README.md` 첫머리의 "현재 상태"는 12-13 기준이다.

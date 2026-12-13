---
name: project3-brief
description: "프로젝트 3 공식 발제(2026-12-02 공개, 저장소 project3overview.md) — 지금 설계와 어긋나는 핵심 요구사항·일정"
metadata:
  node_type: memory
  type: project
  originSessionId: 0a1fb4d4-76b6-4543-9d9e-34258de66f95
  modified: 2026-12-02T06:02:52.970Z
---

발제 원문: 저장소 루트 `project3overview.md` (사용자가 노션에서 복사해 둔 것, 2026-12-02). 일정 12/2~12/14, **12/13 23:59 까지 main 에 반영한 시연 커밋**으로 12/14 시연. 기존 저장소 팀은 코드를 `project3/` 에 정리.

지금 설계와 어긋나는 요구사항 (2026-12-02 기준, 아직 반영 안 함):
- 3D 위치: **손목 D435** 관측을 촬영 시각 TF 로 로봇 좌표로 (지금은 전방 데크 D435)
- 집기: **바닥의 물품**, 같은 물품을 **세움·눕힘** 둘 다 (지금은 받침대 위 세운 물품)
- VLA 필수: 접근·집기·놓기 중 하나 이상을 VLA 가 실물에서 결정. 미사용 = 필수 미완료 + 15점 0. 원출력·변환값·거부 기록 필요
- VLM: 정상·모호·부재 유형별 서로 다른 장면 3개 이상, 모호·부재는 보류 + 이동·집기 차단
- 지도: **실물 SLAM 으로 생성·저장** 필수 (도면/에셋 좌표로 만든 지도는 불인정), 실측 거리와 비교
- Nav: 장애물 정지 → 재계획 → 우회·재개 (별도 단위 시험)
- 맵: 7개 후보 중 추첨한 공통 실물 배치 (1일차)
- 기록: 회차 ID, 실패·미확인·개입 포함 지표 (자율 성공률·사이클 타임·처리량), ROS 2 bag 재현(다른 팀원이 재계산), contributions.md

**Why:** 받침대·전방 카메라 전제 설계로 Isaac 에서 쌓은 것이 발제와 다름 — 무엇을 유지하고 바꿀지 사용자와 계획부터.
**How to apply:** 설계 변경은 계획 보고 후. Safety Gate·VLM 보류 로직·측정 도구·기록은 재사용 후보. 관련: [[env-not-final]], [[recycle-robot-project3]], [[upstream-learning-vla]]

**2026-12-02 사용자 결정:** (1) 발제 기준 수정은 Claude 가 전부 구현, 기능별 작은 PR 로 (팀원은 리뷰로 참여). (2) 최소 미션: 집는 물품 1종·세움만 전체 공정, 나머지 종류는 VLM 정상·모호·부재 장면용 방해물, 눕힘은 VLA 비교 시험만, VLA 는 '접근' 담당, 수량 1·수거함 고정. 물품 종류는 실물 파지 시험 뒤 결정.
PR (2026-12-02): #6 명세 머지됨. #7 Gate 바닥·손가락 윤곽 → #8 회차 기록 (#7 위) → #9 VLA 어댑터 (#8 위), 이 순서로 머지. 다음: VLM SelectTarget·HOLD(결과 hold 는 이것만 씀), 지표·bag 재판정, 미션 /vla/enable 연결. #7~#9 머지됨. 2026-12-02 결정: VLM 모호·부재 보류 = 결과 hold (aborted 아님, 명세 10절 고침). 아크릴 벽 반사 → VLM 전에 3D 위치로 경기장 밖·깊이 없음 후보 제거 (경계는 SLAM 전까지 yaml 임시값), 판정은 걸러진 후보 수 기준. 2라운드 브랜치: feat/vlm-select-hold, feat/metrics-replay, feat/mission-vla-approach, feat/nav-obstacle-test (원격에 test 브랜치가 있어 test/ 접두어 불가 → PR #10), 마지막 문서 docs/status-1202. 결정 대기: success_allowed_retries, 집을 물품 1종.
2026-12-02 밤: #10·#11 머지됨. #12 VLM 선택·보류(반사 필터, 리뷰 반영) · #14 VLA 접근(#12 위에 쌓음, base=feat/vlm-select-hold) 올림. #13 은 사용자 firmware001. 남은 일 목록은 docs/status-1202 워크트리의 todo.md 19절 (아직 커밋 전). #12 머지 뒤 tools/metrics vlm_log 필드명 vlm_verdict 로 맞추고 recompute_vlm 작성.
2026-12-03 새벽: #12·#13·#14 머지됨 (사용자). #16 docs/status-1202 (todo 19절 정리·test_type 이름 복구·metrics VLM 필드명) 올림. 다음 세션 시작점 = todo.md 19-1 (feat/vlm-recompute 로컬 브랜치, 아직 빈 상태: VLM 재계산 도구 + recycle_vla 간헐 실패 테스트), 그다음 overview2.html. 사용자: 토큰 사용 많다고 지적 → 에이전트 남발 자제, 필요한 것만.
2026-12-03: 새 배포 경기장 (Project3_R6_실습자료/project3_isaac_assets, 2400×2000 mm 닫힌 미로, 받침대 없이 바닥 수거, round_001/004/007) 을 models/arena 에 반영 → PR #20 (arenanew, 로봇 파일 제외). 기존 sim 시나리오(p3_assets.py, recycle_scene.py, scenarios/p3_*)·nav_test·arena 경계는 옛 맵 기준이라 다시 맞춰야 함. feat/hw-startup-recover (기동 복귀) 는 사용자 요청으로 보류, 미커밋 (scratchpad/wt-hw-recover). 메인 체크아웃은 arenanew 브랜치에 있음.

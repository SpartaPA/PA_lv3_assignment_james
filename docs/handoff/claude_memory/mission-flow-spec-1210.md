---
name: mission-flow-spec-1210
description: "사용자 확정 미션 흐름 (12-10): 명령 → presearch(팔만) → 항상 중앙 이동 → search → 집기 → 수거함 → 다음 명령은 search 부터"
metadata:
  node_type: memory
  type: project
  originSessionId: 3fd0fdef-5f2b-44bf-86e9-dfb075861f02
  modified: 2026-12-10T09:39:05.288Z
---

1. 명령 ("전부 수거해줘" / "캔 수거해줘") 을 VLM (Lens-0) 쪽이 받는다.
2. presearch: 시작 자리에서 팔을 최대로 뻗어 scan (지도에 없는 장애물·동적 장애물·쓰레기 확인). 탐색 중 차체는 안 움직임.
3. 확인이 끝나면 (대상이 보였어도) 본 장애물·쓰레기를 피해 지도 중앙 (관측 지점) 으로 이동해 search.
4. search: 지정 종류, 또는 현재 위치에서 가장 가까운 쓰레기.
5. 집기 → 그 종류 수거함 접근 → 버리기.
6. 다음 예약 명령은 4번 search 부터 (presearch·중앙 이동 반복 안 함).

**Why:** 12-10 사용자가 직접 정리. 코드 세션에 "그냥 둬" 로 잘못 전달된 적 있음 — 이게 최종.
**How to apply:** 미션 동작을 판단·검증할 때 이 흐름 기준. 실물 집기 = ACT, 시뮬 집기 = 계산(IK, SIM_PICK=ik).

관련: [[feedback-sim-to-code-session]], [[sim-session-setup-1210]]

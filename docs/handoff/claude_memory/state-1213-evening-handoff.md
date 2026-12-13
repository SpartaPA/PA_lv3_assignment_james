---
name: state-1213-evening-handoff
description: "12-13 저녁 상태 — PR #154 feat/my-integration 에 머지(사용자 요청), 깊이가 멂(Lens 맞음) 실측, 수거함 좌표·남은 문제, 다른 컴퓨터 인계 (다음 세션 시작점)"
metadata:
  node_type: memory
  type: project
  originSessionId: 45b144d3-4d0c-4dc6-9bd6-1cedccfcaca9
  modified: 2026-12-13T10:26:13.551Z
---

12-13 19:40 기준 (마감 12-13 24:00).

- **PR #154 → feat/my-integration 머지됨 (df789ac).** 사용자가 직접 "합쳐서" 라고 요청해서 한 것이다. 평소에는 [[feedback-never-merge]] 규칙을 따른다.
- **인계:** 다른 사람 컴퓨터로 이어 감. 인계 문서는 `docs/handoff/` (HANDOFF_1213.md + claude_memory/ 복사본).
- **실측으로 확정 (줄자):**
  - Lens 바닥 시선 위치는 맞다 (42.4 vs 42 cm).
  - 깊이는 5~10% 멀다 (D435 깊이 오차). 그 결과:
    - 미션 `vlm_snap_radius` 를 0 으로 둔다.
    - 누운 물체 위치는 Lens 로 잰다 (`posture`: solo 높이 → 상자 비율 2.2).
  - "카메라 pitch 오차" 판단은 틀렸다.
- **수거함 (실물로 맞춤, bins.yaml):** 캔 (-2.15, 0.72), 페트 (-2.15, 0.15), 종이팩 (-2.15, -0.45).
  - 태그는 1.7 m 에서만 보여 좌표 갱신은 안 됨. 이름 맞바꾸기(swapMovedBins)만 가능.
- **지도:** arena_slam.pgm 에 칸막이 끝을 y 0.55 까지 연장했다. 추정값이라 실측이 필요하다.
- **이 날 고친 실패:**
  - 쥔 물체를 장애물로 기억함 → holding_ 과 scan_items_layer 비우기로 해결.
  - 끝난 mission_node 가 남음 → `_Exit` 로 해결.
  - lv3 stop 이 DDS shm 을 정리한다.
  - 잡음 판정 0.002.
  - 옆으로 넣기 금지 (정면 25°).
  - 실패 뒤 물러나 다시 search.
  - 처음 대상이 우선 (충돌한 물체는 deferred_ 로 나중에 집음).
- **남은 것:**
  - 세운 캔이 손가락 사이로 빠짐 (경계 파지). 원인 미확정. close_before/after 사진이 남는다.
  - 누운 물체 집기는 성공한 적이 없다.
  - 스캔 때 Lens 가 종이팩을 페트로 분류함.
  - search 중 보이면 바로 가기는 미구현.
  - Pi ros2_control 'stack smashing' (OpenCR 통신 오류 뒤) 미해결.

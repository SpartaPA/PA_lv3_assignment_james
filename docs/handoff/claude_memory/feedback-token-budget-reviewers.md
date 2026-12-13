---
name: feedback-token-budget-reviewers
description: 검토 팀은 검토자 1명으로 — 사용자가 토큰 소모를 이유로 여러 번 줄이라고 함 (2026-12-05)
metadata:
  node_type: memory
  type: feedback
  originSessionId: da5897b5-4c97-471a-890e-0db82bcf4d30
  modified: 2026-12-05T10:02:00.365Z
---

리뷰·검토가 필요할 때 검토자는 **1명**(필요하면 DA 관점을 그 한 명에게 같이 맡김)으로 한다. 병렬 3~4명 구성은 쓰지 않는다. 작은 문서 변경은 검토 없이.

**Why:** 2026-12-05 "검토자 한 명으로 줄이자 토큰 너무 빨리쓰네". 12-04 에도 "토큰 얼마없어서 검증 1명, 안전 1명은 줄이자". 전역 CLAUDE.md 의 다인 팀·DA 규칙보다 이 최신 지시가 우선.

**How to apply:** 구현은 에이전트 1명, 검토는 1명 (DA+안전 겸임 프롬프트). 사용자가 명시적으로 여러 명을 요청할 때만 늘린다. 관련: [[recycle-robot-user-prefs]]

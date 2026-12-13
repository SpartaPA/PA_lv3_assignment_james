---
name: feedback-branch-from-my-integration
description: 새 작업 브랜치는 feat/my-integration 에서 따고 PR base 도 feat/my-integration (develop 아님) — 12-12 사용자 지시
metadata:
  node_type: memory
  type: feedback
  originSessionId: 45b144d3-4d0c-4dc6-9bd6-1cedccfcaca9
  modified: 2026-12-12T10:13:05.440Z
---

새 작업은 `feat/my-integration` 에서 브랜치를 따고, PR base 도 `feat/my-integration` 으로 한다. develop 으로 PR 열지 않는다.

**Why:** 팀 개발자들이 feat/my-integration 에서 같이 작업 중이고, 이 브랜치가 최종 완성되면 사용자가 develop 에 올린다 (12-12). 내가 PR #142 base 를 develop 으로 바꿨다가 되돌림.

**How to apply:** 브랜치 만들기 전 `git fetch` 후 `origin/feat/my-integration` 기준 (브랜치 생성 전 묻는 규칙은 그대로). PR 은 `--base feat/my-integration`, Draft. 이 지시는 [[feedback-sim-session-work-orders]] 의 "develop 기준" 보다 우선. 관련 [[state-1212-handoff-drop-ik]]

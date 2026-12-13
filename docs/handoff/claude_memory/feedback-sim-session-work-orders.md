---
name: feedback-sim-session-work-orders
description: 시뮬 세션의 작업 지시 → develop 기준 기능명 브랜치 새로 파고 작업·검증·push·PR까지 (12-10 상시 허락)
metadata:
  type: feedback
---
2026-12-10 사용자 지시: 시뮬 세션(~/git/RealPJ3/lv3_sim)이 실물 코드를 시뮬로 검증하다가 수정 지시를 보내면, 이 실물 세션이
develop 기준으로 기능명 브랜치를 새로 만들고 작업 → 검증 → commit·push → PR 생성까지 한다.
**Why:** 시뮬 세션과 실물 세션을 나눠 돌리며 수정 왕복을 빠르게 하려고.
**How to apply:** 이 경우에 한해 "브랜치 만들기 전 묻기"·"commit·push 직접 안 함" 규칙의 예외(상시 허락). 메인 작업트리의 미커밋 수정을 건드리지 않게 worktree(scratchpad)에서 develop 기준으로 작업. 지시 내용이 모호하거나 설계 변경이면 계획부터 보고. PR 은 Draft 로 올리고(12-10 사용자: 시뮬 검증 전엔 open 금지) 시뮬 통과 보고 뒤 Ready 로 바꿈, merge 하지 않음. 끝나면 브랜치·PR 링크를 보고(시뮬 세션이 받아 검증하도록).
[[worktree-layout]] [[state-1210-one-cycle-d435]]

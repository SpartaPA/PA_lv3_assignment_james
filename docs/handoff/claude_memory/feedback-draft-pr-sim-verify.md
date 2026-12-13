---
name: feedback-draft-pr-sim-verify
description: "코드 세션 작업은 모두 draft PR, 시뮬 세션이 그 PR 기반으로 검증 끝내고 문제없으면 코드 세션에 알림 (12-10)"
metadata:
  node_type: memory
  type: feedback
  originSessionId: 3fd0fdef-5f2b-44bf-86e9-dfb075861f02
  modified: 2026-12-10T10:21:37.018Z
---

코드 세션의 모든 작업은 draft PR 로 올린다. 시뮬 세션은 그 PR 코드로 시뮬을 구성해 검증을 끝내고, 문제가 없으면 코드 세션에 "문제없음" 을 알린다. 문제가 있으면 근거와 함께 다시 지시.

**Why:** 12-10 사용자 지시 — 코드 수정과 시뮬 검증을 나눠 효율적으로.
**How to apply:** PR 이 오면 scratchpad 사본(develop 또는 PR 브랜치 + 필요한 미merge 패치)에 겹쳐 컨테이너 /root/lcy_sim_ws 를 다시 빌드 (recycle_* build 삭제 후 — tar mtime 때문에 안 다시 컴파일됨), 무작위 배치(SIM_SEED 없이)로 검증.

관련: [[feedback-sim-to-code-session]], [[mission-flow-spec-1210]]

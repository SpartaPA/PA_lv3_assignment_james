---
name: feedback-sim-to-code-session
description: "시뮬에서 실제 노드 코드 수정이 필요하면 \"미션 노드 코드 세션\"에 바로 작업 지시 (지시 전 필요성 재검토)"
metadata:
  node_type: memory
  type: feedback
  originSessionId: 3fd0fdef-5f2b-44bf-86e9-dfb075861f02
  modified: 2026-12-10T03:17:34.659Z
---

시뮬 세션은 시뮬 전용 파일(sim/, 시뮬 설정)만 직접 고친다. ROS 노드 등 실제 코드(ros2/, tools/act_pick 등)를 고쳐야 할 문제가 나오면
직접 고치지 말고, 그때마다 SendMessage 로 "미션 노드 코드 세션"에 작업 지시를 보낸다. 보내기 전에 정말 노드 수정이 필요한지
(시뮬 차이·설정으로 풀리는지, 재현 근거가 있는지) 한 번 더 검토한다. 지시에는 증거(로그 경로·수치)와 재현 방법을 담는다.

**Why:** 12-10 사용자 — 시뮬에서 고친 것이 결국 코드에 반영돼야 하고, 코드 세션이 직접 고치는 게 효율적.
**How to apply:** 고치기 전 "시뮬 전용인가?" 먼저 판단. 이미 시뮬 브랜치에서 노드 코드를 고친 것(예: one-cycle cherry-pick)은 실물에 이미 있는지 확인 후 필요하면 전달.

관련: [[sim-session-setup-1210]]

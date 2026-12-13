---
name: upstream-learning-vla
description: 기준선 upstream(waffle-mpx-lyrical 9fbf0c1) main 의 learning/ 에 VLA 가 이미 있다 — 처음에 놓쳐 문서가 틀렸던 일
metadata:
  node_type: memory
  type: feedback
  originSessionId: d50b9335-54dc-4c80-9df4-c1d6a7512650
  modified: 2026-12-01T00:33:03.160Z
---

upstream main(9fbf0c1) 의 `learning/` 에 VLA(SmolVLM2-500M + 행동 헤드, 체크포인트 waffle-hf-vla.pt), 시연 녹화, ros_policy 실행기, Isaac 평가(블록 집기 0/8)가 있다. 처음 저장소 검토 때 KNOWN_ISSUES 의 VLA 브랜치만 보고 main 의 learning/ 을 열지 않아 "VLA 시연 데이터 없음" 으로 잘못 적었고, 사용자가 발표 자료(docs/overview2.html)에서 VLA 어댑터가 빠진 것을 지적했다 (2026-12-01). 우리 쪽에 없는 것은 미션 ↔ VLA 어댑터.

**Why:** 사용자는 VLA·VLM 을 "제일 중요" 하다고 했고, 팀원들은 HTML 만 보고 판단한다. 기준선에 있는 것을 "없다" 고 쓰면 팀 전체가 잘못 안다.
**How to apply:** 무엇이 "없다/제외" 라고 쓰기 전에 기준선 upstream 전체 트리(learning/, sim/, tools/, lessons/)를 git ls-tree 로 훑어 확인한다. 관련: [[recycling-robot-rules]], [[recycle-robot-project3]]

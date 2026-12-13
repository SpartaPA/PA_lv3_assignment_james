---
name: feedback-no-remeasure
description: pa3 팔 영점 실측은 12-08 에 끝남 (~/act_models/PA3_JOINT_OFFSET_MEASURED) — 다시 실측하자고 하지 말 것 (12-12 사용자 짜증)
metadata:
  node_type: memory
  type: feedback
  originSessionId: 4d1dae71-97d3-4a21-926a-e90738573ef0
  modified: 2026-12-12T05:50:13.723Z
---

pa3 관절 영점은 2026-12-08 실측 완료 (표시 파일 `~/act_models/PA3_JOINT_OFFSET_MEASURED`, 결과 joint_offset = PA22_ZERO, pa3 = pa22 같은 구조).
12-12 집기 실패(바닥 찍음)를 보고 내가 "영점 실측 필요" 라고 또 말해 사용자가 "실측은 이미 다 해놨는데 지긋지긋" 이라고 함.

**Why:** 이미 한 실측을 기억 못 하고 반복 요구 → 시간 낭비·신뢰 하락.
**How to apply:** 실측을 제안하기 전에 메모리·표시 파일·커밋에서 이미 했는지 먼저 확인. 했으면 그 값을 전제로 다른 원인(처짐·IK 목표·ACT 단계·영상)을 찾는다. 새 실측이 정말 필요하면 이전 실측과 무엇이 다른지 근거를 먼저 댄다.
[[real-act-mission-1208-state]] [[feedback-measure-step-by-step]]

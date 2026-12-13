---
name: feedback-env-may-differ
description: 이 노트북 계정(pa3)은 다른 사람 것 — 메모리에 적힌 환경(경로·IP·설치·설정)이 지금 쓰는 사람의 환경과 다를 수 있으니 실행 전 실제로 확인 (12-12)
metadata:
  node_type: memory
  type: feedback
  originSessionId: 462fdf27-83ad-428a-8d0e-a3bc4771c5b2
  modified: 2026-12-12T06:36:17.597Z
---

2026-12-12 사용자: "이 계정은 딴 사람 꺼라, 예전에 니가 알고 있는 환경이랑 지금 내가 쓰는 환경이 다를 수 있음을 인지해야 해."
실제로 그날 robots/pa3.env 의 Pi IP(.109)가 이미 바뀌어(.57) 수집이 실패했고, 노트북엔 /opt/ros 가 없고 ~/ros2_lyrical(소스 빌드)만 있었다.

**Why:** 메모리는 이 계정의 이전 세션(다른 사람 작업 포함)에서 쓰인 것이라, 지금 사용자의 로봇·네트워크·설치 상태와 어긋날 수 있다.
**How to apply:** 메모리의 경로·IP·호스트명·설치 여부·robot.env 값은 "그때 사실"로만 보고, 명령을 안내하거나 고치기 전에 ls·getent·ssh hostname 등으로 지금 값을 먼저 확인한다. 고정값(IP 등)은 가능하면 실행 시 조회로. 어긋나면 사용자에게 어느 쪽이 맞는지 묻는다.
[[code-state-1212]] [[state-1211-solo-run]] [[recycling-robot-env]]

**메인/서브 (12-12 사용자 지시):** 환경 정보를 바꿀 때 메인(계정 원래 환경, [[recycling-robot-env]])을 덮어쓰지 말고, 현재 사용자 환경은 서브 [[env-sub-current-user]] 에 따로 기록·갱신한다. 이 사용자와의 작업에선 서브 우선.

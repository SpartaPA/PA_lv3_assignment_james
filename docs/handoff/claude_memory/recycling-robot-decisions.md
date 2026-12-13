---
name: recycling-robot-decisions
description: 사용자가 확정한 사항 — Pi 26.04, DOMAIN 11, upstream main 기준, 대상 물체, 배포용 저장소, 손목 카메라·VLA 순서 등
metadata:
  type: project
---

2026-11-30 확정:
- Pi = Ubuntu 26.04 arm64. 실물 ROS_DOMAIN_ID = 11 (하드코딩 대신 기본값 + 덮어쓰기).
- 기준선 = waffle-mpx-lyrical main (feature/open-instruction-vla 는 안 씀). upstream 의 미커밋 관절 한계 확장은 포함하지 않음.
- 대상 물체 = 캔/알루미늄, 빈 500 ml 페트병, 우유 종이팩 (인수인계의 의류·전자기기는 대체됨).
- LV3_James 는 다른 사람들이 받아 쓰는 저장소 → 문제 소지 부분은 코드에서 빼고 KNOWN_ISSUES 로 안내.

2026-12-01 확정:
- 손목 카메라는 추후 장착. VLA 시연 녹화·추가 학습은 그 뒤 (todo.md 1절).
- VLA 진행 순서: Safety Gate 연속 스트림 모드(완료, 기본 꺼짐) → vla_adapter → Isaac 시연 녹화·학습. SmolVLM 등 내려받기는 허락 후.
- 주행 속도는 recycle_bringup/config/drive_speed.yaml 한 곳에서, 시뮬레이션 기준 약 2배(0.26 m/s). 실물은 낮춰 시작.
- 명령이 불확실하면 실행하지 않고 다시 묻고, VLM 이 요청 물건이 아니라고 하면 집지 않고 정지.
- 로봇은 항상 시작 구역에서 출발해 주행한다 (물품 앞에서 생성하는 시나리오 금지).

관련: [[recycling-robot-goal]], [[recycle-robot-project3]]
- VLM 은 Xiaomi Lens-0 하나뿐 (12-10 사용자 확정). Qwen·Ollama 는 실물·시뮬 모두 안 쓴다 — 제안·설정·문서에서 꺼내지 말 것. Pi 로 나누지 않음. 실물 미션은 지금처럼 모든 ROS 기능이 Pi 에서.

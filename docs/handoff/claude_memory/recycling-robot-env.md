---
name: recycling-robot-env
description: 분리수거 로봇 HW·Pi·노트북, 저장소 경로, 작성자 PC 의 컨테이너 구성(Isaac·ROS)과 빌드 방법
metadata:
  type: reference
---

**로봇**: TurtleBot3 Waffle + OpenManipulator-X, OpenCR, Dynamixel, RealSense D435 (데크 앞 수평), LDS LiDAR. 손목 카메라는 추후 장착.
**Pi**: pa3rpi, Ubuntu 26.04 arm64 + ROS 2 Lyrical (인수인계의 22.04 는 오류). Pi 가 OpenCR·LDS·D435·ros2_control·Safety Gate 담당 예정.
**노트북**: Legion Pro 5, RTX 5060 Laptop 8 GB. GPU 가 좁다 (12-10 실측: Isaac+ROS 약 3.5 GB, VLM Lens-0 약 4.2 GB).

**저장소**
- 메인 작업 저장소 (2026-12-01부터): /home/pa3/git/RealPJ3/PA_lv3_assignment_james (github SpartaPA/PA_lv3_assignment_james, 기본 브랜치 develop. 2026-12-01 dev 브랜치 커밋 5a06ba5 → PR SpartaPA/PA_lv3_assignment_james#1 (dev→develop, 사용자 "이번만 직접" 승인으로 직접 push). 문서의 clone 주소·폴더명 PA_lv3_assignment_james 로 변경)
- 이전 저장소: /home/pa3/git/PJ3_James = LV3_James (github developlcy-oss/LV3_James, dev 브랜치 5c26d8b, PR #1). docker/ 와 sim/sim.local.env (개인 docker 실행 파일)는 아직 이전 저장소에만 있음
- 기준선 upstream: ~/git/mpx/waffle-mpx-lyrical main 9fbf0c1 (waffle.repos 로 고정, 고치지 않음)

**작성자 PC 실행 구성 (팀원은 docker 를 안 씀 — 문서는 직접 설치 기준으로)**
- ROS 2 Lyrical: 컨테이너 isaacRosDocker (워크스페이스 /root/lv3_ws). 호스트에는 /opt/ros 없음
- Isaac Sim 6.2 / Isaac Lab: 컨테이너 isaac-lab-base (/opt/isaaclab-venv 에 torch·transformers)
- 빌드·테스트: `TEST=1 tools/container_build.sh --packages-up-to recycle_bringup` (저장소를 컨테이너로 복사해 colcon)
- 시뮬레이션: sim/run.sh (자동), sim/console.sh (Isaac 창 + 자연어 명령), sim/vla.sh (VLA 붙이기), ROS_DOMAIN_ID 99 + LOCALHOST
- 실물 ROS_DOMAIN_ID 11

관련: [[recycling-robot-decisions]], [[recycle-robot-ops-lessons]]

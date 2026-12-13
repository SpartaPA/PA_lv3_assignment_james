---
name: recycling-robot-goal
description: 분리수거 로봇 목표·아키텍처(C++ 제어·Python AI)·인식/파지 원칙·공식 평가 요구사항
metadata:
  type: project
---

**목표**: TurtleBot3 Waffle + OpenManipulator-X 실물 분리수거 로봇. 발제 경기장(project3_isaac_assets)의 받침대 Space1~3 에
회차마다 무작위로 놓인 알루미늄 캔·빈 500 ml 페트병·우유 종이팩을 찾아 집어 종류별 수거함에 넣는다. 말로 지시("종이팩 수거해줘").
최우선은 실물에서 인식 → 접근 → 집기 → 이동 → 놓기 → 확인을 안정적으로 하는 것.

**역할 분담**: C++ = 미션·Nav2 제어·팔 제어·Safety Gate·TF/좌표, 기존 드라이버 재사용. Python = VLM(Lens-0)·VLA·학습·분석.
둘은 ROS 2 Topic/Service/Action 으로만 연결, AI 지연·장애가 안전 제어를 막으면 안 됨.

**원칙**: VLM 에 정밀 3D 위치를 맡기지 않음(깊이 + TF). 기하 중심 ≠ 파지점(그리퍼 구조·접근 방향 고려). VLA 출력은 Safety Gate 를 지난 뒤에만 실행.

**공식 요구사항 (최종 제출에서 누락 금지)**: VLM 작업 대상 판단, SLAM/Nav2 이동, VLA 생성 행동 실제 적용, 모델 원출력·로봇 명령 변환 기록,
안전 검사 후 실물 실행, 최종 배치를 새 관측으로 확인, ROS 2 bag 기록·재현, 자율 성공률·사이클 타임·처리량·배치 오차 평가.

관련: [[recycling-robot-decisions]], [[recycle-robot-project3]], [[upstream-learning-vla]]

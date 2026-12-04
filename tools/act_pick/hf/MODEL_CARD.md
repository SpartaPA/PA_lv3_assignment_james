---
library_name: lerobot
tags: [act, robotics, openmanipulator-x, turtlebot3]
---
# act-pick-recycle-v2 (checkpoint 030000)

LeRobot 0.7.0 ACT 정책. 와플봇 + OpenMANIPULATOR-X 손목 RealSense D435 영상으로 서 있는 재활용품(캔·페트·종이팩)을 집는 팔 궤적을 낸다.
실행 코드·설치: 팀 저장소 `tools/act_pick` (README).

- 입력: `observation.images.wrist` 240×320, `observation.state` 5 (joint1~4 + 그리퍼 자리 0), `observation.environment_state` 7 (물체 종류 one-hot can/pet/carton + 0 4개)
- 출력: `action` joint1~4, chunk 20 (10 Hz), n_action_steps 10. 그리퍼는 학습하지 않음(실행기 규칙)
- 학습: 데이터셋 `recycle-v2-train` (손 시연 34개, 4574 프레임), 3만 스텝, batch 16, lr 1e-5, ResNet18, 영상 증강 켬, seed 1, 마지막 l1 0.041
- 오프라인 10스텝 예측 오차(rad): 종이팩 0.058 (유지 기준 0.123), 페트 0.078 (0.147), 캔 0.062 (0.068)
- 실기(2026-12-04): 종이팩 단독 2/2, 종이팩+페트 장면 종이팩 1/2, 옆 위치 페트 0/1

## 주의
- **관절값을 그대로 입·출력** → 만든 로봇(영점 차이 j1 +0.822, j2 −0.788, j3 −0.764, j4 −0.072 rad)과 영점이 다른 로봇에서는 엉뚱한 자세로 감. 팀 모터 영점 통일 후 데이터 변환 또는 재학습 필요.
- 서 있는 물체, 정면 근처, 물체 1개 장면 시연만으로 학습. 옆 물체로는 잘 못 감.
- 시험은 종이팩 권장.

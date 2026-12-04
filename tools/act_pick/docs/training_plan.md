# ACT 집기 학습 계획 (2026-12-04)

목표: 집기는 ACT로. 노트북 GPU(8 GB)에서 빠르고 정확하게. 근거 자료는 맨 아래.

## 결론
- **실물 시연을 늘리는 것**이 가장 효과가 큽니다. ACT 성공률은 저가형 팔 연구에서 시연 12개 1/40 → 50개 18/40 → 100개 37/40이었습니다. 지금 학습 데이터는 34개(물체당 약 11개)라 가파르게 오르는 구간에 있습니다.
- **모델이 맡는 범위를 줄입니다.** joint1은 Lens 조준값으로 고정하고 물체는 정면에 둡니다. 옆 물체 실패(I-031)를 피하고 필요한 시연 수를 줄입니다.
- **시뮬+실물 섞어 학습**은 효과가 확인됐지만(실물만 대비 평균 +38%), 손목 카메라 시점의 시뮬 장면과 시연 1,000개 이상, 시뮬 비율 조정이 필요해 마지막 단계로 둡니다. 같은 궤적을 실물에서 재현해 짝 맞추는 방식은 쓰지 않습니다.
- **모델은 ACT 유지**: π0.5는 적은 데이터에서 더 좋지만 8 GB GPU·실행 속도에 맞지 않습니다. SmolVLA는 환경이 바뀌면 크게 떨어진 보고가 있습니다.

## 단계

| # | 할 일 | 도구 | 완료 기준 |
|---|---|---|---|
| 1 | 관절 영점 확정 | `tools/dxl/opencr_dump.sh zero <호스트>` → `setup` → 다시 `zero` (`docs/dxl_standard.md` 2-1절) | 4관절 모두 ±0.05 rad |
| 2 | 기존 34개 에피소드 변환 | `episodes_to_lerobot.py --joint-offset <1단계 변화값>` | 변환 데이터로 오프라인 평가(`eval/act_eval_offline.py`)가 기존과 비슷 |
| 3 | 정면 시연 추가: 물체마다 50개 이상 | `pi_rec.py` → `bag_to_episode.py` → `episodes_to_lerobot.py --trim-idle 0.01` | 아래 "시연 규칙" |
| 4 | 030000에서 이어 학습 | `lerobot-train ... --policy.path=<030000>` (README 5절 설정) | 평가 에피소드 오차가 기존보다 낮음 |
| 5 | 끊김 개선 | 비동기 추론 또는 시간 앙상블 (아래) | 실기에서 연속 동작 |
| 6 | 물체마다 20회 실기 평가 | `act_runner.py --execute` 반복 → `eval/summarize_runs.py act_runs` | 비율과 95% 구간 기록 |
| 7 | (시간이 남으면) 시뮬 데이터 | Isaac 손목 시점 + IK 교사 시연 1,000개 이상, 입력은 검출 박스(ManiBox 방식), 시뮬 비율 조정 | 실물 20회 평가에서 6단계보다 좋음 |

### 시연 규칙 (3단계)
- **매번 같은 방식으로 집습니다.** 같은 접근 방향과 같은 높이로 잡습니다. 시연마다 전략이 다르면 정책이 흔들립니다.
- 시작 자세는 접힌 자세, 물체는 정면 15~20 cm. joint1은 실행 때 조준값으로 정하므로 시연에서도 처음에 물체 쪽으로 돌린 뒤 움직이지 않습니다.
- 앞뒤 정지 구간은 `--trim-idle`로 자릅니다. 정지 구간을 남기면 정책이 멈춰 있는 동작까지 따라 배웁니다.
- 전체의 약 1/4은 **빗나간 자세에서 다시 집는 시연**으로 채웁니다.
- 모든 시연은 1단계 영점 확정 **뒤에** 모읍니다.

### 끊김 개선 (5단계)
- 지금은 1초 궤적을 다 실행한 뒤 다음을 예측합니다. Gate가 실행 중인 궤적에 새 궤적을 받지 않기 때문입니다(README 7절).
- LeRobot 비동기 추론(실행 중 다음 예측)은 SmolVLA에서 작업 시간을 약 2배 줄였습니다. ACT는 예측이 짧아(약 100 ms) 같은 방식이 맞습니다.
- 시간 앙상블(`--policy.temporal_ensemble_coeff`, `n_action_steps=1`)은 매 스텝 예측해 겹치는 값을 평균합니다. 동작은 부드럽지만 Gate 스트림 입력이 필요합니다.
- RTC(실시간 청킹)는 확산·플로 모델용이라 ACT에는 해당하지 않습니다.

## 근거 자료
- [Sim-and-Real Co-Training (RSS 2025)](https://arxiv.org/abs/2503.24361) · [프로젝트 페이지](https://co-training.github.io): 실물 20 + 시뮬 1,000, 시뮬 비율 99%가 그 작업에서 최적, 반반은 낮음
- [From 12 to 200 Demonstrations: ACT, Diffusion Policy, SmolVLA, π0.5 on a Low-Cost Arm](https://arxiv.org/pdf/2610.37170)
- [Benchmarking VLA Models on SO-101](https://arxiv.org/html/2606.08881v2)
- [ManiBox: 박스 입력 정책, 시뮬 학습 후 실물 바로 적용](https://arxiv.org/html/2411.01850v2)
- [ACT 원 논문](https://arxiv.org/pdf/2304.13705) · [Hugging Face 비동기 추론](https://huggingface.co/blog/async-robot-inference) · [RTC](https://arxiv.org/abs/2506.07339)

수치는 대부분 SO-100/101 같은 다른 저가형 팔과 다른 작업에서 나온 값입니다. 우리 로봇에서는 6단계 평가로 확인합니다.

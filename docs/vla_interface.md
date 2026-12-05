# VLA 입출력 규격 (State · Action · 실행 경로)

기준: 2026-12-04 develop. 코드가 바뀌면 이 문서도 같이 고친다.
근거 파일: `learning/actions.py`, `learning/policy.py`, `learning/ros_policy.py`, `ros2/control/recycle_vla/` (어댑터), `docs/mission_spec_v1.md` §8.

## 1. 모델

| 항목 | 값 |
|---|---|
| 종류 | `policy.py --kind vla`: **SmolVLM2-500M-Video-Instruct (고정, rev 4cde9d2)** + Waffle 행동 헤드 (행동 축마다 257 구간, RT-2 방식) |
| 체크포인트 | `learning/checkpoints/waffle-hf-vla.pt` (upstream waffle-mpx-lyrical, Hugging Face OpenMANIPULATOR-X 집기 시연으로 학습) |
| 영상 전처리 | `single-512` (긴 변 512, 분할 없음). 체크포인트에 기록된 값과 다르면 로드 거부 |
| 지시문 | `--instruction` (어댑터 `policy_instruction: pick_and_place` 와 같아야 함, `require_instruction_match`) |
| 성능 기록 | upstream 평가 Isaac 블록 집기 0/8 → **지금은 '접근' 역할만** 실물에 씀 |

LeRobot SmolVLA 같은 다른 VLA 로 바꾸면 아래 State·Action 규격을 처음부터 다시 맞추고 다시 학습해야 한다 (자동 호환 없음).

## 2. 입력 (State)

`learning/actions.py` 스키마 **`waffle-twist-joint-position-v1`**, 7 차원:

| 순서 | 이름 | 단위 | 출처 (ros_policy.py) | 정규화 범위 [LOW, HIGH] |
|---|---|---|---|---|
| 0 | `linear_m_s` | m/s | `/odom` twist.linear.x | [−0.12, 0.12] |
| 1 | `yaw_rad_s` | rad/s | `/odom` twist.angular.z | [−0.65, 0.65] |
| 2 | `joint1` | rad | `/joint_states` | [−0.9π, 0.9π] |
| 3 | `joint2` | rad | `/joint_states` | [−0.57π, 0.5π] |
| 4 | `joint3` | rad | `/joint_states` | [−0.3π, 0.44π] |
| 5 | `joint4` | rad | `/joint_states` | [−0.57π, 0.65π] |
| 6 | `gripper_left_joint` | m | `/joint_states` | [−0.010, 0.019] |

- 정규화: `2·(x − LOW)/(HIGH − LOW) − 1` 후 [−1, 1] 로 자름 (`normalized()`).
- 영상: `/camera/color/image_raw` (rgb8/bgr8 → RGB), 손목 D435 (팀 URDF 12-02 부터 손목. 체크포인트는 손목 영상으로 학습되지 않음).
- 샘플 주기 `--hz` 기본 5 Hz. 영상·관절·odom 은 message_filters 로 묶음.

### 정규화 범위와 지금 한계의 차이 (바꾸지 않음, 기록만)
| 관절 | 정규화 범위 (체크포인트) | 지금 URDF (#21) | 실물 |
|---|---|---|---|
| joint2 하한 | −0.57π = −1.791 | **−2.15** | 휴식 자세 −2.066 → 정규화 −1 로 잘림 |
| joint3 상한 | 0.44π = 1.382 | **1.65** | 휴식 자세 1.517 → +1 로 잘림 |
| joint4 하한 | −0.57π | **−1.30** (손목 브라켓) | — |
| 그리퍼 하한 | −0.010 | **−0.015** | 빈손으로 닫으면 −0.010 에서 멈춤 (12-03 실측) |

정규화 범위를 바꾸면 체크포인트가 학습한 입력 분포와 달라지므로 **재학습 전에는 바꾸지 않는다.**
휴식 자세처럼 범위 밖 상태는 잘린 값으로 들어가므로, VLA 창은 운반·기준 자세처럼 범위 안 자세에서 연다.

## 3. 출력 (Action)

같은 7 차원·같은 순서·같은 단위, **절대 목표값** (관절 위치·그리퍼 위치·바퀴 속도). 델타가 아니다.
- `ros_policy.py` (`--execute` 없이) 가 `/learning/predicted_action` (sensor_msgs/JointState, `header` = 영상 header, `name` = NAMES) 으로 원출력만 낸다.
- `--execute` 로 직접 `cmd_vel`·`arm_controller/joint_trajectory` 에 내는 방식은 **실물에서 쓰지 않는다** (어댑터가 그런 발행자가 있으면 창 열기를 거부).
- 한 번에 한 걸음 (action chunk 아님). 추론 0.45 s 초과·관측 나이 [−0.1, 0.45) 밖이면 실행기 스스로 버림.

## 4. 어댑터 (`recycle_vla`, 실물 실행 경로)

```
ros_policy.py ──/learning/predicted_action──► vla_adapter ──/safety/arm|gripper/follow_joint_trajectory──► Safety Gate ──► 컨트롤러
mission ──/vla/enable (창 열기·pre-grasp 목표)──►        └──/vla/result (reached | timeout | stopped | rejected)──► mission
                                                           └──/vla/decision (판정 기록 JSON) + <log_dir>/<run_id>.jsonl
```

| 단계 | 규칙 (`config/vla_adapter.yaml`) |
|---|---|
| 창 | `/vla/enable` 로 열고 닫음. 실물 허용 역할 `approach` 만 (`real_robot_roles`). 창 밖 원출력은 기록만 |
| 형식 | 이름·순서가 NAMES 와 같고 7 개, 모두 유한, 관측 나이 [−0.1, 0.5) s, 같은 창에서 직전 판정 관측보다 stamp 가 뒤 (중복·역순 거부, PR #41), joint_states 0.5 s 안 |
| 바퀴 | 항상 보내지 않음. 0 이 아니면 거부로 기록 |
| 그리퍼 | approach 에서는 명령 안 함 (열림 유지), 닫기 후보는 거부 |
| 팔 | 목표가 범위·바닥·keepout(손목 카메라 포함) 검사를 통과해야 함. **범위 밖이면 자르지 않고 거부.** 통과하면 한 걸음 ≤ 0.07 rad, 0.5 s, 간격 ≥ 0.5 s |
| 끝 | reached = FK 로 pre-grasp 오차 ≤ 15 mm / timeout 20 s / stopped (걸음 3 s 초과, E-stop, Gate stop, 시계 어긋남, enable=false) / rejected (연속 10 회 거부) |
| Gate | 모든 걸음은 Gate 를 지남 (관절 한계·속도·충돌 근사·heartbeat). 어댑터 검사와 같은 설정 파일 |

## 5. 미션 연결 (구현: `recycle_control_master/src/pick/vla_approach.cpp`, 상세 [mission_spec_v1.md](mission_spec_v1.md) §8-1)

`Pick/MOVE_ARM_TO_PREGRASP` 에서 control_master 가: 계산으로 pre-grasp 목표를 구함 → `/vla/enable` → `/vla/result` → (reached) 팔 멈춤 확인 →
**pre-grasp 에서 이어서 계산 집기** (`start_from_pregrasp`). 창은 control_master 만 연다 (어댑터 `safe_publishers`).
켜는 파라미터는 `mission.yaml` `control_master:` 구역 `use_vla_approach` (기본 false) — 평가 회차(`run_kind: eval`)는 이 값과 무관하게 켜고,
`/vla/enable` 이 없으면 회차 시작을 거부한다. timeout 은 `vla_approach.max_attempts` (2) 안에서 다시,
연습 회차만 `vla_fallback_in_practice: true` 일 때 계산 집기로 대체(개입 `vla_fallback` 기록). 실행 순서는 [team_guide.md](team_guide.md) 3절 5).

## 6. 재학습할 때 맞출 것
- 손목 D435 영상으로 시연 녹화 (`ros_policy.py --record`) — 지금 체크포인트는 손목 시점이 아님
- 정규화 범위를 지금 한계(위 표)로 바꿀지 결정 → 스키마 이름을 바꿔(`…-v2`) 옛 체크포인트와 섞이지 않게
- 물품: 코카콜라 250 ml 캔 50×130, 몬스터볼 소다 220 ml 몸통 48, 초코에몽 190 ml 45×33×120 mm (12-03 실측)
- 재계산: `tools/metrics` 의 VLA 재계산(`vla_recompute`)이 같은 판정 코드로 bag 을 다시 판정

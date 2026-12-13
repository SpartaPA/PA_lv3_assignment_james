# recycle_vla — VLA 어댑터

저장소 `learning/ros_policy.py` (upstream 에서 가져온 VLA 실행기, SmolVLM2-500M + 행동 헤드)가 내는 행동 후보를 받아서, Safety Gate와 같은 검사 코드로 판정합니다.
통과한 후보만 Gate 입력으로 보냅니다. 판정 기준은 `docs/mission_spec_v1.md` §8입니다.
VLA가 맡는 동작은 **접근**(관측 자세 → pre-grasp)뿐입니다.

**정책은 단일 작업입니다.** upstream 체크포인트는 `pick_and_place` 한 가지 지시로 학습됐습니다. 사람의 지시문("캔 수거해줘")은
VLA에 들어가지 않습니다. 어떤 물품을 집을지는 VLM 대상 선택과, 그 물품 위치로 미션이 계산해 넘기는 pre-grasp 목표가 정합니다.
미션 기록(`vla_approach` 줄)에는 지시 원문(`run_instruction`)과 보낸 지시(`policy_instruction`)를 둘 다 남깁니다.

- 입력: `/learning/predicted_action` (`sensor_msgs/JointState`, 7개 값 = `actions.py` NAMES, header = 영상 stamp)
- 창: `/vla/enable` (`recycle_interfaces/srv/VlaEnable`)로 엽니다. 창이 닫혀 있는 동안 들어온 후보는 기록만 하고 보내지 않습니다.
- 출력: `/safety/arm/follow_joint_trajectory`, `/safety/gripper/follow_joint_trajectory` (Gate 액션 입력).
  출력 이름이 `/safety/`로 시작하지 않으면 노드가 시작하지 않습니다.
- 판정은 성분별로 합니다.
  - 바퀴: 0이 아니면 거부로 기록합니다(`base_not_allowed_in_approach`).
  - 그리퍼: 접근 중에는 닫기 후보를 거부합니다.
  - 팔: [목표 검사]로 관절 한계, 바닥(FK), overshoot를 봅니다. [걸음 검사]로 keepout과 경로를 봅니다.
  - 범위 밖 후보는 **잘라서 보내지 않고 거부**합니다.
- 완료: `end_effector_link`와 pre-grasp 목표 사이 오차가 `pos_tolerance_m`(기본 15 mm) 이하이면 `reached`입니다. 시간 상한은 기본 20 s입니다.
- 기록: `/vla/decision`(JSON), `/vla/result`, 그리고 `<log_dir>/<mission run_id>/vla.jsonl`.
  `window_open`(역할·관절·pre-grasp·검사값)과 step(원출력·`joint_state`·`joint_state_age_s`·`now_sec/now_nanosec`)은 `/vla/decision` 에도 나오므로
  bag 만으로 `ros2 run recycle_vla vla_recompute <jsonl> --urdf <urdf>` 가 판정을 다시 계산합니다 (`tools/metrics/replay_check.py` 가 부름).
  미션 회차가 진행 중(`/mission/status` run_active)이면 그 회차 폴더(`mission.jsonl` 옆)에 쓰고, 아니면 `no_run/vla.jsonl`에 씁니다.
  `log_dir`이 비어 있으면 mission과 같은 규칙으로 `$LV3_RUN_DIR`, 그것도 없으면 `~/lv3_runs`를 씁니다.
  Gate 이벤트는 `source_stamp`(어댑터가 보낸 `header.stamp`)로 걸음과 맞춰 `match: source_stamp`로 기록합니다.
  요약은 `python3 sim/vla_summary.py <vla.jsonl> [창 run_id]`로 봅니다.
  요약에는 관측 지연 p50/p95가 포함됩니다.

## 실물에서 실행 (approach 역할만 허용)

**ros_policy 는 반드시 `--execute` 없이, 그리고 명령 토픽을 `/vla/blocked/*` 로 돌려서 띄운다.**
카메라는 기본으로 `/camera/color/image_raw/compressed` 를 받는다 (Wi-Fi 대역. Isaac 에서만 `--raw`).
어댑터도 실물(`use_sim_time` false)이면 `compressed:=auto` 로 `/compressed` 를 받아 첫 걸음·거부 영상을 `.jpg` 그대로 저장한다 (시뮬은 raw → `.ppm`).
`--execute`가 없어도 ros_policy는 `cmd_vel`과 `arm_controller/joint_trajectory` 발행자를 만듭니다.
그래서 remap이 없으면 어댑터가 창 열기를 거부합니다. 창을 열기 전에 명령 토픽의 발행자를 검사하기 때문입니다.

```bash
# 1) VLA 실행기 (GPU 가 있는 PC). 저장소의 learning/ 폴더에서 (저장소 = 작업 공간 배치면 $WAFFLE_WS, ~/lv3_ws 안에 받았으면 ~/lv3_ws/PA_lv3_assignment_james)
cd $WAFFLE_WS/learning
python3 ros_policy.py --policy checkpoints/waffle-hf-vla.pt --instruction pick_and_place --hz 5 \
  --trace /tmp/vla_trace.jsonl \
  --ros-args -r cmd_vel:=/vla/blocked/cmd_vel \
             -r arm_controller/joint_trajectory:=/vla/blocked/arm \
             -r gripper_controller/joint_trajectory:=/vla/blocked/gripper

# 2) 어댑터 (instruction 은 위 --instruction 과 같게)
ros2 launch recycle_vla vla_adapter.launch.py instruction:=pick_and_place

# 3) 관측 자세에 선 뒤 접근 창 열기 (pre-grasp 목표는 base_footprint 기준 손끝 위치 [m])
ros2 service call /vla/enable recycle_interfaces/srv/VlaEnable \
  "{run_id: real01, instruction: pick_and_place, role: approach, has_pregrasp_target: true,
    pregrasp_target: {x: 0.25, y: 0.0, z: 0.12}, pos_tolerance_m: 0.015, timeout_s: 20.0, enable: true}"
ros2 topic echo /vla/result --once     # reached | rejected | timeout | stopped
```

파이썬 환경: `ros_policy.py` 는 `rclpy` 와 `torch`·`transformers` 를 한 파이썬에서 씁니다. `learning/requirements.txt` 에는 torch 가 없고
("Isaac Lab 3 PyTorch 환경에 추가") docker·Isaac 없이 맞추는 절차는 아직 문서화되지 않았습니다. 미션과 함께 쓰는 전체 순서는 [docs/team_guide.md](../../../docs/team_guide.md) 3절.

### 시계 동기화 (chrony) 확인

어댑터는 관측 나이(받은 시각 − 영상 stamp)를 0.5 s로 제한합니다. 창을 연 뒤 처음 3개 후보에서 이 값의 중앙값이 −0.1 s보다 작으면
"clock skew, check chrony"로 창을 닫습니다. 실행 전에 로봇(Pi)과 VLA PC **둘 다**에서 확인하세요.

```bash
chronyc tracking | grep -E 'System time|Leap status'   # System time 오프셋이 수 ms 이내, Leap status: Normal
```

## 시뮬레이션 (작성자 PC 전용 (Isaac))

미션과 연결하려면 `VLA_APPROACH=1 sim/console.sh` 뒤 `sim/vla.sh --serve` (창은 control_master 가 PICK 직전에 엽니다, `docs/mission_spec_v1.md` §8-1).
단독 시험은 `sim/vla.sh --target X,Y,Z`를 실행하면 실행기(원출력만 냄)와 어댑터를 함께 띄우고 창을 엽니다.
예전 직접 모드는 `--direct`이며, Gate 스트림 모드가 켜져 있어야 하고 sim에서만 씁니다.

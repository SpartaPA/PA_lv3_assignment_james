# papimon 미션 디버깅 가이드 (2026-12-11)

회차가 이상할 때 **어느 단계에서 틀어졌는지**부터 찾는다. 단계마다 볼 로그 문구, 데이터, 알려진 원인을 적었다.

## 0. 설정이 한 곳인지 (가장 먼저)
- 미션 설정은 `ros2/mission/recycle_mission/config/mission_papimon.yaml` **하나**뿐이다.
  - `~/lv3_runs/mission_papimon.yaml`은 이 파일로 가는 링크다.
  - 탐지 설정: `tools/act_pick/cfg/act_pick_papimon_real_v7c.yaml`
  - 집기 인자: `tools/act_pick_pa22/pick_robot.sh`의 `ARGS`
  - Nav2·AMCL: `ros2/control/recycle_navigation/config/nav2_params.yaml`
  - Pi 제어 주기: Pi의 `~/lv3_ws/PA_lv3_assignment_james/ros2/platform/recycle_bringup/config/hardware_controller_manager.yaml` (30 Hz)
- 실행 스크립트는 `tools/papimon_run/`에 있고, `~/lv3_runs/*`는 그 파일로 가는 링크다.
- `up` 뒤 `preflight`에 "실제로 읽은 미션·탐지 값" 항목이 있다. ✗면 수정이 적용되지 않은 상태로 시험하는 것이다.
- 12-11 교훈: `go`가 12-09 생성본을 계속 읽어 하루치 yaml 수정이 적용되지 않았다. 값이 의심되면 `ros2 param get /mission_master <키>`로 실제 값을 본다 (domain 27).

## 1. 기동·준비
| 증상 | 볼 곳 | 원인·처리 |
|---|---|---|
| up에서 papimon 연결 안 됨 | `~/.papimon_ip`, `ping` | 대개 Pi 부팅 지연. IP는 10.2.170.114 |
| 첫 go가 "mission status 못 받음" | go 출력 | 원인 미확정. 대기 45 초로 늘림. 재발하면 출력 원문을 기록 |
| 위치가 처음부터 틀림 | `match.py` 점수 | 60% 미만이면 자동으로 /initialpose, 40% 미만이면 막음 |

## 2. 관측 (Search)
- 로그 문구
  - `전체 스캔: 정면(joint1 …) 먼저`
  - `팔만 사용 (search_arm_only)`
  - `[지도] can(x,y) 장축 …`
  - `detect_recall cls=… added=N`
  - `관측 직전 위치 보정: …`
- **차체가 움직이면**: `팔만 사용` 로그가 없으면 설정이 미적용이거나, 수거함을 못 찾아 `start_bin_locate`(0.8 m 후진)로 간 것이다.
- **보이는 물체를 지도에 안 넣으면**
  1. `act_pick_server` 로그 `dropped`: 우리 필터가 버린 것 (`wide`·`motion_or_pick`·`range`)
  2. `dropped`가 비어 있고 박스도 없으면 Lens가 놓친 것. `detect_recall added`가 0인지 본다.
  3. 바로 앞 바닥은 그리퍼에 가려 안 보인다. 근거리 자세(`look_pose_count 2`)로 봤는지 확인한다.
- **같은 물체가 둘로 보이면**: `merge_radius_m 0.25`, recall 중복(IoU<0.3이면 추가)
- **오탐이 지도에 오래 남으면**: `forget_misses 40`, `confirm_observations 1`, 크기 검사 꺼짐 탓이다.

## 3. 위치 (AMCL)
- 증상: RViz에서 벽이 겹치거나 돌아가 보이고, 물체 위치가 몇 cm 밀린다.
- 볼 곳
  - `amcl_refine` 로그 `위치 보정: 일치도 a% → b%`, `위치 보정 안 함`
  - bag의 `/tf`(map→odom)
- 분석: bag으로 라이다-지도 벽 일치도를 시간순으로 본다 (스크립트는 `/tmp/refine_test.py`. 사라졌으면 아래 bag 분석 방법으로 다시 만든다). 99%면 정상, 85% 미만이면 틀어짐이다.
- 알려진 원인
  - 제자리 장시간 회전 (12-11 18:47, 60 초 1240°) → `goto_step` 허용각 수정
  - AMCL 갱신 조건이 느슨함 → 수정

## 4. 주행 (Drive)
- 로그 문구
  - `전역 경로 N 점 → 웨이포인트 M 개 추종`
  - `5 s 동안 못 움직임` → 재계획
  - `장축 없이 일반 접근으로`
- **제자리에서 빙빙 돌면**: bag의 `/cmd_vel` angular.z 적분과 `/odom` yaw 변화를 비교한다. 짧은 목표(0.2~0.5 m)에서 생겼다.
- **BLOCKED / 경로 없음**: costmap 팽창(0.10), 물체 장애물층(`items_inflation` 0.05)

## 5. 집기 (Pick)
- 로그 위치
  - `~/lv3_runs/pick_handover/pick_HHMMSS.log`: Lens 결과, `END …`
  - `tools/act_pick_pa22/act_runs/<시각>/`: `lens_view*.jpg`, `lens_overlay*.jpg`, `log.jsonl`
- **"집기 포기 (집기 쪽이 실패로 답함)"**는 결과일 뿐이다. 진짜 이유는 pick 로그의 `END HOLD(...)`에 있다.

| 결과 | 원인 |
|---|---|
| `HOLD(target_wrong_class)` | Lens 종류 재검증 불일치. 12-11에 끔 (`--trust-lens --no-verify-class`) |
| `HOLD(target_absent)` | 물체 앞에서 Lens가 못 찾음. 3 프레임 재시도. 사진으로 물체가 화면에 있었는지 확인 |
| `HOLD(measure)` / `NO reachable grasp` | IK 도달 불가. 접근 위치나 거리 문제 |
| `target_far` | 원래는 wrong_class까지 이 이름으로 표시됐다 (반환코드 4). pick 로그로 구분한다 |

- **위험**: 재검증을 끄면 그리퍼를 물체로 잡을 수 있다 (12-09 전례). 사진에서 박스가 화면 하단 중앙에 있으면 의심한다.
- 반복 실패: `max_retries 99`, 연속 실패 정지 꺼짐 → 오탐이면 같은 자리를 계속 시도할 수 있다.

## 6. 수거함 (Place)
- `수거함 X 추정: (x,y,yaw) ← 추정`: 두 개로 세 번째를 추정한 것이다. 슬롯 순서 `bin_slot_order` [can, pet, carton]이 오늘 경기장과 맞는지 확인한다.
- 수거함을 못 찾으면 `start_bin_locate`(0.8 m 후진)로 간다.

## 회차 뒤 분석 순서 (매 회차)
1. 감시 로그: `~/lv3_runs/watch/*.log`
   - `[경고]`, `[오류]`, `실패`, `HOLD`, `포기`, `연속 실패`
   - `[기록] run_end`의 outcome과 reason
2. pick 로그와 act_runs 사진 (집기 실패마다)
3. bag 분석
   - `~/lv3_runs/run_bags/<HHMMSS>_mission/*.mcap`을 /tmp로 복사한다.
   - `bash -c "source /opt/ros/lyrical/setup.bash; ros2 bag reindex -s mcap <dir>"`
   - `source ~/lv3_ws/install/setup.bash` 뒤 python `rosbag2_py`로 읽는다.
   - 들어 있음: `/rosout`(WARN 이상), `/odom`, `/scan`, `/cmd_vel`, `/tf`, `/tf_mission`, `/recycle/objects`, `/perception/object_map`, `/joint_states`, `/control/status`, `/perception/status`
   - 없음: 카메라 영상, costmap
4. 결과는 `tools/papimon_run/change_log.md`에 남긴다.

## 아직 확인 안 된 것 (다음 회차에서 볼 것)
- [ ] develop 병합(0ab17e9)으로 바뀐 것: 정밀 이동 0.10→0.20 m/s·회전 0.5→1.0 rad/s (drive_speed.yaml), 스캔 겹침 0.15→0.08, 원래 자세 재관측 생략, 둘러보기 팔 0.55 rad/s, Lens 분류 프롬프트 합침. 접근 정렬이 나빠지면 drive_speed.yaml real.precise_* 부터 되돌린다
- [ ] `amcl_refine` 실제 동작: 로그와 bag 일치도
- [ ] `팔만 사용`이 동작해 관측 중 차체가 정지하는지
- [ ] 근거리 두 자세 관측에서 바로 앞 물체가 보이는지
- [ ] `detect_recall added` 횟수와 관측 시간 증가
- [ ] trust-lens로 그리퍼 오인이 생기는지
- [ ] 수거함 추정 정확도
- [ ] 장축 방향 접근 성공 사례
- [ ] 첫 go 실패 재발 여부

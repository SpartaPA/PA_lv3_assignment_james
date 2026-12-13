# control_master 상태 (/control/status, 4 Hz). mission_master 의 회차 시작 검사가 읽는다 (R10 heartbeat·VLA 준비·odom·scan).
std_msgs/Header header
bool mission_alive            # mission 생존 신호 (/mission/status) 가 mission_lease_s 안에 옴 (R5)
bool heartbeat_active         # /safety/heartbeat 를 지금 내는 중 (publish_heartbeat 이고 mission_alive)
bool estop_latched            # /safety/estop 을 받은 뒤 아직 해제 안 됨 (새 goal REJECT, 재개 없음)
bool odom_ok                  # /odom 신선
bool scan_ok                  # /scan 신선 (require_scan=false 면 true)
bool arm_ready                # /arm_task 액션 서버 있음
string active_goal            # "" | Drive | Pick | Place | Recover (활성 goal 하나만, R3)
string active_step            # 활성 goal 의 단계 (feedback.step)
bool holding_known            # /manipulation/holding 을 받은 적 있음
bool holding
bool vla_window_open          # VLA 창 열림 (Drive REJECT, R8)
bool vla_settle_pending       # VLA 창 뒤 팔 멈춤 확인 전 (Drive REJECT)
bool vla_use_param            # use_vla_approach (평가 회차는 mission 이 이 값과 상관없이 켠다)
bool vla_enable_ready         # /vla/enable 서비스 있음
string vla_not_ready          # pre-grasp 계산기 준비 안 된 사유 ("" = 준비됨)
uint16 last_reject_code       # 마지막 REJECT 사유 (FailureCode: BUSY·INTERLOCK·SAFETY_STOP·LEASE_EXPIRED·INVALID_GOAL)
string last_reject_reason
# 마지막 REJECT 가 어느 goal 인지 (mission 의 action client 가 거부 직후 seq·run_id 로 찾아 실패 사유·code 로 쓴다).
# REJECT 할 때마다 이 메시지를 바로 한 번 더 낸다
string last_reject_action     # Drive | Pick | Place | Recover
uint32 last_reject_seq        # 거부한 goal 의 seq
string last_reject_run_id     # 거부한 goal 의 run_id
uint32 reject_count           # 시작 뒤 REJECT 수 (같은 seq 가 다시 와도 새 거부로 알 수 있게)

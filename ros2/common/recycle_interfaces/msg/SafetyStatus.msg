std_msgs/Header header
bool estop_latched
bool heartbeat_ok
bool heartbeat_required   # require_heartbeat 설정 (true 면 /safety/heartbeat 가 끊길 때 정지)
bool joint_state_ok
bool arm_busy
string last_reason

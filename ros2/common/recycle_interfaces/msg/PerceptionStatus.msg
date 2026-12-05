# perception_master 상태 (/perception/status, 4 Hz). mission_master 가 생존 확인에 쓴다
# (회차 시작 검사·진행 중 goal 동안 신선도 — DDS 의 action server_is_ready 가 서버 사망을 늦게 알리는 것을 보완).
std_msgs/Header header
string active_goal            # "" | SearchObject | ObserveCheck

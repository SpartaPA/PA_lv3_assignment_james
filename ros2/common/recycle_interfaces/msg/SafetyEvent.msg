# Safety Gate 판단 기록. rosbag 으로 "원출력 → 실제 명령" 을 재현하는 데 쓴다.
std_msgs/Header header
string channel   # base | arm | gripper | estop | heartbeat
string verdict   # accept | clip | reject | stop
string reason
string request   # 들어온 명령 요약
string command   # 실제로 내보낸 명령 요약 (reject 면 비어 있음)
# ---- 팔·그리퍼 궤적 요청 추적 (VLA 어댑터 등 요청자가 자기 명령과 맞춰 보는 데 쓴다). 바퀴·E-stop 이벤트는 기본값.
# 들어온 궤적 요청(액션 goal · 토픽 메시지 · 스트림 걸음) 하나마다 Gate 가 accept 또는 reject 이벤트를 반드시 하나 남긴다
# (스트림도 생략·간추림 없음). 같은 요청의 뒤따르는 stop 이벤트(취소·abort·끊김)도 같은 seq 를 쓴다.
# 그래서 stop 은 요청당 둘 이상일 수 있다. 예: 스트림이 끊기면 "연속 명령 끊김" stop 이 먼저 나오고, 하위 goal 이
# 취소되어 끝날 때 "취소됨" stop 이 같은 seq 로 한 번 더 나온다. seq 로 묶을 때는 accept/reject 하나 + stop 0~2 개로 본다.
# 주의: 이 필드들을 추가하면서 메시지 정의(타입 해시)가 바뀌었다. 이전 버전으로 녹화한 bag 의 /safety/events 는
# 새 타입으로 디코딩되지 않는다 (이전 코드로 재생하거나 다시 녹화).
uint64 seq                                  # Gate 가 받은 궤적 요청 순번 (노드 시작 후 1 부터, 채널 공통). 0 = 요청과 무관
builtin_interfaces/Time source_stamp        # 들어온 JointTrajectory.header.stamp 그대로 (요청자가 넣은 값)
string source                               # action | topic | stream (요청 경로)
string[] joint_names                        # 요청 궤적의 joint_names
float64[] positions                         # 요청 궤적 마지막 점 positions (joint_names 순, 없으면 빈 배열)

# VLA 실행 창 하나의 결과 (/vla/result). 기준: docs/mission_spec_v1.md §8
std_msgs/Header header
string run_id
string role
string instruction
string outcome          # reached (손끝이 pre-grasp 목표 오차 안) | rejected (연속 거부) | timeout | stopped
string reason
uint32 steps            # 창 안에서 받은 원출력 수
uint32 accepted         # 검사 통과 (보냄 + 보낼 것 없음)
uint32 sent             # Gate 로 보낸 걸음 수
uint32 rejected         # 어댑터 검사 거부 (팔 후보 또는 형식)
uint32 gate_rejected    # Gate 가 거부한 걸음 수
uint32 busy             # 직전 걸음 실행 중이라 건너뛴 원출력 수
uint32 converged        # 모델 목표가 현재 자세에 머문 구간 수 (완료 아님, 기록용)
float64 final_ee_error_m  # 창이 닫힐 때 pre-grasp 목표까지 손끝 오차 (목표 없거나 모르면 -1)
float64 duration_s

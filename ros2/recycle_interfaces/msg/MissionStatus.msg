std_msgs/Header header
string state
string target_class
uint32 cycle
uint32 succeeded
uint32 failed
string message
# 회차 (run): 지시 하나 = 회차 하나 (/mission/collect, /mission/start 가 받아들여 시작될 때). 뒤에 덧붙인 필드.
# 회차 조건 (run_kind·test_type·env·mission_version·input_source)·설정 지문은 /mission/run_log 의 run_start 줄에만.
# run_kind 는 run_id 에도 들어 있다 (<시각>-<run_kind>-<번호>).
string run_id          # 진행 중이거나 마지막 회차. 아직 없으면 ""
bool run_active        # 회차 진행 중
string run_outcome     # 진행 중이면 "", 끝나면 success | fail | unconfirmed | aborted | hold | cycle_limit
uint32 interventions   # 이 회차의 사람 개입 수 (>0 이면 자율 성공에서 제외)

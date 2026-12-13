std_msgs/Header header
# 미션 3계층 (mission_logic.hpp). 상위 Mission → 중위 Task → 하위 Action
string state           # 상위 Mission: IDLE | RUN | COMPLETE | ERROR (COMPLETE 의 이유는 run_outcome, VLM 보류는 hold)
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
# 3계층의 Task·Action 과 Drive 목표 (뒤에 덧붙인 필드). state 가 RUN 이 아니면 셋 다 ""
string task            # 중위 Task: Search | Drive | Pick | Place | Fail | Retry
string action          # 하위 Action: 예) DETECT_ITEMS, FOLLOW_PATH, MOVE_ARM_TO_PREGRASP, CONFIRM_IN_BIN (없으면 "")
string drive_target    # Drive 의 목표: OBJECT (물체 앞 standoff) | BIN (수거함 앞). 그 밖 Task 는 ""
ObjectTarget target_geometry  # 현재 목표 좌표와 바닥 장축 (활성 목표가 없으면 빈 값)

# VLM 대상 선택 후보 하나 (SelectTarget.srv). mission 이 아크릴 벽 반사 필터를 통과시킨 것만 넣는다.
uint32 id                       # 후보 번호 (영상에 그릴 번호, 1 부터)
string class_name               # 탐지기가 낸 종류 (can | pet | carton). VLM 에는 참고로만 준다
float32 score                   # 탐지 점수 평균
uint32 observations             # 합친 관측 수
geometry_msgs/Point position    # SelectTarget.frame_id 기준 [m] (탐지기 물체 중심 추정)
# 컬러 영상의 탐지 상자 [px] (최근 프레임). 모르면 -1 → VLM 노드가 position 을 영상에 투영해 상자를 만든다
int32 u_min
int32 v_min
int32 u_max
int32 v_max

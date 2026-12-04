# 관측으로 정한 물체 하나 (Perception → Mission → Control). 관측 묶음(ObservationMerger Cluster) 의 평균.
string class_name                  # can | pet | carton
geometry_msgs/PoseStamped pose     # 위치 평균 (position.z = 높이 평균). header.frame_id = odom,
                                   # header.stamp = 이 값을 만든 시각. orientation 은 쓰지 않음 (w=1)
float64 confidence                 # 탐지 점수 평균
uint32 observations                # 묶인 관측 수
float64 position_std_m             # sqrt(var_x + var_y)

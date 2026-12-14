cmake_minimum_required(VERSION 3.20)
project(recycle_solo)

# clangd 가 쓸 compile_commands.json 을 build/ 에 만든다
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(control_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(image_transport REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc highgui aruco)
find_package(Eigen3 REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(nav2_msgs REQUIRED)

# 팔·그리퍼 명령 + 자세 파일 (여러 노드가 같이 쓴다)
add_library(recycle_solo_arm
  src/arm_client.cpp
  src/pose_store.cpp
)
target_include_directories(recycle_solo_arm PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(recycle_solo_arm PUBLIC
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  ${sensor_msgs_TARGETS}
  ${control_msgs_TARGETS}
  ${trajectory_msgs_TARGETS}
  yaml-cpp::yaml-cpp
)

# teach 노드: 키보드로 자세 기록·재생 (실물 검증 1단계 집기 단독)
add_executable(teach_node src/teach_node.cpp)
target_link_libraries(teach_node recycle_solo_arm)

# 깊이 탐지 노드: 손목 카메라 깊이로 로봇 앞 물체 위치·긴 축·높이 (실물 검증 2단계 화면 맞춤)
add_executable(depth_object_node src/depth_object_node.cpp)
target_link_libraries(depth_object_node
  rclcpp::rclcpp
  image_transport::image_transport
  cv_bridge::cv_bridge
  tf2::tf2
  tf2_ros::tf2_ros
  tf2_eigen::tf2_eigen
  ${geometry_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${OpenCV_LIBS}
  Eigen3::Eigen
)

# 영상 보기 노드: 손목 카메라 컬러 영상 (압축) + 가운데 십자선. look 자세 맞출 때
add_executable(camera_view_node src/camera_view_node.cpp)
target_link_libraries(camera_view_node
  rclcpp::rclcpp
  image_transport::image_transport
  cv_bridge::cv_bridge
  ${sensor_msgs_TARGETS}
  ${OpenCV_LIBS}
)

# 화면 맞춤 노드: /solo/object 가 기록한 목표에 오도록 회전·직진 (실물 검증 2단계), 선택으로 집기까지
add_executable(align_node src/align_node.cpp)
target_link_libraries(align_node
  recycle_solo_arm
  ${geometry_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  tf2::tf2
  tf2_ros::tf2_ros
)

install(TARGETS recycle_solo_arm
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
# Wi-Fi 중계 노드: 로봇 도메인 ↔ 노트북 Nav2 도메인 토픽 옮기기 (3단계 Nav2)
add_executable(wifi_relay_node src/wifi_relay_node.cpp)
target_link_libraries(wifi_relay_node rclcpp::rclcpp)

# 스캔 필터 노드: /scan 에서 자기 부품 점을 지운 /scan_nav (Nav2 용)
add_executable(scan_filter_node src/scan_filter_node.cpp)
target_link_libraries(scan_filter_node
  rclcpp::rclcpp
  tf2::tf2
  tf2_ros::tf2_ros
  ${sensor_msgs_TARGETS}
)

# 경기장 스캔 노드: 팔을 돌리며 AprilTag 수거함 → data/bins.yaml, 바닥 물체·장애물 → data/objects.yaml (3단계-2·3)
add_executable(arena_scan_node src/arena_scan_node.cpp)
target_link_libraries(arena_scan_node
  ament_index_cpp::ament_index_cpp
  recycle_solo_arm
  rclcpp::rclcpp
  image_transport::image_transport
  cv_bridge::cv_bridge
  tf2::tf2
  tf2_ros::tf2_ros
  yaml-cpp::yaml-cpp
  ${geometry_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${std_msgs_TARGETS}
  ${OpenCV_LIBS}
)

# 미션 노드: 스캔 → 집기 → 수거함에 넣기 반복 (3단계-4). Nav2 액션 + 하위 노드 실행
add_executable(mission_node src/mission_node.cpp)
target_link_libraries(mission_node
  recycle_solo_arm
  rclcpp_action::rclcpp_action
  ${nav2_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  tf2_ros::tf2_ros
  ament_index_cpp::ament_index_cpp
  ${OpenCV_LIBS}
  yaml-cpp::yaml-cpp
)

# 대상 고르기 회귀 시험 (실물 회차 데이터 test/fixtures/*.yaml): ros2 run recycle_solo target_logic_test <fixtures...>
add_executable(target_logic_test test/target_logic_test.cpp)
target_include_directories(target_logic_test PRIVATE include)
target_link_libraries(target_logic_test yaml-cpp::yaml-cpp)
install(TARGETS target_logic_test DESTINATION lib/${PROJECT_NAME})
# 사각지대 고르기 시험 (실물 SLAM 지도): ros2 run recycle_solo blind_spot_test $(ros2 pkg prefix recycle_solo)/share/recycle_solo/config/nav/arena_slam.pgm
add_executable(blind_spot_test test/blind_spot_test.cpp)
target_include_directories(blind_spot_test PRIVATE include)
install(TARGETS blind_spot_test DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY test/fixtures DESTINATION share/${PROJECT_NAME}/test)

install(TARGETS mission_node arena_scan_node teach_node depth_object_node camera_view_node align_node wifi_relay_node scan_filter_node
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)

ament_package()

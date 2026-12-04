cmake_minimum_required(VERSION 3.16)
project(recycle_mission)
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(recycle_interfaces REQUIRED)
find_package(recycle_kinematics REQUIRED)
find_package(recycle_manipulation REQUIRED)  # ArmPlanner: VLA 접근 pre-grasp 목표를 arm_task_server 와 같은 계산으로

# 순수 로직 (ROS 의존 없음)
add_library(mission_logic src/mission_logic.cpp src/cycle_log.cpp src/run_record.cpp src/grasp_check.cpp
  src/target_select.cpp src/vla_approach_logic.cpp)
target_include_directories(mission_logic PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_link_libraries(mission_logic PUBLIC recycle_kinematics::recycle_kinematics recycle_manipulation::arm_planner)

# 파라미터 선언·검사 (노드와 테스트가 같이 씀)
add_library(mission_params src/mission_params.cpp)
target_link_libraries(mission_params PUBLIC mission_logic rclcpp::rclcpp)

# VLM 대상 선택 단계 (SelectTarget 서비스 호출·반사 필터·보류 판단)
add_library(target_select_step src/target_select_step.cpp)
target_link_libraries(target_select_step PUBLIC mission_logic rclcpp::rclcpp tf2_ros::tf2_ros
  tf2_geometry_msgs::tf2_geometry_msgs ${geometry_msgs_TARGETS} ${recycle_interfaces_TARGETS})

# VLA 접근 클라이언트 (노드와 test_vla_approach_node 가 같이 씀)
add_library(mission_vla STATIC src/vla_approach.cpp)
target_link_libraries(mission_vla PUBLIC mission_logic rclcpp::rclcpp tf2_ros::tf2_ros
  tf2_geometry_msgs::tf2_geometry_msgs ${geometry_msgs_TARGETS} ${sensor_msgs_TARGETS} ${recycle_interfaces_TARGETS})

# mission_manager 노드 (클래스 하나를 Task 별 파일로 나눔, 선언 src/mission_manager.hpp).
# 실행 파일과 test_mission_hold 가 같이 쓴다
add_library(mission_node STATIC src/mission_manager.cpp src/task_search.cpp src/task_drive.cpp src/task_pick.cpp
  src/task_place.cpp src/task_fail_retry.cpp)
target_include_directories(mission_node PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src>)
target_link_libraries(mission_node PUBLIC mission_params target_select_step mission_vla
  rclcpp_action::rclcpp_action tf2::tf2 tf2_ros::tf2_ros tf2_geometry_msgs::tf2_geometry_msgs
  ${geometry_msgs_TARGETS} ${nav_msgs_TARGETS} ${nav2_msgs_TARGETS} ${sensor_msgs_TARGETS}
  ${std_msgs_TARGETS} ${std_srvs_TARGETS} ${recycle_interfaces_TARGETS})

add_executable(mission_manager src/mission_manager_main.cpp)
target_link_libraries(mission_manager mission_node)

install(TARGETS mission_logic mission_params target_select_step ARCHIVE DESTINATION lib LIBRARY DESTINATION lib)
install(TARGETS mission_manager DESTINATION lib/${PROJECT_NAME})

# VLM 선택 기록 재계산 (run_log vlm_select → 같은 판단 함수 → 재계산값, tools/metrics/recompute_vlm.py 가 대조).
# recycle_vla 의 vla_recompute 와 같이 JSON 라이브러리가 없으면 이것만 건너뛴다
find_package(nlohmann_json QUIET)
if(nlohmann_json_FOUND)
  add_executable(vlm_recompute src/vlm_recompute_main.cpp)
  target_link_libraries(vlm_recompute mission_logic nlohmann_json::nlohmann_json)
  install(TARGETS vlm_recompute DESTINATION lib/${PROJECT_NAME})
else()
  message(WARNING "nlohmann_json 없음 → vlm_recompute (VLM 선택 재계산 도구) 를 빌드하지 않음")
endif()
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_mission_logic test/test_mission_logic.cpp)
  target_link_libraries(test_mission_logic mission_logic)
  ament_add_gtest(test_run_record test/test_run_record.cpp)
  target_link_libraries(test_run_record mission_logic)
  # VLM 대상 선택: 반사 필터·판정 수 세기·보류 규칙 (ROS 없음)
  ament_add_gtest(test_target_select test/test_target_select.cpp)
  target_link_libraries(test_target_select mission_logic)
  # VLM 대상 선택 단계 (가짜 SelectTarget 서비스로 보류·시간 초과·서비스 없음)
  ament_add_gtest(test_target_select_step test/test_target_select_step.cpp TIMEOUT 60)
  target_link_libraries(test_target_select_step target_select_step)
  # mission_manager 노드 (같은 프로세스, 가짜 서비스·액션): VLM 보류 → COMPLETE(hold) 뒤 Nav·팔·바퀴 명령이 없는지,
  # 상태 메시지 3계층 (state·task·action), eval 필터 거부
  ament_add_gtest(test_mission_hold test/test_mission_hold.cpp TIMEOUT 120)
  target_link_libraries(test_mission_hold mission_node)
  target_compile_definitions(test_mission_hold PRIVATE
    MISSION_YAML="${CMAKE_CURRENT_SOURCE_DIR}/config/mission.yaml")
  # VLA 접근: pre-grasp 목표 = arm_task_server pregrasp, outcome → 사이클 처리 (평가/연습), 평가 회차 시작 거부
  ament_add_gtest(test_vla_approach test/test_vla_approach.cpp)
  target_link_libraries(test_vla_approach mission_logic)
  target_compile_definitions(test_vla_approach PRIVATE
    TEST_URDF="${CMAKE_CURRENT_SOURCE_DIR}/../../models/robot/recycle_bot.urdf"
    MANIPULATION_YAML="${CMAKE_CURRENT_SOURCE_DIR}/../recycle_bringup/config/manipulation.yaml")
  # VLA 접근 클라이언트 + 가짜 /vla/enable·/vla/result·/safety/status·arm_task_server 파라미터 (한 프로세스)
  ament_add_gtest(test_vla_approach_node test/test_vla_approach_node.cpp TIMEOUT 120)
  target_link_libraries(test_vla_approach_node mission_vla)
  target_compile_definitions(test_vla_approach_node PRIVATE
    TEST_URDF="${CMAKE_CURRENT_SOURCE_DIR}/../../models/robot/recycle_bot.urdf")

  # config/mission.yaml 의 grasp_cell 이 고정 커밋 URDF 에서 IK·KeepOut 검사를 통과하는지
  ament_add_gtest(test_mission_config test/test_mission_config.cpp)
  target_link_libraries(test_mission_config mission_params)
  target_compile_definitions(test_mission_config PRIVATE
    TEST_URDF="${CMAKE_CURRENT_SOURCE_DIR}/../../models/robot/recycle_bot.urdf"
    MISSION_YAML="${CMAKE_CURRENT_SOURCE_DIR}/config/mission.yaml")
endif()

ament_package()

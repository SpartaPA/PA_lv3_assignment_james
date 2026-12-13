cmake_minimum_required(VERSION 3.16)
project(recycle_mission_core)
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(recycle_interfaces REQUIRED)
find_package(recycle_kinematics REQUIRED)
find_package(recycle_manipulation REQUIRED)  # ArmPlanner: VLA 접근 pre-grasp 목표를 arm_task_server 와 같은 계산으로

# 공통 라이브러리 recycle_mission_core: 세 Master (mission·perception·control) 가 같이 링크한다 (공유 라이브러리, ROS 노드 없음).
#   logic/  순수 로직 (mission_logic·grasp_check·vla_approach_logic, ROS 없음)
#   params/ 파라미터 선언·검사 (mission_params, class_params)
#   select/ VLM 대상 선택 (target_select 순수 규칙 + target_select_step = SelectTarget 서비스·반사 필터·보류)
#   record/ 회차·사이클 기록 (run_record, cycle_log)
add_library(recycle_mission_core SHARED
  src/logic/mission_logic.cpp src/logic/object_map.cpp src/logic/grasp_check.cpp src/logic/vla_approach_logic.cpp
  src/params/mission_params.cpp
  src/select/target_select.cpp src/select/target_select_step.cpp
  src/record/run_record.cpp src/record/cycle_log.cpp)
target_include_directories(recycle_mission_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(recycle_mission_core PUBLIC recycle_kinematics::recycle_kinematics
  recycle_manipulation::arm_planner rclcpp::rclcpp tf2_ros::tf2_ros tf2_geometry_msgs::tf2_geometry_msgs
  ${geometry_msgs_TARGETS} ${recycle_interfaces_TARGETS})

install(DIRECTORY include/ DESTINATION include)
install(TARGETS recycle_mission_core EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp geometry_msgs tf2_ros tf2_geometry_msgs recycle_interfaces recycle_kinematics
  recycle_manipulation)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_mission_logic test/test_mission_logic.cpp)
  target_link_libraries(test_mission_logic recycle_mission_core)
  # control feedback.step ↔ Action 이름 대조 (control_master 소스 src/**/*.cpp 의 feedback("…") 를 하위 폴더까지 읽는다)
  target_compile_definitions(test_mission_logic PRIVATE
    CONTROL_SRC_DIR="${CMAKE_CURRENT_SOURCE_DIR}/../../control/recycle_control_master/src")
  ament_add_gtest(test_object_map test/test_object_map.cpp)
  target_link_libraries(test_object_map recycle_mission_core)
  # 수거함 위치 출처 (bin_source live: AprilTag 관측 / yaml)
  ament_add_gtest(test_bin_source test/test_bin_source.cpp)
  target_link_libraries(test_bin_source recycle_mission_core)
  ament_add_gtest(test_run_record test/test_run_record.cpp)
  target_link_libraries(test_run_record recycle_mission_core)
  # VLM 대상 선택: 반사 필터·판정 수 세기·보류 규칙 (ROS 없음)
  ament_add_gtest(test_target_select test/test_target_select.cpp)
  target_link_libraries(test_target_select recycle_mission_core)
  # VLM 대상 선택 단계 (가짜 SelectTarget 서비스로 보류·시간 초과·서비스 없음)
  ament_add_gtest(test_target_select_step test/test_target_select_step.cpp TIMEOUT 60)
  target_link_libraries(test_target_select_step recycle_mission_core)
  # VLA 접근: pre-grasp 목표 = arm_task_server pregrasp, outcome → 사이클 처리 (평가/연습), 평가 회차 시작 거부
  ament_add_gtest(test_vla_approach test/test_vla_approach.cpp)
  target_link_libraries(test_vla_approach recycle_mission_core)
  target_compile_definitions(test_vla_approach PRIVATE
    TEST_URDF="${CMAKE_CURRENT_SOURCE_DIR}/../../../models/robot/recycle_bot.urdf"
    MANIPULATION_YAML="${CMAKE_CURRENT_SOURCE_DIR}/../../platform/recycle_bringup/config/manipulation.yaml")
endif()

ament_package()

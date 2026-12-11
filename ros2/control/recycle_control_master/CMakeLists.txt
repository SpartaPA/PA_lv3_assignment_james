cmake_minimum_required(VERSION 3.16)
project(recycle_control_master)
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(recycle_interfaces REQUIRED)
find_package(recycle_kinematics REQUIRED)
find_package(recycle_manipulation REQUIRED)
find_package(recycle_mission_core REQUIRED)

# control_master: Drive · Pick · Place · Recover action 서버. /cmd_vel 유일 발행자 (R1), /safety/heartbeat,
# 팔 (/arm_task) · Nav2 · VLA 창 (/vla/enable). 안전 R1~R11 (node/control_master.hpp)
#   node/    노드 (ControlMaster, 실행 파일 main)
#   drive/   Task DRIVE (drive_server, nav_client, carry_guard)
#   pick/    Task PICK (pick_server, vla_approach)
#   place/   Task PLACE (place_server)
#   recover/ Task RETRY 실행 (recover_server)
#   shared/  여러 Task 공용 (base_motion, arm_client)
#   safety/  goal 받기 전 E-stop·lease·인터록 검사 (goal_server.hpp, interlock)
# include 는 src/ 기준 경로 ("drive/drive_server.hpp"). 설치 헤더 = include/recycle_control_master/<폴더>/
add_library(control_master_component SHARED src/node/control_master.cpp
  src/drive/drive_server.cpp src/drive/nav_client.cpp src/drive/carry_guard.cpp
  src/pick/pick_server.cpp src/pick/vla_approach.cpp
  src/place/place_server.cpp
  src/recover/recover_server.cpp
  src/shared/base_motion.cpp src/shared/arm_client.cpp
  src/safety/interlock.cpp)
target_include_directories(control_master_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src>
  $<INSTALL_INTERFACE:include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(control_master_component PUBLIC recycle_mission_core::recycle_mission_core
  rclcpp_action::rclcpp_action rclcpp_components::component tf2::tf2 ${nav_msgs_TARGETS} ${nav2_msgs_TARGETS}
  ${sensor_msgs_TARGETS} ${trajectory_msgs_TARGETS} ${std_msgs_TARGETS} ${std_srvs_TARGETS})
rclcpp_components_register_nodes(control_master_component "recycle_mission::ControlMaster")
add_executable(control_master src/node/control_master_main.cpp)
target_link_libraries(control_master control_master_component)

install(DIRECTORY src/ DESTINATION include/${PROJECT_NAME} FILES_MATCHING PATTERN "*.hpp")
install(TARGETS control_master_component EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS control_master DESTINATION lib/${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(recycle_mission_core rclcpp rclcpp_action rclcpp_components geometry_msgs nav_msgs nav2_msgs
  sensor_msgs trajectory_msgs std_msgs std_srvs tf2 tf2_ros tf2_geometry_msgs recycle_interfaces recycle_kinematics recycle_manipulation)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_interlock test/test_interlock.cpp)
  ament_add_gtest(test_bin_scan test/test_bin_scan.cpp)
  ament_add_gtest(test_align_pre test/test_align_pre.cpp)
  target_include_directories(test_align_pre PRIVATE src)
  ament_add_gtest(test_turn_direction test/test_turn_direction.cpp)
  target_include_directories(test_turn_direction PRIVATE src)
  target_link_libraries(test_bin_scan control_master_component)
  target_link_libraries(test_interlock control_master_component)
  # VLA 접근 클라이언트 (control_master) + 가짜 /vla/enable·/vla/result·/safety/status·arm_task_server 파라미터 (한 프로세스)
  ament_add_gtest(test_vla_approach_node test/test_vla_approach_node.cpp TIMEOUT 120)
  target_link_libraries(test_vla_approach_node control_master_component)
  target_compile_definitions(test_vla_approach_node PRIVATE
    TEST_URDF="${CMAKE_CURRENT_SOURCE_DIR}/../../../models/robot/recycle_bot.urdf")
endif()

ament_package()

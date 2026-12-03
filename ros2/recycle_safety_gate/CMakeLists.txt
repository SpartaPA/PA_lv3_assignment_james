cmake_minimum_required(VERSION 3.16)
project(recycle_safety_gate)
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(control_msgs REQUIRED)
find_package(recycle_interfaces REQUIRED)
find_package(recycle_kinematics REQUIRED)

# ROS 와 무관한 검사 로직 (gtest 대상)
add_library(safety_checks STATIC src/checks.cpp)
set_target_properties(safety_checks PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(safety_checks PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(safety_checks PUBLIC recycle_kinematics::recycle_kinematics)

add_executable(safety_gate src/safety_gate_node.cpp)
target_link_libraries(safety_gate safety_checks rclcpp::rclcpp rclcpp_action::rclcpp_action
  ${std_msgs_TARGETS} ${std_srvs_TARGETS} ${geometry_msgs_TARGETS} ${sensor_msgs_TARGETS}
  ${trajectory_msgs_TARGETS} ${control_msgs_TARGETS} ${recycle_interfaces_TARGETS})

install(TARGETS safety_gate DESTINATION lib/${PROJECT_NAME})
# 검사 로직을 다른 패키지(recycle_vla 어댑터)가 Gate 와 같은 코드로 쓰도록 내보낸다
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS safety_checks EXPORT export_safety_checks
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
ament_export_targets(export_safety_checks HAS_LIBRARY_TARGET)
ament_export_dependencies(recycle_kinematics)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_checks test/test_checks.cpp)
  target_link_libraries(test_checks safety_checks)
  target_compile_definitions(test_checks PRIVATE
    TEST_URDF="${CMAKE_CURRENT_SOURCE_DIR}/../../models/robot/turtlebot3_manipulation_wrist_d435.urdf")

  # 노드 수준: 실제 safety_gate 실행 파일 + 가짜 컨트롤러 (ROS_DOMAIN_ID 격리)
  find_package(ament_cmake_ros REQUIRED)
  ament_add_ros_isolated_pytest_test(test_gate_node test/test_gate_node.py
    TIMEOUT 180
    ENV
      "GATE_EXE=$<TARGET_FILE:safety_gate>"
      "TEST_URDF=${CMAKE_CURRENT_SOURCE_DIR}/../../models/robot/turtlebot3_manipulation_wrist_d435.urdf")
endif()

ament_package()

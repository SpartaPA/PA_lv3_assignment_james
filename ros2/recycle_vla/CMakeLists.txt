cmake_minimum_required(VERSION 3.16)
project(recycle_vla)
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(control_msgs REQUIRED)
find_package(recycle_interfaces REQUIRED)
find_package(recycle_kinematics REQUIRED)
find_package(recycle_safety_gate REQUIRED)

# ROS 와 무관한 판정 로직 (gtest 대상). 검사는 Safety Gate 의 safety_checks 를 그대로 쓴다
add_library(vla_decision STATIC src/decision.cpp)
set_target_properties(vla_decision PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(vla_decision PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_link_libraries(vla_decision PUBLIC recycle_safety_gate::safety_checks)

add_executable(vla_adapter src/vla_adapter_node.cpp)
target_link_libraries(vla_adapter vla_decision rclcpp::rclcpp rclcpp_action::rclcpp_action
  ${std_msgs_TARGETS} ${sensor_msgs_TARGETS} ${trajectory_msgs_TARGETS} ${control_msgs_TARGETS}
  ${recycle_interfaces_TARGETS})

install(TARGETS vla_adapter DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_decision test/test_decision.cpp)
  target_link_libraries(test_decision vla_decision)
  target_compile_definitions(test_decision PRIVATE
    TEST_URDF="${CMAKE_CURRENT_SOURCE_DIR}/../../models/robot/turtlebot3_manipulation_9fbf0c1.urdf")

  # 노드 수준: 실제 vla_adapter + 실제 safety_gate (스트림 꺼짐) + 가짜 컨트롤러 (ROS_DOMAIN_ID 격리)
  find_package(ament_cmake_ros REQUIRED)
  ament_add_ros_isolated_pytest_test(test_adapter_node test/test_adapter_node.py
    TIMEOUT 120
    ENV
      "ADAPTER_EXE=$<TARGET_FILE:vla_adapter>"
      "TEST_URDF=${CMAKE_CURRENT_SOURCE_DIR}/../../models/robot/turtlebot3_manipulation_9fbf0c1.urdf")
endif()

ament_package()

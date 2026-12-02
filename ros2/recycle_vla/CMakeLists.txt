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

# 기록 재계산 (vla.jsonl 원출력 → 같은 decide() → 기록과 대조). JSON·YAML 라이브러리가 없으면 이것만 건너뛴다
find_package(ament_index_cpp REQUIRED)
find_package(nlohmann_json QUIET)
find_package(yaml-cpp QUIET)
if(nlohmann_json_FOUND AND yaml-cpp_FOUND)
  if(TARGET yaml-cpp::yaml-cpp)
    set(VLA_YAML_TARGET yaml-cpp::yaml-cpp)
  else()
    set(VLA_YAML_TARGET yaml-cpp)
  endif()
  add_library(vla_recompute_core STATIC src/recompute.cpp)
  target_link_libraries(vla_recompute_core PUBLIC vla_decision nlohmann_json::nlohmann_json ${VLA_YAML_TARGET})
  add_executable(vla_recompute src/vla_recompute_main.cpp)
  target_link_libraries(vla_recompute vla_recompute_core ament_index_cpp::ament_index_cpp)
  install(TARGETS vla_recompute DESTINATION lib/${PROJECT_NAME})
  set(VLA_RECOMPUTE ON)
else()
  message(WARNING "nlohmann_json 또는 yaml-cpp 없음 → vla_recompute (기록 재계산 도구) 를 빌드하지 않음")
endif()
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_decision test/test_decision.cpp)
  target_link_libraries(test_decision vla_decision)
  target_compile_definitions(test_decision PRIVATE
    TEST_URDF="${CMAKE_CURRENT_SOURCE_DIR}/../../models/robot/turtlebot3_manipulation_wrist_d435.urdf")

  if(VLA_RECOMPUTE)
    ament_add_gtest(test_recompute test/test_recompute.cpp)
    target_link_libraries(test_recompute vla_recompute_core)
    target_compile_definitions(test_recompute PRIVATE
      TEST_URDF="${CMAKE_CURRENT_SOURCE_DIR}/../../models/robot/turtlebot3_manipulation_wrist_d435.urdf"
      ADAPTER_YAML="${CMAKE_CURRENT_SOURCE_DIR}/config/vla_adapter.yaml"
      GATE_YAML="${CMAKE_CURRENT_SOURCE_DIR}/../recycle_safety_gate/config/safety_gate.yaml")
  endif()

  # 노드 수준: 실제 vla_adapter + 실제 safety_gate (스트림 꺼짐) + 가짜 컨트롤러 (ROS_DOMAIN_ID 격리)
  find_package(ament_cmake_ros REQUIRED)
  set(VLA_TEST_ENV
    "ADAPTER_EXE=$<TARGET_FILE:vla_adapter>"
    "TEST_URDF=${CMAKE_CURRENT_SOURCE_DIR}/../../models/robot/turtlebot3_manipulation_wrist_d435.urdf")
  if(VLA_RECOMPUTE)
    # 어댑터가 남긴 기록을 vla_recompute 로 다시 판정 (부분 재계산이 아닌 완전 재계산인지)
    list(APPEND VLA_TEST_ENV "RECOMPUTE_EXE=$<TARGET_FILE:vla_recompute>")
  endif()
  ament_add_ros_isolated_pytest_test(test_adapter_node test/test_adapter_node.py
    TIMEOUT 120
    ENV ${VLA_TEST_ENV})
endif()

ament_package()

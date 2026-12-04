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

find_package(rclcpp_components REQUIRED)

# 공통 라이브러리 recycle_mission_core: 세 Master (mission·perception·control) 가 같이 링크한다 (공유 라이브러리).
#   순수 로직 (mission_logic·cycle_log·run_record·grasp_check·target_select·vla_approach_logic, ROS 없음) +
#   파라미터 선언·검사 (mission_params) + VLM 대상 선택 단계 (target_select_step, SelectTarget 서비스·반사 필터·보류)
add_library(recycle_mission_core SHARED src/mission_logic.cpp src/cycle_log.cpp src/run_record.cpp src/grasp_check.cpp
  src/target_select.cpp src/vla_approach_logic.cpp src/mission_params.cpp src/target_select_step.cpp)
target_include_directories(recycle_mission_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_link_libraries(recycle_mission_core PUBLIC recycle_kinematics::recycle_kinematics
  recycle_manipulation::arm_planner rclcpp::rclcpp tf2_ros::tf2_ros tf2_geometry_msgs::tf2_geometry_msgs
  ${geometry_msgs_TARGETS} ${recycle_interfaces_TARGETS})

# mission_master (src/mission): 컴포넌트 recycle_mission::MissionMaster + 실행 파일 mission_master.
# Task 마다 클래스 (TaskBase ─ SearchTask·DriveTask·PickTask·PlaceTask·FailTask·RetryTask), 공통 상태 MissionContext,
# 사이클·단계 기록 StageRecorder. 바퀴·팔·Nav2·VLA 명령 없음 (control 의 action 만)
add_library(mission_master_component SHARED src/mission/mission_master.cpp src/mission/stage_recorder.cpp
  src/mission/search_task.cpp src/mission/drive_task.cpp src/mission/pick_task.cpp src/mission/place_task.cpp
  src/mission/fail_task.cpp src/mission/retry_task.cpp)
target_include_directories(mission_master_component PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src/mission>)
target_link_libraries(mission_master_component PUBLIC recycle_mission_core rclcpp_action::rclcpp_action
  rclcpp_components::component tf2::tf2 ${std_msgs_TARGETS} ${std_srvs_TARGETS})
rclcpp_components_register_nodes(mission_master_component "recycle_mission::MissionMaster")
add_executable(mission_master src/mission/mission_master_main.cpp)
target_link_libraries(mission_master mission_master_component)

# perception_master (src/perception): SearchObject · ObserveCheck action 서버. 바퀴·팔 명령 없음
add_library(perception_master_component SHARED src/perception/perception_master.cpp
  src/perception/search_server.cpp src/perception/observe_check_server.cpp)
target_include_directories(perception_master_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src/perception>)
target_link_libraries(perception_master_component PUBLIC recycle_mission_core rclcpp_action::rclcpp_action
  rclcpp_components::component tf2::tf2)
rclcpp_components_register_nodes(perception_master_component "recycle_mission::PerceptionMaster")
add_executable(perception_master src/perception/perception_master_main.cpp)
target_link_libraries(perception_master perception_master_component)

# control_master (src/control): Drive · Pick · Place · Recover action 서버. /cmd_vel 유일 발행자 (R1), /safety/heartbeat,
# 팔 (/arm_task) · Nav2 · VLA 창 (/vla/enable). 안전 R1~R11 (control_master.hpp)
add_library(control_master_component SHARED src/control/control_master.cpp src/control/base_motion.cpp
  src/control/nav_client.cpp src/control/arm_client.cpp src/control/carry_guard.cpp src/control/interlock.cpp
  src/control/drive_server.cpp src/control/pick_server.cpp src/control/place_server.cpp
  src/control/recover_server.cpp src/control/vla_approach.cpp)
target_include_directories(control_master_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src/control>)
target_link_libraries(control_master_component PUBLIC recycle_mission_core rclcpp_action::rclcpp_action
  rclcpp_components::component tf2::tf2 ${nav_msgs_TARGETS} ${nav2_msgs_TARGETS} ${sensor_msgs_TARGETS}
  ${std_msgs_TARGETS} ${std_srvs_TARGETS})
rclcpp_components_register_nodes(control_master_component "recycle_mission::ControlMaster")
add_executable(control_master src/control/control_master_main.cpp)
target_link_libraries(control_master control_master_component)

install(TARGETS recycle_mission_core mission_master_component perception_master_component control_master_component
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS mission_master perception_master control_master DESTINATION lib/${PROJECT_NAME})

# VLM 선택 기록 재계산 (run_log vlm_select → 같은 판단 함수 → 재계산값, tools/metrics/recompute_vlm.py 가 대조).
# recycle_vla 의 vla_recompute 와 같이 JSON 라이브러리가 없으면 이것만 건너뛴다
find_package(nlohmann_json QUIET)
if(nlohmann_json_FOUND)
  add_executable(vlm_recompute src/vlm_recompute_main.cpp)
  target_link_libraries(vlm_recompute recycle_mission_core nlohmann_json::nlohmann_json)
  install(TARGETS vlm_recompute DESTINATION lib/${PROJECT_NAME})
else()
  message(WARNING "nlohmann_json 없음 → vlm_recompute (VLM 선택 재계산 도구) 를 빌드하지 않음")
endif()
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_mission_logic test/test_mission_logic.cpp)
  target_link_libraries(test_mission_logic recycle_mission_core)
  # control feedback.step ↔ Action 이름 대조 (control 소스의 feedback("…") 를 읽는다)
  target_compile_definitions(test_mission_logic PRIVATE CONTROL_SRC_DIR="${CMAKE_CURRENT_SOURCE_DIR}/src/control")
  ament_add_gtest(test_run_record test/test_run_record.cpp)
  target_link_libraries(test_run_record recycle_mission_core)
  # VLM 대상 선택: 반사 필터·판정 수 세기·보류 규칙 (ROS 없음)
  ament_add_gtest(test_target_select test/test_target_select.cpp)
  target_link_libraries(test_target_select recycle_mission_core)
  # VLM 대상 선택 단계 (가짜 SelectTarget 서비스로 보류·시간 초과·서비스 없음)
  ament_add_gtest(test_target_select_step test/test_target_select_step.cpp TIMEOUT 60)
  target_link_libraries(test_target_select_step recycle_mission_core)
  # mission_master + perception_master + control_master (같은 프로세스 = container 모드, 가짜 서비스·액션): VLM 보류 →
  # COMPLETE(hold) 뒤 Nav·팔·바퀴 명령이 없는지, 상태 메시지 3계층 (state·task·action), eval 필터 거부, 정지 때 goal 취소
  ament_add_gtest(test_mission_hold test/test_mission_hold.cpp TIMEOUT 120)
  target_link_libraries(test_mission_hold mission_master_component perception_master_component control_master_component)
  target_compile_definitions(test_mission_hold PRIVATE
    MISSION_YAML="${CMAKE_CURRENT_SOURCE_DIR}/config/mission.yaml")
  # perception_master 서버 단위 (가짜 /recycle/objects·/mission/status·TF): SearchObject OBSERVE/SELECT,
  # ObserveCheck TARGET·SPOT_EMPTY·IN_BIN, lease 만료, 바퀴 명령 없음
  ament_add_gtest(test_perception_master test/test_perception_master.cpp TIMEOUT 120)
  target_link_libraries(test_perception_master perception_master_component)
  target_compile_definitions(test_perception_master PRIVATE
    MISSION_YAML="${CMAKE_CURRENT_SOURCE_DIR}/config/mission.yaml")
  # VLA 접근: pre-grasp 목표 = arm_task_server pregrasp, outcome → 사이클 처리 (평가/연습), 평가 회차 시작 거부
  ament_add_gtest(test_vla_approach test/test_vla_approach.cpp)
  target_link_libraries(test_vla_approach recycle_mission_core)
  target_compile_definitions(test_vla_approach PRIVATE
    TEST_URDF="${CMAKE_CURRENT_SOURCE_DIR}/../../models/robot/recycle_bot.urdf"
    MANIPULATION_YAML="${CMAKE_CURRENT_SOURCE_DIR}/../recycle_bringup/config/manipulation.yaml")
  # VLA 접근 클라이언트 (control_master) + 가짜 /vla/enable·/vla/result·/safety/status·arm_task_server 파라미터 (한 프로세스)
  ament_add_gtest(test_vla_approach_node test/test_vla_approach_node.cpp TIMEOUT 120)
  target_link_libraries(test_vla_approach_node control_master_component)
  # control_master 서버 단위 (가짜 /odom·/mission/status·/arm_task·/manipulation/holding): R1 발행자, 인터록 REJECT,
  # E-stop abort·재개 없음, lease 만료 abort·heartbeat 중단, carrying 불일치 REJECT, VLA 창 중 Drive REJECT, cancel 즉시 0
  ament_add_gtest(test_control_master test/test_control_master.cpp TIMEOUT 180)
  target_link_libraries(test_control_master control_master_component mission_master_component
    perception_master_component)
  target_compile_definitions(test_control_master PRIVATE
    MISSION_YAML="${CMAKE_CURRENT_SOURCE_DIR}/config/mission.yaml"
    TEST_URDF="${CMAKE_CURRENT_SOURCE_DIR}/../../models/robot/recycle_bot.urdf")
  # mission → 하위 Master action 클라이언트 (가짜 action 서버): 거부 사유 찾기 (REJECT → FailureCode·사유),
  # 취소한 goal 의 결과 (VLA 기록 줄) 를 버리지 않고 넘김, 늦게 수락된 goal 취소 (R11)
  ament_add_gtest(test_master_client test/test_master_client.cpp TIMEOUT 60)
  target_link_libraries(test_master_client mission_master_component)
  ament_add_gtest(test_interlock test/test_interlock.cpp)
  target_link_libraries(test_interlock control_master_component)
  target_compile_definitions(test_vla_approach_node PRIVATE
    TEST_URDF="${CMAKE_CURRENT_SOURCE_DIR}/../../models/robot/recycle_bot.urdf")

  # config/mission.yaml 의 grasp_cell 이 고정 커밋 URDF 에서 IK·KeepOut 검사를 통과하는지
  ament_add_gtest(test_mission_config test/test_mission_config.cpp)
  target_link_libraries(test_mission_config recycle_mission_core)
  target_compile_definitions(test_mission_config PRIVATE
    TEST_URDF="${CMAKE_CURRENT_SOURCE_DIR}/../../models/robot/recycle_bot.urdf"
    MISSION_YAML="${CMAKE_CURRENT_SOURCE_DIR}/config/mission.yaml")
endif()

ament_package()

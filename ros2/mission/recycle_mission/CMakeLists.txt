cmake_minimum_required(VERSION 3.16)
project(recycle_mission)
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
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(recycle_interfaces REQUIRED)
find_package(recycle_kinematics REQUIRED)
find_package(recycle_manipulation REQUIRED)
find_package(recycle_mission_core REQUIRED)  # 공통 라이브러리 (ros2/common/recycle_mission_core)

# 패키지 4개 (README.md):
#   recycle_mission_core       공통 라이브러리 (노드 없음)
#   recycle_perception_master  perception_master (관측·대상 선택·확인 action 서버)
#   recycle_control_master     control_master (주행·팔·VLA action 서버)
#   recycle_mission (여기)     mission_master + launch/mission.launch.py + config/mission.yaml + 세 Master 통합 시험

# mission_master: 컴포넌트 recycle_mission::MissionMaster + 실행 파일 mission_master.
#   node/   노드 (MissionMaster, 공통 상태 MissionContext, 사이클·단계 기록 StageRecorder, 하위 Master action 클라이언트)
#   tasks/  Task 마다 클래스 (TaskBase ─ search/ drive/ pick/ place/ fail/ retry/)
# 바퀴·팔·Nav2·VLA 명령 없음 (control 의 action 만). include 는 src/ 기준 경로 ("tasks/pick/pick_task.hpp")
add_library(mission_master_component SHARED src/node/mission_master.cpp src/node/stage_recorder.cpp
  src/tasks/search/search_task.cpp src/tasks/drive/drive_task.cpp src/tasks/pick/pick_task.cpp
  src/tasks/place/place_task.cpp src/tasks/fail/fail_task.cpp src/tasks/retry/retry_task.cpp)
target_include_directories(mission_master_component PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src>)
target_link_libraries(mission_master_component PUBLIC recycle_mission_core::recycle_mission_core
  rclcpp_action::rclcpp_action rclcpp_components::component tf2::tf2 tf2_ros::tf2_ros ${std_msgs_TARGETS} ${std_srvs_TARGETS})
rclcpp_components_register_nodes(mission_master_component "recycle_mission::MissionMaster")
add_executable(mission_master src/node/mission_master_main.cpp)
target_link_libraries(mission_master mission_master_component)

install(TARGETS mission_master_component ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS mission_master DESTINATION lib/${PROJECT_NAME})

# VLM 선택 기록 재계산 (run_log vlm_select → 같은 판단 함수 → 재계산값, tools/metrics/recompute_vlm.py 가 대조).
# 설치 경로 lib/recycle_mission/vlm_recompute 를 tools/metrics 가 찾는다.
# recycle_vla 의 vla_recompute 와 같이 JSON 라이브러리가 없으면 이것만 건너뛴다
find_package(nlohmann_json QUIET)
if(nlohmann_json_FOUND)
  add_executable(vlm_recompute src/tools/vlm_recompute_main.cpp)
  target_link_libraries(vlm_recompute recycle_mission_core::recycle_mission_core nlohmann_json::nlohmann_json)
  install(TARGETS vlm_recompute DESTINATION lib/${PROJECT_NAME})
else()
  message(WARNING "nlohmann_json 없음 → vlm_recompute (VLM 선택 재계산 도구) 를 빌드하지 않음")
endif()
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

# 4 패키지로 나뉘기 전 빌드한 작업 공간 (colcon 기본 isolated install) 에는 install/recycle_mission 아래에 옛 파일이 남는다:
# perception_master·control_master 실행 파일과 librecycle_mission_core·perception/control 컴포넌트 라이브러리.
# recycle_mission 은 의존 순서상 LD_LIBRARY_PATH 맨 앞이라 옛 .so 가 새 패키지의 .so 를 가린다 → 설치 때 지운다.
# merge-install (모든 패키지가 같은 install/) 이면 그 이름이 새 패키지의 파일이므로 건드리지 않는다.
install(CODE "
  if(CMAKE_INSTALL_PREFIX MATCHES \"/recycle_mission/?$\")
    foreach(f lib/librecycle_mission_core.so lib/libperception_master_component.so lib/libcontrol_master_component.so
              lib/recycle_mission/perception_master lib/recycle_mission/control_master)
      if(EXISTS \"\${CMAKE_INSTALL_PREFIX}/\${f}\" OR IS_SYMLINK \"\${CMAKE_INSTALL_PREFIX}/\${f}\")
        message(STATUS \"옛 파일 지움 (패키지 분리 전): \${CMAKE_INSTALL_PREFIX}/\${f}\")
        file(REMOVE \"\${CMAKE_INSTALL_PREFIX}/\${f}\")
      endif()
    endforeach()
  endif()
")

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  # 통합 시험: 다른 패키지가 설치·export 한 헤더·라이브러리를 쓴다
  find_package(recycle_perception_master REQUIRED)
  find_package(recycle_control_master REQUIRED)
  set(PERCEPTION_MASTER recycle_perception_master::perception_master_component)
  set(CONTROL_MASTER recycle_control_master::control_master_component)
  # mission_master + perception_master + control_master (같은 프로세스 = container 모드, 가짜 서비스·액션): VLM 보류 →
  # COMPLETE(hold) 뒤 Nav·팔·바퀴 명령이 없는지, 상태 메시지 3계층 (state·task·action), eval 필터 거부, 정지 때 goal 취소
  ament_add_gtest(test_mission_hold test/test_mission_hold.cpp TIMEOUT 120)
  target_link_libraries(test_mission_hold mission_master_component ${PERCEPTION_MASTER} ${CONTROL_MASTER})
  target_compile_definitions(test_mission_hold PRIVATE
    MISSION_YAML="${CMAKE_CURRENT_SOURCE_DIR}/config/mission.yaml")
  # perception_master 서버 단위 (가짜 /recycle/objects·/mission/status·TF): SearchObject OBSERVE/SELECT,
  # ObserveCheck TARGET·SPOT_EMPTY·IN_BIN, lease 만료, 바퀴 명령 없음 (config/mission.yaml 값으로)
  ament_add_gtest(test_perception_master test/test_perception_master.cpp TIMEOUT 120)
  target_link_libraries(test_perception_master ${PERCEPTION_MASTER})
  target_compile_definitions(test_perception_master PRIVATE
    MISSION_YAML="${CMAKE_CURRENT_SOURCE_DIR}/config/mission.yaml")
  # control_master 서버 단위 (가짜 /odom·/mission/status·/arm_task·/manipulation/holding): R1 발행자, 인터록 REJECT,
  # E-stop abort·재개 없음, lease 만료 abort·heartbeat 중단, carrying 불일치 REJECT, VLA 창 중 Drive REJECT, cancel 즉시 0
  ament_add_gtest(test_control_master test/test_control_master.cpp TIMEOUT 180)
  target_link_libraries(test_control_master ${CONTROL_MASTER} mission_master_component ${PERCEPTION_MASTER})
  target_compile_definitions(test_control_master PRIVATE
    MISSION_YAML="${CMAKE_CURRENT_SOURCE_DIR}/config/mission.yaml"
    TEST_URDF="${CMAKE_CURRENT_SOURCE_DIR}/../../../models/robot/recycle_bot.urdf")
  # mission → 하위 Master action 클라이언트 (가짜 action 서버): 거부 사유 찾기 (REJECT → FailureCode·사유),
  # 취소한 goal 의 결과 (VLA 기록 줄) 를 버리지 않고 넘김, 늦게 수락된 goal 취소 (R11)
  ament_add_gtest(test_master_client test/test_master_client.cpp TIMEOUT 60)
  target_link_libraries(test_master_client mission_master_component)
  # config/mission.yaml 의 grasp_cell 이 고정 커밋 URDF 에서 IK·KeepOut 검사를 통과하는지
  ament_add_gtest(test_mission_config test/test_mission_config.cpp)
  target_link_libraries(test_mission_config recycle_mission_core::recycle_mission_core)
  target_compile_definitions(test_mission_config PRIVATE
    TEST_URDF="${CMAKE_CURRENT_SOURCE_DIR}/../../../models/robot/recycle_bot.urdf"
    MISSION_YAML="${CMAKE_CURRENT_SOURCE_DIR}/config/mission.yaml")
endif()

ament_package()

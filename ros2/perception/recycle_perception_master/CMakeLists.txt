cmake_minimum_required(VERSION 3.16)
project(recycle_perception_master)
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(recycle_interfaces REQUIRED)
find_package(recycle_mission_core REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)

# perception_master: SearchObject · ObserveCheck action 서버. 바퀴·팔 명령 없음
#   node/    노드 (PerceptionMaster, 실행 파일 main)
#   search/  Task SEARCH (search_server = /perception/search_object)
#   observe/ PICK 전 재확인 · PLACE 수거 확인 (observe_check_server = /perception/observe_check)
# include 는 src/ 기준 경로 ("search/search_server.hpp"). 설치 헤더 = include/recycle_perception_master/<폴더>/
add_library(perception_master_component SHARED src/node/perception_master.cpp
  src/search/search_server.cpp src/observe/observe_check_server.cpp)
target_include_directories(perception_master_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src>
  $<INSTALL_INTERFACE:include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(perception_master_component PUBLIC recycle_mission_core::recycle_mission_core
  rclcpp_action::rclcpp_action rclcpp_components::component tf2::tf2
  ${std_msgs_TARGETS} ${visualization_msgs_TARGETS})
rclcpp_components_register_nodes(perception_master_component "recycle_mission::PerceptionMaster")
add_executable(perception_master src/node/perception_master_main.cpp)
target_link_libraries(perception_master perception_master_component)

install(DIRECTORY src/ DESTINATION include/${PROJECT_NAME} FILES_MATCHING PATTERN "*.hpp")
install(TARGETS perception_master_component EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS perception_master DESTINATION lib/${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(recycle_mission_core rclcpp rclcpp_action rclcpp_components tf2 tf2_ros tf2_geometry_msgs std_msgs visualization_msgs
  recycle_interfaces)

ament_package()

cmake_minimum_required(VERSION 3.16)
project(recycle_kinematics)
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(urdf REQUIRED)
find_package(Eigen3 REQUIRED)

add_library(${PROJECT_NAME} SHARED src/robot_model.cpp src/arm_kinematics.cpp)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(${PROJECT_NAME} PUBLIC urdf::urdf Eigen3::Eigen)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(urdf Eigen3)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_arm_kinematics test/test_arm_kinematics.cpp)
  target_link_libraries(test_arm_kinematics ${PROJECT_NAME})
  # 팀 URDF 12-02 를 펼친 한 벌 (models/robot/, 분석·다른 패키지 테스트도 이것을 씀)
  target_compile_definitions(test_arm_kinematics PRIVATE
    TEST_URDF="${CMAKE_CURRENT_SOURCE_DIR}/../../models/robot/turtlebot3_manipulation_wrist_d435.urdf"
    # 손목 브라켓 충돌 메시 (ArmCollisionConfig wrist_bracket_lo/hi 의 근거, 시험이 꼭짓점 경계 상자와 대조)
    TEST_WRIST_STL="${CMAKE_CURRENT_SOURCE_DIR}/../turtlebot3_manipulation_description/meshes/mount/project3_wrist.stl")
endif()

ament_package()

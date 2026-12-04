################################################################################
# Set minimum required version of cmake, project name and compile options
################################################################################
cmake_minimum_required(VERSION 3.5)
project(turtlebot3_manipulation_description)

################################################################################
# Find ament packages and libraries for ament and system dependencies
################################################################################
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(Eigen3 REQUIRED)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

# gripper crank / rod angles from the finger position (/joint_states -> /joint_states_full)
add_executable(gripper_linkage_state src/gripper_linkage_state.cpp)
target_include_directories(gripper_linkage_state PRIVATE include)
target_link_libraries(gripper_linkage_state rclcpp::rclcpp ${sensor_msgs_TARGETS} Eigen3::Eigen)

################################################################################
# Install
################################################################################
install(DIRECTORY launch rviz urdf meshes ros2_control gazebo
  DESTINATION share/${PROJECT_NAME}
)
install(TARGETS gripper_linkage_state
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_gripper_linkage test/test_gripper_linkage.cpp)
  target_include_directories(test_gripper_linkage PRIVATE include)
  target_link_libraries(test_gripper_linkage Eigen3::Eigen)
endif()

################################################################################
# Macro for ament package
################################################################################
ament_package()

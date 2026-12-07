cmake_minimum_required(VERSION 3.16)
project(recycle_interfaces)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  msg/DetectedObject.msg
  msg/DetectedObjectArray.msg
  msg/SafetyEvent.msg
  msg/SafetyStatus.msg
  msg/MissionStatus.msg
  msg/VlaResult.msg
  msg/TargetCandidate.msg
  msg/FailureCode.msg
  msg/StepTrace.msg
  msg/ObjectTarget.msg
  msg/ControlStatus.msg
  msg/PerceptionStatus.msg
  action/ArmTask.action
  action/SearchObject.action
  action/ObserveCheck.action
  action/Drive.action
  action/Pick.action
  action/Place.action
  action/Recover.action
  action/ActPick.action
  srv/CheckObject.srv
  srv/Collect.srv
  srv/Intervention.srv
  srv/VlaEnable.srv
  srv/SelectTarget.srv
  DEPENDENCIES builtin_interfaces std_msgs geometry_msgs)
ament_export_dependencies(rosidl_default_runtime)
ament_package()

cmake_minimum_required(VERSION 3.16)
project(recycle_bringup)
find_package(ament_cmake REQUIRED)
install(DIRECTORY launch config maps DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/image_throttle.py scripts/teleop scripts/startup_home.py DESTINATION lib/${PROJECT_NAME})
# 모터 설정 팀 기준 확인 (docs/dxl_standard.md, tools/dxl/standard.json): OpenCR 가 꽂힌 로봇 컴퓨터에서만, 빌드할 때마다.
# 이 로봇의 실측(tools/dxl/robots/<호스트>.json)이 없거나 기준과 다르면 경고만 낸다 (모터 쓰기는 펌웨어 전환·토크 OFF 가
# 필요해 빌드가 하지 않음 → tools/dxl/opencr_dump.sh setup <호스트>).
file(GLOB _opencr_port /dev/serial/by-id/*OpenCR*)
if(_opencr_port)
  add_custom_target(dxl_standard_check ALL
    COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/../../../tools/dxl/dxl_check.py check --warn
    VERBATIM)
endif()
ament_package()

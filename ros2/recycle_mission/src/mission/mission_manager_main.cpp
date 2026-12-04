// mission_manager 실행 파일 (process 모드). 노드 구현은 mission_manager.cpp · task_*.cpp (컴포넌트 라이브러리 mission_master_component)
#include <cstdio>
#include <memory>

#include "mission_manager.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int rc = 0;
  try {
    auto node = std::make_shared<recycle_mission::MissionManager>();
    rclcpp::spin(node);
    node->end_run_on_shutdown();  // Ctrl-C·SIGTERM 로 spin 이 끝남 → 열린 회차를 aborted 로 닫는다
  } catch (const std::exception & e) {
    std::fprintf(stderr, "mission_manager 종료: %s\n", e.what());
    rc = 1;
  }
  rclcpp::shutdown();
  return rc;
}

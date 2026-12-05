// perception_master 실행 파일 (process 모드, launch masters:=process). container 모드는 컴포넌트로 같은 클래스를 띄운다
#include <cstdio>
#include <memory>

#include "node/perception_master.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int rc = 0;
  try {
    rclcpp::spin(std::make_shared<recycle_mission::PerceptionMaster>());
  } catch (const std::exception & e) {
    std::fprintf(stderr, "perception_master 종료: %s\n", e.what());
    rc = 1;
  }
  rclcpp::shutdown();
  return rc;
}

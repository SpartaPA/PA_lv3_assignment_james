// PlaceServer (control_master): Place action.
//   [인터록] 바퀴 명령 0 · odom 정지가 interlock_still_s 이어질 때까지 (R3)
//   MOVE_ARM_TO_PLACE_POSE · OPEN_GRIPPER · RETRACT_ARM  팔 PLACE 하나 (arm_task_server). 표시는 팔 feedback 에 맞춰
//   CHECK_RELEASE_SUCCESS  팔 PLACE 결과 확인 ("놓음")
// 놓은 뒤 확인 자세로 가기는 mission 이 Drive(VIEW) 로, 관측 판정은 perception_master ObserveCheck.
// 옮겨 온 곳: mission_manager task_place.cpp (enter_place·tick_place 의 팔 부분·on_arm_stage 의 Place 부분).
#pragma once

#include <string>
#include <utility>

#include "recycle_interfaces/action/place.hpp"
#include "safety/goal_server.hpp"

namespace recycle_mission
{

class PlaceServer : public GoalServer<recycle_interfaces::action::Place>
{
public:
  PlaceServer(ControlMaster & m, const std::string & action_name);

private:
  std::pair<uint16_t, std::string> check_goal(const Goal & g) override;
  void start() override;
  void step() override;
  void on_finish(bool ok) override;
  void on_arm_stage(const std::string & stage);

  bool arm_sent_ = false;
  rclcpp::Time wait_since_{0, 0, RCL_ROS_TIME};
};

}  // namespace recycle_mission

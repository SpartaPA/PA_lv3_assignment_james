// RecoverServer (control_master): Recover action (mission Retry).
//   SAFE_ARM      (VLA 창 뒤면 팔 멈춤 확인, settle) → [인터록: 바퀴 0 · odom 정지] → 팔 HOME
//                 (CARRY_IF_HOLDING 이고 들고 있으면 CARRY: 든 채 HOME(정면) 이면 물체가 LiDAR 앞을 가린다)
//   SELECT_RETRY  팔이 끝난 뒤에만 바퀴: 목표가 카메라 시야 밖 (standoff_m 보다 가까움) 이면 바라보며 standoff_m 로 물러나기
// 실패 (VLA 뒤 팔이 안 멈춤·팔 HOME 실패·odom 끊김·물러나기 실패) → mission 은 ERROR (사람 확인).
// 옮겨 온 곳: mission_manager task_fail_retry.cpp (enter_retry·retry_after_vla·tick_retry).
#pragma once

#include <string>

#include "recycle_interfaces/action/recover.hpp"
#include "safety/goal_server.hpp"

namespace recycle_mission
{

class RecoverServer : public GoalServer<recycle_interfaces::action::Recover>
{
public:
  RecoverServer(ControlMaster & m, const std::string & action_name);

private:
  enum class Phase { SETTLE, WAIT_STILL, ARM, BACKOFF };

  void start() override;
  void step() override;
  void on_finish(bool ok) override;
  void send_arm();
  void after_arm(const std::string & msg);

  Phase phase_ = Phase::SETTLE;
  rclcpp::Time wait_since_{0, 0, RCL_ROS_TIME};
};

}  // namespace recycle_mission

// ArmClient (control_master): /arm_task 클라이언트 (Pick·Place·Recover 공용).
// 옮겨 온 곳: mission_manager.cpp (send_arm·cancel_arm·poll_arm).
// R11: goal 마다 seq 를 올리고, 이미 취소한 뒤 늦게 수락된 goal 은 바로 취소한다.
// R3: 보내기 전에 바퀴 명령 0 · odom 정지 (ControlMaster::arm_motion_allowed) 를 다시 확인한다 — 아니면 보내지 않고 실패.
#pragma once

#include <functional>
#include <optional>
#include <string>
#include <utility>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include "recycle_interfaces/action/arm_task.hpp"

namespace recycle_mission
{

class ControlMaster;

class ArmClient
{
public:
  using ArmTask = recycle_interfaces::action::ArmTask;

  explicit ArmClient(ControlMaster & m);

  bool ready() const { return client_->action_server_is_ready(); }
  // on_stage: 지금 goal 의 feedback 단계 (arm_task_server stage 이름)
  void send(const ArmTask::Goal & goal, std::function<void(const std::string &)> on_stage = nullptr);
  // 진행 중 goal 취소 (기다리지 않음). VLA 창은 ControlMaster::halt 가 따로 닫는다
  void cancel();
  // 결과 기다리기. 끝났으면 true 와 ok·msg. arm_task_timeout_s 를 넘으면 취소하고 실패 ("<what> 시간 초과")
  bool poll(const char * what, bool & ok, std::string & msg);
  // 결과를 아직 못 받은 goal 이 있음 (보낸 뒤 결과 전)
  bool busy() const { return busy_; }
  double gripper_position() const { return gripper_; }

private:
  ControlMaster & m_;
  rclcpp_action::Client<ArmTask>::SharedPtr client_;
  unsigned seq_ = 0;
  bool busy_ = false;
  double gripper_ = 0.0;
  rclcpp::Time sent_{0, 0, RCL_ROS_TIME};  // 동작 시간은 ROS 시계 (시뮬레이션 시간 기준)
  std::optional<std::pair<bool, std::string>> result_;
  rclcpp_action::ClientGoalHandle<ArmTask>::SharedPtr gh_;
};

}  // namespace recycle_mission

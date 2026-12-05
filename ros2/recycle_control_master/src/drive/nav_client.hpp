// NavClient (control_master): Nav2 NavigateToPose 클라이언트 + AMCL 재보정 (/request_nomotion_update).
// 옮겨 온 곳: mission_manager task_drive.cpp (send_nav·cancel_nav·start_relocalize·tick_relocalize).
// R11: goal 마다 seq 를 올리고, 이미 취소한 뒤 늦게 수락된 goal 은 바로 취소한다.
#pragma once

#include <optional>
#include <string>
#include <utility>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_srvs/srv/empty.hpp>

namespace recycle_mission
{

class ControlMaster;

class NavClient
{
public:
  using NavigateToPose = nav2_msgs::action::NavigateToPose;

  explicit NavClient(ControlMaster & m);

  bool ready() const { return client_->action_server_is_ready(); }
  void send(const geometry_msgs::msg::PoseStamped & pose);
  void cancel();
  bool active() const { return active_; }
  double elapsed() const;
  // 결과 (한 번): {성공, 설명}
  std::optional<std::pair<bool, std::string>> take_result();

  // AMCL 재보정: 멈춘 채 relocalize_s 동안 0.3 s 마다 /request_nomotion_update. true = 끝남 (끔·서비스 없음 포함)
  void start_relocalize();
  bool tick_relocalize();

private:
  ControlMaster & m_;
  rclcpp_action::Client<NavigateToPose>::SharedPtr client_;
  rclcpp::Client<std_srvs::srv::Empty>::SharedPtr reloc_client_;
  unsigned seq_ = 0;
  bool active_ = false;
  std::optional<std::pair<bool, std::string>> result_;
  rclcpp_action::ClientGoalHandle<NavigateToPose>::SharedPtr gh_;
  rclcpp::Time sent_{0, 0, RCL_ROS_TIME};
  rclcpp::Time reloc_since_{0, 0, RCL_ROS_TIME};
  rclcpp::Time reloc_last_{0, 0, RCL_ROS_TIME};
};

}  // namespace recycle_mission

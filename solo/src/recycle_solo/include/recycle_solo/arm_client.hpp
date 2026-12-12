// 팔·그리퍼 명령 창구.
// 명령은 Pi 의 안전 게이트 액션(/safety/arm/..., /safety/gripper/...)으로만 보낸다.
// 게이트 규칙: 관절 한계 안쪽, 구간 평균 속도 팔 0.6 rad/s·그리퍼 0.03 m/s 이하, 첫 점 시간 팔 0.5 s·그리퍼 0.3 s 이상.
#pragma once

#include <array>
#include <chrono>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

namespace recycle_solo
{

// 팔 관절 joint1~joint4 값 (rad)
using ArmJoints = std::array<double, 4>;

// 관절 한계 (URDF 값에서 게이트 여유 0.05 rad 를 더 뺀 값). 이 밖의 목표는 잘라서 보낸다
ArmJoints clampArm(const ArmJoints & joints);
double clampGripper(double position);

class ArmClient
{
public:
  // node 에 파라미터를 선언한다: arm_action, gripper_action, arm_speed, gripper_speed
  explicit ArmClient(rclcpp::Node & node);

  // 최근 /joint_states 값. 아직 못 받았으면 nullopt
  std::optional<ArmJoints> armPosition() const;
  // 그리퍼 값은 solo 규약(pa05 = gripper.reversed, 값이 커질수록 닫힘)으로 주고받는다.
  // 반대 방향 로봇(pa3)이면 Pi arm_task_server 의 gripper.reversed 를 보고 URDF 한계 안에서 뒤집어 보낸다
  std::optional<double> gripperPosition() const;
  // 마지막 /joint_states 를 받은 뒤 지난 시간 (s). 못 받았으면 무한대
  double jointStateAge() const;

  // 목표까지 움직이고 끝날 때까지 기다린다. 성공하면 true.
  // 결과를 기다리며 멈추므로, 노드가 다른 스레드에서 spin 중일 때만 부른다.
  bool moveArm(const ArmJoints & target);
  bool moveGripper(double target);

private:
  using FollowJointTrajectory = control_msgs::action::FollowJointTrajectory;
  using ActionClient = rclcpp_action::Client<FollowJointTrajectory>;

  // 점 하나짜리 궤적을 보낸다. 걸리는 시간 = max(최소 시간, 가장 많이 움직이는 관절의 거리 / 속도)
  bool send(
    ActionClient & client, const std::string & action_name, const std::vector<std::string> & names,
    const std::vector<double> & from, const std::vector<double> & to,
    double speed, double min_time);
  void onJointState(const sensor_msgs::msg::JointState & msg);
  bool mirrored() const;  // 이 로봇이 solo 규약과 반대 방향인가 (처음 한 번 Pi 에 묻는다)

  rclcpp::Logger logger_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
  ActionClient::SharedPtr arm_action_;
  ActionClient::SharedPtr gripper_action_;
  std::string arm_action_name_;
  std::string gripper_action_name_;
  double arm_speed_;      // rad/s
  double gripper_speed_;  // m/s

  mutable std::mutex mutex_;
  std::optional<ArmJoints> arm_;
  std::optional<double> gripper_;  // 로봇 값 그대로
  mutable std::optional<bool> mirror_;
  std::optional<std::chrono::steady_clock::time_point> joint_state_time_;
};

}  // namespace recycle_solo

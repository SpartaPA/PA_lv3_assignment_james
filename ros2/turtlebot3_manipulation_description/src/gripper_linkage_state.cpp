// /joint_states -> /joint_states_full: 같은 메시지 + gripper_crank_joint, gripper_left_rod_joint, gripper_right_rod_joint
// (gripper_left_joint 위치로 계산). robot_state_publisher·move_group 이 /joint_states_full 을 읽는다.
#include <algorithm>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include "turtlebot3_manipulation_description/gripper_linkage.hpp"

using sensor_msgs::msg::JointState;

class GripperLinkageState : public rclcpp::Node
{
public:
  GripperLinkageState() : Node("gripper_linkage_state")
  {
    std::string prefix = declare_parameter<std::string>("prefix", "");
    // model.launch 기본값이 '""' 라 따옴표를 벗긴다
    prefix.erase(std::remove_if(prefix.begin(), prefix.end(), [](char c) { return c == '"' || c == '\''; }),
                 prefix.end());
    finger_ = prefix + "gripper_left_joint";
    linkage_ = {prefix + "gripper_crank_joint", prefix + "gripper_left_rod_joint", prefix + "gripper_right_rod_joint"};
    pub_ = create_publisher<JointState>("joint_states_full", 10);
    sub_ = create_subscription<JointState>(
      "joint_states", 10, [this](JointState::ConstSharedPtr m) { on_state(*m); });
  }

private:
  void on_state(const JointState & m)
  {
    const size_t n = m.name.size();
    const bool has_pos = m.position.size() == n, has_vel = m.velocity.size() == n, has_eff = m.effort.size() == n;
    JointState out;
    out.header = m.header;
    double finger = 0.0;
    bool finger_found = false;
    for (size_t i = 0; i < n; ++i) {
      if (std::find(linkage_.begin(), linkage_.end(), m.name[i]) != linkage_.end()) continue;
      out.name.push_back(m.name[i]);
      if (has_pos) out.position.push_back(m.position[i]);
      if (has_vel) out.velocity.push_back(m.velocity[i]);
      if (has_eff) out.effort.push_back(m.effort[i]);
      if (has_pos && m.name[i] == finger_) {
        finger = m.position[i];
        finger_found = true;
      }
    }
    if (finger_found) {
      if (auto a = turtlebot3_manipulation_description::solve_linkage(finger)) {
        for (int k = 0; k < 3; ++k) {
          out.name.push_back(linkage_[k]);
          out.position.push_back((*a)[k]);
          if (has_vel) out.velocity.push_back(0.0);
          if (has_eff) out.effort.push_back(0.0);
        }
      }
    }
    pub_->publish(out);
  }

  std::string finger_;
  std::vector<std::string> linkage_;
  rclcpp::Publisher<JointState>::SharedPtr pub_;
  rclcpp::Subscription<JointState>::SharedPtr sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GripperLinkageState>());
  rclcpp::shutdown();
  return 0;
}

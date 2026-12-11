#include "drive/nav_client.hpp"

#include "shared/base_motion.hpp"
#include "node/control_master.hpp"

namespace recycle_mission
{

NavClient::NavClient(ControlMaster & m)
: m_(m)
{
  client_ = rclcpp_action::create_client<NavigateToPose>(&m_, m_.params().nav2_action);
  path_client_ = rclcpp_action::create_client<nav2_msgs::action::ComputePathToPose>(&m_, "compute_path_to_pose");
  reloc_client_ = m_.create_client<std_srvs::srv::Empty>(m_.params().relocalize_service);
}

double NavClient::elapsed() const
{
  return (m_.now() - sent_).seconds();
}

void NavClient::send(const geometry_msgs::msg::PoseStamped & pose)
{
  const unsigned seq = ++seq_;
  active_ = true;
  result_.reset();
  sent_ = m_.now();
  NavigateToPose::Goal g;
  g.pose = pose;
  rclcpp_action::Client<NavigateToPose>::SendGoalOptions o;
  o.goal_response_callback = [this, seq](rclcpp_action::ClientGoalHandle<NavigateToPose>::SharedPtr gh) {
      if (seq != seq_) {
        if (gh) {
          client_->async_cancel_goal(gh);  // 이미 취소된 요청이 늦게 수락됨 (R11)
        }
        return;
      }
      if (!gh) {
        result_ = std::make_pair(false, std::string("Nav2 goal 거부"));
      }
      gh_ = gh;
    };
  o.result_callback = [this, seq](const rclcpp_action::ClientGoalHandle<NavigateToPose>::WrappedResult & r) {
      if (seq != seq_) {
        return;
      }
      gh_.reset();
      result_ = std::make_pair(r.code == rclcpp_action::ResultCode::SUCCEEDED,
        "Nav2 code " + std::to_string(static_cast<int>(r.code)));
    };
  client_->async_send_goal(g, o);
}

void NavClient::request_path(const geometry_msgs::msg::PoseStamped & goal)
{
  const unsigned seq = ++path_seq_;
  path_result_.reset();
  nav2_msgs::action::ComputePathToPose::Goal g;
  g.goal = goal;
  g.use_start = false;  // 지금 로봇 자리에서
  rclcpp_action::Client<nav2_msgs::action::ComputePathToPose>::SendGoalOptions o;
  o.goal_response_callback = [this, seq](rclcpp_action::ClientGoalHandle<nav2_msgs::action::ComputePathToPose>::SharedPtr gh) {
      if (seq == path_seq_ && !gh) {
        path_result_ = std::make_pair(false, nav_msgs::msg::Path());
      }
    };
  o.result_callback = [this, seq](const rclcpp_action::ClientGoalHandle<nav2_msgs::action::ComputePathToPose>::WrappedResult & r) {
      if (seq != path_seq_) {
        return;
      }
      path_result_ = std::make_pair(r.code == rclcpp_action::ResultCode::SUCCEEDED, r.result ? r.result->path : nav_msgs::msg::Path());
    };
  path_client_->async_send_goal(g, o);
}

std::optional<std::pair<bool, nav_msgs::msg::Path>> NavClient::take_path()
{
  if (!path_result_) {
    return std::nullopt;
  }
  auto r = std::move(path_result_);
  path_result_.reset();
  return r;
}

void NavClient::cancel()
{
  ++seq_;
  active_ = false;
  result_.reset();
  if (gh_) {
    try {
      client_->async_cancel_goal(gh_);
    } catch (const std::exception & e) {  // 이미 끝난 goal
      RCLCPP_DEBUG(m_.get_logger(), "Nav2 취소: %s", e.what());
    }
    gh_.reset();
  }
}

std::optional<std::pair<bool, std::string>> NavClient::take_result()
{
  if (!result_) {
    return std::nullopt;
  }
  auto r = std::move(result_);
  result_.reset();
  active_ = false;
  return r;
}

void NavClient::start_relocalize()
{
  m_.motion().request_stop();
  reloc_since_ = m_.now();
  reloc_last_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
}

bool NavClient::tick_relocalize()
{
  const auto & p = m_.params();
  if (p.relocalize_s <= 0.0 || !reloc_client_->service_is_ready()) {
    return true;
  }
  if ((m_.now() - reloc_since_).seconds() >= p.relocalize_s) {
    return true;
  }
  m_.motion().send_cmd(0.0, 0.0);
  if ((m_.now() - reloc_last_).seconds() >= 0.3) {
    reloc_last_ = m_.now();
    reloc_client_->async_send_request(std::make_shared<std_srvs::srv::Empty::Request>());
  }
  return false;
}

}  // namespace recycle_mission

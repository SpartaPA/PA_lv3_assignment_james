#include "shared/arm_client.hpp"

#include <cstdio>

#include "node/control_master.hpp"

namespace recycle_mission
{

ArmClient::ArmClient(ControlMaster & m)
: m_(m)
{
  client_ = rclcpp_action::create_client<ArmTask>(&m_, "/arm_task");
}

void ArmClient::send(const ArmTask::Goal & goal, std::function<void(const std::string &)> on_stage)
{
  result_.reset();
  const unsigned seq = ++seq_;
  sent_ = m_.now();
  if (!m_.arm_motion_allowed()) {  // R3: 바퀴가 움직이는 중에는 팔 명령을 내지 않는다
    char buf[128];
    std::snprintf(buf, sizeof(buf), "인터록: 차체가 멈추지 않아 팔 명령을 보내지 않음 (정지 %.2f s < %.2f s)",
      m_.still_for(), m_.params().interlock_still_s);
    result_ = std::make_pair(false, std::string(buf));
    return;
  }
  if (!client_->action_server_is_ready()) {
    result_ = std::make_pair(false, std::string("/arm_task 서버 없음"));
    return;
  }
  busy_ = true;
  rclcpp_action::Client<ArmTask>::SendGoalOptions o;
  o.goal_response_callback = [this, seq](rclcpp_action::ClientGoalHandle<ArmTask>::SharedPtr gh) {
      if (seq != seq_) {
        if (gh) {
          client_->async_cancel_goal(gh);  // 이미 취소된 요청이 늦게 수락됨 (R11)
        }
        return;
      }
      if (!gh) {
        busy_ = false;
        result_ = std::make_pair(false, std::string("arm_task goal 거부"));
      }
      gh_ = gh;
    };
  if (on_stage) {
    o.feedback_callback = [this, seq, on_stage](rclcpp_action::ClientGoalHandle<ArmTask>::SharedPtr,
        const std::shared_ptr<const ArmTask::Feedback> fb) {
        if (seq == seq_) {
          on_stage(fb->stage);
        }
      };
  }
  o.result_callback = [this, seq](const rclcpp_action::ClientGoalHandle<ArmTask>::WrappedResult & r) {
      if (seq != seq_) {
        return;
      }
      gh_.reset();
      busy_ = false;
      if (r.code != rclcpp_action::ResultCode::SUCCEEDED || !r.result) {
        // arm_task_server 는 실패 사유를 abort 결과 message 에 담는다 (예: 빈손, IK 해 없음, Gate 거부)
        std::string why = r.result && !r.result->message.empty() ? r.result->message :
          std::string("결과 없음");
        if (r.result) {
          gripper_ = r.result->gripper_position;
        }
        result_ = std::make_pair(false, std::string("arm_task ") +
          (r.code == rclcpp_action::ResultCode::CANCELED ? "취소" : "실패") + ": " + why);
        return;
      }
      gripper_ = r.result->gripper_position;
      char buf[64];
      std::snprintf(buf, sizeof(buf), " (gripper %.4f)", r.result->gripper_position);
      result_ = std::make_pair(static_cast<bool>(r.result->success), r.result->message + buf);
    };
  client_->async_send_goal(goal, o);
}

void ArmClient::cancel()
{
  ++seq_;
  busy_ = false;
  result_.reset();
  if (gh_) {
    try {
      client_->async_cancel_goal(gh_);
    } catch (const std::exception & e) {  // 이미 끝난 goal
      RCLCPP_DEBUG(m_.get_logger(), "arm_task 취소: %s", e.what());
    }
    gh_.reset();
  }
}

bool ArmClient::poll(const char * what, bool & ok, std::string & msg)
{
  if (result_) {
    ok = result_->first;
    msg = result_->second;
    result_.reset();
    return true;
  }
  if ((m_.now() - sent_).seconds() > m_.params().arm_task_timeout_s) {
    cancel();
    ok = false;
    msg = std::string(what) + " 시간 초과";
    return true;
  }
  return false;
}

}  // namespace recycle_mission

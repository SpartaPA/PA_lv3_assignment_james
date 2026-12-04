// mission → 하위 Master action 클라이언트 (perception_master SearchObject·ObserveCheck, 2단계에 control_master 도).
// 안전 검토 R11: goal 마다 seq 를 올리고, 응답·결과 콜백은 지금 seq 만 받는다. 이미 취소(seq 증가)한 뒤 늦게 수락된
// goal 은 바로 취소한다 (send_arm·send_nav 와 같은 패턴). R6: goal 에 lease_s 를 싣는다 (서버가 /mission/status 로 감시).
// 결과가 timeout_s 안에 안 오면 (서버가 죽음) 취소하고 TIMEOUT 결과를 만든다.
// 콜백은 노드 executor 안에서만 (단일 스레드 · 기본 callback group) 돈다.
#pragma once

#include <cstdio>
#include <functional>
#include <memory>
#include <optional>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include "recycle_interfaces/msg/failure_code.hpp"

namespace recycle_mission
{

template<class ActionT>
class MasterClient
{
public:
  using Goal = typename ActionT::Goal;
  using Result = typename ActionT::Result;
  using Feedback = typename ActionT::Feedback;
  using GoalHandle = rclcpp_action::ClientGoalHandle<ActionT>;
  using Code = recycle_interfaces::msg::FailureCode;

  MasterClient(rclcpp::Node & node, const std::string & name)
  : node_(node), name_(name), client_(rclcpp_action::create_client<ActionT>(&node, name)) {}

  bool ready() const { return client_->action_server_is_ready(); }
  bool busy() const { return busy_; }
  const std::string & name() const { return name_; }

  // goal.seq · lease_s 는 여기서 채운다. on_feedback 은 지금 goal 의 feedback 만 받는다
  void send(Goal goal, double lease_s, double timeout_s,
    std::function<void(const Feedback &)> on_feedback = nullptr)
  {
    cancel();  // 앞 goal 이 남아 있으면 취소 (seq 증가)
    result_.reset();
    const unsigned seq = ++seq_;
    goal.seq = seq;
    goal.lease_s = lease_s;
    busy_ = true;
    timeout_s_ = timeout_s;
    sent_ = steady_.now();
    if (!client_->action_server_is_ready()) {
      result_ = make(Code::CONFIG_ERROR, name_ + " 서버 없음");
      busy_ = false;
      return;
    }
    typename rclcpp_action::Client<ActionT>::SendGoalOptions o;
    o.goal_response_callback = [this, seq](typename GoalHandle::SharedPtr gh) {
        if (seq != seq_) {
          if (gh) {
            client_->async_cancel_goal(gh);  // 이미 취소된 요청이 늦게 수락됨 (R11)
          }
          return;
        }
        if (!gh) {
          result_ = make(Code::INVALID_GOAL, name_ + " goal 거부");
          busy_ = false;
          return;
        }
        gh_ = gh;
      };
    if (on_feedback) {
      o.feedback_callback = [this, seq, on_feedback](typename GoalHandle::SharedPtr,
          const std::shared_ptr<const Feedback> fb) {
          if (seq == seq_) {
            on_feedback(*fb);
          }
        };
    }
    o.result_callback = [this, seq](const typename GoalHandle::WrappedResult & r) {
        if (seq != seq_) {
          return;
        }
        gh_.reset();
        busy_ = false;
        if (r.result) {
          result_ = *r.result;
          if (r.code == rclcpp_action::ResultCode::CANCELED && result_->code == Code::NONE) {
            result_->code = Code::CANCELED;
          }
        } else {
          result_ = make(r.code == rclcpp_action::ResultCode::CANCELED ? Code::CANCELED : Code::TIMEOUT,
              name_ + " 결과 없음");
        }
      };
    client_->async_send_goal(goal, o);
  }

  // 결과가 나왔으면 한 번 돌려준다. 시간 초과면 취소하고 TIMEOUT 결과
  std::optional<Result> poll()
  {
    if (result_) {
      auto r = std::move(result_);
      result_.reset();
      return r;
    }
    if (busy_ && (steady_.now() - sent_).seconds() > timeout_s_) {
      cancel();
      char buf[96];
      std::snprintf(buf, sizeof(buf), " 결과 시간 초과 (%.0f s)", timeout_s_);
      return make(Code::TIMEOUT, name_ + buf);
    }
    return std::nullopt;
  }

  // 진행 중 goal 취소 (정지·E-stop·보류·Task 실패). 늦은 응답·결과는 seq 로 버린다
  void cancel()
  {
    ++seq_;
    result_.reset();
    busy_ = false;
    if (gh_) {
      try {
        client_->async_cancel_goal(gh_);
      } catch (const std::exception & e) {  // 이미 끝난 goal (서버가 막 결과를 보냄)
        RCLCPP_DEBUG(node_.get_logger(), "%s 취소: %s", name_.c_str(), e.what());
      }
      gh_.reset();
    }
  }

private:
  static Result make(uint16_t code, const std::string & reason)
  {
    Result r;
    r.success = false;
    r.code = code;
    r.reason = reason;
    return r;
  }

  rclcpp::Node & node_;
  std::string name_;
  typename rclcpp_action::Client<ActionT>::SharedPtr client_;
  rclcpp::Clock steady_{RCL_STEADY_TIME};
  unsigned seq_ = 0;
  bool busy_ = false;
  double timeout_s_ = 0.0;
  rclcpp::Time sent_{0, 0, RCL_STEADY_TIME};
  std::optional<Result> result_;
  typename GoalHandle::SharedPtr gh_;
};

}  // namespace recycle_mission

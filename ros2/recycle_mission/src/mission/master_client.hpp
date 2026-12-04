// mission → 하위 Master action 클라이언트 (perception_master SearchObject·ObserveCheck, control_master Drive·Pick·Place·Recover).
// 안전 검토 R11: goal 마다 seq 를 올리고, 응답·결과 콜백은 지금 seq 만 받는다. 이미 취소(seq 증가)한 뒤 늦게 수락된
// goal 은 바로 취소한다 (control ArmClient·NavClient 와 같은 패턴). R6: goal 에 lease_s 를 싣는다 (서버가 /mission/status 로 감시).
// R7: control_master 는 앞 goal 이 끝나기 전 새 goal 을 REJECT 한다 → 같은 서버 Master 의 클라이언트들이 진행 중 goal 수
//     (group) 를 나눠 갖고, 앞 goal (취소한 것 포함) 의 결과를 받은 뒤에 새 goal 을 보낸다 (drain_wait_s 넘으면 그냥 보냄).
//     보내기는 send() 와 poll() 에서 (mission tick 이 기다리는 클라이언트를 매 주기 poll 한다).
// 결과가 timeout_s 안에 안 오면 (서버가 죽음) 취소하고 TIMEOUT 결과를 만든다.
// 콜백은 노드 executor 안에서만 (단일 스레드 · 기본 callback group) 돈다.
#pragma once

#include <algorithm>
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

  // group: 같은 서버 Master 의 클라이언트들이 같이 쓰는 진행 중 goal 수 (nullptr = 이 클라이언트만)
  MasterClient(rclcpp::Node & node, const std::string & name, std::shared_ptr<int> group = nullptr,
    double drain_wait_s = 3.0)
  : node_(node), name_(name), client_(rclcpp_action::create_client<ActionT>(&node, name)),
    inflight_(group ? group : std::make_shared<int>(0)), drain_wait_s_(drain_wait_s) {}

  bool ready() const { return client_->action_server_is_ready(); }
  bool busy() const { return busy_; }
  int inflight() const { return *inflight_; }
  const std::string & name() const { return name_; }

  // goal.seq · lease_s 는 여기서 채운다. on_feedback 은 지금 goal 의 feedback 만 받는다.
  // 앞 goal 이 서버에서 아직 안 끝났으면 (group 의 진행 중 수 > 0) 결과가 올 때까지 기다렸다 poll() 에서 보낸다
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
    pending_ = Pending{std::move(goal), std::move(on_feedback), seq};
    dispatch();
  }

  // 결과가 나왔으면 한 번 돌려준다. 시간 초과면 취소하고 TIMEOUT 결과
  std::optional<Result> poll()
  {
    dispatch();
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
    pending_.reset();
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
  struct Pending
  {
    Goal goal;
    std::function<void(const Feedback &)> on_feedback;
    unsigned seq;
  };

  // 기다리던 goal 을 보낸다: 앞 goal 결과가 다 왔거나 drain_wait_s 가 지났으면
  void dispatch()
  {
    if (!pending_ || pending_->seq != seq_) {
      pending_.reset();
      return;
    }
    if (*inflight_ > 0 && (steady_.now() - sent_).seconds() < drain_wait_s_) {
      return;
    }
    if (*inflight_ > 0) {
      RCLCPP_WARN(node_.get_logger(), "%s: 앞 goal 결과가 %.1f s 안에 안 옴 — 새 goal 을 그냥 보냄 (서버가 BUSY 로 거부할 수 있음)",
        name_.c_str(), drain_wait_s_);
      *inflight_ = 0;
    }
    Pending p = std::move(*pending_);
    pending_.reset();
    const unsigned seq = p.seq;
    auto inflight = inflight_;
    typename rclcpp_action::Client<ActionT>::SendGoalOptions o;
    o.goal_response_callback = [this, seq, inflight](typename GoalHandle::SharedPtr gh) {
        if (!gh) {
          *inflight = std::max(0, *inflight - 1);  // 거부: 결과가 오지 않는다
        }
        if (seq != seq_) {
          if (gh) {
            client_->async_cancel_goal(gh);  // 이미 취소된 요청이 늦게 수락됨 (R11)
          }
          return;
        }
        if (!gh) {
          result_ = make(Code::INVALID_GOAL, name_ + " goal 거부 (서버 로그 참조: BUSY·INTERLOCK·SAFETY_STOP 등)");
          busy_ = false;
          return;
        }
        gh_ = gh;
      };
    if (p.on_feedback) {
      auto on_feedback = p.on_feedback;
      o.feedback_callback = [this, seq, on_feedback](typename GoalHandle::SharedPtr,
          const std::shared_ptr<const Feedback> fb) {
          if (seq == seq_) {
            on_feedback(*fb);
          }
        };
    }
    o.result_callback = [this, seq, inflight](const typename GoalHandle::WrappedResult & r) {
        *inflight = std::max(0, *inflight - 1);  // 이 goal 은 서버에서 끝남 (취소한 goal 포함)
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
    ++*inflight_;
    client_->async_send_goal(p.goal, o);
  }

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
  std::shared_ptr<int> inflight_;
  double drain_wait_s_;
  std::optional<Pending> pending_;
};

}  // namespace recycle_mission

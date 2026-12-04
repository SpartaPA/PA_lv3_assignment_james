// mission → 하위 Master action 클라이언트 (perception_master SearchObject·ObserveCheck, control_master Drive·Pick·Place·Recover).
// 안전 검토 R11: goal 마다 seq 를 올리고, 응답·결과 콜백은 지금 seq 만 받는다. 이미 취소(seq 증가)한 뒤 늦게 수락된
// goal 은 바로 취소한다 (control ArmClient·NavClient 와 같은 패턴). R6: goal 에 lease_s 를 싣는다 (서버가 /mission/status 로 감시).
// R7: control_master 는 앞 goal 이 끝나기 전 새 goal 을 REJECT 한다 → 같은 서버 Master 의 클라이언트들이 진행 중 goal 수
//     (group) 를 나눠 갖고, 앞 goal (취소한 것 포함) 의 결과를 받은 뒤에 새 goal 을 보낸다 (drain_wait_s 넘으면 그냥 보냄).
//     보내기는 send() 와 poll() 에서 (mission tick 이 기다리는 클라이언트를 매 주기 poll 한다).
// 결과가 timeout_s 안에 안 오면 취소하고 TIMEOUT 결과를 만든다.
// 서버 Master 생존 (set_alive_check, mission: 상태 토픽 신선도): 보낼 때·기다리는 동안 서버 Master 가 죽었으면 timeout 을
//     기다리지 않고 취소하고 MASTER_LOST 결과 (DDS 의 server_is_ready 는 서버 사망을 늦게 알린다).
// 거부 사유 (3단계): 서버가 REJECT 하면 결과가 없다 → set_reject_lookup 으로 준 함수 (mission: /control/status last_reject_*)
//     로 그 goal (seq·run_id) 의 FailureCode·사유를 reject_wait_s 동안 찾아 결과로 만든다. 못 찾으면 INVALID_GOAL "goal 거부".
// 지난 goal 의 결과 (3단계): 취소·대체한 goal (seq 가 지난 것) 의 결과는 poll() 로 돌려주지 않지만, set_stale_result_handler
//     로 준 함수에 그 goal 의 run_id 와 같이 넘긴다 (mission: 취소된 Pick 의 VLA 기록 줄을 잃지 않게).
// 콜백은 노드 executor 안에서만 (단일 스레드 · 기본 callback group) 돈다.
#pragma once

#include <algorithm>
#include <cstdio>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <utility>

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
  // (seq, run_id) → 서버가 남긴 거부 {FailureCode, 사유}. 아직 모르면 nullopt
  using RejectLookup = std::function<std::optional<std::pair<uint16_t, std::string>>(unsigned, const std::string &)>;
  // 지난 goal (취소·대체·시간 초과 뒤) 의 결과와 그 goal 의 run_id
  using StaleHandler = std::function<void(const Result &, const std::string &)>;
  // 서버 Master 가 살아 있나. 죽었으면 사유
  using AliveCheck = std::function<std::optional<std::string>()>;

  // group: 같은 서버 Master 의 클라이언트들이 같이 쓰는 진행 중 goal 수 (nullptr = 이 클라이언트만)
  MasterClient(rclcpp::Node & node, const std::string & name, std::shared_ptr<int> group = nullptr,
    double drain_wait_s = 3.0)
  : node_(node), name_(name), client_(rclcpp_action::create_client<ActionT>(&node, name)),
    inflight_(group ? group : std::make_shared<int>(0)), drain_wait_s_(drain_wait_s) {}

  void set_reject_lookup(RejectLookup f, double wait_s = 1.0)
  {
    reject_lookup_ = std::move(f);
    reject_wait_s_ = wait_s;
  }
  void set_stale_result_handler(StaleHandler f) { stale_ = std::move(f); }
  void set_alive_check(AliveCheck f) { alive_ = std::move(f); }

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
    if (alive_) {
      if (const auto why = alive_()) {
        result_ = make(Code::MASTER_LOST, name_ + ": " + *why);
        busy_ = false;
        return;
      }
    }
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
    check_rejected();
    if (result_) {
      auto r = std::move(result_);
      result_.reset();
      return r;
    }
    if (busy_ && alive_) {  // 서버 Master 사망 → 결과 시간 초과를 기다리지 않음 (시간 초과보다 먼저 본다)
      if (const auto why = alive_()) {
        cancel();
        return make(Code::MASTER_LOST, name_ + ": " + *why);
      }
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
    rejected_.reset();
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
  struct Rejected
  {
    unsigned seq;
    std::string run_id;
    rclcpp::Time at;
  };

  // 거부된 goal 의 사유를 찾는다 (서버 상태 토픽이 응답보다 늦게 올 수 있어 reject_wait_s 동안)
  void check_rejected()
  {
    if (!rejected_ || rejected_->seq != seq_) {
      rejected_.reset();
      return;
    }
    if (const auto why = reject_lookup_(rejected_->seq, rejected_->run_id)) {
      result_ = make(why->first, name_ + " goal 거부: " + why->second);
    } else if ((steady_.now() - rejected_->at).seconds() > reject_wait_s_) {
      result_ = make(Code::INVALID_GOAL, name_ + " goal 거부 (사유를 받지 못함 — 서버 로그 참조)");
    } else {
      return;
    }
    rejected_.reset();
    busy_ = false;
  }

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
    const std::string run_id = p.goal.run_id;
    auto inflight = inflight_;
    typename rclcpp_action::Client<ActionT>::SendGoalOptions o;
    o.goal_response_callback = [this, seq, run_id, inflight](typename GoalHandle::SharedPtr gh) {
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
          if (reject_lookup_) {  // 서버가 남긴 사유 (FailureCode) 를 찾아 결과로 (poll 에서)
            rejected_ = Rejected{seq, run_id, steady_.now()};
            check_rejected();
            return;
          }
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
    o.result_callback = [this, seq, run_id, inflight](const typename GoalHandle::WrappedResult & r) {
        *inflight = std::max(0, *inflight - 1);  // 이 goal 은 서버에서 끝남 (취소한 goal 포함)
        if (seq != seq_) {
          if (stale_ && r.result) {
            stale_(*r.result, run_id);  // 취소·대체한 goal 의 결과 (기록 줄 등은 버리지 않는다)
          }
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
  RejectLookup reject_lookup_;
  double reject_wait_s_ = 1.0;
  std::optional<Rejected> rejected_;
  StaleHandler stale_;
  AliveCheck alive_;
};

}  // namespace recycle_mission

// GoalServer<ActionT> (control_master): Drive·Pick·Place·Recover 서버의 공통 틀.
//   on_goal    lease_s 검사 → ControlMaster::admit (E-stop·mission lease·활성 goal/인터록, R3·R4·R5)
//              → 서버별 check_goal (R8·R9) → 거부면 REJECT (사유·code 는 로그와 /control/status last_reject_*)
//   on_cancel  하위 취소를 기다리지 않고 바로 ControlMaster::halt (바퀴 0, Nav2·팔·VLA 취소) → ACCEPT (R7).
//              goal 은 다음 tick 에 canceled 로 끝나고, 그때까지 새 goal 은 REJECT (활성 슬롯이 안 비었음)
//   tick       취소 중 → canceled, goal lease (R6) 만료 → abort (LEASE_EXPIRED), 그 밖 → step()
//   finish     result (success·code·reason·failed_step·steps) 를 채워 끝내고 활성 슬롯을 비운다
// 단계 기록: feedback(step) 이 바뀔 때마다 StepTrace 하나 (result.steps).
#pragma once

#include <memory>
#include <optional>
#include <string>
#include <utility>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include "recycle_interfaces/msg/failure_code.hpp"
#include "shared/base_motion.hpp"
#include "node/control_master.hpp"

namespace recycle_mission
{

template<class ActionT>
class GoalServer
{
public:
  using Goal = typename ActionT::Goal;
  using Result = typename ActionT::Result;
  using Feedback = typename ActionT::Feedback;
  using GoalHandle = rclcpp_action::ServerGoalHandle<ActionT>;
  using Code = recycle_interfaces::msg::FailureCode;

  GoalServer(ControlMaster & m, const std::string & action_name, Interlock::Kind kind)
  : m_(m), kind_(kind), name_(Interlock::name(kind))
  {
    server_ = rclcpp_action::create_server<ActionT>(&m_, action_name,
        [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const Goal> g) {return on_goal(*g);},
        [this](const std::shared_ptr<GoalHandle> gh) {return on_cancel(gh);},
        [this](const std::shared_ptr<GoalHandle> gh) {on_accepted(gh);});
  }
  virtual ~GoalServer() = default;

  bool active() const { return static_cast<bool>(gh_); }
  const std::string & step_name() const { return step_; }

  void tick()
  {
    if (!gh_) {
      return;
    }
    if (gh_->is_canceling()) {
      finish(false, Code::CANCELED, "취소");
      return;
    }
    if (const auto why = m_.lease_expired(accepted_steady_, goal_->lease_s)) {
      RCLCPP_ERROR(m_.get_logger(), "%s abort: %s — 바퀴 0, 하위 취소", name_.c_str(), why->c_str());
      m_.halt(*why);
      finish(false, Code::LEASE_EXPIRED, *why);
      return;
    }
    if (pending_fail_) {
      const auto f = *pending_fail_;
      pending_fail_.reset();
      finish(false, f.first, f.second);
      return;
    }
    step();
    // feedback 은 단계가 바뀔 때만 내므로, 수락 응답 전에 낸 것 (클라이언트가 버림) 을 메우려 0.5 s 마다 지금 단계를 다시 낸다
    if (gh_ && (m_.steady_now() - fb_at_).seconds() > 0.5) {
      publish_feedback();
    }
  }

  // ControlMaster 가 끝냄 (E-stop·mission lease 만료). 정지는 이미 halt 로 했다
  void abort_now(uint16_t code, const std::string & reason)
  {
    if (gh_) {
      finish(false, code, reason);
    }
  }

protected:
  // control 이 만든 회차 기록 줄: result.record_lines 에 쌓고 (정상·취소·abort 결과 모두 실림) 바로 /control/run_log 로도
  void add_record(const std::string & line)
  {
    result_->record_lines.push_back(line);
    m_.publish_record(line);
  }

  // 서버별 goal 검사 (R8·R9). {0, ""} = 받음
  virtual std::pair<uint16_t, std::string> check_goal(const Goal &) { return {Code::NONE, ""}; }
  virtual void start() = 0;  // 받은 직후 (goal_ 있음)
  virtual void step() = 0;   // 매 주기
  virtual void on_finish(bool /*ok*/) {}  // 끝날 때 서버 상태 정리 (result_ 채우기도)

  void feedback(const std::string & step, const std::string & detail = "")
  {
    if (!gh_) {
      return;
    }
    if (step != step_) {
      if (!step_.empty()) {
        result_->steps.push_back(m_.trace(step_, step_since_, "ok", note_));
      }
      RCLCPP_INFO(m_.get_logger(), "%s: %s → %s%s%s", name_.c_str(), step_.empty() ? "(시작)" : step_.c_str(),
        step.c_str(), detail.empty() ? "" : " — ", detail.c_str());
      step_ = step;
      step_since_ = m_.now();
    }
    note_ = detail;
    publish_feedback();
  }

  void publish_feedback()
  {
    auto fb = std::make_shared<Feedback>();
    fb->step = step_;
    fb->detail = note_;
    fill_feedback(*fb);
    gh_->publish_feedback(fb);
    fb_at_ = m_.steady_now();
  }
  virtual void fill_feedback(Feedback &) {}

  // start() 안에서 바로 실패: 다음 tick 에 finish (수락 콜백 안에서 끝내지 않는다)
  void fail_later(uint16_t code, const std::string & reason) { pending_fail_ = std::make_pair(code, reason); }

  void finish(bool ok, uint16_t code, const std::string & reason)
  {
    if (!gh_) {
      return;
    }
    m_.motion().clear();
    m_.motion().request_stop();
    on_finish(ok);
    auto r = std::move(result_);
    r->success = ok;
    r->code = ok ? Code::NONE : code;
    r->reason = reason;
    r->failed_step = ok ? "" : step_;
    const char * outcome = ok ? "ok" : code == Code::CANCELED ? "cancel" : "fail";
    if (!step_.empty()) {
      r->steps.push_back(m_.trace(step_, step_since_, outcome, reason));
    }
    auto gh = std::move(gh_);
    gh_.reset();
    goal_.reset();
    step_.clear();
    m_.interlock().end();
    m_.beep_result(ok, code == Code::CANCELED);
    if (ok) {
      RCLCPP_INFO(m_.get_logger(), "%s 성공: %s", name_.c_str(), reason.c_str());
    } else {
      RCLCPP_WARN(m_.get_logger(), "%s 실패 [code %u, %s]: %s", name_.c_str(), code, r->failed_step.c_str(),
        reason.c_str());
    }
    if (code == Code::CANCELED && gh->is_canceling()) {
      gh->canceled(r);
    } else if (ok) {
      gh->succeed(r);
    } else {
      gh->abort(r);
    }
    m_.publish_status();
  }

  ControlMaster & m_;
  std::shared_ptr<const Goal> goal_;
  std::shared_ptr<Result> result_;
  std::string step_;
  rclcpp::Time accepted_steady_{0, 0, RCL_STEADY_TIME};

private:
  rclcpp_action::GoalResponse on_goal(const Goal & g)
  {
    std::pair<uint16_t, std::string> r{Code::NONE, ""};
    if (!(g.lease_s > 0.0)) {
      r = {Code::INVALID_GOAL, "lease_s 가 0 이하"};
    }
    if (r.first == Code::NONE) {
      r = m_.admit(kind_);
    }
    if (r.first == Code::NONE) {
      r = check_goal(g);
    }
    if (r.first != Code::NONE) {
      m_.note_reject(r.first, name_ + " goal 거부: " + r.second, name_, g.seq, g.run_id);
      return rclcpp_action::GoalResponse::REJECT;
    }
    m_.interlock().begin(kind_);  // 슬롯을 바로 잡는다 (같은 주기에 온 다른 goal 은 BUSY/INTERLOCK)
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse on_cancel(const std::shared_ptr<GoalHandle> gh)
  {
    if (gh_ && gh == gh_) {  // R7: 하위 취소 완료를 기다리지 않고 바퀴 0
      m_.halt(name_ + " 취소");
    }
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  void on_accepted(const std::shared_ptr<GoalHandle> & gh)
  {
    gh_ = gh;
    goal_ = gh->get_goal();
    result_ = std::make_shared<Result>();
    accepted_steady_ = m_.steady_now();
    step_.clear();
    note_.clear();
    pending_fail_.reset();
    RCLCPP_INFO(m_.get_logger(), "%s goal 받음 (run %s, cycle %u, seq %u)", name_.c_str(), goal_->run_id.c_str(),
      goal_->cycle, goal_->seq);
    m_.note_goal_run(goal_->run_id);  // 회차 진행 판단 (footprint·Nav2 가속) — start() 가 Nav2 goal 을 보내기 전에
    start();
    m_.publish_status();
  }

  Interlock::Kind kind_;
  std::string name_;
  typename rclcpp_action::Server<ActionT>::SharedPtr server_;
  std::shared_ptr<GoalHandle> gh_;
  rclcpp::Time step_since_{0, 0, RCL_ROS_TIME};
  std::string note_;
  rclcpp::Time fb_at_{0, 0, RCL_STEADY_TIME};
  std::optional<std::pair<uint16_t, std::string>> pending_fail_;
};

}  // namespace recycle_mission

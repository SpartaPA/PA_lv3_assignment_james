#include "search/search_server.hpp"

#include <utility>

#include "node/perception_master.hpp"

namespace recycle_mission
{

SearchServer::SearchServer(PerceptionMaster & m, const std::string & action_name)
: m_(m), merger_(m.params().merge_radius_m)
{
  server_ = rclcpp_action::create_server<Action>(&m_, action_name,
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const Action::Goal> g) {return on_goal(*g);},
      [](const std::shared_ptr<GoalHandle>) {return rclcpp_action::CancelResponse::ACCEPT;},  // tick 에서 끝냄
      [this](const std::shared_ptr<GoalHandle> gh) {on_accepted(gh);});
}

rclcpp_action::GoalResponse SearchServer::on_goal(const Action::Goal & g)
{
  const bool arrays_ok = g.retry_classes.size() == g.retry_positions.size() &&
    g.retry_classes.size() == g.retry_excluded.size();
  if ((g.mode != Action::Goal::OBSERVE && g.mode != Action::Goal::SELECT) || !(g.lease_s > 0.0) || !arrays_ok ||
    (g.mode == Action::Goal::OBSERVE && !(g.observe_s >= 0.0)))
  {
    RCLCPP_WARN(m_.get_logger(), "SearchObject goal 거부 (INVALID_GOAL): mode %u, lease_s %.2f, retry 배열 %s", g.mode,
      g.lease_s, arrays_ok ? "ok" : "길이 다름");
    return rclcpp_action::GoalResponse::REJECT;
  }
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

// 새 goal 은 앞 goal 을 대체한다 (관측만 하므로 안전). 앞 goal 은 CANCELED 로 끝낸다
void SearchServer::on_accepted(const std::shared_ptr<GoalHandle> & gh)
{
  if (active_) {
    if (selecting_) {
      m_.select_step().cancel();
    }
    finish(std::make_shared<Action::Result>(), false, FailureCode::CANCELED, "새 SearchObject goal 로 대체");
  }
  active_ = gh;
  goal_ = gh->get_goal();
  accepted_steady_ = m_.steady_now();
  since_ = m_.now();
  selecting_ = false;
  auto fb = std::make_shared<Action::Feedback>();
  if (goal_->mode == Action::Goal::OBSERVE) {
    if (goal_->reset) {  // Search 첫 방향: 앞 관측 묶음·VLM 선택 관측 기록을 비운다 (나누기 전 enter_search)
      merger_.clear();
      m_.select_step().cancel();
    }
    fb->step = "OBSERVE";
    fb->detail = "관측 중 (" + std::to_string(merger_.clusters().size()) + " 묶음)";
    gh->publish_feedback(fb);
    return;
  }
  fb->step = "SELECT";
  fb->detail = goal_->use_vlm_select ? "VLM 대상 선택 중" : "대상 선택";
  gh->publish_feedback(fb);
  start_select();
}

bool SearchServer::observing() const
{
  return active_ && goal_->mode == Action::Goal::OBSERVE &&
         (m_.now() - since_).seconds() >= m_.params().observe_settle_s;
}

void SearchServer::on_frame(const rclcpp::Time & stamp, const std::vector<Observation> & frame,
  std::vector<TargetSelectStep::Box> boxes, const std::vector<std::string> & no_depth)
{
  if (!observing()) {
    return;
  }
  m_.select_step().note_frame(stamp, std::move(boxes), no_depth);  // VLM 대상 선택용 관측 프레임
  for (const auto & o : frame) {
    merger_.add(o);
  }
}

void SearchServer::on_tf_fail()
{
  if (observing()) {
    m_.select_step().note_tf_fail();  // VLM 선택은 이 관측을 믿지 않는다 (보류)
  }
}

// 대상 선택. 재시도 기록은 mission 이 goal 로 준다 (RetryBook 순서 그대로, 제외 항목은 kExcluded 회)
void SearchServer::start_select()
{
  const auto & g = *goal_;
  RetryBook retries(g.retry_match_radius_m > 0.0 ? g.retry_match_radius_m : 0.15);
  for (std::size_t i = 0; i < g.retry_classes.size(); ++i) {
    retries.append(g.retry_classes[i], {g.retry_positions[i].x, g.retry_positions[i].y},
      g.retry_excluded[i] ? RetryBook::kExcluded : 0);
  }
  SelectParams q = m_.params().select;
  q.classes = g.classes;
  q.max_retries = 0;  // 제외 판단은 mission 이 retry_excluded 로 이미 했다 (0 회 = 통과, kExcluded = 제외)
  if (g.use_vlm_select) {
    TargetSelectStep::Request req;
    req.run_id = g.run_id;
    req.instruction = g.instruction;
    req.requested = g.requested;
    req.run_kind = g.run_kind;
    req.test_type = g.test_type;
    req.ctx.first_selection = g.first_selection;
    req.quality = q;
    selecting_ = true;
    m_.select_step().start(merger_.clusters(), retries, req);  // 결과는 tick (poll)
    return;
  }
  auto r = std::make_shared<Action::Result>();
  const auto & cs = merger_.clusters();
  r->clusters = static_cast<uint32_t>(cs.size());
  std::string why;
  const auto pose = m_.robot_pose(why);
  if (!pose) {
    finish(r, false, FailureCode::TF_FAIL, "대상 선택: 차체 위치를 모름 (" + why + ")");
    return;
  }
  const auto idx = select_target(cs, *pose, q, retries);
  // 후보마다 선택 조건 결과 (12-05 실물: "조건 통과 없음" 만 남아 어느 조건인지 몰랐음)
  for (std::size_t i = 0; i < cs.size(); ++i) {
    const auto & c = cs[i];
    const double d = distance(position(*pose), c.mean());
    std::string fail;
    if (!q.classes.empty() && std::find(q.classes.begin(), q.classes.end(), c.cls) == q.classes.end()) {
      fail += " 종류 아님";
    }
    if (c.n < q.min_observations) {
      fail += " 관측 " + std::to_string(c.n) + " < " + std::to_string(q.min_observations);
    }
    if (c.mean_score() < q.min_score) {
      fail += " 점수 부족";
    }
    if (retries.failures(c.cls, c.mean()) > q.max_retries) {
      fail += " 재시도 초과";
    }
    if (d > q.max_distance) {
      fail += " 너무 멂";
    }
    RCLCPP_INFO(m_.get_logger(), "후보 %zu: %s (%.2f, %.2f) n=%zu score=%.2f 거리 %.2f m std %.3f →%s", i, c.cls.c_str(),
      c.mean().x, c.mean().y, c.n, c.mean_score(), d, c.std_xy(), fail.empty() ? " 통과" : fail.c_str());
  }
  if (!idx) {
    finish(r, true, FailureCode::NO_TARGET, "후보 " + std::to_string(cs.size()) + " 묶음, 조건 통과 없음");
    return;
  }
  r->found = true;
  r->target = to_object_target(cs[*idx], m_.params().odom_frame, m_.now());
  finish(r, true, FailureCode::NONE, "규칙 선택 (가장 가까운 조건 통과 묶음)");
}

void SearchServer::tick()
{
  if (!active_) {
    return;
  }
  if (active_->is_canceling()) {
    if (selecting_) {
      m_.select_step().cancel();
    }
    finish(std::make_shared<Action::Result>(), false, FailureCode::CANCELED, "취소");
    return;
  }
  if (const auto why = m_.lease_expired(accepted_steady_, goal_->lease_s)) {
    if (selecting_) {
      m_.select_step().cancel();
    }
    RCLCPP_WARN(m_.get_logger(), "SearchObject abort: %s", why->c_str());
    finish(std::make_shared<Action::Result>(), false, FailureCode::LEASE_EXPIRED, *why);
    return;
  }
  if (goal_->mode == Action::Goal::OBSERVE) {
    if ((m_.now() - since_).seconds() >= goal_->observe_s) {
      auto r = std::make_shared<Action::Result>();
      r->clusters = static_cast<uint32_t>(merger_.clusters().size());
      finish(r, true, FailureCode::NONE, "관측 " + std::to_string(r->clusters) + " 묶음");
    }
    return;
  }
  if (!selecting_) {
    return;
  }
  const auto res = m_.select_step().poll();
  if (!res) {
    return;
  }
  selecting_ = false;
  const SelectDecision & d = res->decision;
  RCLCPP_INFO(m_.get_logger(), "SearchObject SELECT (VLM): %s — %s", to_string(d.action), d.detail.c_str());
  auto r = std::make_shared<Action::Result>();
  const auto & cs = merger_.clusters();
  r->clusters = static_cast<uint32_t>(cs.size());
  r->select_record = res->log_json;
  switch (d.action) {
    case SelectAction::GO:
      r->found = true;
      r->target = to_object_target(cs.at(d.cluster), m_.params().odom_frame, m_.now());
      finish(r, true, FailureCode::NONE, d.detail);
      break;
    case SelectAction::HOLD:
      r->hold_reason = d.hold_reason;
      finish(r, false, FailureCode::HOLD, d.detail);
      break;
    case SelectAction::DONE:
      finish(r, true, FailureCode::NO_TARGET, d.detail);
      break;
  }
}

void SearchServer::finish(const std::shared_ptr<Action::Result> & r, bool ok, uint16_t code, const std::string & reason)
{
  if (!active_) {
    return;
  }
  const std::string step = goal_->mode == Action::Goal::OBSERVE ? "OBSERVE" : "SELECT";
  r->success = ok;
  r->code = code;
  r->reason = reason;
  r->failed_step = ok ? "" : step;
  const char * outcome = ok ? "ok" : code == FailureCode::CANCELED ? "cancel" : "fail";
  r->steps.push_back(m_.trace(step, since_, outcome, reason));
  auto gh = std::move(active_);
  active_.reset();
  selecting_ = false;
  if (code == FailureCode::CANCELED && gh->is_canceling()) {
    gh->canceled(r);
  } else if (ok) {
    gh->succeed(r);
  } else {
    gh->abort(r);
  }
}

}  // namespace recycle_mission

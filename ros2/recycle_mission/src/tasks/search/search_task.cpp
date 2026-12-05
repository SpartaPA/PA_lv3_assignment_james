#include "tasks/search/search_task.hpp"

#include <cmath>
#include <cstdio>
#include <sstream>

namespace recycle_mission
{

namespace
{
constexpr double kDeg = M_PI / 180.0;
}

void SearchTask::enter()
{
  c_.cancel_perception();
  c_.target_valid = false;
  c_.rec.reset_cycle();  // Search 단계 기록부터 새 사이클 기록에 쌓인다
  index_ = 0;
  clusters_ = 0;
  const double step = c_.p.search_step_deg;
  positions_ = c_.p.search_max_deg >= 360.0 - 1e-6 ?
    static_cast<int>(std::ceil(360.0 / step - 1e-9)) :
    static_cast<int>(std::floor(c_.p.search_max_deg / step + 1e-9)) + 1;
  c_.ops.set_action(Action::DETECT_ITEMS);
  turning_ = false;
  send_observe(true);  // 첫 방향: 앞 관측 묶음을 비우고 시작
}

void SearchTask::cancel()
{
  c_.search->cancel();
  c_.drive->cancel();
}

// 지금 방향에서 search_dwell_s 동안 관측 (perception_master SearchObject OBSERVE)
void SearchTask::send_observe(bool reset)
{
  SearchObjectA::Goal g;
  c_.fill(g);
  g.mode = SearchObjectA::Goal::OBSERVE;
  g.reset = reset;
  g.observe_s = c_.p.search_dwell_s;
  c_.search->send(g, c_.p.master_lease_s, c_.p.perception_goal_timeout_s);
}

std::optional<TaskResult> SearchTask::tick()
{
  const Action a = c_.ops.action();
  if (a == Action::SELECT_TARGET) {  // 대상 선택 응답 대기 (멈춘 채, Nav·팔 없음)
    if (const auto r = c_.search->poll()) {
      return on_select_result(*r);
    }
    return std::nullopt;
  }
  if (a != Action::DETECT_ITEMS) {
    return std::nullopt;
  }
  if (!turning_) {
    const auto r = c_.search->poll();
    if (!r) {
      return std::nullopt;
    }
    if (!r->success) {
      return TaskResult::fail("관측 실패: " + r->reason, r->code);
    }
    clusters_ = r->clusters;
    if (index_ + 1 >= positions_) {
      c_.ops.set_action(Action::ESTIMATE_POSE, "관측 끝: 후보 " + std::to_string(clusters_) + " 묶음");
      begin_select();
      return std::nullopt;
    }
    // 다음 방향으로 제자리 회전 (control_master Drive(HEADING), base_frame 기준 상대 yaw)
    DriveA::Goal g;
    c_.fill(g);
    g.drive_target = DriveA::Goal::HEADING;
    g.target = c_.stamped(c_.p.base_frame, Pose2d{0.0, 0.0, c_.p.search_step_deg * kDeg});
    g.carrying = c_.picked;
    c_.drive->send(g, c_.p.master_lease_s, c_.p.control_goal_timeout_s,
      [this](const DriveA::Feedback & fb) {c_.ops.on_control_feedback(fb.step, fb.detail, false);});
    turning_ = true;
    return std::nullopt;
  }
  const auto r = c_.drive->poll();
  if (!r) {
    return std::nullopt;
  }
  if (!r->success) {
    return TaskResult::fail(r->reason, r->code);
  }
  ++index_;
  turning_ = false;
  send_observe(false);
  return std::nullopt;
}

// 대상 선택 (Nav 로 물품에 가기 전). 관측을 멈춘 뒤 부른다. 결과는 tick → on_select_result
void SearchTask::begin_select()
{
  SearchObjectA::Goal g;
  c_.fill(g);
  g.mode = SearchObjectA::Goal::SELECT;
  g.classes = c_.select_params().classes;
  g.requested = c_.only;
  g.instruction = c_.run.instruction().text;
  g.run_kind = c_.run.meta().run_kind;
  g.test_type = c_.run.meta().test_type;
  g.use_vlm_select = c_.select_on;
  // 최초 판단 = 이 회차에서 아직 수거를 마친 대상이 없음 (첫 사이클이 실패한 뒤의 부재도 보류)
  g.first_selection = c_.succeeded == 0;
  for (const auto & e : c_.retries.entries()) {  // 재시도 기록 (한도를 넘었거나 VLM 이 거부한 목표는 제외)
    geometry_msgs::msg::Point pt;
    pt.x = e.p.x;
    pt.y = e.p.y;
    g.retry_classes.push_back(e.cls);
    g.retry_positions.push_back(pt);
    g.retry_excluded.push_back(e.count > c_.p.select.max_retries);
  }
  g.retry_match_radius_m = c_.retries.radius();
  c_.ops.set_action(Action::SELECT_TARGET, c_.select_on ? "VLM 대상 선택 중" : "");
  c_.search->send(g, c_.p.master_lease_s, c_.p.perception_goal_timeout_s,
    [this](const SearchObjectA::Feedback & fb) {c_.ops.on_perception_feedback(fb.step, fb.detail);});
}

std::optional<TaskResult> SearchTask::on_select_result(const SearchObjectA::Result & r)
{
  if (!r.select_record.empty()) {  // VLM 대상 선택 기록 줄 (perception_master 가 만든 vlm_select JSON 그대로)
    c_.ops.log_line(r.select_record);
    const char * act = r.found ? "go" : r.code == fc::HOLD ? "hold" : "done";
    RCLCPP_INFO(c_.node.get_logger(), "VLM 대상 선택: %s — %s", act, r.reason.c_str());
  }
  if (r.found) {
    return select_and_finish(r);
  }
  if (r.code == fc::HOLD) {
    // VLM 보류 (모호·부재·VLM 오류): 이동·팔 명령 없이 멈추고 새 지시 또는 /mission/stop 을 기다린다.
    // Mission COMPLETE (hold), 회차 결과 hold
    const std::string why = "보류(" + r.hold_reason + "): " + r.reason;
    return TaskResult::abort(RunEnd::HELD, why, why + " — 이동·팔 차단, 새 지시 또는 /mission/stop 대기");
  }
  if (r.code == fc::NO_TARGET) {
    return TaskResult::ok(r.reason, false);
  }
  return TaskResult::fail("대상 선택 실패: " + r.reason, r.code);
}

TaskResult SearchTask::select_and_finish(const SearchObjectA::Result & r)
{
  c_.ops.set_action(Action::SELECT_TARGET);
  std::ostringstream o;
  o << "후보 " << r.clusters << " 묶음";
  const auto & t = r.target;
  c_.ops.begin_cycle(t);
  char buf[160];
  std::snprintf(buf, sizeof(buf), ", 선택 %s (%.3f, %.3f) n=%u score=%.2f std=%.3f 시도 %d", t.class_name.c_str(),
    t.pose.pose.position.x, t.pose.pose.position.y, t.observations, t.confidence, t.position_std_m,
    c_.rec.record().attempt);
  o << buf;
  const ClassParams * cp = c_.p.find(t.class_name);
  if (cp == nullptr) {
    return TaskResult::fail("클래스 파라미터 없음: " + t.class_name, fc::INVALID_GOAL);
  }
  if (cp->bin_pose.empty()) {
    // 집은 뒤 놓을 곳이 없으면 위험하므로 움직이기 전에 실패시킨다
    return TaskResult::fail(t.class_name +
             ".bin_pose 가 비어 있음 — config/mission.yaml 에 수거함 위치 [x, y, yaw] 를 측정해 넣을 것", fc::INVALID_GOAL);
  }
  RCLCPP_INFO(c_.node.get_logger(), "%s", o.str().c_str());
  return TaskResult::ok(o.str());
}

}  // namespace recycle_mission

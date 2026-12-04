// Task Search (MissionMaster 멤버, 선언은 mission_master.hpp).
//   DETECT_ITEMS (방향마다 perception SearchObject OBSERVE, 사이에 control Drive(HEADING) 제자리 회전)
//   → ESTIMATE_POSE (관측 묶음 수) → SELECT_TARGET (SearchObject SELECT: 규칙 또는 VLM 선택·보류).
// 관측 병합·대상 선택은 perception_master (SearchServer), 회전은 control_master (DriveServer). Perception 은 Control 을
// 직접 부르지 않는다 — mission 이 OBSERVE ↔ HEADING 을 search 위치 수만큼 번갈아 부른다.
// 수거함 위치 준비는 Task 가 아니라 IDLE→RUN 시작 처리 안 (mission_manager.cpp start_mission).
#include "mission_master.hpp"

#include <cmath>
#include <sstream>

namespace recycle_mission
{

// ---------------- Search ----------------
void MissionMaster::enter_search()
{
  cancel_perception();
  target_valid_ = false;
  cycle_open_ = false;
  record_ = CycleRecord{};
  record_.start = stage_.start;
  record_.stages.clear();
  search_index_ = 0;
  search_clusters_ = 0;
  const double step = p_.search_step_deg;
  search_positions_ = p_.search_max_deg >= 360.0 - 1e-6 ?
    static_cast<int>(std::ceil(360.0 / step - 1e-9)) :
    static_cast<int>(std::floor(p_.search_max_deg / step + 1e-9)) + 1;
  set_action(Action::DETECT_ITEMS);
  search_turning_ = false;
  send_observe(true);  // 첫 방향: 앞 관측 묶음을 비우고 시작
}

// 지금 방향에서 search_dwell_s 동안 관측 (perception_master SearchObject OBSERVE)
void MissionMaster::send_observe(bool reset)
{
  SearchObject::Goal g;
  fill_master_goal(g);
  g.mode = SearchObject::Goal::OBSERVE;
  g.reset = reset;
  g.observe_s = p_.search_dwell_s;
  search_client_->send(g, p_.master_lease_s, p_.perception_goal_timeout_s);
}

void MissionMaster::tick_search()
{
  if (action_ == Action::SELECT_TARGET) {  // 대상 선택 응답 대기 (멈춘 채, Nav·팔 없음)
    if (const auto r = search_client_->poll()) {
      on_select_result(*r);
    }
    return;
  }
  if (action_ != Action::DETECT_ITEMS) {
    return;
  }
  if (!search_turning_) {
    const auto r = search_client_->poll();
    if (!r) {
      return;
    }
    if (!r->success) {
      finish(false, "관측 실패: " + r->reason);
      return;
    }
    search_clusters_ = r->clusters;
    if (search_index_ + 1 >= search_positions_) {
      set_action(Action::ESTIMATE_POSE, "관측 끝: 후보 " + std::to_string(search_clusters_) + " 묶음");
      begin_select();
      return;
    }
    // 다음 방향으로 제자리 회전 (control_master Drive(HEADING), base_frame 기준 상대 yaw)
    DriveA::Goal g;
    fill_master_goal(g);
    g.drive_target = DriveA::Goal::HEADING;
    g.target = stamped(p_.base_frame, Pose2d{0.0, 0.0, p_.search_step_deg * kDeg});
    g.carrying = picked_;
    drive_client_->send(g, p_.master_lease_s, p_.control_goal_timeout_s,
      [this](const DriveA::Feedback & fb) {on_control_feedback(fb.step, fb.detail, false);});
    search_turning_ = true;
    return;
  }
  const auto r = drive_client_->poll();
  if (!r) {
    return;
  }
  if (!r->success) {
    finish(false, r->reason);
    return;
  }
  ++search_index_;
  search_turning_ = false;
  send_observe(false);
}

// 대상 선택 (Nav 로 물품에 가기 전). 관측을 멈춘 뒤 부른다. 결과는 tick_search → on_select_result
void MissionMaster::begin_select()
{
  SearchObject::Goal g;
  fill_master_goal(g);
  g.mode = SearchObject::Goal::SELECT;
  g.classes = select_params().classes;
  g.requested = only_;
  g.instruction = run_.instruction().text;
  g.run_kind = run_.meta().run_kind;
  g.test_type = run_.meta().test_type;
  g.use_vlm_select = select_on_;
  // 최초 판단 = 이 회차에서 아직 수거를 마친 대상이 없음 (첫 사이클이 실패한 뒤의 부재도 보류)
  g.first_selection = succeeded_ == 0;
  for (const auto & e : retries_.entries()) {  // 재시도 기록 (한도를 넘었거나 VLM 이 거부한 목표는 제외)
    geometry_msgs::msg::Point pt;
    pt.x = e.p.x;
    pt.y = e.p.y;
    g.retry_classes.push_back(e.cls);
    g.retry_positions.push_back(pt);
    g.retry_excluded.push_back(e.count > p_.select.max_retries);
  }
  g.retry_match_radius_m = retries_.radius();
  set_action(Action::SELECT_TARGET, select_on_ ? "VLM 대상 선택 중" : "");
  search_client_->send(g, p_.master_lease_s, p_.perception_goal_timeout_s,
    [this](const SearchObject::Feedback & fb) {on_perception_feedback(fb.step, fb.detail);});
}

void MissionMaster::on_select_result(const SearchObject::Result & r)
{
  using Code = recycle_interfaces::msg::FailureCode;
  if (!r.select_record.empty()) {  // VLM 대상 선택 기록 줄 (perception_master 가 만든 vlm_select JSON 그대로)
    log_line(r.select_record);
    const char * act = r.found ? "go" : r.code == Code::HOLD ? "hold" : "done";
    RCLCPP_INFO(get_logger(), "VLM 대상 선택: %s — %s", act, r.reason.c_str());
  }
  if (r.found) {
    select_and_finish(r);
  } else if (r.code == Code::HOLD) {
    hold_mission(r.hold_reason, r.reason);
  } else if (r.code == Code::NO_TARGET) {
    finish(true, r.reason, false);
  } else {
    finish(false, "대상 선택 실패: " + r.reason);
  }
}

// VLM 보류 (모호·부재·VLM 오류): 이동·팔 명령 없이 멈추고 새 지시 또는 /mission/stop 을 기다린다.
// Mission COMPLETE (hold), 회차 결과 hold
void MissionMaster::hold_mission(const std::string & reason, const std::string & detail)
{
  const std::string why = "보류(" + reason + "): " + detail;
  abort_mission(why, RunEnd::HELD);
  message_ = why + " — 이동·팔 차단, 새 지시 또는 /mission/stop 대기";
  publish_status();
}

void MissionMaster::select_and_finish(const SearchObject::Result & r)
{
  set_action(Action::SELECT_TARGET);
  std::ostringstream o;
  o << "후보 " << r.clusters << " 묶음";
  const auto & t = r.target;
  begin_cycle(t);
  char buf[160];
  std::snprintf(buf, sizeof(buf), ", 선택 %s (%.3f, %.3f) n=%u score=%.2f std=%.3f 시도 %d", t.class_name.c_str(),
    t.pose.pose.position.x, t.pose.pose.position.y, t.observations, t.confidence, t.position_std_m, record_.attempt);
  o << buf;
  const ClassParams * cp = p_.find(t.class_name);
  if (cp == nullptr) {
    finish(false, "클래스 파라미터 없음: " + t.class_name);
  } else if (cp->bin_pose.empty()) {
    // 집은 뒤 놓을 곳이 없으면 위험하므로 움직이기 전에 실패시킨다
    finish(false, t.class_name + ".bin_pose 가 비어 있음 — config/mission.yaml 에 수거함 위치 [x, y, yaw] 를 측정해 넣을 것");
  } else {
    RCLCPP_INFO(get_logger(), "%s", o.str().c_str());
    finish(true, o.str());
  }
}

}  // namespace recycle_mission

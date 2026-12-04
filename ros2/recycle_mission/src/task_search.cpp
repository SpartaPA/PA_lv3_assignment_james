// Task PreSearch · Search (MissionManager 멤버, 선언은 mission_manager.hpp).
//   PreSearch: [OBSERVE_POSE · FIND_BINS — PR2] → STORE_BIN_POSES (PR1: yaml bin_pose 그대로, 바로 성공)
//   Search:    DETECT_ITEMS (제자리 회전하며 관측) → ESTIMATE_POSE (관측 묶음) → SELECT_TARGET (규칙 또는 VLM 선택·보류)
#include "mission_manager.hpp"

#include <cmath>
#include <sstream>

namespace recycle_mission
{

// ---------------- PreSearch ----------------
// 수거함 위치는 아직 탐지하지 않는다 (PR2: 관측 자세 → 수거함 탐지 → 저장). 지금은 클래스별 yaml bin_pose (bin_frame) 를 쓴다
void MissionManager::enter_pre_search()
{
  set_action(Action::STORE_BIN_POSES);
  std::size_t known = 0;
  for (const auto & c : p_.classes) {
    known += c.bin_pose.size() == 3 ? 1 : 0;
  }
  pending_ok_ = "수거함 위치: yaml bin_pose " + std::to_string(known) + "/" + std::to_string(p_.classes.size()) +
    " 클래스 (" + p_.bin_frame + ")";
}

// ---------------- Search ----------------
void MissionManager::enter_search()
{
  select_step_->cancel();
  merger_.clear();
  target_valid_ = false;
  cycle_open_ = false;
  record_ = CycleRecord{};
  record_.start = stage_.start;
  record_.stages.clear();
  search_index_ = 0;
  const double step = p_.search_step_deg;
  search_positions_ = p_.search_max_deg >= 360.0 - 1e-6 ?
    static_cast<int>(std::ceil(360.0 / step - 1e-9)) :
    static_cast<int>(std::floor(p_.search_max_deg / step + 1e-9)) + 1;
  request_stop();
  set_action(Action::DETECT_ITEMS);
  start_observing();
  search_turning_ = false;
}

void MissionManager::tick_search()
{
  if (!odom_fresh()) {
    finish(false, odom_lost());
    return;
  }
  if (select_step_->busy()) {  // VLM 대상 선택 응답 대기 (멈춘 채, Nav·팔 없음)
    tick_select();
    return;
  }
  if (action_ != Action::DETECT_ITEMS) {
    return;
  }
  if (!search_turning_) {
    if ((now() - observe_since_).seconds() < p_.search_dwell_s) {
      return;
    }
    observing_ = false;
    if (search_index_ + 1 >= search_positions_) {
      set_action(Action::ESTIMATE_POSE, "관측 끝: 후보 " + std::to_string(merger_.clusters().size()) + " 묶음");
      select_on_ ? begin_select() : select_and_finish();
      return;
    }
    Pose2d g = *pose_;
    g.yaw = wrap_angle(g.yaw + p_.search_step_deg * kDeg);
    start_motion({Segment{g, true, 0.0}});
    search_turning_ = true;
    return;
  }
  std::string why;
  switch (tick_motion(why)) {
    case MoveResult::DONE:
      ++search_index_;
      search_turning_ = false;
      start_observing();
      break;
    case MoveResult::FAILED: finish(false, why); break;
    default: break;
  }
}

// VLM 대상 선택 시작 (Nav 로 물품에 가기 전). 관측을 멈춘 뒤 부른다. 결과는 tick_select
void MissionManager::begin_select()
{
  TargetSelectStep::Request q;
  q.run_id = run_.run_id();
  q.instruction = run_.instruction().text;
  q.requested = only_;
  q.run_kind = run_.meta().run_kind;
  q.test_type = run_.meta().test_type;
  // 최초 판단 = 이 회차에서 아직 수거를 마친 대상이 없음 (첫 사이클이 실패한 뒤의 부재도 보류)
  q.ctx.first_selection = succeeded_ == 0;
  q.quality = select_params();
  set_action(Action::SELECT_TARGET, "VLM 대상 선택 중");
  select_step_->start(merger_.clusters(), retries_, q);
}

void MissionManager::tick_select()
{
  const auto r = select_step_->poll();
  if (!r) {
    return;
  }
  log_line(r->log_json);
  const SelectDecision & d = r->decision;
  RCLCPP_INFO(get_logger(), "VLM 대상 선택: %s — %s", to_string(d.action), d.detail.c_str());
  switch (d.action) {
    case SelectAction::GO: select_and_finish(d.cluster); break;
    case SelectAction::HOLD: hold_mission(d.hold_reason, d.detail); break;
    case SelectAction::DONE: finish(true, d.detail, false); break;
  }
}

// VLM 보류 (모호·부재·VLM 오류): 이동·팔 명령 없이 멈추고 새 지시 또는 /mission/stop 을 기다린다.
// Mission COMPLETE (hold), 회차 결과 hold
void MissionManager::hold_mission(const std::string & reason, const std::string & detail)
{
  const std::string why = "보류(" + reason + "): " + detail;
  abort_mission(why, RunEnd::HELD);
  message_ = why + " — 이동·팔 차단, 새 지시 또는 /mission/stop 대기";
  publish_status();
}

void MissionManager::select_and_finish(std::optional<size_t> chosen)
{
  set_action(Action::SELECT_TARGET);
  const auto & cs = merger_.clusters();
  const auto idx = chosen ? chosen : select_target(cs, *pose_, select_params(), retries_);
  std::ostringstream o;
  o << "후보 " << cs.size() << " 묶음";
  if (!idx) {
    o << ", 조건 통과 없음";
    finish(true, o.str(), false);
    return;
  }
  const Cluster & c = cs[*idx];
  begin_cycle(c);
  char buf[160];
  std::snprintf(buf, sizeof(buf), ", 선택 %s (%.3f, %.3f) n=%zu score=%.2f std=%.3f 시도 %d", c.cls.c_str(),
    c.mean().x, c.mean().y, c.n, c.mean_score(), c.std_xy(), record_.attempt);
  o << buf;
  const ClassParams * cp = p_.find(c.cls);
  if (cp == nullptr) {
    finish(false, "클래스 파라미터 없음: " + c.cls);
  } else if (cp->bin_pose.empty()) {
    // 집은 뒤 놓을 곳이 없으면 위험하므로 움직이기 전에 실패시킨다
    finish(false, c.cls + ".bin_pose 가 비어 있음 — config/mission.yaml 에 수거함 위치 [x, y, yaw] 를 측정해 넣을 것");
  } else {
    RCLCPP_INFO(get_logger(), "%s", o.str().c_str());
    finish(true, o.str());
  }
}

}  // namespace recycle_mission

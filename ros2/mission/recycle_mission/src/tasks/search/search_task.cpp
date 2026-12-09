#include "tasks/search/search_task.hpp"

#include <algorithm>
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
  scanned_ = false;
  clusters_ = 0;
  bin_located_ = false;
  reused_ = false;
  looking_next_ = false;
  c_.ops.set_action(Action::DETECT_ITEMS);
  if (!c_.seeded && start_seed()) {  // 도구 전체 스캔 물품으로 기억 시작 (결과는 tick)
    return;
  }
  if (c_.p.search_reuse && c_.memory_valid) {
    reused_ = true;
    begin_select();  // 전체 스캔 기억에서 바로 고른다 (다 떨어졌으면 on_select_result 가 스캔)
    return;
  }
  start_scan();
}

void SearchTask::cancel()
{
  c_.search->cancel();
  c_.drive->cancel();
}


// ---------------- 도구 전체 스캔 물품으로 기억 시작 ----------------
// 이번 회차에 고를 수 있는 종류의 scan_items 를 perception 에 넘긴다. 없으면 false (제자리 전체 스캔으로)
bool SearchTask::start_seed()
{
  c_.seeded = true;
  SearchObjectA::Goal g;
  c_.fill(g);
  g.mode = SearchObjectA::Goal::SEED;
  g.seed_frame = c_.p.map_frame;
  const auto allowed = c_.select_params().classes;
  for (const auto & cp : c_.p.classes) {
    if (!allowed.empty() && std::find(allowed.begin(), allowed.end(), cp.name) == allowed.end()) {
      continue;
    }
    for (std::size_t i = 0; i + 1 < cp.scan_items.size(); i += 2) {
      geometry_msgs::msg::Point pt;
      pt.x = cp.scan_items[i];
      pt.y = cp.scan_items[i + 1];
      g.seed_classes.push_back(cp.name);
      g.seed_points.push_back(pt);
    }
  }
  if (g.seed_points.empty()) {
    return false;
  }
  phase_ = Phase::SEED;
  c_.ops.set_action(Action::DETECT_ITEMS, "도구 전체 스캔 물품 " + std::to_string(g.seed_points.size()) + " 개로 기억 시작");
  c_.search->send(g, c_.p.master_lease_s, c_.p.perception_goal_timeout_s);
  return true;
}

// ---------------- 전체 스캔 ----------------
// 각도는 perception_master 가 경기장 모양으로 계산 (결과는 tick → on_plan)
void SearchTask::start_scan()
{
  scanned_ = true;
  phase_ = Phase::PLAN;
  c_.ops.set_action(Action::DETECT_ITEMS, "전체 스캔 각도 계산");
  SearchObjectA::Goal g;
  c_.fill(g);
  g.mode = SearchObjectA::Goal::PLAN;
  c_.search->send(g, c_.p.master_lease_s, c_.p.perception_goal_timeout_s);
}

void SearchTask::on_plan(const SearchObjectA::Result & r)
{
  angles_.clear();
  if (r.success && !r.look_angles.empty()) {
    angles_.assign(r.look_angles.begin(), r.look_angles.end());
  } else {
    // 경기장 다각형·지도 위치가 없으면 앞쪽 0° 를 가운데로 -max/2 … +max/2 고정 간격
    const int n = static_cast<int>(std::floor(c_.p.search_max_deg / c_.p.search_step_deg + 1e-9)) + 1;
    for (int i = 0; i < n; ++i) {
      angles_.push_back((-0.5 * c_.p.search_max_deg + i * c_.p.search_step_deg) * kDeg);
    }
    RCLCPP_WARN(c_.node.get_logger(), "전체 스캔 각도를 못 구해 고정 간격 %d 개로 (%s)", n, r.reason.c_str());
  }
  // 한 방향으로 쓸도록 정렬 (팔은 원래 자세 joint1 ≈ 0 에서 출발 → 0 에 가까운 끝부터). 계획 순서 그대로면 좌우를 오가
  // 0 → −47 → 47 → −92 → 93° 처럼 팔이 465° 를 돌았다 (정렬하면 185°, 12-09 09:40 실물)
  std::sort(angles_.begin(), angles_.end());
  if (std::fabs(angles_.back()) < std::fabs(angles_.front())) {
    std::reverse(angles_.begin(), angles_.end());
  }
  index_ = 0;
  restoring_ = false;
  rest_observed_ = false;
  phase_ = Phase::SCAN_LOOK;
  send_look(angles_[0], false, false);
}

// 팔 joint1 을 joint1 [rad] 로 (keep_pose = joint2~4 그대로, 아니면 멀리 보는 자세), restore = 둘러보기 전 자세로
void SearchTask::send_look(double joint1, bool keep_pose, bool restore)
{
  DriveA::Goal g;
  c_.fill(g);
  g.drive_target = DriveA::Goal::ARM_LOOK;
  g.look_restore = restore;
  g.look_keep_pose = keep_pose;
  g.target = c_.stamped(c_.p.base_frame, Pose2d{0.0, 0.0, joint1});
  g.carrying = c_.picked;
  c_.drive->send(g, c_.p.master_lease_s, c_.p.control_goal_timeout_s,
    [this](const DriveA::Feedback & fb) {c_.ops.on_control_feedback(fb.step, fb.detail, false);});
}

// 지금 방향에서 search_dwell_s 동안 관측 (perception_master SearchObject OBSERVE). local = 근처 묶음에
void SearchTask::send_observe(bool reset, bool local)
{
  SearchObjectA::Goal g;
  c_.fill(g);
  g.mode = SearchObjectA::Goal::OBSERVE;
  g.reset = reset;
  g.local = local;
  g.observe_s = looking_next_ && c_.p.look_next_observe_s > 0.0 ? c_.p.look_next_observe_s : c_.p.search_dwell_s;
  c_.search->send(g, c_.p.master_lease_s, c_.p.perception_goal_timeout_s);
}

std::optional<TaskResult> SearchTask::tick()
{
  switch (phase_) {
    case Phase::SEED:
      if (const auto r = c_.search->poll()) {
        if (!r->success) {  // TF 없음 등 → 제자리 전체 스캔으로
          RCLCPP_WARN(c_.node.get_logger(), "스캔 물품으로 기억 시작 실패 (%s) → 제자리 전체 스캔", r->reason.c_str());
          start_scan();
          return std::nullopt;
        }
        RCLCPP_INFO(c_.node.get_logger(), "%s", r->reason.c_str());
        c_.memory_valid = true;
        begin_select();  // 다 쓰면 on_select_result 가 제자리 전체 스캔 (scanned_ = false)
      }
      return std::nullopt;
    case Phase::PLAN:
      if (const auto r = c_.search->poll()) {
        if (c_.p.search_require_plan && (!r->success || r->look_angles.empty())) {
          const std::string why = "탐색 방향 없음: " + r->reason;
          return TaskResult::abort(RunEnd::FAILED, why, why);
        }
        on_plan(*r);
      }
      return std::nullopt;
    case Phase::SCAN_LOOK: return step_look(Phase::SCAN_OBSERVE, false);
    case Phase::SCAN_OBSERVE: return step_observe(Phase::SCAN_LOOK, false);
    case Phase::SELECT:
      if (const auto r = c_.search->poll()) {
        return on_select_result(*r);
      }
      return std::nullopt;
    case Phase::VIEW: return step_view();
    case Phase::LOCAL_LOOK: return step_look(Phase::LOCAL_OBSERVE, true);
    case Phase::LOCAL_OBSERVE: return step_observe(Phase::LOCAL_LOOK, true);
    case Phase::LOCAL_SELECT:
      if (const auto r = c_.search->poll()) {
        return on_local_select_result(*r);
      }
      return std::nullopt;
    case Phase::BIN_DRIVE:
    case Phase::BIN_LOOK:
    case Phase::BIN_DWELL:
      return step_bin_locate();
    case Phase::VIEWPOINT_DRIVE:
      return step_viewpoint();
  }
  return std::nullopt;
}

// 팔 이동 (ARM_LOOK) 결과 → 관측 (전체 스캔·근처 공통)
std::optional<TaskResult> SearchTask::step_look(Phase observe_phase, bool local)
{
  const auto r = c_.drive->poll();
  if (!r) {
    return std::nullopt;
  }
  if (!r->success) {
    return TaskResult::fail(r->reason, r->code);
  }
  if (restoring_) {
    restoring_ = false;
    if (local) {  // 근처 다시 보기 끝 → 근처 묶음에서 고르기
      begin_local_select();
      return std::nullopt;
    }
    // 둘러보기 자세는 멀리를 본다 → 가까운 바닥(원래 자세 시야)도 한 번 더 관측 (12-05 실물: 0.6 m 앞 캔을 놓침)
    rest_observed_ = true;
    phase_ = observe_phase;
    send_observe(false, false);
    return std::nullopt;
  }
  phase_ = observe_phase;
  send_observe(index_ == 0, local);  // 첫 각도면 앞 관측 묶음을 비우고 시작
  return std::nullopt;
}

// 관측 결과 → 다음 각도, 마지막이면 팔을 원래 자세로
std::optional<TaskResult> SearchTask::step_observe(Phase look_phase, bool local)
{
  const auto r = c_.search->poll();
  if (!r) {
    return std::nullopt;
  }
  if (!r->success) {
    return TaskResult::fail("관측 실패: " + r->reason, r->code);
  }
  if (!local && rest_observed_) {  // 원래 자세에서 마지막 관측까지 끝 → 기억에서 고르기
    c_.memory_valid = true;
    c_.ops.set_action(Action::ESTIMATE_POSE, "전체 스캔 끝: 후보 " + std::to_string(r->clusters) + " 묶음");
    begin_select();
    return std::nullopt;
  }
  if (index_ + 1 >= angles_.size()) {
    restoring_ = true;
  } else {
    ++index_;
  }
  phase_ = look_phase;
  send_look(restoring_ ? 0.0 : angles_[index_], local && !c_.p.local_look_far && !looking_next_, restoring_);
  return std::nullopt;
}

// ---------------- 기억에서 고르기 ----------------
// 관측을 멈춘 뒤 부른다. 결과는 tick → on_select_result
void SearchTask::begin_select()
{
  phase_ = Phase::SELECT;
  looking_next_ = false;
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
  auto add = [&g](const std::string & cls, const Vec2 & p, bool excluded) {
      geometry_msgs::msg::Point pt;
      pt.x = p.x;
      pt.y = p.y;
      g.retry_classes.push_back(cls);
      g.retry_positions.push_back(pt);
      g.retry_excluded.push_back(excluded);
    };
  for (const auto & e : c_.retries.entries()) {  // 재시도 기록 (한도를 넘었거나 VLM 이 거부한 목표는 제외)
    add(e.cls, e.p, e.count > c_.p.select.max_retries);
  }
  for (const auto & t : c_.collected) {  // 수거를 마친 대상 (기억에 남아 있음)
    add(t.cls, t.p, true);
  }
  g.retry_match_radius_m = c_.retries.radius();
  c_.ops.set_action(Action::SELECT_TARGET, c_.select_on ? "VLM 대상 선택 중" : "");
  c_.search->send(g, c_.p.master_lease_s, c_.p.perception_goal_timeout_s,
    [this](const SearchObjectA::Feedback & fb) {c_.ops.on_perception_feedback(fb.step, fb.detail);});
}

std::optional<TaskResult> SearchTask::on_select_result(const SearchObjectA::Result & r)
{
  clusters_ = r.clusters;
  if (!r.select_record.empty()) {  // VLM 대상 선택 기록 줄 (perception_master 가 만든 vlm_select JSON 그대로)
    c_.ops.log_line(r.select_record);
    const char * act = r.found ? "go" : r.code == fc::HOLD ? "hold" : "done";
    RCLCPP_INFO(c_.node.get_logger(), "VLM 대상 선택: %s — %s", act, r.reason.c_str());
  }
  if (r.found) {
    const auto & p = r.target.pose.pose.position;
    mem_ = Target{r.target.class_name, Vec2{p.x, p.y}, p.z};
    if (start_look_next()) {  // 선 자리에서 팔만 돌려 다시 본다 (근처 다시 보기 대신)
      return std::nullopt;
    }
    if (!c_.p.local_search) {
      c_.target_memory = mem_.p;
      return select_and_finish(r.target, r.clusters, r.reason);
    }
    start_view();
    return std::nullopt;
  }
  if (r.code == fc::HOLD) {
    // VLM 보류 (모호·부재·VLM 오류): 이동·팔 명령 없이 멈추고 새 지시 또는 /mission/stop 을 기다린다.
    // Mission COMPLETE (hold), 회차 결과 hold
    const std::string why = "보류(" + r.hold_reason + "): " + r.reason;
    return TaskResult::abort(RunEnd::HELD, why, why + " — 이동·팔 차단, 새 지시 또는 /mission/stop 대기");
  }
  if (r.code == fc::NO_TARGET) {
    if (!scanned_) {  // 기억한 대상을 다 썼다 → 지금 자리에서 전체 스캔
      RCLCPP_INFO(c_.node.get_logger(), "기억한 대상 없음 (%s) → 지금 자리에서 전체 스캔", r.reason.c_str());
      start_scan();
      return std::nullopt;
    }
    if (start_viewpoint("대상 없음 (" + r.reason + ")")) {  // 관측 지점에서 먼 물품까지 다시 본다
      return std::nullopt;
    }
    return TaskResult::ok(r.reason, false);
  }
  return TaskResult::fail("대상 선택 실패: " + r.reason, r.code);
}

// ---------------- 다음 대상 쪽 보기 ----------------
// 앞 사이클 기억으로 고른 대상을 지금 자리 (보통 수거함에 넣은 자리) 에서 팔 joint1 만 돌려 본다. 차체는 그대로.
// 관측·선택은 근처 다시 보기와 같은 근처 묶음 (LOCAL_LOOK → LOCAL_OBSERVE → 팔 원래 자세 → LOCAL_SELECT)
bool SearchTask::start_look_next()
{
  if (!c_.p.look_next || !reused_ || scanned_ || c_.picked) {
    return false;
  }
  const auto robot = c_.robot_pose(c_.p.odom_frame);
  if (!robot) {
    RCLCPP_WARN(c_.node.get_logger(), "다음 대상 쪽 보기 못 함: 차체 위치 모름 (TF %s → %s)", c_.p.odom_frame.c_str(),
      c_.p.base_frame.c_str());
    return false;
  }
  const ArmLookAt a = arm_look_at(*robot, mem_.p, c_.j1x, c_.p.look_next_min_m, c_.p.look_next_max_m,
      c_.p.look_next_max_joint1_deg * kDeg);
  char buf[200];
  if (!a.ok) {
    RCLCPP_INFO(c_.node.get_logger(), "다음 대상 쪽 보기 건너뜀: 기억한 %s (%.2f, %.2f) %s", mem_.cls.c_str(), mem_.p.x,
      mem_.p.y, a.why.c_str());
    return false;
  }
  std::snprintf(buf, sizeof(buf), "다음 대상 쪽 보기: 기억한 %s (%.2f, %.2f) %s", mem_.cls.c_str(), mem_.p.x, mem_.p.y,
    a.why.c_str());
  c_.ops.set_action(Action::DETECT_ITEMS, buf);
  RCLCPP_INFO(c_.node.get_logger(), "%s", buf);
  looking_next_ = true;
  angles_ = {a.joint1};
  index_ = 0;
  restoring_ = false;
  phase_ = Phase::LOCAL_LOOK;
  send_look(a.joint1, false, false);  // 둘러보기 자세 (멀리 봄)
  return true;
}

// ---------------- 근처 다시 보기 ----------------
// 기억 위치를 바라보는 거리로 (control Drive VIEW: 이미 그 거리면 제자리 회전만)
void SearchTask::start_view()
{
  phase_ = Phase::VIEW;
  char buf[160];
  std::snprintf(buf, sizeof(buf), "기억한 %s (%.2f, %.2f) 근처로", mem_.cls.c_str(), mem_.p.x, mem_.p.y);
  c_.ops.set_action(Action::DETECT_ITEMS, buf);
  RCLCPP_INFO(c_.node.get_logger(), "%s", buf);
  DriveA::Goal g;
  c_.fill(g);
  g.drive_target = DriveA::Goal::VIEW;
  g.target = c_.stamped(c_.p.odom_frame, Pose2d{mem_.p.x, mem_.p.y, 0.0});
  g.view_min_m = c_.p.local_view_min_m;
  g.view_max_m = c_.p.local_view_max_m;
  g.carrying = c_.picked;
  c_.drive->send(g, c_.p.master_lease_s, c_.p.control_goal_timeout_s,
    [this](const DriveA::Feedback & fb) {c_.ops.on_control_feedback(fb.step, fb.detail, false);});
}

// 근처 자리로 이동 (Drive VIEW) 결과 → 근처 둘러보기 시작
std::optional<TaskResult> SearchTask::step_view()
{
  const auto r = c_.drive->poll();
  if (!r) {
    return std::nullopt;
  }
  if (!r->success) {
    return TaskResult::fail("근처 다시 보기 자리로 이동 실패: " + r->reason, r->code, r->failed_step);
  }
  // 대상을 바라보고 섰다 → 팔 자세 그대로 joint1 만 -a, 0, +a
  const double a = c_.p.local_look_deg * kDeg;
  angles_ = a > 0.0 ? std::vector<double>{-a, 0.0, a} : std::vector<double>{0.0};
  index_ = 0;
  restoring_ = false;
  c_.ops.set_action(Action::DETECT_ITEMS, "근처 다시 보기");
  phase_ = Phase::LOCAL_LOOK;
  send_look(angles_[0], !c_.p.local_look_far, false);
  return std::nullopt;
}

void SearchTask::begin_local_select()
{
  phase_ = Phase::LOCAL_SELECT;
  SearchObjectA::Goal g;
  c_.fill(g);
  g.mode = SearchObjectA::Goal::SELECT;
  g.local = true;
  g.near.x = mem_.p.x;
  g.near.y = mem_.p.y;
  g.near_class = mem_.cls;
  g.near_radius_m = looking_next_ ? c_.p.look_next_match_radius_m : c_.p.local_match_radius_m;
  c_.search->send(g, c_.p.master_lease_s, c_.p.perception_goal_timeout_s);
}

std::optional<TaskResult> SearchTask::on_local_select_result(const SearchObjectA::Result & r)
{
  if (!r.success) {
    return TaskResult::fail("근처 다시 보기 선택 실패: " + r.reason, r.code);
  }
  // 고친 위치가 재시도 한도를 넘긴 목표면 (기억 위치와 떨어져 기억 쪽에서 안 걸러짐) 이 기억도 뺀다
  bool over_retry = false;
  if (r.found) {
    const auto & p = r.target.pose.pose.position;
    over_retry = c_.retries.failures(mem_.cls, Vec2{p.x, p.y}) > c_.p.select.max_retries;
  }
  if (r.found && !over_retry) {
    c_.target_memory = mem_.p;
    return select_and_finish(r.target, clusters_, r.reason);
  }
  // 기억 위치에 없음 (또는 재시도 한도 초과) → 이 기억을 빼고 다음 대상
  RCLCPP_INFO(c_.node.get_logger(), "%s%s → 이 기억을 빼고 다시 고름", looking_next_ ? "다음 대상 쪽 보기: " : "",
    r.found ? "근처에서 찾은 대상이 재시도 한도 초과" : r.reason.c_str());
  c_.retries.exclude(mem_.cls, mem_.p);
  begin_select();
  return std::nullopt;
}

std::optional<TaskResult> SearchTask::select_and_finish(const recycle_interfaces::msg::ObjectTarget & t,
  unsigned clusters, const std::string & how)
{
  // 고른 대상의 수거함을 아직 못 봤으면 (bin_source live) 사이클을 열기 전에 수거함부터 찾으러 간다
  if (const ClassParams * cp0 = c_.p.find(t.class_name);
    cp0 != nullptr && cp0->bin_pose.empty() && c_.p.bin_source == "live" && !bin_located_)
  {
    std::string why;
    if (start_bin_locate(t.class_name, why)) {
      pending_t_ = t;
      pending_clusters_ = clusters;
      pending_how_ = how;
      return std::nullopt;
    }
    RCLCPP_WARN(c_.node.get_logger(), "수거함 찾으러 가기 못 함: %s", why.c_str());
  }
  c_.ops.set_action(Action::SELECT_TARGET);
  std::ostringstream o;
  o << "후보 " << clusters << " 묶음";
  c_.ops.begin_cycle(t);
  char buf[200];
  std::snprintf(buf, sizeof(buf), ", 선택 %s (%.3f, %.3f) n=%u score=%.2f std=%.3f 시도 %d (기억 위치 %.3f, %.3f)",
    t.class_name.c_str(), t.pose.pose.position.x, t.pose.pose.position.y, t.observations, t.confidence,
    t.position_std_m, c_.rec.record().attempt, c_.target_memory.x, c_.target_memory.y);
  o << buf;
  if (!how.empty()) {
    o << " — " << how;
  }
  const ClassParams * cp = c_.p.find(t.class_name);
  if (cp == nullptr) {
    return TaskResult::fail("클래스 파라미터 없음: " + t.class_name, fc::INVALID_GOAL);
  }
  if (cp->bin_pose.empty() && c_.p.bin_source == "live" && c_.viewpoint_done) {
    // 관측 지점까지 가 봤는데도 수거함을 못 봤다 → 재시도해도 같은 둘러보기를 되풀이할 뿐이라 회차를 끝낸다
    const std::string why = t.class_name + " 수거함 위치 없음 — 시작 자리·관측 지점 둘러보기 모두 태그를 못 봄";
    return TaskResult::abort(RunEnd::FAILED, why, why + " (수거함 위치·태그·관측 지점 확인)");
  }
  if (cp->bin_pose.empty()) {
    // 집은 뒤 놓을 곳이 없으면 위험하므로 움직이기 전에 실패시킨다
    return TaskResult::fail(t.class_name + (c_.p.bin_source == "live" ?
             " 수거함 위치 없음 — 태그를 못 봄 (수거함 찾으러 가기도 실패)" :
             ".bin_pose 가 비어 있음 — config/mission.yaml 에 수거함 위치 [x, y, yaw] 를 측정해 넣을 것"), fc::INVALID_GOAL);
  }
  RCLCPP_INFO(c_.node.get_logger(), "%s", o.str().c_str());
  return TaskResult::ok(o.str());
}

// ---------------- 수거함 찾으러 가기 ----------------
// 이미 본 수거함 (bin_pose = 수거함을 바라보고 선 자세) 에서 bin_locate_back_m 더 물러난 자리로 Nav2 (Drive BIN, 최종
// 직선 없음) → 팔 둘러보기 자세로 bin_locate_angles_deg 를 bin_locate_dwell_s 씩 → 팔 원래 자세. 그동안 bin_tags 가
// 태그를 보면 mission_master 가 클래스 bin_pose 를 채운다. 수거함은 한 줄로 붙어 있어 한 곳 앞에서 나머지가 보인다
bool SearchTask::start_bin_locate(const std::string & cls, std::string & why)
{
  bin_located_ = true;
  if (c_.picked) {
    why = "물건을 든 채로는 팔 둘러보기를 못 함";
    return false;
  }
  const ClassParams * known = nullptr;
  for (const auto & cp : c_.p.classes) {
    if (cp.bin_pose.size() == 3) {
      known = &cp;
      break;
    }
  }
  if (known == nullptr) {
    // 본 수거함이 없으면 관측 지점 (bin_locate.viewpoint) 에서 전체 둘러보기. 끝나면 다시 고른다 (select_and_finish)
    bin_located_ = false;
    if (start_viewpoint(cls + " 수거함을 못 봄 (태그 0 개)")) {
      return true;
    }
    bin_located_ = true;
    why = "본 수거함이 하나도 없음 (시작 둘러보기에서 태그 0 개, 관측 지점 없음·이미 감)";
    return false;
  }
  const auto & b = known->bin_pose;
  const Pose2d v{b[0] - c_.p.bin_locate_back_m * std::cos(b[2]), b[1] - c_.p.bin_locate_back_m * std::sin(b[2]), b[2]};
  char buf[200];
  std::snprintf(buf, sizeof(buf), "%s 수거함 찾으러: %s 수거함 앞 (%.2f, %.2f) 에서 둘러보기", cls.c_str(),
    known->name.c_str(), v.x, v.y);
  c_.ops.set_action(Action::DETECT_ITEMS, buf);
  RCLCPP_INFO(c_.node.get_logger(), "%s", buf);
  phase_ = Phase::BIN_DRIVE;
  DriveA::Goal g;
  c_.fill(g);
  g.drive_target = DriveA::Goal::BIN;  // final_pose 없음 → Nav2 (있으면) 로 그 자세까지
  g.target = c_.stamped(c_.p.bin_frame, v);
  g.carrying = c_.picked;
  c_.drive->send(g, c_.p.master_lease_s, c_.p.control_goal_timeout_s,
    [this](const DriveA::Feedback & fb) {c_.ops.on_control_feedback(fb.step, fb.detail, false);});
  return true;
}

std::optional<TaskResult> SearchTask::step_bin_locate()
{
  if (phase_ == Phase::BIN_DWELL) {
    if (std::chrono::steady_clock::now() < dwell_until_) {
      return std::nullopt;
    }
    if (index_ + 1 >= angles_.size()) {
      restoring_ = true;
    } else {
      ++index_;
    }
    phase_ = Phase::BIN_LOOK;
    send_look(restoring_ ? 0.0 : angles_[index_], false, restoring_);
    return std::nullopt;
  }
  const auto r = c_.drive->poll();
  if (!r) {
    return std::nullopt;
  }
  if (!r->success) {
    if (restoring_) {
      return TaskResult::fail("수거함 찾기 뒤 팔 되돌리기 실패: " + r->reason, r->code, r->failed_step);
    }
    RCLCPP_WARN(c_.node.get_logger(), "수거함 찾으러 가기 중 실패 (%s) → 지금까지 본 것으로", r->reason.c_str());
    return finish_bin_locate();
  }
  if (phase_ == Phase::BIN_DRIVE) {
    angles_.clear();
    for (const double a : c_.p.bin_locate_angles_deg) {
      angles_.push_back(a * kDeg);
    }
    index_ = 0;
    restoring_ = false;
    phase_ = Phase::BIN_LOOK;
    send_look(angles_[0], false, false);
    return std::nullopt;
  }
  // BIN_LOOK 끝
  if (restoring_) {
    restoring_ = false;
    return finish_bin_locate();
  }
  dwell_until_ = std::chrono::steady_clock::now() +
    std::chrono::milliseconds(static_cast<int>(c_.p.bin_locate_dwell_s * 1000.0));
  phase_ = Phase::BIN_DWELL;
  return std::nullopt;
}

std::optional<TaskResult> SearchTask::finish_bin_locate()
{
  const ClassParams * cp = c_.p.find(pending_t_.class_name);
  RCLCPP_INFO(c_.node.get_logger(), "수거함 찾기 끝: %s 수거함 %s", pending_t_.class_name.c_str(),
    cp != nullptr && cp->bin_pose.size() == 3 ? "찾음" : "못 찾음");
  return select_and_finish(pending_t_, pending_clusters_, pending_how_);
}

// ---------------- 관측 지점에서 다시 둘러보기 ----------------
// bin_locate.viewpoint (bin_frame) 로 Nav2 주행 (Drive BIN, 최종 직선 없음): 라이다 장애물은 Nav2 costmap 이, 둘러보기에서 본
// 바닥 물체는 SELECT 때 control 에 알린 위치를 피한다. 도착하면 전체 스캔 (태그는 bin_tags 가 계속 찾음) → 다시 고르기.
// 물건을 든 동안은 가지 않는다 (팔 둘러보기 불가)
bool SearchTask::start_viewpoint(const std::string & why)
{
  const auto & v = c_.p.bin_locate_viewpoint;
  // 회차당 한 번 (Search 마다 하면 실패 → 재시도 → 새 Search 가 또 가서 무한 반복, 12-08 22:46 실물)
  if (c_.viewpoint_done || v.size() != 3 || c_.picked) {
    return false;
  }
  c_.viewpoint_done = true;
  char buf[220];
  std::snprintf(buf, sizeof(buf), "%s → 관측 지점 (%.2f, %.2f) 으로 가서 다시 둘러보기", why.c_str(), v[0], v[1]);
  c_.ops.set_action(Action::DETECT_ITEMS, buf);
  RCLCPP_INFO(c_.node.get_logger(), "%s", buf);
  phase_ = Phase::VIEWPOINT_DRIVE;
  DriveA::Goal g;
  c_.fill(g);
  g.drive_target = DriveA::Goal::BIN;  // final_pose 없음 → Nav2 로 그 자세까지
  // 도착 방향은 가는 방향 그대로: 도착 뒤 전체 둘러보기라 방향은 상관없고, 고정 yaw 면 Nav2 가 끝에서 제자리 반 바퀴를
  // 돈다 (12-09 실물: 179° 로 출발 → yaw 0 맞추느라 반 바퀴). 차체 위치를 모르면 설정한 yaw
  double yaw = v[2];
  if (const auto robot = c_.robot_pose(c_.p.bin_frame)) {
    if (std::hypot(v[0] - robot->x, v[1] - robot->y) > 0.05) {
      yaw = std::atan2(v[1] - robot->y, v[0] - robot->x);
    }
  }
  g.target = c_.stamped(c_.p.bin_frame, Pose2d{v[0], v[1], yaw});
  g.carrying = c_.picked;
  c_.drive->send(g, c_.p.master_lease_s, c_.p.control_goal_timeout_s,
    [this](const DriveA::Feedback & fb) {c_.ops.on_control_feedback(fb.step, fb.detail, false);});
  return true;
}

std::optional<TaskResult> SearchTask::step_viewpoint()
{
  const auto r = c_.drive->poll();
  if (!r) {
    return std::nullopt;
  }
  if (!r->success) {
    RCLCPP_WARN(c_.node.get_logger(), "관측 지점으로 가기 실패 (%s) → 지금 자리에서 다시 둘러보기", r->reason.c_str());
  } else {
    RCLCPP_INFO(c_.node.get_logger(), "관측 지점 도착 → 전체 둘러보기");
  }
  start_scan();  // 끝나면 begin_select → 대상·수거함 다시 판단
  return std::nullopt;
}

}  // namespace recycle_mission

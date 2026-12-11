#include "tasks/search/search_task.hpp"

#include <std_srvs/srv/empty.hpp>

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
  initial_observe_pending_ = false;
  clusters_ = 0;
  bin_located_ = false;
  reused_ = false;
  looking_next_ = false;
  view_mode_ = false;
  c_.ops.set_action(Action::DETECT_ITEMS);
  if (c_.p.search_reuse && c_.memory_valid) {
    reused_ = true;
    begin_select();  // 전체 스캔 기억에서 바로 고른다 (다 떨어졌으면 on_select_result 가 스캔)
    return;
  }
  // Papimon requires arena-based angles, with no blind sweep fallback.
  initial_observe_pending_ = c_.p.search_require_plan;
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
  g.focus_center_path = initial_observe_pending_;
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
  // 12-11: 정면(joint1 가장 0 에 가까운 각도)을 맨 처음에 본다. 한 방향 관측이 끝나야 (완료 프레임) 다음 방향으로 팔이 돈다
  if (angles_.size() > 1) {
    const auto front = std::min_element(angles_.begin(), angles_.end(),
      [](double x, double y) {return std::abs(x) < std::abs(y);});
    std::rotate(angles_.begin(), front, front + 1);
    RCLCPP_INFO(c_.node.get_logger(), "전체 스캔: 정면(joint1 %.0f°) 먼저 관측한 뒤 나머지 %zu 방향", angles_[0] / kDeg, angles_.size() - 1);
  }
  index_ = 0;
  restoring_ = false;
  rest_observed_ = false;
  phase_ = Phase::SCAN_LOOK;
  send_look(angles_[0], false, false);
}

// 팔 joint1 을 joint1 [rad] 로 (keep_pose = joint2~4 그대로, 아니면 멀리 보는 자세), restore = 둘러보기 전 자세로
void SearchTask::send_look(double joint1, bool keep_pose, bool restore, std::size_t pose_index)
{
  DriveA::Goal g;
  c_.fill(g);
  g.drive_target = DriveA::Goal::ARM_LOOK;
  g.look_restore = restore;
  g.look_keep_pose = keep_pose;
  g.look_pose_index = static_cast<uint8_t>(pose_index);
  g.target = c_.stamped(c_.p.base_frame, Pose2d{0.0, 0.0, joint1});
  g.carrying = c_.picked;
  c_.drive->send(g, c_.p.master_lease_s, c_.p.control_goal_timeout_s,
    [this](const DriveA::Feedback & fb) {c_.ops.on_control_feedback(fb.step, fb.detail, false);});
}

// 지금 방향에서 search_dwell_s 동안 관측 (perception_master SearchObject OBSERVE). local = 근처 묶음에
void SearchTask::send_observe(bool reset, bool local)
{
  // 12-09: 관측 직전 AMCL 재보정 (제자리 관측·팔만 돌리기는 AMCL 갱신 조건 (5 cm·0.1 rad) 에 안 걸려 틀어진 위치로 물체를 잰다).
  // 응답은 기다리지 않는다 (다음 스캔에서 바로 갱신, 관측은 수 초)
  if (!reloc_) {
    reloc_ = c_.node.create_client<std_srvs::srv::Empty>("/request_nomotion_update");
  }
  if (reloc_->service_is_ready()) {
    reloc_->async_send_request(std::make_shared<std_srvs::srv::Empty::Request>());
  }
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
    case Phase::VIEW_PLAN:
      if (const auto r = c_.search->poll()) {
        if (!r->success || !r->move) {
          RCLCPP_INFO(c_.node.get_logger(), "관측 자리로 옮기지 않음: %s", r->reason.c_str());
          return after_viewpoint();
        }
        c_.ops.set_action(Action::DETECT_ITEMS, r->reason);
        RCLCPP_INFO(c_.node.get_logger(), "%s", r->reason.c_str());
        angles_.assign(r->look_angles.begin(), r->look_angles.end());
        view_mode_ = true;
        phase_ = Phase::BIN_DRIVE;
        DriveA::Goal g;
        c_.fill(g);
        g.drive_target = DriveA::Goal::BIN;  // final_pose 없음 → Nav2 로 그 자세까지
        g.target = c_.stamped(c_.p.map_frame, Pose2d{r->view_x, r->view_y, r->view_yaw});
        g.carrying = c_.picked;
        c_.drive->send(g, c_.p.master_lease_s, c_.p.control_goal_timeout_s,
          [this](const DriveA::Feedback & fb) {c_.ops.on_control_feedback(fb.step, fb.detail, false);});
      }
      return std::nullopt;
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
    if (!c_.p.search_rest_observe) {  // 원래 자세 관측 생략 → 바로 기억에서 고르기
      c_.memory_valid = true;
      // 12-11 23:05: 시작 출발 자리 관측 뒤 중앙 관측 자리로 (이 분기가 아래 중앙 이동 분기를 건너뛰고 있었음)
      if (initial_observe_pending_ && (!c_.p.search_arm_only || c_.p.search_center_after_start)) {
        initial_observe_pending_ = false;
        RCLCPP_INFO(c_.node.get_logger(), "출발 자리 짧은 관측 끝 → 중앙 관측 자리 계산");
        start_viewpoint();
        return std::nullopt;
      }
      c_.ops.set_action(Action::ESTIMATE_POSE, "전체 스캔 끝 (원래 자세 관측 생략)");
      begin_select();
      return std::nullopt;
    }
    rest_observed_ = true;
    phase_ = observe_phase;
    send_observe(false, false);
    return std::nullopt;
  }
  phase_ = observe_phase;
  send_observe(index_ == 0 && look_pose_index_ == 0, local);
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
    if (initial_observe_pending_) {
      initial_observe_pending_ = false;
      if (c_.p.search_arm_only && !c_.p.search_center_after_start) {  // 12-11: search_arm_only 는 읽기만 하고 쓰이지 않았다 → 차체 이동 없이 팔 관측 결과로 바로 고른다
        RCLCPP_INFO(c_.node.get_logger(), "출발 위치 유효 방향 관측 완료 → 팔만 사용 (search_arm_only): 중앙 관측 자리로 이동 안 함");
      } else {
        RCLCPP_INFO(c_.node.get_logger(), "출발 위치 유효 방향 관측 완료 → 중앙 관측 자리 계산");
        start_viewpoint();
        return std::nullopt;
      }
    }
    c_.ops.set_action(Action::ESTIMATE_POSE, "전체 스캔 끝: 후보 " + std::to_string(r->clusters) + " 묶음");
    begin_select();
    return std::nullopt;
  }
  // 12-11 22:50: 시작 출발 자리 관측은 팔 자세 1 개만 (중앙 관측 자리에서 다시 본다)
  const bool short_start = initial_observe_pending_ && c_.p.search_center_after_start;
  if ((!local || looking_next_) && !restoring_ && !short_start &&
    look_pose_index_ + 1 < static_cast<std::size_t>(c_.p.look_pose_count))
  {
    ++look_pose_index_;
  } else if (index_ + 1 >= angles_.size()) {
    restoring_ = true;
    look_pose_index_ = 0;
  } else {
    ++index_;
    look_pose_index_ = 0;
  }
  phase_ = look_phase;
  send_look(restoring_ ? 0.0 : angles_[index_],
    local && !c_.p.local_look_far && !looking_next_, restoring_, look_pose_index_);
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
  // A live bin is required for placement. If some bins are already known,
  // collect those classes first instead of blocking the entire first cycle.
  if (c_.p.bin_source == "live") {
    std::vector<std::string> ready;
    for (const auto & cp : c_.p.classes) {
      if (cp.bin_pose.size() == 3 &&
        (g.classes.empty() || std::find(g.classes.begin(), g.classes.end(), cp.name) != g.classes.end()))
      {
        ready.push_back(cp.name);
      }
    }
    if (!ready.empty()) {
      g.classes = std::move(ready);
    }
  }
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
    // 첫 대상인데 관측 자리를 아직 안 갔으면 먼저 거기로 (거기서 다시 고른 뒤 아래 정밀 관측)
    const auto * selected_class = c_.p.find(r.target.class_name);
    const bool viewpoint_first = !c_.p.search_arm_only && c_.cycle == 0 && !bin_located_ &&
      c_.p.bin_source == "live" && (selected_class == nullptr || selected_class->bin_pose.size() != 3);
    // 12-09: 고른 대상은 늘 다시 봐서 정밀 위치로 접근한다 (멀리서 한 번 본 위치는 10~20 cm 틀려 ACT 가 HOLD).
    // 가까우면 팔만 돌려 보고 (다음 대상 쪽 보기), 멀면 0.55~0.75 m 로 다가가 정면을 본다 (근처 다시 보기)
    if (!viewpoint_first && !c_.picked) {
      if (start_look_next()) {
        return std::nullopt;
      }
      if (!refine_skip_ && !c_.p.search_arm_only) {
        // look_next가 현재 자세에서 볼 수 없을 때만 유효한 관측 거리로 이동한다.
        start_view();
        return std::nullopt;
      }
      if (c_.p.search_arm_only && !refine_skip_) {  // 팔로 못 보는 거리면 기억(관측 1 회) 위치 그대로 쓴다
        RCLCPP_INFO(c_.node.get_logger(), "팔로 볼 수 없는 거리 → 팔만 사용 (search_arm_only): 다가가서 보지 않고 기억 위치 그대로");
      }
    }
    refine_skip_ = false;
    c_.target_memory = mem_.p;
    return select_and_finish(r.target, r.clusters, r.reason);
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
    // 이 자리에서 안 보임 → 수거함 보는 곳 (가운데) 으로 옮겨 한 번 더 찾는다 (벽에 가린 물체)
    std::string why;
    pending_t_ = recycle_interfaces::msg::ObjectTarget();
    if (!bin_located_ && c_.p.search_arm_only) {  // 팔만 사용: 자리를 옮겨 다시 찾지 않는다
      bin_located_ = true;
      RCLCPP_INFO(c_.node.get_logger(), "이 자리에서 안 보임 → 팔만 사용 (search_arm_only): 자리 옮겨 다시 찾지 않음");
    } else if (!bin_located_) {  // 이 자리에서 안 보임 → 안 본 곳이 보이는 자리로 옮겨 다시
      bin_located_ = true;
      // A located bin gives a reliable place to look toward the adjacent
      // tags. The generic viewpoint score has no bin target without centers.
      if (c_.p.bin_source == "live") {
        const bool missing_bin = std::any_of(c_.p.classes.begin(), c_.p.classes.end(),
          [](const ClassParams & cp) {return cp.bin_pose.size() != 3;});
        if (missing_bin && start_bin_locate("", why)) {
          return std::nullopt;
        }
      }
      start_viewpoint();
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
  if (!c_.p.look_next || c_.picked) {
    return false;
  }
  // 12-09: 같은 물체를 통신·주행 문제 (odom 늦음·막힘 등) 로 다시 시도할 때는 물체가 그대로이니 다시 보지 않는다 (10 s, 반복 관측)
  if (is_transient_failure(c_.failure.code) &&
    std::hypot(mem_.p.x - c_.target.p.x, mem_.p.y - c_.target.p.y) < c_.retries.radius())
  {
    RCLCPP_INFO(c_.node.get_logger(), "다음 대상 쪽 보기 건너뜀: 같은 %s 를 다시 시도 (앞 실패 %s 는 물체 위치와 무관)", mem_.cls.c_str(),
      failure_code_name(c_.failure.code).c_str());
    refine_skip_ = true;
    return false;
  }
  const auto robot = c_.robot_pose(c_.p.odom_frame);
  if (!robot) {
    RCLCPP_WARN(c_.node.get_logger(), "다음 대상 쪽 보기 못 함: 차체 위치 모름 (TF %s → %s)", c_.p.odom_frame.c_str(),
      c_.p.base_frame.c_str());
    return false;
  }
  // ponytail: 0.9 m 고정 — 이보다 멀면 깊이 오차가 커서 다가가 본다 (start_view). 필요하면 파라미터로
  constexpr double kNearLookM = 0.9;
  const ArmLookAt a = arm_look_at(*robot, mem_.p, c_.j1x, c_.p.look_next_min_m, std::min(c_.p.look_next_max_m, kNearLookM),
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
  look_pose_index_ = 0;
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
    if (r->code == fc::NAV_FAILED || r->code == fc::BLOCKED) {
      RCLCPP_WARN(c_.node.get_logger(), "재관측 경로 실패 (%s) — %s 후보 제외 후 다시 선택",
        r->reason.c_str(), mem_.cls.c_str());
      c_.retries.exclude(mem_.cls, mem_.p);
      begin_select();
      return std::nullopt;
    }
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
  // 12-11: 근처 재확인에서 못 봐도 (재시도 한도를 넘긴 게 아니면) 한 번 관측된 기억 위치를 그대로 쓴다. 지우면 can·carton 이 1 회 관측뿐이라 no_target 이 됐다 (19:11)
  if (!r.found) {
    recycle_interfaces::msg::ObjectTarget t;
    t.class_name = mem_.cls;
    t.pose.header.frame_id = c_.p.odom_frame;
    t.pose.header.stamp = c_.node.now();
    t.pose.pose.position.x = mem_.p.x;
    t.pose.pose.position.y = mem_.p.y;
    t.pose.pose.position.z = mem_.z;
    t.pose.pose.orientation.w = 1.0;
    t.confidence = 0.5;
    if (c_.retries.failures(mem_.cls, mem_.p) <= c_.p.select.max_retries) {
      RCLCPP_WARN(c_.node.get_logger(), "%s근처 재확인에서 %s 을 못 봄 (%s) → 기억 위치 (%.2f, %.2f) 그대로 사용",
        looking_next_ ? "다음 대상 쪽 보기: " : "", mem_.cls.c_str(), r.reason.c_str(), mem_.p.x, mem_.p.y);
      c_.target_memory = mem_.p;
      return select_and_finish(t, clusters_, "기억 위치 그대로 (재확인에서 못 봄)");
    }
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
  // 회차 첫 대상이면 (물체를 본 다음) 수거함이 다 보이는 곳에서 태그를 본다
  if (c_.p.search_arm_only) {
    c_.ops.infer_missing_bin();  // 3 종류 중 2 개를 봤으면 나머지는 추정 (실제로 보이면 그 값으로 바뀜)
  }
  // 12-11: 수거함을 최소 2 개 본 뒤에 집는다 (2 개면 나머지 하나는 위 추정으로 정해짐). 1 개만 봤으면 대상 수거함을
  // 알아도 먼저 수거함 쪽에서 둘러본다 (20:33 회차: PET 수거함 하나만 보고 집어, 다른 종류는 놓을 곳이 없었다)
  std::size_t bins_known = 0;
  for (const auto & cp : c_.p.classes) {
    bins_known += cp.bin_pose.size() == 3 ? 1 : 0;
  }
  const bool need_more_bins = c_.p.search_arm_only && bins_known < 2;
  if (const ClassParams * cp0 = c_.p.find(t.class_name);
    cp0 != nullptr && (cp0->bin_pose.empty() || need_more_bins) && c_.p.bin_source == "live" && !bin_located_)
  {
    RCLCPP_INFO(c_.node.get_logger(), "수거함 %zu 개만 앎 (대상 %s 수거함 %s) → 집기 전에 수거함 둘러보기", bins_known,
      t.class_name.c_str(), cp0->bin_pose.empty() ? "모름" : "앎");
    std::string why;
    if (c_.cycle == 0 && !c_.p.search_arm_only) {  // 첫 대상: 관측 자리로 옮겨 안 본 곳·수거함을 보고 다시 고른다
      bin_located_ = true;
      pending_t_ = t;
      pending_clusters_ = clusters;
      pending_how_ = how;
      start_viewpoint();
      return std::nullopt;
    }
    if (start_bin_locate(need_more_bins ? "" : t.class_name, why)) {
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
  if (cp->bin_pose.empty()) {
    c_.ops.infer_missing_bin();  // 12-11: 수거함을 찾아본 뒤에도 이 종류만 없으면 나머지 둘의 간격으로 추정 (p 는 p_ 참조라 바로 반영)
  }
  if (cp->bin_pose.empty()) {
    // 집은 뒤 놓을 곳이 없으면 위험하므로 움직이기 전에 실패시킨다
    return TaskResult::fail(t.class_name + (c_.p.bin_source == "live" ?
             " 수거함 위치 없음 — 태그 또는 사용 가능한 저장 좌표 없음" :
             ".bin_pose 가 비어 있음 — config/mission.yaml 에 수거함 위치 [x, y, yaw] 를 측정해 넣을 것"), fc::INVALID_GOAL);
  }
  RCLCPP_INFO(c_.node.get_logger(), "%s", o.str().c_str());
  return TaskResult::ok(o.str());
}

// ---------------- 관측 자리 (12-09) ----------------
// 첫 스캔 뒤 (또는 이 자리에서 안 보일 때) 이미 본 시야를 빼고 안 본 바닥·태그를 못 본 수거함이 가장 많이 보이는 자리를
// perception 이 고른다 (VIEWPOINT). 옮길 가치가 없으면 그대로. 옮기면 안 본 방향만 관측하고 새 정보로 다시 고른다
void SearchTask::start_viewpoint()
{
  phase_ = Phase::VIEW_PLAN;
  c_.ops.set_action(Action::DETECT_ITEMS, "관측 자리 계산");
  SearchObjectA::Goal g;
  c_.fill(g);
  g.mode = SearchObjectA::Goal::VIEWPOINT;
  g.requested = c_.only;  // 요청한 종류 (비면 전부) — 다 보였으면 perception 이 건너뜀
  if (g.requested.empty()) {
    for (const auto & cp : c_.p.classes) {g.requested.push_back(cp.name);}
  }
  bool unknown_bin_center = false;
  for (const auto & cp : c_.p.classes) {  // 태그를 아직 못 본 수거함 (yaml 대략 위치)
    if (c_.p.bin_source == "live" && cp.bin_pose.size() != 3 && cp.bin_center.size() != 3 &&
      std::find(g.requested.begin(), g.requested.end(), cp.name) != g.requested.end())
    {
      unknown_bin_center = true;
    }
    if (cp.bin_pose.size() != 3 && cp.bin_center.size() == 3) {
      geometry_msgs::msg::Point b;
      b.x = cp.bin_center[0];
      b.y = cp.bin_center[1];
      g.bin_points.push_back(b);
    }
  }
  // Empty bin_points means no coordinates, not necessarily all bins observed.
  if (unknown_bin_center) {
    g.requested.clear();
  }
  c_.search->send(g, c_.p.master_lease_s, c_.p.perception_goal_timeout_s);
}

std::optional<TaskResult> SearchTask::after_viewpoint()
{
  const bool moved = view_mode_;
  view_mode_ = false;
  scanned_ = true;  // 방금 둘러봤다 → 안 보이면 제자리 전체 스캔을 또 하지 않는다
  if (moved || pending_t_.class_name.empty()) {
    begin_select();  // 새로 본 물체·수거함까지 넣어 다시 고른다
    return std::nullopt;
  }
  return select_and_finish(pending_t_, pending_clusters_, pending_how_);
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
    why = "본 수거함이 하나도 없음 (시작 둘러보기에서 태그 0 개)";
    return false;
  }
  std::vector<double> b = known->bin_pose;
  if (cls.empty()) {  // 먼저 보기: 수거함들의 가운데를 바라보고 물러선 자리 (한 줄이라 다 보인다)
    double x = 0.0, y = 0.0, n = 0.0;
    for (const auto & cp : c_.p.classes) {
      if (cp.bin_pose.size() == 3) {x += cp.bin_pose[0]; y += cp.bin_pose[1]; n += 1.0;}
    }
    b = {x / n, y / n, known->bin_pose[2]};
  }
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
    if (view_mode_) {
      const auto o = c_.search->poll();
      if (!o) {
        return std::nullopt;
      }
      if (!o->success) {
        RCLCPP_WARN(c_.node.get_logger(), "관측 자리 관측 실패 (%s) → 다음 각도", o->reason.c_str());
      }
    } else if (std::chrono::steady_clock::now() < dwell_until_) {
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
    if (view_mode_) {
      // A blocked viewpoint must not leave the robot waiting for another
      // Nav2 candidate. Observe once from the current safe pose, then select
      // from that result and let the next target decide the next move.
      RCLCPP_WARN(c_.node.get_logger(), "관측 자리 이동 실패 (%s) → 현재 위치에서 1회 관측", r->reason.c_str());
      view_mode_ = false;
      angles_ = {0.0};
      index_ = 0;
      look_pose_index_ = 0;
      restoring_ = false;
      rest_observed_ = false;
      phase_ = Phase::SCAN_LOOK;
      send_look(0.0, false, false, 0);
      return std::nullopt;
    }
    RCLCPP_WARN(c_.node.get_logger(), "수거함 찾으러 가기 중 실패 (%s) → 지금까지 본 것으로", r->reason.c_str());
    return finish_bin_locate();
  }
  if (phase_ == Phase::BIN_DRIVE) {
    if (!view_mode_) {
      angles_.clear();
      for (const double a : c_.p.bin_locate_angles_deg) {
        angles_.push_back(a * kDeg);
      }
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
  if (view_mode_) {
    send_observe(false, false);
  }
  return std::nullopt;
}

std::optional<TaskResult> SearchTask::finish_bin_locate()
{
  if (view_mode_) {
    return after_viewpoint();
  }
  if (pending_t_.class_name.empty()) {  // 안 보여서 옮겨 온 것 → 여기서 다시 전체 스캔
    c_.ops.set_action(Action::DETECT_ITEMS, "옮긴 자리에서 다시 찾기");
    start_scan();
    return std::nullopt;
  }
  const ClassParams * cp = c_.p.find(pending_t_.class_name);
  RCLCPP_INFO(c_.node.get_logger(), "수거함 찾기 끝: %s 수거함 %s", pending_t_.class_name.c_str(),
    cp != nullptr && cp->bin_pose.size() == 3 ? "찾음" : "못 찾음");
  return select_and_finish(pending_t_, pending_clusters_, pending_how_);
}

}  // namespace recycle_mission

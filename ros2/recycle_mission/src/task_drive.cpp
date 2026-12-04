// Task Drive 와 이동 공용 (MissionManager 멤버, 선언은 mission_manager.hpp). 같은 Task 를 목표만 바꿔 두 번 부른다.
//   Drive(target): SET_DRIVE_GOAL (OBJECT = 물체 앞 standoff, BIN = 클래스 bin_pose + bin_frame TF)
//                  → PLAN_PATH (경로 방식: use_nav2 이고 서버 있으면 Nav2, 아니면 odom 직선. bin_path_method)
//                  → PATH_CHECK (통과 단계: Nav2 경로는 Nav2 planner·costmap 에 맡기고, odom 직선은 FOLLOW_PATH 중 전방 scan 검사)
//                  → FOLLOW_PATH [→ RELOCALIZE → FOLLOW_PATH (nav2_approach)] → ARRIVE_CHECK.
//                  PATH_MONITOR (전방 장애물 정지·대기, 운반 중 낙하 감지) 는 Action 이 아니라 FOLLOW_PATH 중 상시 기능.
//                  OBJECT 도착 → Pick, BIN 도착 → Place (next_task)
// 그 밖: odom 직선 이동 (회전 → 직진 → 회전), Nav2 목표, Nav2 footprint·속도 제한·운반 중 가속 제한, AMCL 재보정.
#include "mission_manager.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/utils.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace recycle_mission
{

// ---------------- odom 이동 ----------------
void MissionManager::start_motion(std::vector<Segment> segs)
{
  motion_.clear();
  motion_.segs = std::move(segs);
  begin_segment();
}

void MissionManager::begin_segment()
{
  if (!motion_.active()) {
    return;
  }
  const Segment & seg = motion_.segs[motion_.i];
  motion_.phase = seg.rotate_only ? GoToPhase::ROTATE_FINAL : GoToPhase::ROTATE_TO_PATH;
  motion_.seg_since = now();
  motion_.blocked_since.reset();
  motion_.stall_ref.reset();
}

bool MissionManager::scan_fresh() const
{
  return scan_ && (steady_.now() - scan_rx_).seconds() < p_.scan_timeout_s;
}

MissionManager::MoveResult MissionManager::tick_motion(std::string & why)
{
  if (!motion_.active()) {
    return MoveResult::DONE;
  }
  if (!odom_fresh()) {
    why = odom_lost();
    return MoveResult::FAILED;
  }
  if ((now() - motion_.seg_since).seconds() > p_.segment_timeout_s) {
    why = "이동 시간 초과 (구간 " + std::to_string(motion_.i + 1) + ")";
    const Pose2d & g = motion_.segs[motion_.i].goal;
    RCLCPP_WARN(get_logger(), "%s: 단계 %s, 남은 거리 %.3f m, 목표 방향 오차 %.3f rad, 현재 (%.3f, %.3f, %.3f) "
      "목표 (%.3f, %.3f, %.3f) odom", why.c_str(), to_string(motion_.phase),
      std::hypot(g.x - pose_->x, g.y - pose_->y), wrap_angle(g.yaw - pose_->yaw), pose_->x, pose_->y, pose_->yaw,
      g.x, g.y, g.yaw);
    return MoveResult::FAILED;
  }
  const Segment & seg = motion_.segs[motion_.i];
  const GoToParams go = motion_params();
  const GoToStep st = goto_step(motion_.phase, *pose_, seg.goal, go);
  if (st.driving()) {
    double front = std::numeric_limits<double>::infinity();
    if (scan_fresh()) {  // 진행 방향 섹터
      front = sector_min_range(scan_->ranges, scan_->angle_min, scan_->angle_increment, scan_->range_min,
          scan_->range_max, seg.front_half_angle, p_.scan_yaw_offset_rad);
    } else if (p_.require_scan) {
      why = "/scan 끊김";
      return MoveResult::FAILED;
    }
    if (front < p_.stop_distance_m) {
      request_stop();
      if (!motion_.blocked_since) {
        motion_.blocked_since = now();
        RCLCPP_WARN(get_logger(), "전방 장애물 %.2f m — 정지 후 대기", front);
      } else if ((now() - *motion_.blocked_since).seconds() > p_.obstacle_wait_s) {
        char buf[64];
        std::snprintf(buf, sizeof(buf), "전방 장애물 %.2f m (%.0f s 대기)", front, p_.obstacle_wait_s);
        why = buf;
        return MoveResult::FAILED;
      }
      return MoveResult::RUNNING;
    }
    motion_.blocked_since.reset();
    // 멈춤 감지: 직진 명령 중인데 stall_s 동안 거의 못 감
    const Vec2 here = position(*pose_);
    if (!motion_.stall_ref || distance(here, motion_.stall_ref->first) > p_.stall_move_m) {
      motion_.stall_ref = std::make_pair(here, now());
    } else if ((now() - motion_.stall_ref->second).seconds() > p_.stall_s) {
      const double left = distance(here, position(seg.goal));
      motion_.stall_ref.reset();
      if (left > p_.stall_accept_m) {
        char buf[96];
        std::snprintf(buf, sizeof(buf), "막혀 멈춤 (구간 %zu, 남은 거리 %.3f m)", motion_.i + 1, left);
        why = buf;
        return MoveResult::FAILED;
      }
      RCLCPP_WARN(get_logger(), "구간 %zu: 목표 %.3f m 앞에서 멈춤 — 도착으로 보고 다음으로", motion_.i + 1, left);
      ++motion_.i;
      if (!motion_.active()) {
        request_stop();
        return MoveResult::DONE;
      }
      begin_segment();
      return MoveResult::RUNNING;
    }
  } else {
    motion_.stall_ref.reset();
  }
  motion_.phase = st.phase;
  if (st.phase == GoToPhase::DONE) {
    ++motion_.i;
    if (!motion_.active()) {
      request_stop();
      return MoveResult::DONE;
    }
    begin_segment();
    return MoveResult::RUNNING;
  }
  send_cmd(limit_drive_accel(st.cmd.v), limit_turn_accel(st.cmd.w));
  return MoveResult::RUNNING;
}

// ---------------- Drive: SET_DRIVE_GOAL · PLAN_PATH ----------------
// 목표 자세와 경로 방식을 정한다. 정해지면 같은 호출 안에서 PATH_CHECK → FOLLOW_PATH. 실패는 다음 tick 에 (pending_fail_)
void MissionManager::enter_drive()
{
  set_action(Action::SET_DRIVE_GOAL);
  plan_ = PathPlan();
  plan_note_.clear();
  const double front = p_.front_half_angle_deg * kDeg;
  char note[160];
  if (drive_target_ == DriveTarget::OBJECT) {
    if (!odom_fresh()) {
      pending_fail_ = odom_lost();
      return;
    }
    const Pose2d g = standoff_pose(*pose_, target_.p, p_.standoff_m);
    set_action(Action::PLAN_PATH);
    plan_.route = Route::ODOM;
    plan_.segs = {Segment{g, false, front}};
    std::snprintf(note, sizeof(note), "물체 앞 standoff (%.3f, %.3f, %.0f°) %s, odom 직선", g.x, g.y, g.yaw / kDeg,
      p_.odom_frame.c_str());
    begin_follow_path(note);
    return;
  }
  if (drive_target_ != DriveTarget::BIN) {
    pending_fail_ = "경로 목표 없음";
    return;
  }
  const ClassParams & cp = *p_.find(target_.cls);
  if (cp.bin_pose.size() != 3) {
    pending_fail_ = cp.name + ".bin_pose 가 비어 있음 — 수거함 위치를 측정해 넣을 것";
    return;
  }
  const Pose2d bin{cp.bin_pose[0], cp.bin_pose[1], cp.bin_pose[2]};
  set_action(Action::PLAN_PATH);
  if (p_.bin_path_method == "nav2_approach") {
    // Nav2 로 수거함 앞까지 (이웃 수거함 옆이면 footprint 가 걸리므로 옆으로 떨어진 bin_approach_pose), 마지막은 odom 직선
    if (!nav_client_->action_server_is_ready()) {
      pending_fail_ = "bin_path_method=nav2_approach 인데 " + p_.nav2_action + " 서버 없음";
      return;
    }
    const auto & a = cp.bin_approach_pose;
    plan_.route = Route::NAV2_APPROACH;
    plan_.nav_goal = stamped(p_.bin_frame, a.size() == 3 ? Pose2d{a[0], a[1], a[2]} : pre_pose(bin, p_.final_pre_m));
    plan_.final = bin;
    begin_follow_path("Nav2 로 수거함 앞 (" + p_.bin_frame + ") → AMCL 재보정 → odom 직선");
    return;
  }
  geometry_msgs::msg::PoseStamped goal = stamped(p_.bin_frame, bin);
  if (p_.use_nav2 && nav_client_->action_server_is_ready()) {
    plan_.route = Route::NAV2;
    plan_.nav_goal = goal;
    begin_follow_path("Nav2 로 수거함 (" + p_.bin_frame + ")");
    return;
  }
  if (p_.use_nav2) {
    RCLCPP_WARN(get_logger(), "use_nav2=true 이지만 %s 서버 없음 — odom 직선 이동", p_.nav2_action.c_str());
  }
  if (p_.bin_frame != p_.odom_frame) {
    try {
      const auto tf = tf_buffer_->lookupTransform(p_.odom_frame, p_.bin_frame, tf2::TimePointZero);
      geometry_msgs::msg::PoseStamped out;
      tf2::doTransform(goal, out, tf);
      goal = out;
    } catch (const tf2::TransformException & e) {
      pending_fail_ = std::string("bin_frame 변환 실패: ") + e.what();
      return;
    }
  }
  plan_.route = Route::ODOM;
  plan_.segs = {Segment{
      Pose2d{goal.pose.position.x, goal.pose.position.y, tf2::getYaw(goal.pose.orientation)}, false, front}};
  begin_follow_path("수거함까지 odom 직선");
}

// ---------------- Drive: PATH_CHECK · FOLLOW_PATH ----------------
// PATH_CHECK 는 지금 통과 단계: Nav2 경로의 장애물·통과 가능 여부는 Nav2 (planner·costmap) 가 보고,
// odom 직선은 따로 미리 검사하지 않고 FOLLOW_PATH 중 전방 scan 섹터로 막힘을 본다 (tick_motion).
void MissionManager::begin_follow_path(const std::string & note)
{
  plan_note_ = note;
  set_action(Action::PATH_CHECK, note);
  set_action(Action::FOLLOW_PATH);
  nav_active_ = false;
  nav_result_.reset();
  track_phase_ = TrackPhase::MOVE;
  if (plan_.route == Route::ODOM) {
    start_motion(plan_.segs);
    return;
  }
  plan_.nav_goal.header.stamp = now();
  send_nav(plan_.nav_goal);
}

void MissionManager::tick_drive()
{
  if (check_drop()) {  // 운반 중 낙하 (PATH_MONITOR — FOLLOW_PATH 중 상시 감시)
    return;
  }
  const bool by_nav = plan_.route != Route::ODOM && track_phase_ == TrackPhase::MOVE;
  if (by_nav) {
    if (nav_result_) {
      const auto [ok, msg] = *nav_result_;
      nav_result_.reset();
      nav_active_ = false;
      if (!ok) {
        finish(false, plan_.route == Route::NAV2_APPROACH ? "수거함 앞 Nav2 실패: " + msg : msg);
        return;
      }
      if (plan_.route == Route::NAV2) {
        arrive(msg);
        return;
      }
      track_phase_ = TrackPhase::RELOCALIZE;  // 수거함 위치(bin_frame)로 odom 직선 목표를 만들기 전에 위치를 다시 맞춘다
      set_action(Action::RELOCALIZE);
      start_relocalize();
      return;
    }
    if (nav_active_ && nav_elapsed() > p_.nav2_timeout_s) {
      cancel_nav();
      finish(false, "Nav2 시간 초과");
    }
    return;
  }
  if (track_phase_ == TrackPhase::RELOCALIZE) {
    if (!tick_relocalize()) {
      return;
    }
    const auto g = to_odom(p_.bin_frame, plan_.final);
    if (!g) {
      finish(false, p_.bin_frame + "→" + p_.odom_frame + " TF 없음");
      return;
    }
    start_motion({Segment{*g, false, p_.final_front_half_angle_deg * kDeg}});
    track_phase_ = TrackPhase::FINAL;
    set_action(Action::FOLLOW_PATH);
    return;
  }
  std::string why;
  const MoveResult r = tick_motion(why);  // 전방 장애물이면 FOLLOW_PATH 안에서 멈춰 기다린다 (PATH_MONITOR)
  switch (r) {
    case MoveResult::DONE: arrive(""); break;
    case MoveResult::FAILED: finish(false, why); break;
    default: break;
  }
}

// 도착 판정: odom 구간 완료 또는 Nav2 SUCCEEDED (Drive 의 마지막 Action). 단계 기록 reason = 경로 설명 + 도착 메모
void MissionManager::arrive(const std::string & note)
{
  set_action(Action::ARRIVE_CHECK);
  finish(true, note.empty() ? plan_note_ : plan_note_ + " / " + note);
}

// ---------------- Nav2 ----------------
void MissionManager::send_nav(const geometry_msgs::msg::PoseStamped & pose)
{
  const unsigned seq = ++nav_seq_;
  nav_active_ = true;
  nav_sent_ = now();
  NavigateToPose::Goal g;
  g.pose = pose;
  rclcpp_action::Client<NavigateToPose>::SendGoalOptions o;
  o.goal_response_callback = [this, seq](rclcpp_action::ClientGoalHandle<NavigateToPose>::SharedPtr gh) {
      if (seq != nav_seq_) {
        if (gh) {
          nav_client_->async_cancel_goal(gh);
        }
        return;
      }
      if (!gh) {
        nav_result_ = std::make_pair(false, std::string("Nav2 goal 거부"));
      }
      nav_gh_ = gh;
    };
  o.result_callback = [this, seq](const rclcpp_action::ClientGoalHandle<NavigateToPose>::WrappedResult & r) {
      if (seq != nav_seq_) {
        return;
      }
      nav_gh_.reset();
      nav_result_ = std::make_pair(r.code == rclcpp_action::ResultCode::SUCCEEDED,
        "Nav2 code " + std::to_string(static_cast<int>(r.code)));
    };
  nav_client_->async_send_goal(g, o);
}

void MissionManager::cancel_nav()
{
  ++nav_seq_;
  nav_active_ = false;
  if (nav_gh_) {
    nav_client_->async_cancel_goal(nav_gh_);
    nav_gh_.reset();
  }
}

// ---------------- Nav2 footprint ----------------
void MissionManager::publish_footprint()
{
  if (footprint_pubs_.empty() || !footprint_active()) {
    return;  // 미션 밖에서는 launch 기본값 (넓은 쪽) 을 건드리지 않음
  }
  const auto & f = picked_ ? p_.footprint_carry : p_.footprint_empty;
  geometry_msgs::msg::Polygon poly;
  for (size_t i = 0; i + 1 < f.size(); i += 2) {
    geometry_msgs::msg::Point32 pt;
    pt.x = static_cast<float>(f[i]);
    pt.y = static_cast<float>(f[i + 1]);
    poly.points.push_back(pt);
  }
  for (const auto & pub : footprint_pubs_) {
    pub->publish(poly);
  }
  publish_speed_limit();
  apply_nav_accel();
}

void MissionManager::publish_speed_limit()
{
  if (speed_limit_pub_) {  // 든 동안 Nav2(MPPI) 속도도 같은 비율로. 0 = 제한 없음
    nav2_msgs::msg::SpeedLimit lim;
    lim.percentage = true;
    lim.speed_limit = picked_ && p_.carry_speed_scale < 1.0 ? 100.0 * p_.carry_speed_scale : 0.0;
    speed_limit_pub_->publish(lim);
  }
}

// 든 동안 Nav2 MPPI 가속(az_max, ax_max, ax_min)을 낮추고 빈손이면 되돌린다.
// 실패·Nav2 늦게 뜸은 footprint 타이머(2 s)가 다시 시도
void MissionManager::apply_nav_accel()
{
  if (!nav_param_client_) {
    return;
  }
  if (nav_accel_pending_) {  // 응답이 안 오면(controller_server 재시작 등) 5 s 뒤 다시
    if ((steady_.now() - nav_accel_since_).seconds() < 5.0) {
      return;
    }
    nav_accel_pending_ = false;
  }
  if (!nav_param_client_->service_is_ready()) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000, "%s 파라미터 서비스 없음 — 운반 중 가속 미적용",
      p_.nav_controller_node.c_str());
    return;
  }
  std::vector<std::string> unread;  // 빈손 값은 launch 가 준 현재 값 (운영자가 인자로 바꿨을 수 있음)
  for (const auto & a : nav_accels_) {
    if (!a.base) {
      unread.push_back(a.name);
    }
  }
  if (!unread.empty()) {
    nav_accel_pending_ = true;
    nav_accel_since_ = steady_.now();
    nav_param_client_->get_parameters(unread,
      [this, unread](std::shared_future<std::vector<rclcpp::Parameter>> f) {
        nav_accel_pending_ = false;
        const auto v = f.get();
        for (size_t k = 0; k < unread.size(); ++k) {
          for (auto & a : nav_accels_) {
            if (a.name != unread[k]) {
              continue;
            }
            a.base = k < v.size() && v[k].get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE ?
              v[k].as_double() : a.fallback;
            RCLCPP_INFO(get_logger(), "Nav2 %s 빈손 값 %.2f", a.name.c_str(), *a.base);
          }
        }
        apply_nav_accel();
      });
    return;
  }
  std::vector<rclcpp::Parameter> want;
  bool same = true;
  for (const auto & a : nav_accels_) {
    const double w = picked_ ? a.carry : *a.base;
    want.emplace_back(a.name, w);
    same = same && a.set && *a.set == w;
  }
  // 빈손 값은 바뀔 때 한 번만, 운반 값은 2 s 마다 다시 (controller_server 가 재시작돼 yaml 값으로 돌아갔을 수 있음)
  if (!picked_ && same) {
    return;
  }
  nav_accel_pending_ = true;
  nav_accel_since_ = steady_.now();
  nav_param_client_->set_parameters(want,
    [this, want](std::shared_future<std::vector<rcl_interfaces::msg::SetParametersResult>> f) {
      nav_accel_pending_ = false;
      const auto r = f.get();
      bool any = false;
      for (size_t k = 0; k < want.size() && k < nav_accels_.size(); ++k) {
        auto & a = nav_accels_[k];
        const double w = want[k].as_double();
        if (k < r.size() && r[k].successful) {
          if (!a.set || *a.set != w) {
            RCLCPP_INFO(get_logger(), "Nav2 %s = %.2f (%s)", a.name.c_str(), w, picked_ ? "운반 중" : "빈손");
          }
          a.set = w;
          any = true;
        } else {
          RCLCPP_WARN(get_logger(), "Nav2 %s 설정 실패: %s", a.name.c_str(),
            k < r.size() ? r[k].reason.c_str() : "응답 없음");
        }
      }
      if (any) {
        publish_speed_limit();  // MPPI 가 파라미터 갱신 때 속도 제한을 되돌릴 수 있어 다시 보냄
      }
    });
}

// 든 동안 odom 회전 명령의 변화율 제한 (제자리 회전 시작·멈춤 때 물품에 걸리는 충격을 줄인다). 정지 명령은 제한 없음
double MissionManager::limit_turn_accel(double w) const
{
  if (!picked_ || p_.carry_angular_accel_rps2 <= 0.0) {
    return w;
  }
  const double dw = p_.carry_angular_accel_rps2 / p_.control_rate_hz;
  return std::clamp(w, last_w_ - dw, last_w_ + dw);
}

// 든 동안 odom 직진 명령의 증가율 제한 (출발 때 물품에 걸리는 충격). 줄이는 쪽·정지는 제한 없음 (목표를 넘지 않게)
double MissionManager::limit_drive_accel(double v) const
{
  if (!picked_ || p_.carry_linear_accel_mps2 <= 0.0) {
    return v;
  }
  if (v * last_v_ < 0.0) {  // 방향이 바뀌면 한 주기 0 을 거친다 (줄이는 쪽이라 제한 없음)
    return 0.0;
  }
  if (std::abs(v) <= std::abs(last_v_)) {
    return v;
  }
  const double dv = p_.carry_linear_accel_mps2 / p_.control_rate_hz;
  return std::clamp(v, last_v_ - dv, last_v_ + dv);
}

// odom 직선·회전 이동 한계. 물품을 든 동안은 carry_speed_scale 만큼 느리게
GoToParams MissionManager::motion_params() const
{
  GoToParams g = p_.go;
  if (picked_) {
    g.max_linear *= p_.carry_speed_scale;
    g.max_angular *= p_.carry_speed_scale;
    g.min_linear = std::min(g.min_linear, g.max_linear);
    g.min_angular = std::min(g.min_angular, g.max_angular);
  }
  return g;
}

void MissionManager::set_picked(bool picked)
{
  const bool changed = picked != picked_;
  picked_ = picked;
  if (changed) {
    publish_footprint();
  }
}

// ---------------- AMCL 재보정 ----------------
// 멈춘 채 /request_nomotion_update 를 0.3 s 마다 불러 AMCL 이 지금 스캔으로 다시 맞추게 한다.
void MissionManager::start_relocalize()
{
  request_stop();
  reloc_since_ = now();
  reloc_last_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
}

// true = 끝남 (끔·서비스 없음 포함)
bool MissionManager::tick_relocalize()
{
  if (p_.relocalize_s <= 0.0 || !reloc_client_->service_is_ready()) {
    return true;
  }
  if ((now() - reloc_since_).seconds() >= p_.relocalize_s) {
    return true;
  }
  send_cmd(0.0, 0.0);
  if ((now() - reloc_last_).seconds() >= 0.3) {
    reloc_last_ = now();
    reloc_client_->async_send_request(std::make_shared<std_srvs::srv::Empty::Request>());
  }
  return false;
}

// ---------------- 운반 중 떨어뜨림 (Drive/FOLLOW_PATH 중 상시 감시) ----------------
// 이번 Pick 뒤 holding 이 true 였다가 false 가 되면 떨어뜨린 것 → Drive 실패 → Fail → Retry
// (사유에 "떨어뜨림" → 빈손 footprint·속도). 손끝 위치(map)는 사유에만 남긴다.
bool MissionManager::check_drop()
{
  if (!p_.drop_recover || !picked_ || !holding_seen_true_ || !holding_ || *holding_) {
    return false;
  }
  holding_seen_true_ = false;
  char buf[160];
  if (const auto at = drop_point()) {
    std::snprintf(buf, sizeof(buf), "운반 중 떨어뜨림 (그리퍼 빈손 감지, 손끝 map (%.2f, %.2f))", at->x, at->y);
  } else {
    std::snprintf(buf, sizeof(buf), "운반 중 떨어뜨림 (그리퍼 빈손 감지)");
  }
  cancel_nav();
  finish(false, buf);
  return true;
}

// 지금 손끝 위치 (map). TF 가 없으면 nullopt
std::optional<Vec2> MissionManager::drop_point()
{
  try {
    const auto tf = tf_buffer_->lookupTransform(p_.map_frame, p_.ee_frame, tf2::TimePointZero);
    return Vec2{tf.transform.translation.x, tf.transform.translation.y};
  } catch (const tf2::TransformException & e) {
    RCLCPP_WARN(get_logger(), "떨어뜨린 위치 TF 실패 (%s→%s): %s", p_.map_frame.c_str(), p_.ee_frame.c_str(), e.what());
  }
  return std::nullopt;
}

// ---------------- 좌표 ----------------
geometry_msgs::msg::PoseStamped MissionManager::stamped(const std::string & frame, const Pose2d & p) const
{
  geometry_msgs::msg::PoseStamped g;
  g.header.frame_id = frame;
  g.header.stamp = now();
  g.pose.position.x = p.x;
  g.pose.position.y = p.y;
  tf2::Quaternion q;
  q.setRPY(0, 0, p.yaw);
  g.pose.orientation = tf2::toMsg(q);
  return g;
}

// frame 자세 → odom 자세 (최신 TF). map 이면 AMCL 이 map→odom 을 낸다.
std::optional<Pose2d> MissionManager::to_odom(const std::string & frame, const Pose2d & p) const
{
  if (frame == p_.odom_frame) {
    return p;
  }
  try {
    const auto tf = tf_buffer_->lookupTransform(p_.odom_frame, frame, tf2::TimePointZero);
    geometry_msgs::msg::PoseStamped out;
    tf2::doTransform(stamped(frame, p), out, tf);
    return Pose2d{out.pose.position.x, out.pose.position.y, tf2::getYaw(out.pose.orientation)};
  } catch (const tf2::TransformException &) {
    return std::nullopt;
  }
}

}  // namespace recycle_mission

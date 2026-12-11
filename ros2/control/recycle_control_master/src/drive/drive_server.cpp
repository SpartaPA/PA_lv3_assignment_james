#include "drive/approach_choose.hpp"
#include "drive/drive_server.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

#include <tf2/utils.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>  // tf2::getYaw(msg) 가 쓰는 fromMsg 구현 (없으면 Release 링크 실패)

#include "shared/arm_client.hpp"
#include "drive/carry_guard.hpp"
#include "drive/nav_client.hpp"

namespace recycle_mission
{

namespace
{
constexpr double kDeg = M_PI / 180.0;
Pose2d to_pose2d(const geometry_msgs::msg::Pose & p)
{
  return Pose2d{p.position.x, p.position.y, tf2::getYaw(p.orientation)};
}
}  // namespace

namespace
{
const std::vector<std::string> kArmJoints = {"joint1", "joint2", "joint3", "joint4"};
constexpr double kLookTolerance = 0.04;   // [rad] 도착 판정 (overview_scan 과 같음)
}  // namespace

DriveServer::DriveServer(ControlMaster & m, const std::string & action_name)
: GoalServer(m, action_name, Interlock::Kind::DRIVE)
{
  // 팔 둘러보기 자세의 joint2~4 (tools/overview_scan/scan_geometry.py SCAN_Q234 와 같은 값)
  look_q234_ = m_.declare_parameter("arm_look_q234", std::vector<double>{-0.35, -0.85, 1.04});
  look_q234_variants_ = m_.declare_parameter("arm_look_q234_variants", std::vector<double>{});
  // Safety Gate arm.max_velocity(0.6) 와 같으면 관절값 차이로 경계에서 거부된다 (12-05 실물: 0.600 > 0.600) → 여유를 둔다
  look_speed_ = m_.declare_parameter("arm_look_speed", look_speed_);
  look_min_s_ = m_.declare_parameter("arm_look_min_s", look_min_s_);
  look_pub_ = m_.create_publisher<trajectory_msgs::msg::JointTrajectory>("/arm_controller/joint_trajectory", 10);
  // 둘러보기 때 그리퍼를 연다 (12-07 papimon: 닫힌 손가락이 손목 카메라 아래쪽을 가려 바로 앞 물체가 안 보임).
  // 값은 로봇마다 (열림 방향·한계가 다름). 비우면(NaN) 그리퍼는 그대로
  look_gripper_ = m_.declare_parameter("arm_look_gripper", look_gripper_);
  // 실물에서 검증한 범위만 허용한다. 방향이 로봇마다 달라 각 경계는 선택적으로 설정한다.
  look_gripper_min_ = m_.declare_parameter("arm_look_gripper_min", look_gripper_min_);
  look_gripper_max_ = m_.declare_parameter("arm_look_gripper_max", look_gripper_max_);
  look_grip_pub_ = m_.create_publisher<trajectory_msgs::msg::JointTrajectory>("/gripper_controller/joint_trajectory", 10);
  joints_sub_ = m_.create_subscription<sensor_msgs::msg::JointState>("/joint_states", rclcpp::SensorDataQoS(),
    [this](const sensor_msgs::msg::JointState & js) {
      std::vector<double> q(kArmJoints.size());
      for (std::size_t i = 0; i < kArmJoints.size(); ++i) {
        std::size_t k = 0;
        while (k < js.name.size() && js.name[k] != kArmJoints[i]) {
          ++k;
        }
        if (k >= js.name.size() || k >= js.position.size()) {
          return;  // 팔 관절이 다 들어 있지 않은 메시지 (그리퍼만 등)
        }
        q[i] = js.position[k];
      }
      q_ = q;
    });
  avoid_clearance_m_ = m_.declare_parameter("avoid_clearance_m", avoid_clearance_m_);
  drive_look_q_ = m_.declare_parameter("drive_look_q", std::vector<double>{});
  retarget_radius_m_ = m_.declare_parameter("retarget_radius_m", retarget_radius_m_);
  retarget_min_shift_m_ = m_.declare_parameter("retarget_min_shift_m", retarget_min_shift_m_);
  retarget_agree_m_ = m_.declare_parameter("retarget_agree_m", retarget_agree_m_);
  det_sub_ = m_.create_subscription<recycle_interfaces::msg::DetectedObjectArray>("/recycle/objects", 10,
    [this](const recycle_interfaces::msg::DetectedObjectArray & a) {
      if (!obj_target_ || (!a.header.frame_id.empty() && a.header.frame_id != m_.params().odom_frame)) {
        return;
      }
      std::optional<Vec2> nearest;
      double nearest_d = retarget_radius_m_;
      for (const auto & o : a.objects) {
        if (o.class_name != object_class_) {
          continue;
        }
        const Vec2 v{o.position.x, o.position.y};
        const double d = std::hypot(v.x - obj_target_->x, v.y - obj_target_->y);
        if (d <= nearest_d) {
          nearest_d = d;
          nearest = v;
        }
      }
      if (nearest) {
        det_hits_.emplace_back(m_.now(), *nearest);
      }
      while (det_hits_.size() > 6) {
        det_hits_.pop_front();
      }
    });
  avoid_target_radius_m_ = m_.declare_parameter("avoid_target_radius_m", avoid_target_radius_m_);
  use_global_path_ = m_.declare_parameter("nav_global_path", use_global_path_);
  map_sub_ = m_.create_subscription<recycle_interfaces::msg::DetectedObjectArray>("/perception/object_map",
    rclcpp::QoS(1).reliable().transient_local(), [this](const recycle_interfaces::msg::DetectedObjectArray & a) {
      if (a.header.frame_id != "map") {
        return;
      }
      bodies_map_.clear();
      for (const auto & o : a.objects) {
        bodies_map_.push_back({o.position.x, o.position.y, o.axis_yaw_rad, std::min(o.length_m, 0.35f) / 2.0});
      }
    });
  known_sub_ = m_.create_subscription<geometry_msgs::msg::PoseArray>("/perception/known_items",
    rclcpp::QoS(1).reliable().transient_local(), [this](const geometry_msgs::msg::PoseArray & a) {
      if (!a.header.frame_id.empty() && a.header.frame_id != m_.params().odom_frame) {
        return;  // perception_master 는 odom 으로 낸다
      }
      known_items_.clear();
      for (const auto & q : a.poses) {
        known_items_.push_back(Vec2{q.position.x, q.position.y});
      }
    });
}

namespace
{
// 점 p 와 선분 a-b 사이 거리
double seg_dist(const Vec2 & p, double ax, double ay, double bx, double by)
{
  const double dx = bx - ax, dy = by - ay;
  const double l2 = dx * dx + dy * dy;
  double t = l2 > 1e-9 ? ((p.x - ax) * dx + (p.y - ay) * dy) / l2 : 0.0;
  t = std::clamp(t, 0.0, 1.0);
  return std::hypot(p.x - (ax + t * dx), p.y - (ay + t * dy));
}

// 선분 a-b 와 몸통 선분 (c ± h·u) 사이 최소 거리 (h = 0 이면 점). 누운 물체는 중심점이 아니라 몸통 전체가 장애물
double body_dist(const Vec2 & c, double ux, double uy, double h, double ax, double ay, double bx, double by)
{
  if (h <= 0.0) {
    return seg_dist(c, ax, ay, bx, by);
  }
  const Vec2 p{c.x - h * ux, c.y - h * uy}, q{c.x + h * ux, c.y + h * uy};
  auto cross = [](double x1, double y1, double x2, double y2, double x3, double y3) {
      return (x2 - x1) * (y3 - y1) - (y2 - y1) * (x3 - x1);
    };
  const double d1 = cross(ax, ay, bx, by, p.x, p.y), d2 = cross(ax, ay, bx, by, q.x, q.y);
  const double d3 = cross(p.x, p.y, q.x, q.y, ax, ay), d4 = cross(p.x, p.y, q.x, q.y, bx, by);
  if (d1 * d2 < 0.0 && d3 * d4 < 0.0) {
    return 0.0;  // 서로 교차
  }
  return std::min({seg_dist(p, ax, ay, bx, by), seg_dist(q, ax, ay, bx, by),
      seg_dist(Vec2{ax, ay}, p.x, p.y, q.x, q.y), seg_dist(Vec2{bx, by}, p.x, p.y, q.x, q.y)});
}
}  // namespace

std::optional<std::vector<BaseMotion::Segment>> DriveServer::object_segments(const Pose2d & here, const Pose2d & g,
  const Vec2 & target, double front, std::string & note) const
{
  const double c = avoid_clearance_m_;
  struct Ob { Vec2 c; double ux, uy, h; };
  // 몸통 정보 (map → odom). 알려진 물체 중심과 12 cm 안의 지도 물체에서 장축·반길이를 가져온다
  std::vector<Body> odom_bodies;
  if (const auto tf = m_.to_odom("map", Pose2d{0.0, 0.0, 0.0})) {
    const double tc = std::cos(tf->yaw), ts = std::sin(tf->yaw);
    for (const auto & b : bodies_map_) {
      odom_bodies.push_back({tf->x + tc * b.x - ts * b.y, tf->y + ts * b.x + tc * b.y, b.yaw + tf->yaw, b.half});
    }
  }
  std::vector<Ob> obs;
  std::optional<std::size_t> own;
  double own_d = avoid_target_radius_m_;
  for (std::size_t i = 0; i < known_items_.size(); ++i) {
    const double d = std::hypot(known_items_[i].x - target.x, known_items_[i].y - target.y);
    if (d < own_d) {
      own_d = d;
      own = i;
    }
  }
  for (std::size_t i = 0; i < known_items_.size(); ++i) {
    if (!own || i != *own) {
      const auto & o = known_items_[i];
      Ob ob{o, 1.0, 0.0, 0.0};
      double bd = 0.12;
      for (const auto & b : odom_bodies) {
        const double d = std::hypot(b.x - o.x, b.y - o.y);
        if (d < bd) {
          bd = d;
          ob = Ob{o, std::cos(b.yaw), std::sin(b.yaw), b.half};
        }
      }
      obs.push_back(ob);
    }
  }
  auto clear = [&](double ax, double ay, double bx, double by) {
      for (const auto & o : obs) {
        if (body_dist(o.c, o.ux, o.uy, o.h, ax, ay, bx, by) < c) {
          return false;
        }
      }
      return true;
    };
  const std::vector<BaseMotion::Segment> straight{BaseMotion::Segment{g, false, front}};
  if (obs.empty() || clear(here.x, here.y, g.x, g.y)) {
    return straight;
  }
  // 직선에 가장 먼저 걸리는 물체 옆으로 (좌·우 두 후보, 거리 c·1.4·c) — 두 선분이 모두 비면 짧은 쪽
  const double dx = g.x - here.x, dy = g.y - here.y;
  const double len = std::max(std::hypot(dx, dy), 1e-6);
  const double nx = -dy / len, ny = dx / len;
  const Ob * first = nullptr;
  double first_t = 2.0;
  for (const auto & o : obs) {
    if (body_dist(o.c, o.ux, o.uy, o.h, here.x, here.y, g.x, g.y) < c) {
      const double t = ((o.c.x - here.x) * dx + (o.c.y - here.y) * dy) / (len * len);
      if (t < first_t) {
        first_t = t;
        first = &o;
      }
    }
  }
  double best = std::numeric_limits<double>::infinity();
  Pose2d wp{};
  for (const double k : {1.0, 1.4}) {
    for (const double side : {1.0, -1.0}) {
      const double off = c * k * 1.05 + first->h * std::abs(first->ux * nx + first->uy * ny);  // 몸통이 옆으로 뻗은 만큼 더
      const double wx = first->c.x + side * nx * off, wy = first->c.y + side * ny * off;
      if (!clear(here.x, here.y, wx, wy) || !clear(wx, wy, g.x, g.y)) {
        continue;
      }
      const double total = std::hypot(wx - here.x, wy - here.y) + std::hypot(g.x - wx, g.y - wy);
      if (total < best) {
        best = total;
        wp = Pose2d{wx, wy, std::atan2(g.y - wy, g.x - wx)};
      }
    }
  }
  if (!std::isfinite(best)) {
    RCLCPP_WARN(m_.get_logger(), "물체 앞 직선에 다른 물체 (%.2f, %.2f) — 비켜 갈 경유점 없음", first->c.x,
      first->c.y);
    note += ", 다른 물체 못 비킴";
    return std::nullopt;
  }
  RCLCPP_INFO(m_.get_logger(), "물체 앞 직선에 다른 물체 (%.2f, %.2f) → 경유점 (%.2f, %.2f) 로 비켜 감", first->c.x, first->c.y,
    wp.x, wp.y);
  char buf[96];
  std::snprintf(buf, sizeof(buf), ", 물체 (%.2f, %.2f) 비켜 경유점 (%.2f, %.2f)", first->c.x, first->c.y, wp.x, wp.y);
  note += buf;
  return std::vector<BaseMotion::Segment>{
    BaseMotion::Segment{wp, false, front}, BaseMotion::Segment{g, false, front}};
}

std::optional<Pose2d> DriveServer::choose_axis_standoff(
  const Pose2d & here, const Vec2 & target, double axis_yaw, double standoff, std::string & note)
{
  const auto & p = m_.params();
  std::optional<Pose2d> best_goal;
  std::optional<std::vector<BaseMotion::Segment>> best_segments;
  double best_cost = std::numeric_limits<double>::infinity();
  double best_offset = std::numeric_limits<double>::infinity();
  std::string best_note;
  for (const double offset : {0.0, -20.0, 20.0, -40.0, 40.0, -60.0, 60.0}) {
    if (std::abs(offset) > best_offset) {
      break;
    }
    for (const double end : {0.0, M_PI}) {
      const double yaw = wrap_angle(axis_yaw + end + offset * kDeg);
      const Pose2d g{
        target.x - standoff * std::cos(yaw),
        target.y - standoff * std::sin(yaw),
        yaw};
      // 반대편 후보까지 직진하면 대상 자체를 밟는다. 대상 중심 주변을 지나가는 후보는 고르지 않는다.
      if (seg_dist(target, here.x, here.y, g.x, g.y) < avoid_target_radius_m_) {
        continue;
      }
      std::string candidate_note;
      auto candidate = object_segments(here, g, target, p.front_half_angle_deg * kDeg, candidate_note);
      if (!candidate) {
        continue;
      }
      double cost = 0.0;
      Pose2d from = here;
      bool crosses_target = false;
      for (const auto & segment : *candidate) {
        if (seg_dist(target, from.x, from.y, segment.goal.x, segment.goal.y) < avoid_target_radius_m_) {
          crosses_target = true;
          break;
        }
        cost += std::hypot(segment.goal.x - from.x, segment.goal.y - from.y);
        from = segment.goal;
      }
      if (crosses_target) {
        continue;
      }
      if (cost < best_cost) {
        best_cost = cost;
        best_offset = std::abs(offset);
        best_goal = g;
        best_segments = std::move(candidate);
        best_note = std::move(candidate_note);
      }
    }
  }
  if (!best_goal || !best_segments) {
    return std::nullopt;
  }
  object_approach_yaw_ = best_goal->yaw;
  segs_ = std::move(*best_segments);
  char buf[120];
  std::snprintf(buf, sizeof(buf), "장축 기준 접근 %.0f° (장축과 %.0f° 차이)", best_goal->yaw / kDeg, best_offset);
  if (best_note.rfind(", ", 0) == 0) {
    best_note.erase(0, 2);
  }
  note = buf + (best_note.empty() ? std::string{} : ", " + best_note);
  return best_goal;
}

std::pair<uint16_t, std::string> DriveServer::check_goal(const Goal & g)
{
  if (g.drive_target > Goal::ARM_LOOK) {
    return {Code::INVALID_GOAL, "모르는 drive_target " + std::to_string(g.drive_target)};
  }
  // R8: VLA 창이 열렸거나, 닫힌 뒤 팔이 멈췄는지 확인하기 전에는 바퀴를 움직이지 않는다
  if (m_.vla().active()) {
    return {Code::INTERLOCK, "VLA 창이 열려 있음 — Drive 거부"};
  }
  if (m_.vla().settle_pending()) {
    return {Code::INTERLOCK, "VLA 창 뒤 팔 멈춤 확인 전 (Recover 가 확인) — Drive 거부"};
  }
  if (m_.arm().busy()) {
    return {Code::INTERLOCK, "팔 작업 결과 대기 중 — Drive 거부"};
  }
  // R9: 든 채 이동인지 mission 과 arm_task_server 가 같게 알아야 한다 (운반 속도·footprint·낙하 감시)
  if (!m_.params().holding_topic.empty()) {
    const auto h = m_.holding();
    if (g.carrying && !(h && *h)) {
      return {Code::INVALID_GOAL, std::string("carrying=true 인데 ") + m_.params().holding_topic +
        (h ? "=false" : " 을 받은 적 없음")};
    }
    if (!g.carrying && h && *h) {
      return {Code::INVALID_GOAL, "carrying=false 인데 " + m_.params().holding_topic + "=true"};
    }
  }
  if (g.drive_target == Goal::ARM_LOOK && g.carrying) {
    return {Code::INVALID_GOAL, "물품을 든 채 팔 둘러보기는 하지 않음"};
  }
  if (g.drive_target == Goal::ARM_LOOK && std::isfinite(look_gripper_)) {
    if ((std::isfinite(look_gripper_min_) && look_gripper_ < look_gripper_min_) ||
      (std::isfinite(look_gripper_max_) && look_gripper_ > look_gripper_max_))
    {
      return {Code::INVALID_GOAL, "arm_look_gripper 가 실물 검증 범위를 벗어남"};
    }
    if (std::isfinite(look_gripper_min_) && std::isfinite(look_gripper_max_) &&
      look_gripper_min_ > look_gripper_max_)
    {
      return {Code::INVALID_GOAL, "arm_look_gripper_min 이 max 보다 큼"};
    }
  }
  return {Code::NONE, ""};
}

void DriveServer::fill_feedback(Feedback & fb)
{
  fb.blocked = blocked_;
}

std::optional<Vec2> DriveServer::target_odom(std::string & why) const
{
  const auto & t = goal_->target;
  const std::string & f = t.header.frame_id;
  const Pose2d p = to_pose2d(t.pose);
  if (f.empty() || f == m_.params().odom_frame) {
    return position(p);
  }
  if (const auto o = m_.to_odom(f, p)) {
    return position(*o);
  }
  why = f + "→" + m_.params().odom_frame + " TF 없음";
  return std::nullopt;
}

void DriveServer::start()
{
  const auto & p = m_.params();
  route_ = Route::ODOM;
  phase_ = Phase::MOVE;
  segs_.clear();
  relocalize_after_ = false;
  blocked_ = false;
  plan_note_.clear();
  backed_off_ = false;
  backoff_resume_ = false;
  carrying_ = goal_->carrying;
  feedback("SET_DRIVE_GOAL");
  const double front = p.front_half_angle_deg * kDeg;
  char note[160];
  const uint8_t kind = goal_->drive_target;
  if (kind == Goal::ARM_LOOK) {
    start_look();
    return;
  }
  if (kind != Goal::BIN && !m_.odom_fresh(1.5)) {
    fail_later(Code::ODOM_LOST, m_.odom_lost());
    return;
  }
  std::string why;
  if (kind == Goal::OBJECT) {
    const auto obj = target_odom(why);
    if (!obj) {
      fail_later(Code::TF_FAIL, why);
      return;
    }
    obj_target_ = *obj;
    object_class_ = goal_->object_class;
    det_hits_.clear();
    retargets_ = 0;
    if (drive_look_q_.size() == 4 && !carrying_ && q_) {  // 먼저 팔을 바닥 보는 자세로 → 도착하면 출발 (step_look)
      object_pending_ = true;
      phase_ = Phase::LOOK;
      send_arm(drive_look_q_, "물체로 가기 전 팔을 바닥 보는 자세로");
      return;
    }
    start_object_move();
    return;
  }
  if (kind == Goal::HEADING) {
    const auto & t = goal_->target;
    const Pose2d here = *m_.pose();
    double yaw = tf2::getYaw(t.pose.orientation);
    if (t.header.frame_id == p.base_frame) {
      yaw = wrap_angle(here.yaw + yaw);  // 지금 방향 기준 상대 회전
    } else if (!t.header.frame_id.empty() && t.header.frame_id != p.odom_frame) {
      const auto o = m_.to_odom(t.header.frame_id, to_pose2d(t.pose));
      if (!o) {
        fail_later(Code::TF_FAIL, t.header.frame_id + "→" + p.odom_frame + " TF 없음");
        return;
      }
      yaw = o->yaw;
    }
    feedback("PLAN_PATH");
    segs_ = {BaseMotion::Segment{Pose2d{here.x, here.y, yaw}, true, 0.0}};
    std::snprintf(note, sizeof(note), "제자리 회전 → %.0f° %s", yaw / kDeg, p.odom_frame.c_str());
    begin_follow_path(note);
    return;
  }
  if (kind == Goal::VIEW) {
    feedback("PLAN_PATH");
    if (goal_->view_max_m > 0.0) {  // 원위치를 바라보는 거리로 (spot_empty)
      const auto obj = target_odom(why);
      if (!obj) {
        fail_later(Code::TF_FAIL, why);
        return;
      }
      const Pose2d here = *m_.pose();
      const Pose2d g = verify_pose(here, *obj, goal_->view_min_m, goal_->view_max_m);
      if (p.use_nav2) {
        route_ = Route::NAV2;
        nav_goal_ = m_.stamped(p.odom_frame, g);
        begin_follow_path("재관측 위치까지 Nav2 경로");
        return;
      }
      const bool rotate_only = distance(position(here), position(g)) < p.go.position_tolerance;
      segs_ = {BaseMotion::Segment{g, rotate_only, front}};
      std::snprintf(note, sizeof(note), "보는 자세 (%.3f, %.3f, %.0f°) %s%s", g.x, g.y, g.yaw / kDeg,
        p.odom_frame.c_str(), rotate_only ? ", 제자리 회전" : "");
      begin_follow_path(note);
      return;
    }
    // 정해진 보는 자세 (bin_verify_pose, map) → 도착 뒤 AMCL 재보정
    const auto & t = goal_->target;
    if (p.use_nav2) {
      route_ = Route::NAV2;
      nav_goal_ = t;
      relocalize_after_ = true;
      begin_follow_path("수거 확인 위치까지 Nav2 경로");
      return;
    }
    const std::string f = t.header.frame_id.empty() ? p.odom_frame : t.header.frame_id;
    const auto g = m_.to_odom(f, to_pose2d(t.pose));
    if (!g) {
      fail_later(Code::TF_FAIL, f + "→" + p.odom_frame + " TF 없음");
      return;
    }
    segs_ = {BaseMotion::Segment{*g, false, front}};
    relocalize_after_ = true;
    std::snprintf(note, sizeof(note), "보는 자세 (%.3f, %.3f, %.0f°) %s → AMCL 재보정", g->x, g->y, g->yaw / kDeg,
      p.odom_frame.c_str());
    begin_follow_path(note);
    return;
  }
  // BIN
  const auto & t = goal_->target;
  const std::string bin_frame = t.header.frame_id.empty() ? p.odom_frame : t.header.frame_id;
  feedback("PLAN_PATH");
  if (!goal_->final_pose.header.frame_id.empty()) {
    // nav2_approach: Nav2 로 수거함 앞 (이웃 수거함 옆이면 footprint 가 걸리므로 옆으로 떨어진 곳), 마지막은 odom 직선
    if (!m_.nav().ready()) {
      fail_later(Code::NAV_FAILED, "bin_path_method=nav2_approach 인데 " + p.nav2_action + " 서버 없음");
      return;
    }
    route_ = Route::NAV2_APPROACH;
    nav_goal_ = t;
    final_frame_ = goal_->final_pose.header.frame_id;
    final_ = to_pose2d(goal_->final_pose.pose);
    begin_follow_path("Nav2 로 수거함 앞 (" + bin_frame + ") → AMCL 재보정 → odom 직선");
    return;
  }
  if (p.use_nav2) {
    route_ = Route::NAV2;
    nav_goal_ = t;
    begin_follow_path("Nav2 로 수거함 (" + bin_frame + ")");
    return;
  }
  if (!m_.odom_fresh(1.5)) {
    fail_later(Code::ODOM_LOST, m_.odom_lost());
    return;
  }
  const auto g = m_.to_odom(bin_frame, to_pose2d(t.pose));
  if (!g) {
    fail_later(Code::TF_FAIL, "bin_frame 변환 실패: " + bin_frame + "→" + p.odom_frame + " TF 없음");
    return;
  }
  segs_ = {BaseMotion::Segment{*g, false, front}};
  begin_follow_path("수거함까지 odom 직선");
}

void DriveServer::start_object_move()
{
  const auto & p = m_.params();
  object_pending_ = false;
  phase_ = Phase::MOVE;
  const Pose2d here = *m_.pose();
  Pose2d g;
  std::string axis_note;
  std::optional<double> axis_yaw;  // 장축으로 고른 접근 방향 (아래 벽 검사가 이 방향을 우선한다)
  if (goal_->object_axis_length_m > 0.0) {
    const auto axis_goal = choose_axis_standoff(
      here, *obj_target_, goal_->object_axis_yaw_rad, goal_->standoff_m, axis_note);
    if (!axis_goal) {
      // 12-11: 장축 후보가 다 막혀도 사이클을 버리지 않는다 (18:47 can: BLOCKED → 재탐색 144 s 손실). 장축 없이 벽·라이다로 접근 방향을 고른다
      RCLCPP_WARN(m_.get_logger(), "장축 기준 접근 후보에 통과 가능한 경로 없음 → 장축 없이 일반 접근으로 (장축 %.0f cm %.0f°)",
        goal_->object_axis_length_m * 100.0, goal_->object_axis_yaw_rad / kDeg);
      object_approach_yaw_.reset();
      g = standoff_pose(here, *obj_target_, goal_->standoff_m);
    } else {
      g = *axis_goal;
      axis_yaw = axis_goal->yaw;
    }
  } else {
    object_approach_yaw_.reset();
    g = standoff_pose(here, *obj_target_, goal_->standoff_m);
  }
  // 접근 방향을 지도 벽 + 지금 라이다 점으로 고른다 (approach_choose.hpp)
  {
    static const std::vector<recycle_control::Pt> map_walls =
      recycle_control::load_map_walls(m_.declare_parameter<std::string>("approach_map", ""));
    std::vector<recycle_control::Pt> walls;
    if (const auto t = m_.to_odom("map", Pose2d{0.0, 0.0, 0.0})) {
      const double c = std::cos(t->yaw), sn = std::sin(t->yaw);
      for (const auto & w : map_walls) {
        walls.push_back({t->x + c * w.x - sn * w.y, t->y + sn * w.x + c * w.y});
      }
    }
    if (m_.scan_fresh()) {
      const auto & sc = m_.scan();
      for (std::size_t k = 0; k < sc->ranges.size(); ++k) {
        const double r = sc->ranges[k];
        if (!std::isfinite(r) || r < 0.12 || r > 2.0) {continue;}
        const double a = here.yaw + sc->angle_min + k * sc->angle_increment + p.scan_yaw_offset_rad;
        walls.push_back({here.x - 0.024 * std::cos(here.yaw) + r * std::cos(a),
            here.y - 0.024 * std::sin(here.yaw) + r * std::sin(a)});
      }
    }
    const auto a = recycle_control::choose_approach(
      walls, {here.x, here.y}, {obj_target_->x, obj_target_->y}, goal_->standoff_m, 0.26, axis_yaw);
    if (!a) {
      fail_later(Code::BLOCKED, "물체 둘레 어느 방향도 벽에 걸림 (지도·라이다)");
      return;
    }
    g = Pose2d{a->x, a->y, a->yaw};
    RCLCPP_INFO(m_.get_logger(), "접근 방향 %d° 돌려서 선택 (벽 점 지도 %zu 포함 %zu)", a->turned_deg,
      map_walls.size(), walls.size());
  }
  char note[160];
  std::snprintf(note, sizeof(note), "물체 앞 standoff (%.3f, %.3f, %.0f°) %s, odom 직선%s%s", g.x, g.y,
    g.yaw / kDeg, p.odom_frame.c_str(), axis_note.empty() ? "" : " · ", axis_note.c_str());
  std::string n = note;
  // 물체 앞까지도 Nav2 가 장애물을 피해 경로를 만든다 (직선 주행은 옆 벽·물건이 있으면 '전방 장애물'로 멈춤).
  // 도착 뒤 재관측·정렬이 위치를 다시 잡으므로 Nav2 도착 오차는 괜찮다. Nav2 가 없으면 아래 odom 직선
  if (p.use_nav2) {
    route_ = Route::NAV2;
    nav_goal_ = geometry_msgs::msg::PoseStamped();
    nav_goal_.header.frame_id = p.odom_frame;
    nav_goal_.pose.position.x = g.x;
    nav_goal_.pose.position.y = g.y;
    nav_goal_.pose.orientation.z = std::sin(g.yaw / 2.0);
    nav_goal_.pose.orientation.w = std::cos(g.yaw / 2.0);
    std::snprintf(note, sizeof(note), "물체 앞 standoff (%.3f, %.3f, %.0f°) %s, Nav2 경로", g.x, g.y,
      g.yaw / kDeg, p.odom_frame.c_str());
    begin_follow_path(note);
    return;
  }
  if (!object_approach_yaw_) {
    const auto segments = object_segments(here, g, *obj_target_, p.front_half_angle_deg * kDeg, n);
    if (!segments) {
      fail_later(Code::BLOCKED, n);
      return;
    }
    segs_ = *segments;
  }
  begin_follow_path(n);
}

// 이동 중 탐지로 물체 위치 고치기: 대상 근처 최근 두 탐지가 서로 맞으면 그 평균으로 standoff 를 다시 잡는다
bool DriveServer::retarget()
{
  if (!obj_target_ || det_hits_.size() < 2 || route_ != Route::ODOM || phase_ != Phase::MOVE) {
    return false;
  }
  const auto a = det_hits_[det_hits_.size() - 2];
  const auto b = det_hits_.back();
  det_hits_.clear();
  if ((b.first - a.first).seconds() > 8.0 || std::hypot(a.second.x - b.second.x, a.second.y - b.second.y) >
    retarget_agree_m_)
  {
    return false;
  }
  const Vec2 v{(a.second.x + b.second.x) / 2.0, (a.second.y + b.second.y) / 2.0};
  const double shift = std::hypot(v.x - obj_target_->x, v.y - obj_target_->y);
  const Pose2d here = *m_.pose();
  if (shift < retarget_min_shift_m_ || std::hypot(v.x - here.x, v.y - here.y) < goal_->standoff_m + 0.10) {
    return false;  // 거의 그대로이거나 이미 코앞 (마지막 맞춤은 집기가 한다)
  }
  const auto & p = m_.params();
  RCLCPP_INFO(m_.get_logger(), "이동 중 탐지로 물체 위치 고침: (%.2f, %.2f) → (%.2f, %.2f), %.0f cm", obj_target_->x,
    obj_target_->y, v.x, v.y, shift * 100.0);
  obj_target_ = v;
  ++retargets_;
  const double yaw = object_approach_yaw_.value_or(std::atan2(v.y - here.y, v.x - here.x));
  const Pose2d g{
    v.x - goal_->standoff_m * std::cos(yaw),
    v.y - goal_->standoff_m * std::sin(yaw),
    yaw};
  char buf[96];
  std::snprintf(buf, sizeof(buf), "이동 중 고침 %d 회 → 물체 (%.2f, %.2f)", retargets_, v.x, v.y);
  std::string note = buf;
  const auto segments = object_segments(here, g, v, p.front_half_angle_deg * kDeg, note);
  if (!segments) {
    finish(false, Code::BLOCKED, note);
    return true;
  }
  Pose2d from = here;
  for (const auto & segment : *segments) {
    if (seg_dist(v, from.x, from.y, segment.goal.x, segment.goal.y) < avoid_target_radius_m_) {
      finish(false, Code::BLOCKED, note + ", 보정 경로가 목표 물체를 가로지름");
      return true;
    }
    from = segment.goal;
  }
  segs_ = *segments;
  begin_follow_path(note);
  return false;
}

// PATH_CHECK 는 지금 통과 단계: Nav2 경로의 장애물·통과 가능 여부는 Nav2 (planner·costmap) 가 보고,
// odom 직선은 따로 미리 검사하지 않고 FOLLOW_PATH 중 전방 scan 섹터로 막힘을 본다 (BaseMotion::tick).
void DriveServer::begin_follow_path(const std::string & note)
{
  plan_note_ = note;
  feedback("PATH_CHECK", note);
  feedback("FOLLOW_PATH", note);
  if (route_ == Route::ODOM) {
    m_.motion().start(segs_, carrying_);
    return;
  }
  const auto & p = m_.params();
  if (!m_.nav().ready()) {
    fail_later(Code::NAV_FAILED, "Nav2 서버 없음 — 경로 확인 없이 주행할 수 없음");
    return;
  }
  if (nav_goal_.header.frame_id.empty()) {
    nav_goal_.header.frame_id = p.odom_frame;
  }
  if (nav_goal_.header.frame_id != p.map_frame) {
    try {
      const auto tf = m_.tf().lookupTransform(p.map_frame, nav_goal_.header.frame_id, tf2::TimePointZero);
      geometry_msgs::msg::PoseStamped mapped;
      tf2::doTransform(nav_goal_, mapped, tf);
      nav_goal_ = mapped;
    } catch (const tf2::TransformException & e) {
      fail_later(Code::TF_FAIL, std::string("Nav2 목표의 map 변환 실패: ") + e.what());
      return;
    }
  }
  nav_goal_.header.stamp = m_.now();
  gp_active_ = false;
  blk_on_ = false;
  replans_ = 0;
  approach_gp_ = route_ == Route::NAV2_APPROACH;
  if ((route_ == Route::NAV2 || route_ == Route::NAV2_APPROACH) && use_global_path_ && m_.nav().path_ready()) {
    m_.nav().request_path(nav_goal_);
    path_pending_ = true;
    path_since_ = m_.now();
    return;
  }
  m_.nav().send(nav_goal_);
}

// 전역 경로(Nav2 planner)만 받아 0.3 m 웨이포인트로 줄여 odom 추종기에 넘긴다 (MPPI 안 씀). 실패하면 기존 Nav2 주행으로
void DriveServer::tick_path()
{
  const auto r = m_.nav().take_path();
  if (!r) {
    if ((m_.now() - path_since_).seconds() > 5.0) {
      path_pending_ = false;
      gp_active_ = false;
      RCLCPP_WARN(m_.get_logger(), "전역 경로가 5 s 안에 안 옴 → Nav2 주행으로");
      m_.nav().send(nav_goal_);
    }
    return;
  }
  path_pending_ = false;
  const auto goal = m_.to_odom(nav_goal_.header.frame_id, to_pose2d(nav_goal_.pose));
  if (!r->first || r->second.poses.size() < 2 || !goal) {
    RCLCPP_WARN(m_.get_logger(), "전역 경로 실패 (%zu 점) → Nav2 주행으로", r->second.poses.size());
    gp_active_ = false;
    m_.nav().send(nav_goal_);
    return;
  }
  const double front = m_.params().front_half_angle_deg * kDeg;
  std::vector<BaseMotion::Segment> segs;
  double acc = 0.0, last_heading = 0.0;
  bool first = true;
  std::optional<Pose2d> prev;
  for (const auto & ps : r->second.poses) {
    const auto o = m_.to_odom(r->second.header.frame_id, to_pose2d(ps.pose));
    if (!o) {
      continue;
    }
    if (!prev) {
      prev = *o;
      continue;
    }
    const double seg = std::hypot(o->x - prev->x, o->y - prev->y);
    if (seg < 1e-6) {
      continue;
    }
    const double heading = std::atan2(o->y - prev->y, o->x - prev->x);
    const bool turn = !first && std::abs(wrap_angle(heading - last_heading)) > 25.0 * kDeg;
    acc += seg;
    if ((acc >= 0.30 || turn) && std::hypot(goal->x - o->x, goal->y - o->y) > 0.15) {
      BaseMotion::Segment s{Pose2d{o->x, o->y, heading}, false, front};
      s.pass = true;
      segs.push_back(s);
      acc = 0.0;
    }
    last_heading = heading;
    first = false;
    prev = *o;
  }
  segs.push_back(BaseMotion::Segment{*goal, false, front});
  route_ = Route::ODOM;
  segs_ = segs;
  gp_active_ = true;
  RCLCPP_INFO(m_.get_logger(), "전역 경로 %zu 점 → 웨이포인트 %zu 개 추종 (재계획 %d 회째, 로컬 컨트롤러 안 씀)", r->second.poses.size(), segs_.size(), replans_);
  feedback("FOLLOW_PATH", "전역 경로 웨이포인트 " + std::to_string(segs_.size()) + " 개");
  m_.motion().start(segs_, carrying_);
}

// 팔 둘러보기: 4 관절 목표를 한 점 궤적으로 보낸다 (Safety Gate 가 검사·전달). 바퀴는 움직이지 않는다
void DriveServer::start_look()
{
  phase_ = Phase::LOOK;
  look_restore_pending_ = false;
  if (!q_) {
    fail_later(Code::INVALID_GOAL, "/joint_states 에 팔 관절이 안 옴 — 팔 둘러보기 못 함");
    return;
  }
  if (look_q234_.size() != 3 || (!look_q234_variants_.empty() && look_q234_variants_.size() % 3 != 0)) {
    fail_later(Code::INVALID_GOAL, "arm_look_q234 는 3 개여야 함");
    return;
  }
  char note[160];
  if (goal_->look_restore) {
    if (!look_home_) {
      feedback("ARRIVE_CHECK");
      finish(true, Code::NONE, "팔 둘러보기 안 했음 — 되돌릴 것 없음");
      return;
    }
    // 12-11: 둘러보기 전 자세가 아니라 주행 정면 자세 (drive_look_q) 로 돌린다. 시작 때 팔이 틀어져 있으면
    // (joint1 -135°) 그 자세로 돌아가 틀어진 채 주행했다. 들고 있을 때는 들기 전 자세 그대로
    look_target_ = (drive_look_q_.size() == 4 && !carrying_) ? drive_look_q_ : *look_home_;
    look_restore_pending_ = true;
    std::snprintf(note, sizeof(note), "팔 주행 자세로 (joint1 %.0f°)", look_target_[0] / kDeg);
  } else {
    if (!look_home_) {
      look_home_ = *q_;
    }
    const double j1 = tf2::getYaw(goal_->target.pose.orientation);
    if (goal_->look_keep_pose) {  // 근처 다시 보기: joint2~4 는 지금 자세 그대로 (가까운 바닥을 보는 자세)
      look_target_ = {j1, (*q_)[1], (*q_)[2], (*q_)[3]};
    } else {
      const std::size_t pose_count = look_q234_variants_.size() / 3;
      const std::size_t pose = pose_count == 0 ? 0 : std::min<std::size_t>(goal_->look_pose_index, pose_count - 1);
      const std::vector<double> q234 = pose_count == 0 ? look_q234_ :
        std::vector<double>{look_q234_variants_[pose * 3], look_q234_variants_[pose * 3 + 1],
          look_q234_variants_[pose * 3 + 2]};
      look_target_ = {j1, q234[0], q234[1], q234[2]};
    }
    std::snprintf(note, sizeof(note), "팔 둘러보기 joint1 → %.0f°%s", j1 / kDeg, goal_->look_keep_pose ? " (자세 유지)" : "");
  }
  send_arm(look_target_, note);
}

// 팔 4 관절 목표를 한 점 궤적으로 (Safety Gate 경유) + 그리퍼 arm_look_gripper. 도착은 step_look 이 본다
void DriveServer::send_arm(const std::vector<double> & q, const std::string & note)
{
  look_target_ = q;
  double gap = 0.0;
  for (std::size_t i = 0; i < look_target_.size(); ++i) {
    gap = std::max(gap, std::fabs(look_target_[i] - (*q_)[i]));
  }
  look_dur_ = std::max(look_min_s_, gap / look_speed_);
  trajectory_msgs::msg::JointTrajectory msg;
  msg.joint_names = kArmJoints;
  trajectory_msgs::msg::JointTrajectoryPoint pt;
  // 12-09: 점 2개로 보낸다. 점 1개짜리 작은 이동은 Safety Gate 스트림 모드 (ACT 용, stream.enabled) 에서 연속 걸음 으로 분류돼
  // 0.5 s 안에 다음 명령이 없으면 취소된다 (팔 둘러보기 6 s 안에 도착 못 함). 가운데 점을 넣으면 일반 토픽 궤적
  trajectory_msgs::msg::JointTrajectoryPoint mid;
  for (std::size_t i = 0; i < look_target_.size(); ++i) {
    mid.positions.push_back(0.5 * ((*q_)[i] + look_target_[i]));
  }
  mid.time_from_start = rclcpp::Duration::from_seconds(0.5 * look_dur_);
  pt.positions = look_target_;
  pt.time_from_start = rclcpp::Duration::from_seconds(look_dur_);
  msg.points = {mid, pt};
  feedback("PLAN_PATH", note);
  plan_note_ = note;
  feedback("FOLLOW_PATH", note);
  look_t0_ = m_.now();
  look_pub_->publish(msg);
  if (std::isfinite(look_gripper_)) {
    trajectory_msgs::msg::JointTrajectory g;
    g.joint_names = {"gripper_left_joint"};
    trajectory_msgs::msg::JointTrajectoryPoint gp;
    gp.positions = {look_gripper_};
    gp.time_from_start = rclcpp::Duration::from_seconds(1.0);
    trajectory_msgs::msg::JointTrajectoryPoint gm = gp;  // 같은 이유로 점 2개
    gm.time_from_start = rclcpp::Duration::from_seconds(0.5);
    g.points = {gm, gp};
    look_grip_pub_->publish(g);
  }
}

void DriveServer::step_look()
{
  double err = 0.0;
  for (std::size_t i = 0; i < look_target_.size(); ++i) {
    err = std::max(err, std::fabs(look_target_[i] - (*q_)[i]));
  }
  const double elapsed = (m_.now() - look_t0_).seconds();
  if (err < kLookTolerance && elapsed >= look_dur_) {
    if (look_restore_pending_) {
      look_home_.reset();
      look_restore_pending_ = false;
    }
    if (object_pending_) {
      start_object_move();
      return;
    }
    arrive("");
    return;
  }
  if (elapsed > look_dur_ + 5.0) {
    char buf[160];
    std::snprintf(buf, sizeof(buf), "팔 둘러보기 %.0f s 안에 도착 못 함 (남은 오차 %.1f°, Safety Gate 거부일 수 있음)",
      look_dur_ + 5.0, err / kDeg);
    finish(false, Code::TIMEOUT, buf);
  }
}

void DriveServer::step()
{
  if (phase_ == Phase::LOOK) {
    step_look();
    return;
  }
  if (check_drop()) {  // 운반 중 낙하 (PATH_MONITOR — FOLLOW_PATH 중 상시 감시)
    return;
  }
  const auto & p = m_.params();
  const bool by_nav = route_ != Route::ODOM && phase_ == Phase::MOVE;
  if (by_nav && path_pending_) {
    tick_path();
    return;
  }
  if (by_nav) {
    if (const auto res = m_.nav().take_result()) {
      const auto [ok, msg] = *res;
      if (!ok) {
        finish(false, Code::NAV_FAILED, route_ == Route::NAV2_APPROACH ? "수거함 앞 Nav2 실패: " + msg : msg);
        return;
      }
      if (route_ == Route::NAV2) {
        if (relocalize_after_) {
          phase_ = Phase::RELOCALIZE;
          feedback("RELOCALIZE");
          m_.nav().start_relocalize();
          return;
        }
        arrive(msg);
        return;
      }
      phase_ = Phase::RELOCALIZE;  // 수거함 위치(bin_frame)로 odom 직선 목표를 만들기 전에 위치를 다시 맞춘다
      feedback("RELOCALIZE");
      m_.nav().start_relocalize();
      return;
    }
    if (m_.nav().active() && m_.nav().elapsed() > p.nav2_timeout_s) {
      m_.nav().cancel();
      finish(false, Code::TIMEOUT, "Nav2 시간 초과");
    }
    return;
  }
  if (phase_ == Phase::RELOCALIZE) {
    if (!m_.nav().tick_relocalize()) {
      return;
    }
    if (relocalize_after_) {  // VIEW 자세 모드: 재보정까지 끝
      arrive("");
      return;
    }
    const auto g = m_.to_odom(final_frame_, final_);
    if (!g) {
      finish(false, Code::TF_FAIL, final_frame_ + "→" + p.odom_frame + " TF 없음");
      return;
    }
    m_.motion().start({BaseMotion::Segment{*g, false, p.final_front_half_angle_deg * kDeg}}, carrying_);
    phase_ = Phase::FINAL;
    feedback("FOLLOW_PATH");
    return;
  }
  if (retarget()) {
    return;
  }
  // 동적 장애물: 전방이 1.5 s 넘게 막히면 목표는 그대로 두고 전역 경로를 새로 구해 다시 간다 (최대 8 회)
  if (gp_active_ && phase_ == Phase::MOVE) {
    if (!m_.motion().blocked()) {
      blk_on_ = false;
    } else if (!blk_on_) {
      blk_on_ = true;
      blk_since_ = m_.now();
    } else if ((m_.now() - blk_since_).seconds() > 1.5 && replans_ < 8) {
      ++replans_;
      blk_on_ = false;
      m_.motion().clear();
      route_ = approach_gp_ ? Route::NAV2_APPROACH : Route::NAV2;
      m_.nav().request_path(nav_goal_);
      path_pending_ = true;
      path_since_ = m_.now();
      feedback("PATH_CHECK", "전방 장애물 → 전역 경로 다시 계획 " + std::to_string(replans_) + " 회");
      return;
    }
  }
  // 멈춤 (12-11): 막힌 것도 아닌데 5 s 동안 5 cm 도 못 움직이면 (코스트맵에 갇힘 등) 전역 경로를 다시 구한다
  if (gp_active_ && phase_ == Phase::MOVE && m_.pose() && !m_.motion().blocked()) {
    const auto & cp = *m_.pose();
    if (!st_on_ || std::hypot(cp.x - st_x_, cp.y - st_y_) > 0.05) {
      st_on_ = true;
      st_x_ = cp.x;
      st_y_ = cp.y;
      st_t_ = m_.now();
    } else if ((m_.now() - st_t_).seconds() > 5.0 && replans_ < 8) {
      ++replans_;
      st_on_ = false;
      m_.motion().clear();
      route_ = approach_gp_ ? Route::NAV2_APPROACH : Route::NAV2;
      m_.nav().request_path(nav_goal_);
      path_pending_ = true;
      path_since_ = m_.now();
      feedback("PATH_CHECK", "5 s 동안 못 움직임 → 전역 경로 다시 계획 " + std::to_string(replans_) + " 회");
      return;
    }
  }
  std::string why;
  uint16_t code = Code::NONE;
  const auto r = m_.motion().tick(why, code);  // 전방 장애물이면 FOLLOW_PATH 안에서 멈춰 기다린다 (PATH_MONITOR)
  if (m_.motion().blocked() != blocked_) {
    blocked_ = m_.motion().blocked();
    feedback(step_, blocked_ ? "전방 장애물 — 정지 후 대기" : plan_note_);
  }
  switch (r) {
    case BaseMotion::Result::DONE:
      if (backoff_resume_) {  // 후진 끝 → 같은 목표로 경로 다시
        backoff_resume_ = false;
        begin_follow_path(plan_note_);
        return;
      }
      if (approach_gp_ && gp_active_ && phase_ == Phase::MOVE) {  // 수거함 앞 도착 → 재보정 → odom 직선
        approach_gp_ = false;
        phase_ = Phase::RELOCALIZE;
        feedback("RELOCALIZE");
        m_.nav().start_relocalize();
        return;
      }
      if (relocalize_after_ && phase_ == Phase::MOVE) {
        phase_ = Phase::RELOCALIZE;
        feedback("RELOCALIZE");
        m_.nav().start_relocalize();
        return;
      }
      arrive("");
      break;
    case BaseMotion::Result::FAILED:
      if (phase_ == Phase::FINAL && (code == Code::BLOCKED || code == Code::STALLED)) {
        arrive("수거함 앞에서 멈춤 (" + why + ") — 이 자리에서 팔 도달 검사");
        break;
      }
      if (phase_ == Phase::MOVE && !backed_off_ && why.rfind("회전 공간 없음", 0) == 0 && m_.pose()) {
        backed_off_ = true;
        backoff_resume_ = true;
        const Pose2d h = *m_.pose();
        BaseMotion::Segment seg{Pose2d{h.x - 0.15 * std::cos(h.yaw), h.y - 0.15 * std::sin(h.yaw), h.yaw}, false,
          m_.params().front_half_angle_deg * kDeg};
        seg.reverse = true;
        gp_active_ = false;  // 후진 중엔 재계획·멈춤 검사 안 함
        RCLCPP_WARN(m_.get_logger(), "%s → 0.15 m 곧게 후진한 뒤 같은 목표로 다시", why.c_str());
        feedback("FOLLOW_PATH", why + " → 0.15 m 후진 뒤 다시");
        m_.motion().start({seg}, carrying_);
        break;
      }
      finish(false, code, why);
      break;
    default: break;
  }
}

// 도착 판정: odom 구간 완료 또는 Nav2 SUCCEEDED (Drive 의 마지막 Action). reason = 경로 설명 + 도착 메모
void DriveServer::arrive(const std::string & note)
{
  feedback("ARRIVE_CHECK");
  finish(true, Code::NONE, note.empty() ? plan_note_ : plan_note_ + " / " + note);
}

void DriveServer::on_finish(bool)
{
  obj_target_.reset();
  object_class_.clear();
  object_approach_yaw_.reset();
  object_pending_ = false;
  det_hits_.clear();
  m_.nav().cancel();  // 남은 Nav2 goal (낙하·취소·실패) — 이미 끝났으면 아무것도 안 함
  if (m_.pose()) {
    result_->final_pose_reached = m_.stamped(m_.params().odom_frame, *m_.pose());
  }
  result_->route = route_ == Route::ODOM ? "ODOM" : route_ == Route::NAV2 ? "NAV2" : "NAV2_APPROACH";
}

// 운반 중 떨어뜨림: carrying goal 인데 holding 이 false 가 되면 → Drive 실패 (DROPPED) → mission Fail → Retry
// (사유에 "떨어뜨림" → mission 이 빈손으로). 손끝 위치(map)는 사유에만 남긴다.
bool DriveServer::check_drop()
{
  const auto h = m_.holding();
  if (!m_.params().drop_recover || !carrying_ || !h || *h) {
    return false;
  }
  char buf[160];
  if (const auto at = m_.carry().drop_point()) {
    std::snprintf(buf, sizeof(buf), "운반 중 떨어뜨림 (그리퍼 빈손 감지, 손끝 map (%.2f, %.2f))", at->x, at->y);
  } else {
    std::snprintf(buf, sizeof(buf), "운반 중 떨어뜨림 (그리퍼 빈손 감지)");
  }
  m_.nav().cancel();
  finish(false, Code::DROPPED, buf);
  return true;
}

}  // namespace recycle_mission

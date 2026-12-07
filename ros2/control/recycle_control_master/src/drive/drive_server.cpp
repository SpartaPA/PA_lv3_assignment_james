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
  // Safety Gate arm.max_velocity(0.6) 와 같으면 관절값 차이로 경계에서 거부된다 (12-05 실물: 0.600 > 0.600) → 여유를 둔다
  look_speed_ = m_.declare_parameter("arm_look_speed", look_speed_);
  look_pub_ = m_.create_publisher<trajectory_msgs::msg::JointTrajectory>("/arm_controller/joint_trajectory", 10);
  // 둘러보기 때 그리퍼를 연다 (12-07 papimon: 닫힌 손가락이 손목 카메라 아래쪽을 가려 바로 앞 물체가 안 보임).
  // 값은 로봇마다 (열림 방향·한계가 다름). 비우면(NaN) 그리퍼는 그대로
  look_gripper_ = m_.declare_parameter("arm_look_gripper", look_gripper_);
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
      for (const auto & o : a.objects) {
        const Vec2 v{o.position.x, o.position.y};
        if (std::hypot(v.x - obj_target_->x, v.y - obj_target_->y) <= retarget_radius_m_) {
          det_hits_.emplace_back(m_.now(), v);
        }
      }
      while (det_hits_.size() > 6) {
        det_hits_.pop_front();
      }
    });
  avoid_target_radius_m_ = m_.declare_parameter("avoid_target_radius_m", avoid_target_radius_m_);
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
}  // namespace

std::vector<BaseMotion::Segment> DriveServer::object_segments(const Pose2d & here, const Pose2d & g,
  const Vec2 & target, double front, std::string & note) const
{
  const double c = avoid_clearance_m_;
  std::vector<Vec2> obs;
  for (const auto & o : known_items_) {
    if (std::hypot(o.x - target.x, o.y - target.y) > avoid_target_radius_m_) {
      obs.push_back(o);
    }
  }
  auto clear = [&](double ax, double ay, double bx, double by) {
      for (const auto & o : obs) {
        if (seg_dist(o, ax, ay, bx, by) < c) {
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
  const Vec2 * first = nullptr;
  double first_t = 2.0;
  for (const auto & o : obs) {
    if (seg_dist(o, here.x, here.y, g.x, g.y) < c) {
      const double t = ((o.x - here.x) * dx + (o.y - here.y) * dy) / (len * len);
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
      const double wx = first->x + side * nx * c * k * 1.05, wy = first->y + side * ny * c * k * 1.05;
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
    RCLCPP_WARN(m_.get_logger(), "물체 앞 직선에 다른 물체 (%.2f, %.2f) — 비켜 갈 경유점 없음, 직선 그대로", first->x,
      first->y);
    note += ", 다른 물체 못 비킴";
    return straight;
  }
  RCLCPP_INFO(m_.get_logger(), "물체 앞 직선에 다른 물체 (%.2f, %.2f) → 경유점 (%.2f, %.2f) 로 비켜 감", first->x, first->y,
    wp.x, wp.y);
  char buf[96];
  std::snprintf(buf, sizeof(buf), ", 물체 (%.2f, %.2f) 비켜 경유점 (%.2f, %.2f)", first->x, first->y, wp.x, wp.y);
  note += buf;
  return {BaseMotion::Segment{wp, false, front}, BaseMotion::Segment{g, false, front}};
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
  carrying_ = goal_->carrying;
  feedback("SET_DRIVE_GOAL");
  const double front = p.front_half_angle_deg * kDeg;
  char note[160];
  const uint8_t kind = goal_->drive_target;
  if (kind == Goal::ARM_LOOK) {
    start_look();
    return;
  }
  if (kind != Goal::BIN && !m_.odom_fresh()) {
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
      const bool rotate_only = distance(position(here), position(g)) < p.go.position_tolerance;
      segs_ = {BaseMotion::Segment{g, rotate_only, front}};
      std::snprintf(note, sizeof(note), "보는 자세 (%.3f, %.3f, %.0f°) %s%s", g.x, g.y, g.yaw / kDeg,
        p.odom_frame.c_str(), rotate_only ? ", 제자리 회전" : "");
      begin_follow_path(note);
      return;
    }
    // 정해진 보는 자세 (bin_verify_pose, map) → 도착 뒤 AMCL 재보정
    const auto & t = goal_->target;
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
  if (p.use_nav2 && m_.nav().ready()) {
    route_ = Route::NAV2;
    nav_goal_ = t;
    begin_follow_path("Nav2 로 수거함 (" + bin_frame + ")");
    return;
  }
  if (p.use_nav2) {
    RCLCPP_WARN(m_.get_logger(), "use_nav2=true 이지만 %s 서버 없음 — odom 직선 이동", p.nav2_action.c_str());
  }
  if (!m_.odom_fresh()) {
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
  const Pose2d g = standoff_pose(*m_.pose(), *obj_target_, goal_->standoff_m);
  char note[160];
  std::snprintf(note, sizeof(note), "물체 앞 standoff (%.3f, %.3f, %.0f°) %s, odom 직선", g.x, g.y, g.yaw / kDeg,
    p.odom_frame.c_str());
  std::string n = note;
  segs_ = object_segments(*m_.pose(), g, *obj_target_, p.front_half_angle_deg * kDeg, n);
  begin_follow_path(n);
}

// 이동 중 탐지로 물체 위치 고치기: 대상 근처 최근 두 탐지가 서로 맞으면 그 평균으로 standoff 를 다시 잡는다
void DriveServer::retarget()
{
  if (!obj_target_ || det_hits_.size() < 2 || route_ != Route::ODOM || phase_ != Phase::MOVE) {
    return;
  }
  const auto & a = det_hits_[det_hits_.size() - 2];
  const auto & b = det_hits_.back();
  det_hits_.clear();
  if ((b.first - a.first).seconds() > 8.0 || std::hypot(a.second.x - b.second.x, a.second.y - b.second.y) >
    retarget_agree_m_)
  {
    return;
  }
  const Vec2 v{(a.second.x + b.second.x) / 2.0, (a.second.y + b.second.y) / 2.0};
  const double shift = std::hypot(v.x - obj_target_->x, v.y - obj_target_->y);
  const Pose2d here = *m_.pose();
  if (shift < retarget_min_shift_m_ || std::hypot(v.x - here.x, v.y - here.y) < goal_->standoff_m + 0.10) {
    return;  // 거의 그대로이거나 이미 코앞 (마지막 맞춤은 집기가 한다)
  }
  const auto & p = m_.params();
  RCLCPP_INFO(m_.get_logger(), "이동 중 탐지로 물체 위치 고침: (%.2f, %.2f) → (%.2f, %.2f), %.0f cm", obj_target_->x,
    obj_target_->y, v.x, v.y, shift * 100.0);
  obj_target_ = v;
  ++retargets_;
  const Pose2d g = standoff_pose(here, v, goal_->standoff_m);
  segs_ = {BaseMotion::Segment{g, false, p.front_half_angle_deg * kDeg}};
  char buf[96];
  std::snprintf(buf, sizeof(buf), ", 이동 중 고침 %d 회 → 물체 (%.2f, %.2f)", retargets_, v.x, v.y);
  plan_note_ += buf;
  m_.motion().start(segs_, carrying_);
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
  nav_goal_.header.stamp = m_.now();
  m_.nav().send(nav_goal_);
}

// 팔 둘러보기: 4 관절 목표를 한 점 궤적으로 보낸다 (Safety Gate 가 검사·전달). 바퀴는 움직이지 않는다
void DriveServer::start_look()
{
  phase_ = Phase::LOOK;
  if (!q_) {
    fail_later(Code::INVALID_GOAL, "/joint_states 에 팔 관절이 안 옴 — 팔 둘러보기 못 함");
    return;
  }
  if (look_q234_.size() != 3) {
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
    look_target_ = *look_home_;
    look_home_.reset();
    std::snprintf(note, sizeof(note), "팔 원래 자세로 (joint1 %.0f°)", look_target_[0] / kDeg);
  } else {
    if (!look_home_) {
      look_home_ = *q_;
    }
    const double j1 = tf2::getYaw(goal_->target.pose.orientation);
    if (goal_->look_keep_pose) {  // 근처 다시 보기: joint2~4 는 지금 자세 그대로 (가까운 바닥을 보는 자세)
      look_target_ = {j1, (*q_)[1], (*q_)[2], (*q_)[3]};
    } else {
      look_target_ = {j1, look_q234_[0], look_q234_[1], look_q234_[2]};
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
  look_dur_ = std::max(1.5, gap / look_speed_);
  trajectory_msgs::msg::JointTrajectory msg;
  msg.joint_names = kArmJoints;
  trajectory_msgs::msg::JointTrajectoryPoint pt;
  pt.positions = look_target_;
  pt.time_from_start = rclcpp::Duration::from_seconds(look_dur_);
  msg.points = {pt};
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
    g.points = {gp};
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
  if (by_nav) {
    if (const auto res = m_.nav().take_result()) {
      const auto [ok, msg] = *res;
      if (!ok) {
        finish(false, Code::NAV_FAILED, route_ == Route::NAV2_APPROACH ? "수거함 앞 Nav2 실패: " + msg : msg);
        return;
      }
      if (route_ == Route::NAV2) {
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
  retarget();
  std::string why;
  uint16_t code = Code::NONE;
  const auto r = m_.motion().tick(why, code);  // 전방 장애물이면 FOLLOW_PATH 안에서 멈춰 기다린다 (PATH_MONITOR)
  if (m_.motion().blocked() != blocked_) {
    blocked_ = m_.motion().blocked();
    feedback(step_, blocked_ ? "전방 장애물 — 정지 후 대기" : plan_note_);
  }
  switch (r) {
    case BaseMotion::Result::DONE:
      if (relocalize_after_ && phase_ == Phase::MOVE) {
        phase_ = Phase::RELOCALIZE;
        feedback("RELOCALIZE");
        m_.nav().start_relocalize();
        return;
      }
      arrive("");
      break;
    case BaseMotion::Result::FAILED: finish(false, code, why); break;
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

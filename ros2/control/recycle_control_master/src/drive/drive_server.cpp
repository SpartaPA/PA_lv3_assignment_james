#include "drive/drive_server.hpp"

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

DriveServer::DriveServer(ControlMaster & m, const std::string & action_name)
: GoalServer(m, action_name, Interlock::Kind::DRIVE) {}

std::pair<uint16_t, std::string> DriveServer::check_goal(const Goal & g)
{
  if (g.drive_target > Goal::VIEW) {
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
    const Pose2d g = standoff_pose(*m_.pose(), *obj, goal_->standoff_m);
    feedback("PLAN_PATH");
    segs_ = {BaseMotion::Segment{g, false, front}};
    std::snprintf(note, sizeof(note), "물체 앞 standoff (%.3f, %.3f, %.0f°) %s, odom 직선", g.x, g.y, g.yaw / kDeg,
      p.odom_frame.c_str());
    begin_follow_path(note);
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

void DriveServer::step()
{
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

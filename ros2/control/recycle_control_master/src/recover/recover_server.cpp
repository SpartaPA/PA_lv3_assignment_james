#include "recover/recover_server.hpp"

#include <cmath>
#include <cstdio>

#include "recycle_interfaces/action/arm_task.hpp"
#include "shared/arm_client.hpp"

namespace recycle_mission
{

namespace
{
constexpr double kDeg = M_PI / 180.0;
}

RecoverServer::RecoverServer(ControlMaster & m, const std::string & action_name)
: GoalServer(m, action_name, Interlock::Kind::RECOVER) {}

void RecoverServer::start()
{
  feedback("SAFE_ARM");
  wait_since_ = m_.now();
  // VLA 창 뒤면 팔이 멈춘 다음에 HOME/CARRY
  phase_ = m_.vla().settle_pending() ? Phase::SETTLE : Phase::WAIT_STILL;
}

void RecoverServer::step()
{
  const auto & p = m_.params();
  switch (phase_) {
    case Phase::SETTLE: {
        std::string j;
        const Settle s = m_.vla().settle(goal_->run_id, &j);
        if (!j.empty()) {
          add_record(j);
        }
        if (s == Settle::TIMEOUT) {
          // 복구 실패 → mission ERROR (팔 명령을 보내지 않음)
          finish(false, Code::VLA_FAILED, "VLA 창 뒤 팔이 멈추지 않음 (settle_timeout_s) — 다음 팔 명령을 보내지 않음");
          return;
        }
        if (s == Settle::OK) {
          phase_ = Phase::WAIT_STILL;
          wait_since_ = m_.now();
        }
        return;
      }
    case Phase::WAIT_STILL:
      if (m_.arm_motion_allowed()) {
        send_arm();
      } else if ((m_.now() - wait_since_).seconds() > p.interlock_wait_s) {
        char buf[128];
        std::snprintf(buf, sizeof(buf), "인터록: 차체가 %.1f s 안에 멈추지 않음 (정지 %.2f s < %.2f s)",
          p.interlock_wait_s, m_.still_for(), p.interlock_still_s);
        finish(false, Code::INTERLOCK, buf);
      }
      return;
    case Phase::ARM: {
        bool ok = false;
        std::string msg;
        if (!m_.arm().poll("팔 HOME", ok, msg)) {
          return;
        }
        if (!ok) {
          finish(false, msg.find("인터록") != std::string::npos ? Code::INTERLOCK : Code::ARM_FAILED, msg);
          return;
        }
        after_arm(msg);
        return;
      }
    case Phase::BACKOFF: {
        std::string why;
        uint16_t code = Code::NONE;
        switch (m_.motion().tick(why, code)) {
          case BaseMotion::Result::DONE: finish(true, Code::NONE, "HOME 후 목표에서 물러남"); break;
          case BaseMotion::Result::FAILED: finish(true, Code::NONE, "물러나기 못 함 (" + why + ") — 그 자리에서 계속"); break;
          default: break;
        }
        return;
      }
  }
}

void RecoverServer::send_arm()
{
  using ArmTask = recycle_interfaces::action::ArmTask;
  ArmTask::Goal g;
  // 물체를 든 채로 HOME(정면)으로 접으면 매달린 물체가 LiDAR 앞을 가린다 → 옆 운반 자세 유지.
  // CARRY_IF_HOLDING: mission 이 들고 있다고 본다. holding 이 false 로 확실하면 HOME
  const auto h = m_.holding();
  const bool carry = goal_->arm_pose == Goal::CARRY_IF_HOLDING && !(h && !*h);
  g.task = carry ? ArmTask::Goal::CARRY : ArmTask::Goal::HOME;
  phase_ = Phase::ARM;
  m_.arm().send(g);
}

// 팔 HOME 이 끝난 뒤에만 바퀴를 움직인다. 목표가 카메라 시야 밖(standoff 보다 가까움)이면
// 물체를 바라보며 standoff 거리로 물러나 다음 Search 에서 다시 보이게 한다 (항상 전진 주행).
void RecoverServer::after_arm(const std::string & msg)
{
  const auto & p = m_.params();
  feedback("SELECT_RETRY", msg);
  // odom 이 끊긴 채로 Search 로 돌아가면 Search 가 다시 odom 끊김으로 실패해 Retry ↔ Search 를 끝없이 돈다
  // → 복구 실패로 멈춘다 (mission ERROR)
  if (!m_.odom_fresh()) {
    finish(false, Code::ODOM_LOST, "팔 정리 후에도 " + m_.odom_lost());
    return;
  }
  const auto & bt = goal_->backoff_target;
  if (bt.header.frame_id.empty()) {
    finish(true, Code::NONE, msg);
    return;
  }
  Pose2d t{bt.point.x, bt.point.y, 0.0};
  if (bt.header.frame_id != p.odom_frame) {
    const auto o = m_.to_odom(bt.header.frame_id, t);
    if (!o) {
      finish(false, Code::TF_FAIL, "물러나기 실패: " + bt.header.frame_id + "→" + p.odom_frame + " TF 없음");
      return;
    }
    t = *o;
  }
  const Pose2d here = *m_.pose();
  // 새 경로를 짜지 않고 지나온 길을 그대로 후진한다 (돌지 않는다). 최대 0.25 m, 기록이 없으면 곧게 0.15 m
  std::vector<BaseMotion::Segment> segs;
  Pose2d last = here;
  double length = 0.0;
  std::optional<Pose2d> farthest;
  for (auto it = m_.trail().rbegin(); it != m_.trail().rend() && length < 0.25; ++it) {
    const double dx = it->x - last.x, dy = it->y - last.y, d = std::hypot(dx, dy);
    if (d < 0.05) {continue;}
    if (dx * std::cos(last.yaw) + dy * std::sin(last.yaw) >= 0.0 || d > 0.15) {break;}  // 뒤쪽에 이어진 길만
    farthest = *it;
    length += d;
    last = *it;
  }
  if (farthest) {
    BaseMotion::Segment seg{*farthest, false, p.front_half_angle_deg * kDeg};
    seg.reverse = true;
    segs.push_back(seg);
  } else {
    BaseMotion::Segment seg{Pose2d{here.x - 0.15 * std::cos(here.yaw), here.y - 0.15 * std::sin(here.yaw), here.yaw},
      false, p.front_half_angle_deg * kDeg};
    seg.reverse = true;
    segs.push_back(seg);
  }
  RCLCPP_INFO(m_.get_logger(), "물러나기: 지나온 길 후진 1회 명령, %.2f m", length);
  const auto h = m_.holding();
  phase_ = Phase::BACKOFF;
  m_.motion().start(segs, h && *h);
}

void RecoverServer::on_finish(bool)
{
  const auto h = m_.holding();
  result_->holding = h && *h;
}

}  // namespace recycle_mission

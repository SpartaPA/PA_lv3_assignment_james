#include "shared/base_motion.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>

#include "recycle_interfaces/msg/failure_code.hpp"
#include "node/control_master.hpp"

namespace recycle_mission
{

using Code = recycle_interfaces::msg::FailureCode;

BaseMotion::BaseMotion(ControlMaster & m)
: m_(m)
{
  pub_ = m_.create_publisher<geometry_msgs::msg::TwistStamped>("/cmd_vel", 10);
}

void BaseMotion::start(std::vector<Segment> segs, bool carrying)
{
  clear();
  segs_ = std::move(segs);
  carrying_ = carrying;
  begin_segment();
}

void BaseMotion::clear()
{
  segs_.clear();
  i_ = 0;
  blocked_since_.reset();
  stall_ref_.reset();
}

void BaseMotion::begin_segment()
{
  if (!active()) {
    return;
  }
  const Segment & seg = segs_[i_];
  phase_ = seg.rotate_only ? GoToPhase::ROTATE_FINAL : GoToPhase::ROTATE_TO_PATH;
  seg_since_ = m_.now();
  blocked_since_.reset();
  stall_ref_.reset();
}

BaseMotion::Result BaseMotion::tick(std::string & why, uint16_t & code)
{
  if (!active()) {
    return Result::DONE;
  }
  const auto & p = m_.params();
  if (!m_.odom_fresh()) {
    why = m_.odom_lost();
    code = Code::ODOM_LOST;
    return Result::FAILED;
  }
  const Pose2d & pose = *m_.pose();
  if ((m_.now() - seg_since_).seconds() > p.segment_timeout_s) {
    why = "이동 시간 초과 (구간 " + std::to_string(i_ + 1) + ")";
    code = Code::TIMEOUT;
    const Pose2d & g = segs_[i_].goal;
    RCLCPP_WARN(m_.get_logger(), "%s: 단계 %s, 남은 거리 %.3f m, 목표 방향 오차 %.3f rad, 현재 (%.3f, %.3f, %.3f) "
      "목표 (%.3f, %.3f, %.3f) odom", why.c_str(), to_string(phase_),
      std::hypot(g.x - pose.x, g.y - pose.y), wrap_angle(g.yaw - pose.yaw), pose.x, pose.y, pose.yaw,
      g.x, g.y, g.yaw);
    return Result::FAILED;
  }
  const Segment & seg = segs_[i_];
  const GoToStep st = goto_step(phase_, pose, seg.goal, params());
  if (st.driving()) {
    double front = std::numeric_limits<double>::infinity();
    if (m_.scan_fresh()) {  // 진행 방향 섹터
      const auto & s = m_.scan();
      if (st.cmd.v < 0.0) {
        // 후진 중에는 뒤를 본다 (12-08: 앞만 보다가 라이다에 보이는 뒷벽을 밀었다).
        // 0.12 m 안은 자기 부품. 라이다 → 차체 뒤 끝 0.17 m + 여유 5 cm
        front = sector_min_range(s->ranges, s->angle_min, s->angle_increment, std::max(0.12, double(s->range_min)),
            s->range_max, 0.7, p.scan_yaw_offset_rad + M_PI);
        front += p.stop_distance_m - 0.22;  // 아래 앞쪽 정지 거리 비교를 같이 쓴다
      } else if (seg.ignore_odom) {  // 집을 물체는 장애물이 아님 → 로봇 기준으로 옮겨 그 주변 점을 뺀다
        const double dx = seg.ignore_odom->x - pose.x, dy = seg.ignore_odom->y - pose.y;
        const double c = std::cos(pose.yaw), sn = std::sin(pose.yaw);
        front = sector_min_range(s->ranges, s->angle_min, s->angle_increment, s->range_min,
            s->range_max, seg.front_half_angle, p.scan_yaw_offset_rad,
            Vec2{c * dx + sn * dy, -sn * dx + c * dy}, seg.ignore_r);
      } else {
        front = sector_min_range(s->ranges, s->angle_min, s->angle_increment, s->range_min,
            s->range_max, seg.front_half_angle, p.scan_yaw_offset_rad);
      }
    } else if (p.require_scan) {
      why = "/scan 끊김";
      code = Code::SCAN_LOST;
      return Result::FAILED;
    }
    if (front < p.stop_distance_m) {
      request_stop();
      if (!blocked_since_) {
        blocked_since_ = m_.now();
        RCLCPP_WARN(m_.get_logger(), "전방 장애물 %.2f m — 정지 후 대기", front);
      } else if ((m_.now() - *blocked_since_).seconds() > p.obstacle_wait_s) {
        char buf[64];
        std::snprintf(buf, sizeof(buf), "전방 장애물 %.2f m (%.0f s 대기)", front, p.obstacle_wait_s);
        why = buf;
        code = Code::BLOCKED;
        return Result::FAILED;
      }
      return Result::RUNNING;
    }
    blocked_since_.reset();
    // 멈춤 감지: 직진 명령 중인데 stall_s 동안 거의 못 감
    const Vec2 here = position(pose);
    if (!stall_ref_ || distance(here, stall_ref_->first) > p.stall_move_m) {
      stall_ref_ = std::make_pair(here, m_.now());
    } else if ((m_.now() - stall_ref_->second).seconds() > p.stall_s) {
      const double left = distance(here, position(seg.goal));
      stall_ref_.reset();
      if (left > p.stall_accept_m) {
        char buf[96];
        std::snprintf(buf, sizeof(buf), "막혀 멈춤 (구간 %zu, 남은 거리 %.3f m)", i_ + 1, left);
        why = buf;
        code = Code::STALLED;
        return Result::FAILED;
      }
      RCLCPP_WARN(m_.get_logger(), "구간 %zu: 목표 %.3f m 앞에서 멈춤 — 도착으로 보고 다음으로", i_ + 1, left);
      ++i_;
      if (!active()) {
        request_stop();
        return Result::DONE;
      }
      begin_segment();
      return Result::RUNNING;
    }
  } else {
    stall_ref_.reset();
  }
  phase_ = st.phase;
  if (st.phase == GoToPhase::DONE) {
    ++i_;
    if (!active()) {
      request_stop();
      return Result::DONE;
    }
    begin_segment();
    return Result::RUNNING;
  }
  send_cmd(limit_drive_accel(st.cmd.v), limit_turn_accel(st.cmd.w));
  return Result::RUNNING;
}

void BaseMotion::send_cmd(double v, double w)
{
  if (v != 0.0 || w != 0.0) {
    if (const auto why = m_.wheels_blocked()) {  // R3·R8: 팔 작업·VLA 창 중에는 바퀴를 움직이지 않는다
      RCLCPP_ERROR_THROTTLE(m_.get_logger(), *m_.get_clock(), 2000, "바퀴 명령 (%.3f, %.3f) 차단 — %s → 0",
        v, w, why->c_str());
      v = 0.0;
      w = 0.0;
    }
  }
  geometry_msgs::msg::TwistStamped msg;
  msg.header.stamp = m_.now();
  msg.header.frame_id = m_.params().base_frame;
  msg.twist.linear.x = v;
  msg.twist.angular.z = w;
  pub_->publish(msg);
  last_w_ = w;
  last_v_ = v;
  m_.interlock().on_cmd(v, w, m_.steady_now().seconds());
  if (v != 0.0 || w != 0.0) {
    stop_left_ = 0;
  }
}

void BaseMotion::request_stop()
{
  stop_left_ = m_.params().stop_repeat;
}

void BaseMotion::stop_now()
{
  send_cmd(0.0, 0.0);
  request_stop();
}

void BaseMotion::tick_stop()
{
  if (stop_left_ > 0) {
    send_cmd(0.0, 0.0);
    --stop_left_;
  }
}

// odom 직선·회전 이동 한계. 물품을 든 동안은 carry_speed_scale 만큼 느리게
GoToParams BaseMotion::params() const
{
  const auto & p = m_.params();
  GoToParams g = p.go;
  if (carrying_) {
    g.max_linear *= p.carry_speed_scale;
    g.max_angular *= p.carry_speed_scale;
    g.min_linear = std::min(g.min_linear, g.max_linear);
    g.min_angular = std::min(g.min_angular, g.max_angular);
  }
  return g;
}

// 든 동안 odom 회전 명령의 변화율 제한 (제자리 회전 시작·멈춤 때 물품에 걸리는 충격을 줄인다). 정지 명령은 제한 없음
double BaseMotion::limit_turn_accel(double w) const
{
  const auto & p = m_.params();
  if (!carrying_ || p.carry_angular_accel_rps2 <= 0.0) {
    return w;
  }
  const double dw = p.carry_angular_accel_rps2 / p.control_rate_hz;
  return std::clamp(w, last_w_ - dw, last_w_ + dw);
}

// 든 동안 odom 직진 명령의 증가율 제한 (출발 때 물품에 걸리는 충격). 줄이는 쪽·정지는 제한 없음 (목표를 넘지 않게)
double BaseMotion::limit_drive_accel(double v) const
{
  const auto & p = m_.params();
  if (!carrying_ || p.carry_linear_accel_mps2 <= 0.0) {
    return v;
  }
  if (v * last_v_ < 0.0) {  // 방향이 바뀌면 한 주기 0 을 거친다 (줄이는 쪽이라 제한 없음)
    return 0.0;
  }
  if (std::abs(v) <= std::abs(last_v_)) {
    return v;
  }
  const double dv = p.carry_linear_accel_mps2 / p.control_rate_hz;
  return std::clamp(v, last_v_ - dv, last_v_ + dv);
}

}  // namespace recycle_mission

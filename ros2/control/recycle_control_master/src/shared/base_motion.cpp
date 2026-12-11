#include "shared/footprint.hpp"
#include "shared/base_motion.hpp"
#include "shared/turn_direction.hpp"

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
  odom_stale_since_.reset();
  stall_ref_.reset();
}

void BaseMotion::begin_segment()
{
  if (!active()) {
    return;
  }
  const Segment & seg = segs_[i_];
  const bool from_pass = i_ > 0 && segs_[i_ - 1].pass;
  phase_ = seg.rotate_only ? GoToPhase::ROTATE_FINAL : from_pass ? GoToPhase::DRIVE : GoToPhase::ROTATE_TO_PATH;
  turn_dir_ = 0.0;
  turn_near_ = false;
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
    // 12-09: Wi-Fi 지연으로 odom 이 0.5~1 s 늦으면 미션 전체가 실패 → 재관측 반복. 멈추고 기다리다 3 s 넘으면 실패
    constexpr double kOdomGraceS = 3.0;
    if (!odom_stale_since_) {odom_stale_since_ = m_.now();}
    if ((m_.now() - *odom_stale_since_).seconds() > kOdomGraceS) {
      why = m_.odom_lost();
      code = Code::ODOM_LOST;
      return Result::FAILED;
    }
    send_cmd(0.0, 0.0);
    return Result::RUNNING;
  }
  odom_stale_since_.reset();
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
  GoToStep st = seg.reverse ? reverse_step(pose, seg.goal, params()) : goto_step(phase_, pose, seg.goal, params());
  if (seg.pass && !seg.reverse && i_ + 1 < segs_.size()) {
    constexpr double kPassM = 0.10;
    const double dx = seg.goal.x - pose.x, dy = seg.goal.y - pose.y, d = std::hypot(dx, dy);
    const double along = dx * std::cos(pose.yaw) + dy * std::sin(pose.yaw);
    if (d < kPassM || (st.driving() && along <= 0.0) || st.phase == GoToPhase::ROTATE_FINAL ||
      st.phase == GoToPhase::DONE)
    {
      ++i_;
      begin_segment();
      return Result::RUNNING;
    }
    if (st.driving()) {
      double rest = d;
      for (std::size_t k = i_ + 1; k < segs_.size(); ++k) {
        rest += std::hypot(segs_[k].goal.x - segs_[k - 1].goal.x, segs_[k].goal.y - segs_[k - 1].goal.y);
      }
      const auto gp = params();
      st.cmd.v = std::max(st.cmd.v, std::min(gp.max_linear, gp.k_linear * rest));
    }
  }
  // 제자리 회전: 도는 방향을 벽을 보고 고른다 (12-09: 짧은 쪽만 돌아 뒤 모서리 (반경 0.24) 가 벽에 닿음).
  // 짧은 쪽이 닿으면 긴 쪽으로, 둘 다 닿으면 실패. 외곽 = 실측 + 0.5 cm (2 cm 는 벽 0.27 m 안에서 늘 막힘), 라이다는 base 뒤 0.024 m, 0.12 m 안은 자기 부품.
  // 이미 외곽 안에 있는 점은 뺀다 (벽 옆에서 시작해도 빠져나올 수 있게)
  if (!st.driving() && std::abs(st.cmd.w) > 0.0 && m_.scan_fresh()) {
    const double target = phase_ == GoToPhase::ROTATE_FINAL || st.phase == GoToPhase::ROTATE_FINAL ?
      seg.goal.yaw : std::atan2(seg.goal.y - pose.y, seg.goal.x - pose.x);
    const double err = std::atan2(std::sin(target - pose.yaw), std::cos(target - pose.yaw));
    const auto & s = m_.scan();
    const auto hits = [&](double dir, double limit) {
        const double sweep = std::min(limit, dir * err >= 0.0 ? std::abs(err) : 2.0 * M_PI - std::abs(err));
        const auto inside = [](double x, double y) {return recycle_control::in_body(x, y);};
        for (std::size_t k = 0; k < s->ranges.size(); ++k) {
          const double r = s->ranges[k];
          if (!std::isfinite(r) || r < 0.12 || r > 0.30) {continue;}
          const double a = s->angle_min + k * s->angle_increment + p.scan_yaw_offset_rad;
          const double x = r * std::cos(a) + recycle_control::kLidarX, y = r * std::sin(a);
          if (inside(x, y)) {continue;}
          for (double t = 0.1; t < sweep + 0.1; t += 0.1) {
            const double th = dir * std::min(t, sweep);
            if (inside(std::cos(th) * x + std::sin(th) * y, -std::sin(th) * x + std::cos(th) * y)) {return true;}
          }
        }
        return false;
      };
    // 방향: 끝까지 안 닿는 쪽 (처음 한 번). 정지: 곧 (0.2 rad) 닿을 때만 — 미리 막으면 좁은 곳에서 늘 실패
    if (turn_dir_ == 0.0) {
      turn_dir_ = std::copysign(1.0, st.cmd.w);
      if (hits(turn_dir_, 2.0 * M_PI) && !hits(-turn_dir_, 2.0 * M_PI)) {
        turn_dir_ = -turn_dir_;
        RCLCPP_INFO(m_.get_logger(), "회전 방향 바꿈: 짧은 쪽에 벽");
      }
    }
    if (std::abs(err) < recycle_control::kTurnNearRad) {turn_near_ = true;}
    double dir = recycle_control::turn_direction(turn_dir_, turn_near_, st.cmd.w);
    if (hits(dir, 0.2)) {
      if (hits(-dir, 0.2)) {
        request_stop();
        why = "회전 공간 없음: 양쪽 다 벽";
        code = Code::NAV_FAILED;
        return Result::FAILED;
      }
      dir = turn_dir_ = -dir;
    }
    st.cmd.w = dir * std::abs(st.cmd.w);
  } else if (st.driving()) {
    turn_dir_ = 0.0;
    turn_near_ = false;
  }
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
      if (st.cmd.v > 0.0) {
        // 직진 때 차체 폭 안의 옆 벽 (12-09: 정면 섹터 밖 46° 의 벽으로 0.13 m 까지 감). 라이다 기준 차체 앞 끝 0.12 m +
        // 여유 6 cm, 반폭 0.15 m + 1 cm. 집을 물체 둘레는 뺀다
        const auto & s = m_.scan();
        for (std::size_t k = 0; k < s->ranges.size(); ++k) {
          const double r = s->ranges[k];
          if (!std::isfinite(r) || r < std::max(0.10, double(s->range_min))) {continue;}
          const double a = s->angle_min + k * s->angle_increment + p.scan_yaw_offset_rad;
          const double x = r * std::cos(a), y = r * std::sin(a);
          // 가운데 줄 (|y| < 0.10) 은 자기 팔·집은 물체가 라이다에 잡히는 곳 → 앞 섹터 검사가 맡는다 (13:46 수거함 앞 "0.00 m")
          if (x <= 0.0 || std::abs(y) < 0.10 || !recycle_control::in_body(x + recycle_control::kLidarX, y, 0.0)) {continue;}
          if (seg.ignore_odom) {
            const double dx = seg.ignore_odom->x - pose.x, dy = seg.ignore_odom->y - pose.y;
            const double ox = std::cos(pose.yaw) * dx + std::sin(pose.yaw) * dy;
            const double oy = -std::sin(pose.yaw) * dx + std::cos(pose.yaw) * dy;
            if (std::hypot(x - ox, y - oy) < seg.ignore_r) {continue;}
          }
          front = std::min(front, 0.0);
        }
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

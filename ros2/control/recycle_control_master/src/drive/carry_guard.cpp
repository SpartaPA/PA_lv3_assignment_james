#include "drive/carry_guard.hpp"

#include <tf2_ros/buffer.hpp>

#include "node/control_master.hpp"

namespace recycle_mission
{

CarryGuard::CarryGuard(ControlMaster & m)
: m_(m)
{
  const auto & p = m_.params();
  for (const auto & t : p.footprint_topics) {
    footprint_pubs_.push_back(m_.create_publisher<geometry_msgs::msg::Polygon>(t, rclcpp::QoS(1).reliable()));
  }
  if (!p.speed_limit_topic.empty()) {
    speed_limit_pub_ = m_.create_publisher<nav2_msgs::msg::SpeedLimit>(p.speed_limit_topic, rclcpp::QoS(1).reliable());
  }
  // 든 동안 바꿀 Nav2 MPPI 가속 파라미터: {이름, 운반 값, 빈손 기본값(못 읽을 때)}
  if (p.carry_angular_accel_rps2 > 0.0 && p.nav_angular_accel_rps2 > 0.0 && !p.nav_az_param.empty()) {
    nav_accels_.push_back({p.nav_az_param, p.carry_angular_accel_rps2, p.nav_angular_accel_rps2, std::nullopt,
        std::nullopt});
  }
  if (p.carry_linear_accel_mps2 > 0.0 && p.nav_linear_accel_mps2 > 0.0) {
    if (!p.nav_ax_param.empty()) {
      nav_accels_.push_back({p.nav_ax_param, p.carry_linear_accel_mps2, p.nav_linear_accel_mps2, std::nullopt,
          std::nullopt});
    }
    if (!p.nav_ax_min_param.empty()) {
      nav_accels_.push_back({p.nav_ax_min_param, -p.carry_linear_accel_mps2, -p.nav_linear_accel_mps2,
          std::nullopt, std::nullopt});
    }
  }
  if (!nav_accels_.empty() && !p.nav_controller_node.empty()) {
    nav_param_client_ = std::make_shared<rclcpp::AsyncParametersClient>(&m_, p.nav_controller_node);
  }
  // costmap 구독은 volatile 이라 늦게 뜬 Nav2 도 받도록 주기적으로 다시 보낸다
  footprint_timer_ = m_.create_wall_timer(std::chrono::seconds(2), [this] {publish_footprint();});
}

void CarryGuard::set_carrying(bool carrying)
{
  const bool changed = carrying != carrying_;
  carrying_ = carrying;
  if (changed) {
    publish_footprint();
  }
}

void CarryGuard::set_mission_active(bool active)
{
  const bool changed = active != mission_active_;
  mission_active_ = active;
  if (changed) {
    publish_footprint();
    if (!active) {
      apply_nav_accel();  // 미션이 멈추면 Nav2 가속은 빈손 값으로 (수동 주행용)
    }
  }
}

void CarryGuard::publish_footprint()
{
  if (footprint_pubs_.empty() || !mission_active_) {
    return;  // 미션 밖에서는 launch 기본값 (넓은 쪽) 을 건드리지 않음
  }
  const auto & p = m_.params();
  const auto & f = carrying_ ? p.footprint_carry : p.footprint_empty;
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

void CarryGuard::publish_speed_limit()
{
  const auto & p = m_.params();
  if (speed_limit_pub_) {  // 든 동안 Nav2(MPPI) 속도도 같은 비율로. 0 = 제한 없음
    nav2_msgs::msg::SpeedLimit lim;
    lim.percentage = true;
    lim.speed_limit = carrying_ && p.carry_speed_scale < 1.0 ? 100.0 * p.carry_speed_scale : 0.0;
    speed_limit_pub_->publish(lim);
  }
}

// 든 동안 Nav2 MPPI 가속(az_max, ax_max, ax_min)을 낮추고 빈손이면 되돌린다.
// 실패·Nav2 늦게 뜸은 footprint 타이머(2 s)가 다시 시도
void CarryGuard::apply_nav_accel()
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
    RCLCPP_WARN_THROTTLE(m_.get_logger(), *m_.get_clock(), 10000, "%s 파라미터 서비스 없음 — 운반 중 가속 미적용",
      m_.params().nav_controller_node.c_str());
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
            RCLCPP_INFO(m_.get_logger(), "Nav2 %s 빈손 값 %.2f", a.name.c_str(), *a.base);
          }
        }
        apply_nav_accel();
      });
    return;
  }
  const bool carry = effective_carry();
  std::vector<rclcpp::Parameter> want;
  bool same = true;
  for (const auto & a : nav_accels_) {
    const double w = carry ? a.carry : *a.base;
    want.emplace_back(a.name, w);
    same = same && a.set && *a.set == w;
  }
  // 빈손 값은 바뀔 때 한 번만, 운반 값은 2 s 마다 다시 (controller_server 가 재시작돼 yaml 값으로 돌아갔을 수 있음)
  if (!carry && same) {
    return;
  }
  nav_accel_pending_ = true;
  nav_accel_since_ = steady_.now();
  nav_param_client_->set_parameters(want,
    [this, want, carry](std::shared_future<std::vector<rcl_interfaces::msg::SetParametersResult>> f) {
      nav_accel_pending_ = false;
      const auto r = f.get();
      bool any = false;
      for (size_t k = 0; k < want.size() && k < nav_accels_.size(); ++k) {
        auto & a = nav_accels_[k];
        const double w = want[k].as_double();
        if (k < r.size() && r[k].successful) {
          if (!a.set || *a.set != w) {
            RCLCPP_INFO(m_.get_logger(), "Nav2 %s = %.2f (%s)", a.name.c_str(), w, carry ? "운반 중" : "빈손");
          }
          a.set = w;
          any = true;
        } else {
          RCLCPP_WARN(m_.get_logger(), "Nav2 %s 설정 실패: %s", a.name.c_str(),
            k < r.size() ? r[k].reason.c_str() : "응답 없음");
        }
      }
      if (any) {
        publish_speed_limit();  // MPPI 가 파라미터 갱신 때 속도 제한을 되돌릴 수 있어 다시 보냄
      }
    });
}

std::optional<Vec2> CarryGuard::drop_point()
{
  const auto & p = m_.params();
  try {
    const auto tf = m_.tf().lookupTransform(p.map_frame, p.ee_frame, tf2::TimePointZero);
    return Vec2{tf.transform.translation.x, tf.transform.translation.y};
  } catch (const tf2::TransformException & e) {
    RCLCPP_WARN(m_.get_logger(), "떨어뜨린 위치 TF 실패 (%s→%s): %s", p.map_frame.c_str(), p.ee_frame.c_str(), e.what());
  }
  return std::nullopt;
}

}  // namespace recycle_mission

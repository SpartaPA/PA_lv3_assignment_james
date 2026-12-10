// AMCL 지도 위치 + 그 뒤 바퀴 주행거리(odom) = 지금(또는 원하는 시각의) 지도 위치.
// /amcl_pose 는 로봇이 update_min_d 5 cm·update_min_a 0.1 rad 넘게 움직여야 갱신되므로 그 사이에는 늦은 값이다.
// 노트북 Nav2 도메인의 map→odom TF 는 로봇 도메인으로 오지 않아, AMCL 이 낸 시각의 odom 위치를 같이 기억해 두고
// 그 뒤 odom 변화만큼 더한다 (12-08: 늦은 /amcl_pose 로 위치 확인·수거함 방향을 계산하고 있었다).
//   AmclTracker tracker(tf_buffer);
//   tracker.update(amcl_msg);                 // /amcl_pose 콜백에서
//   tracker.poseAt(시각) / tracker.poseNow()  // 지도 위 base_footprint (x, y, yaw)
#pragma once

#include <cmath>
#include <mutex>
#include <optional>

#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <rclcpp/time.hpp>
#include <tf2/time.hpp>
#include <tf2_ros/buffer.hpp>

namespace recycle_solo
{

struct MapPose
{
  double x = 0.0, y = 0.0, yaw = 0.0;
};

class AmclTracker
{
public:
  explicit AmclTracker(tf2_ros::Buffer & tf) : tf_(tf) {}

  // AMCL 위치를 받으면 그 시각의 odom 위치와 짝지어 둔다. odom TF 가 아직 없으면 지금 odom 으로 짝짓는다
  void update(const geometry_msgs::msg::PoseWithCovarianceStamped & msg)
  {
    const auto & p = msg.pose.pose;
    const MapPose amcl{p.position.x, p.position.y, yawOf(p.orientation)};
    auto odom = odomAt(tf2_ros::fromMsg(msg.header.stamp));
    if (!odom) {
      odom = odomAt(tf2::TimePointZero);
    }
    std::lock_guard<std::mutex> lock(mutex_);
    amcl_ = amcl;
    odom_at_amcl_ = odom;
  }

  // time 시각의 지도 위치 (AMCL 이후 odom 변화를 더함). odom 을 못 읽으면 AMCL 값 그대로
  std::optional<MapPose> poseAt(const tf2::TimePoint & time) const
  {
    std::optional<MapPose> amcl, odom_then;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      amcl = amcl_;
      odom_then = odom_at_amcl_;
    }
    if (!amcl) {
      return std::nullopt;
    }
    auto odom_now = odomAt(time);
    if (!odom_now && time != tf2::TimePointZero) {  // 그 시각 odom 이 아직 안 왔으면 최신 odom
      odom_now = odomAt(tf2::TimePointZero);
    }
    if (!odom_then || !odom_now) {
      return amcl;
    }
    // odom_then 기준으로 본 odom_now (로봇 몸 기준 이동량) 를 AMCL 위치에 더한다
    const double dx = odom_now->x - odom_then->x, dy = odom_now->y - odom_then->y;
    const double c = std::cos(odom_then->yaw), s = std::sin(odom_then->yaw);
    const double fx = c * dx + s * dy, fy = -s * dx + c * dy;
    const double ca = std::cos(amcl->yaw), sa = std::sin(amcl->yaw);
    return MapPose{
      amcl->x + ca * fx - sa * fy, amcl->y + sa * fx + ca * fy,
      std::remainder(amcl->yaw + odom_now->yaw - odom_then->yaw, 2 * M_PI)};
  }

  std::optional<MapPose> poseNow() const {return poseAt(tf2::TimePointZero);}

private:
  template<typename Quaternion>
  static double yawOf(const Quaternion & q)
  {
    return std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
  }

  // 기다리지 않고 지금 버퍼에 있는 것만 본다. TF 를 받는 스레드가 따로 없어 기다리면 늘 실패하고
  // "Do not call ... with a timeout" 오류를 낸다 (12-08 실물)
  std::optional<MapPose> odomAt(const tf2::TimePoint & time) const
  {
    try {
      const auto t = tf_.lookupTransform("odom", "base_footprint", time).transform;
      return MapPose{t.translation.x, t.translation.y, yawOf(t.rotation)};
    } catch (const tf2::TransformException &) {
      return std::nullopt;
    }
  }

  tf2_ros::Buffer & tf_;
  mutable std::mutex mutex_;
  std::optional<MapPose> amcl_, odom_at_amcl_;
};

}  // namespace recycle_solo

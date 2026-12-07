// bin_path_method: around 의 팔 도달 검사·넣기 점 (DriveTask 도착 검사와 PlaceTask 가 같이 쓴다. ROS 호출 없음).
//   차체 자세 (bin_frame) 와 수거함 자리 bin_center 로 차체 중심 ~ 수거함 거리 r, joint1 축에서 본 수거함 방향 θ 를 구하고,
//   r 로 near_drop / far_drop 을 골라 그 손끝 점을 joint1 축 둘레로 θ 만큼 돌린다 (= 정면 넣기 자세에서 joint1 만 θ 돌리기)
#pragma once

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "recycle_mission_core/logic/mission_logic.hpp"
#include "recycle_mission_core/params/mission_params.hpp"

namespace recycle_mission
{

struct BinDrop
{
  double r = 0.0;      // 차체 중심 ~ 수거함 [m]
  double theta = 0.0;  // joint1 축에서 본 수거함 방향 (차체 정면 0) [rad]
  bool reachable = false;
  bool near = true;    // true = near_drop, false = far_drop (reachable 일 때만 의미)
  std::string note;    // "거리 0.33 m, 방향 +12° → near_drop" 또는 못 닿는 이유
  double x = 0.0, y = 0.0, z = 0.0, pitch = 0.0;  // 넣기 손끝 (base_footprint) [m], 손 기울기 [rad]
};

inline BinDrop bin_drop(const Pose2d & robot, const std::vector<double> & bin, double j1x, const BinAroundParams & a)
{
  constexpr double kDeg = M_PI / 180.0;
  BinDrop d;
  // 수거함을 차체 (base_footprint) 기준으로
  const double dx = bin[0] - robot.x, dy = bin[1] - robot.y;
  const double c = std::cos(robot.yaw), s = std::sin(robot.yaw);
  const double bx = c * dx + s * dy, by = -s * dx + c * dy;
  d.r = std::hypot(bx, by);
  d.theta = std::atan2(by, bx - j1x);
  const double lo = a.near_reach_m - a.reach_margin_m, hi = a.far_reach_m + a.reach_margin_m;
  char buf[160];
  if (d.r < lo || d.r > hi || std::abs(d.theta) > a.max_turn_deg * kDeg) {
    std::snprintf(buf, sizeof(buf), "수거함 거리 %.2f m, 방향 %+.0f° — 팔이 못 닿음 (%.2f~%.2f m, ±%.0f°)", d.r,
      d.theta / kDeg, lo, hi, a.max_turn_deg);
    d.note = buf;
    return d;
  }
  d.reachable = true;
  d.near = d.r < 0.5 * (a.near_reach_m + a.far_reach_m);
  const auto & drop = d.near ? a.near_drop : a.far_drop;
  const double reach = drop[0] - j1x;  // joint1 축에서 손끝까지 (수평)
  d.x = j1x + reach * std::cos(d.theta);
  d.y = reach * std::sin(d.theta);
  d.z = drop[1];
  d.pitch = drop[2] * kDeg;
  std::snprintf(buf, sizeof(buf), "수거함 거리 %.2f m, 방향 %+.0f° → %s (%.3f, %.3f, %.2f)", d.r, d.theta / kDeg,
    d.near ? "near_drop" : "far_drop", d.x, d.y, d.z);
  d.note = buf;
  return d;
}

}  // namespace recycle_mission

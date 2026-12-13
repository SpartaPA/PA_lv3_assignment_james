// bin_path_method: around 의 자리 고르기·팔 도달 검사·넣기 점 (DriveTask 와 PlaceTask 가 같이 쓴다. ROS 호출 없음).
//   수거함 가운데·정면 방향은 bin_pose 에서 구한다 (bin_source live 면 AprilTag 관측으로 매번 갱신되는 값, yaml 이면
//   클래스 bin_center 가 있으면 그것). 그래서 bin_center 를 따로 넣지 않아도 된다.
//   자리 = 정면 방향에서 angles_deg 만큼 돌린 쪽의 nav2_approach 와 같은 두 점: bin_standoff_m (Nav2 목표) → bin_front_m
//   (odom 직선 마지막 접근, 수거함 가운데를 바라봄). 거리는 direct·nav2_approach 와 같은 bin_front_m·bin_standoff_m.
//   이웃 수거함에 걸리는 자리는 빼고, (지금 위치 → 자리 거리) + (정면에서 벗어난 각도 비용) 이 작은 자리부터 시도한다.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <optional>
#include <string>
#include <vector>

#include "recycle_mission_core/logic/mission_logic.hpp"
#include "recycle_mission_core/params/mission_params.hpp"

namespace recycle_mission
{

struct BinCenter
{
  double x = 0.0, y = 0.0;
  double face = 0.0;   // 정면에서 수거함을 바라보는 방향 [rad] (bin_pose yaw 와 같음)
  std::string origin;  // 로그용
};

// 수거함 가운데: yaml 모드에서 bin_center 가 있으면 그것, 아니면 bin_pose 에서 앞으로 bin_front_m
inline std::optional<BinCenter> bin_center_of(const ClassParams & cp, const MissionParams & p)
{
  if (p.bin_source != "live" && cp.bin_center.size() == 3) {
    return BinCenter{cp.bin_center[0], cp.bin_center[1], cp.bin_center[2], "yaml bin_center"};
  }
  if (cp.bin_pose.size() != 3) {
    return std::nullopt;
  }
  const double yaw = cp.bin_pose[2];
  return BinCenter{cp.bin_pose[0] + p.bin_front_m * std::cos(yaw), cp.bin_pose[1] + p.bin_front_m * std::sin(yaw), yaw,
    p.bin_source == "live" ? "bin_pose (live 관측)" : "bin_pose (yaml)"};
}

struct BinSpot
{
  double angle_deg = 0.0;  // 정면에서 돌린 접근 각도
  Pose2d approach;         // Nav2 목표 (bin_standoff_m)
  Pose2d front;            // 마지막 odom 직선 (bin_front_m)
  double cost = 0.0;
};

namespace bin_detail
{
inline double seg_dist(double px, double py, double ax, double ay, double bx, double by)
{
  const double dx = bx - ax, dy = by - ay, l2 = dx * dx + dy * dy;
  const double t = l2 > 1e-9 ? std::clamp(((px - ax) * dx + (py - ay) * dy) / l2, 0.0, 1.0) : 0.0;
  return std::hypot(px - (ax + t * dx), py - (ay + t * dy));
}
}  // namespace bin_detail

// 후보 자리를 비용 순으로. 이웃 수거함 가운데가 (approach → front 선분) 에서 neighbor_clearance_m 안이면 뺀다.
// robot 이 있으면 비용에 지금 위치 → approach 거리를 더한다. skipped 에 뺀 자리 설명
inline std::vector<BinSpot> plan_bin_spots(const BinCenter & c, const std::optional<Pose2d> & robot,
  const std::vector<BinCenter> & others, const MissionParams & p, std::string & skipped)
{
  constexpr double kDeg = M_PI / 180.0;
  const auto & a = p.bin_around;
  std::vector<BinSpot> out;
  for (const double ang : a.angles_deg) {
    const double yaw = c.face + ang * kDeg;
    BinSpot s;
    s.angle_deg = ang;
    s.approach = Pose2d{c.x - p.bin_standoff_m * std::cos(yaw), c.y - p.bin_standoff_m * std::sin(yaw), yaw};
    s.front = Pose2d{c.x - p.bin_front_m * std::cos(yaw), c.y - p.bin_front_m * std::sin(yaw), yaw};
    bool blocked = false;
    // 바깥(벽) 쪽 자리는 뺀다: 정면 자리보다 다른 수거함 무리에서 멀어지는 각도 (12-08 끝 수거함에서 벽을 밀었다).
    // ponytail: 수거함이 한 벽을 따라 한 줄이라는 가정. 배치가 달라지면 경기장 다각형 거리 검사로 바꾼다
    if (!others.empty()) {
      double ox = 0.0, oy = 0.0;
      for (const auto & o : others) {
        ox += o.x / others.size();
        oy += o.y / others.size();
      }
      const double front_d = std::hypot(c.x - p.bin_standoff_m * std::cos(c.face) - ox,
          c.y - p.bin_standoff_m * std::sin(c.face) - oy);
      blocked = std::hypot(s.approach.x - ox, s.approach.y - oy) > front_d + 0.05;
    }
    for (const auto & o : others) {
      if (bin_detail::seg_dist(o.x, o.y, s.approach.x, s.approach.y, s.front.x, s.front.y) < a.neighbor_clearance_m) {
        blocked = true;
        break;
      }
    }
    if (blocked) {
      char buf[48];
      std::snprintf(buf, sizeof(buf), "%s%+.0f°", skipped.empty() ? "" : ", ", ang);
      skipped += buf;
      continue;
    }
    s.cost = a.angle_cost_m_per_deg * std::fabs(ang);
    if (robot) {
      s.cost += std::hypot(s.approach.x - robot->x, s.approach.y - robot->y);
    }
    out.push_back(s);
  }
  std::stable_sort(out.begin(), out.end(), [](const BinSpot & l, const BinSpot & r) {return l.cost < r.cost;});
  return out;
}

struct BinDrop
{
  double r = 0.0;      // 차체 중심 ~ 수거함 가운데 [m]
  double theta = 0.0;  // joint1 축에서 본 수거함 방향 (차체 정면 0) [rad]
  bool reachable = false;
  bool straight = true;  // 정면 거리 그대로 → 클래스 place_pose (기존 넣기), 아니면 아래 점 (IK)
  std::string note;
  double x = 0.0, y = 0.0, z = 0.0, pitch = 0.0;  // 넣기 점 (base_footprint) [m], 손 기울기 [rad]
};

// 선 자리에서 수거함까지: r 이 bin_front_m ± reach_margin_m 안이고 |θ| ≤ max_turn_deg 이면 넣을 수 있음.
// 거의 정면(|θ| ≤ straight_deg, |r - bin_front_m| ≤ straight_m)이면 기존 place_pose 그대로, 아니면 수거함 가운데 위
// drop_z 의 점을 IK 로 (joint1 이 수거함 쪽으로 돈다)
inline BinDrop bin_drop(const Pose2d & robot, const BinCenter & c, double j1x, const MissionParams & p)
{
  constexpr double kDeg = M_PI / 180.0;
  const auto & a = p.bin_around;
  BinDrop d;
  const double dx = c.x - robot.x, dy = c.y - robot.y;
  const double cs = std::cos(robot.yaw), sn = std::sin(robot.yaw);
  const double bx = cs * dx + sn * dy, by = -sn * dx + cs * dy;  // 수거함 가운데 (base_footprint)
  d.r = std::hypot(bx, by);
  d.theta = std::atan2(by, bx - j1x);
  const double lo = p.bin_front_m - a.reach_margin_m, hi = p.bin_front_m + a.reach_margin_m;
  char buf[192];
  if (d.r < lo || d.r > hi || std::fabs(d.theta) > a.max_turn_deg * kDeg) {
    std::snprintf(buf, sizeof(buf), "수거함 거리 %.2f m, 방향 %+.0f° — 팔이 못 닿음 (%.2f~%.2f m, ±%.0f°)", d.r,
      d.theta / kDeg, lo, hi, a.max_turn_deg);
    d.note = buf;
    return d;
  }
  d.reachable = true;
  d.straight = std::fabs(d.theta) <= a.straight_deg * kDeg && std::fabs(d.r - p.bin_front_m) <= a.straight_m;
  d.x = bx;
  d.y = by;
  d.z = a.drop_z_m;
  d.pitch = a.drop_pitch_deg * kDeg;
  if (d.straight) {
    std::snprintf(buf, sizeof(buf), "수거함 거리 %.2f m, 방향 %+.0f° → 정면 넣기 (place_pose)", d.r, d.theta / kDeg);
  } else {
    std::snprintf(buf, sizeof(buf), "수거함 거리 %.2f m, 방향 %+.0f° → 수거함 가운데 위 점 (%.3f, %.3f, %.2f) IK", d.r,
      d.theta / kDeg, d.x, d.y, d.z);
  }
  d.note = buf;
  return d;
}

}  // namespace recycle_mission

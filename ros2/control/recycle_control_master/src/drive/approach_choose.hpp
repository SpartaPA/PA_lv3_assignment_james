// 물체 접근 방향 고르기 (12-09). standoff 를 "로봇→물체 직선 위" 로 잡으면 벽 너머 물체로 직진했다.
// 물체 둘레 방향마다 standoff → 집기 자리 직진 구간에서 차체가 벽에 안 걸리고, 물체까지 선에 벽이 없는 것만 남긴다.
#pragma once
#include <algorithm>
#include <cmath>
#include <fstream>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#include "shared/footprint.hpp"

namespace recycle_control
{
struct Pt { double x, y; };
struct Approach { double x, y, yaw; int turned_deg; };

// walls 는 로봇·물체와 같은 좌표. cell = 집을 때 물체까지 거리 (base 기준), 차체 = 실측 + 0.5 cm
inline std::optional<Approach> choose_approach(
  const std::vector<Pt> & walls, Pt here, Pt obj, double standoff, double cell = 0.26,
  std::optional<double> prefer_yaw = std::nullopt)
{
  std::vector<Pt> near;
  for (const auto & w : walls) {
    const double d = std::hypot(w.x - obj.x, w.y - obj.y);
    if (d < standoff + 0.30 && d > 0.07) {near.push_back(w);}  // 물체 자신 (라이다에 보임) 은 뺀다
  }
  const double base = std::atan2(obj.y - here.y, obj.x - here.x);
  std::optional<Approach> best;
  double best_cost = 1e9;
  // prefer_yaw (누운 물체의 장축 접근 방향): 이 방향 ±45° 안에서 가장 가까운 것을 우선한다 (벽에 걸릴 때만 조금 돌림).
  // 방향을 아예 안 정하면(없음) 로봇→물체 직선 기준 전체 둘레
  const double ref = prefer_yaw ? *prefer_yaw : base;
  const int lo = prefer_yaw ? -3 : -11, hi = prefer_yaw ? 3 : 12;
  for (int i = lo; i <= hi; ++i) {
    const double yaw = ref + i * 15.0 * M_PI / 180.0, c = std::cos(yaw), s = std::sin(yaw);
    bool ok = true;
    for (const auto & w : near) {
      const double along = (obj.x - w.x) * c + (obj.y - w.y) * s;   // 물체에서 뒤로
      const double side = -(w.x - obj.x) * s + (w.y - obj.y) * c;
      // 차체가 d = standoff..cell 로 직진: x(base) = d - along ∈ (-0.195, 0.105) 인 d 가 있으면 겹침
      const bool body = std::abs(side) < kHalf && along > cell - kFront && along < standoff + kRear;
      const bool sight = std::abs(side) < 0.05 && along > 0.0 && along < standoff;
      if (body || sight) {ok = false; break;}
    }
    if (!ok) {continue;}
    const Approach a{obj.x - standoff * c, obj.y - standoff * s, std::atan2(s, c), i * 15};
    const double turn_w = prefer_yaw ? 2.0 : 0.1;  // 장축 방향이면 거리보다 방향 유지가 우선
    const double cost = std::hypot(a.x - here.x, a.y - here.y) + turn_w * std::abs(i * 15.0 * M_PI / 180.0);
    if (cost < best_cost) {best_cost = cost; best = a;}
  }
  return best;
}

// ROS 지도 (yaml + P5 pgm, negate 0) 의 벽 칸 중심들 (map 좌표). 못 읽으면 빈 목록
inline std::vector<Pt> load_map_walls(const std::string & yaml_path)
{
  std::ifstream y(yaml_path);
  std::string line, image;
  double res = 0.0, ox = 0.0, oy = 0.0;
  while (std::getline(y, line)) {
    std::istringstream in(line);
    std::string key;
    in >> key;
    if (key == "image:") {in >> image;}
    if (key == "resolution:") {in >> res;}
    if (key == "origin:") {char ch; in >> ch >> ox >> ch >> oy;}
  }
  if (image.empty() || res <= 0.0) {return {};}
  std::ifstream f(yaml_path.substr(0, yaml_path.find_last_of('/') + 1) + image, std::ios::binary);
  const auto token = [&f]() {
      std::string t;
      while (f >> t && t[0] == '#') {std::string rest; std::getline(f, rest);}
      return t;
    };
  if (token() != "P5") {return {};}
  const int w = std::stoi(token()), h = std::stoi(token());
  token();
  f.get();
  std::vector<Pt> walls;
  for (int r = 0; r < h; ++r) {
    for (int c = 0; c < w; ++c) {
      const int v = f.get();
      if (v >= 0 && v < 89) {walls.push_back({ox + (c + 0.5) * res, oy + (h - r - 0.5) * res});}
    }
  }
  return walls;
}
}  // namespace recycle_control

#include "recycle_perception/region_items.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <set>
#include <sstream>
#include <utility>

#include <Eigen/Eigenvalues>

namespace recycle_perception
{

RegionAccumulator::RegionAccumulator(std::vector<Region> regions, RegionParams params, FloorBlocked floor_blocked)
: regions_(std::move(regions)), p_(params), floor_blocked_(std::move(floor_blocked)), points_(regions_.size())
{
}

double wrap_axis(double a)
{
  a = std::fmod(a + M_PI / 2.0, M_PI);
  if (a < 0.0) {
    a += M_PI;
  }
  a -= M_PI / 2.0;
  return a >= M_PI / 2.0 ? a - M_PI : a;  // 반올림 오차 대비
}

bool RegionAccumulator::inside(const Region & r, const Eigen::Vector3d & p, double margin)
{
  const double c = std::cos(r.yaw), s = std::sin(r.yaw);
  const double dx = p.x() - r.cx, dy = p.y() - r.cy;
  const double lx = c * dx + s * dy, ly = -s * dx + c * dy;
  return std::abs(lx) <= r.half_x - margin && std::abs(ly) <= r.half_y - margin;
}

void RegionAccumulator::add(const Eigen::Vector3d & p)
{
  // 1) 받침대·수거함 (기존 동작 그대로)
  for (size_t i = 0; i < regions_.size(); ++i) {
    const Region & r = regions_[i];
    if (r.kind == "floor") {
      continue;
    }
    const double dz = p.z() - r.surface_z;
    if (dz < p_.min_height || dz > p_.max_height) {
      continue;
    }
    if (inside(r, p, p_.edge_margin)) {
      points_[i].push_back(p);
      return;
    }
  }
  // 2) 바닥: 받침대·수거함 둘레(+여유) 와 막힌 곳(지도 장애물) 은 제외
  for (size_t i = 0; i < regions_.size(); ++i) {
    const Region & r = regions_[i];
    if (r.kind != "floor") {
      continue;
    }
    const double dz = p.z() - r.surface_z;
    if (dz < p_.min_height || dz > p_.floor_max_height || !inside(r, p, p_.edge_margin)) {
      continue;
    }
    for (const Region & o : regions_) {
      if (o.kind != "floor" && inside(o, p, -p_.floor_exclude_margin)) {
        return;
      }
    }
    if (floor_blocked_ && floor_blocked_(p.x(), p.y())) {
      return;
    }
    points_[i].push_back(p);
    return;
  }
}

RegionItem RegionAccumulator::make_item(const Region & r, const std::vector<Eigen::Vector3d> & pts,
  const std::vector<HeightClass> & classes, const Eigen::Vector3d & camera) const
{
  std::vector<double> zs;
  zs.reserve(pts.size());
  Eigen::Vector2d mean = Eigen::Vector2d::Zero();
  for (const auto & p : pts) {
    zs.push_back(p.z());
    mean += p.head<2>();
  }
  mean /= static_cast<double>(pts.size());
  const size_t k = std::min(zs.size() - 1, static_cast<size_t>(p_.top_percentile * (zs.size() - 1)));
  std::nth_element(zs.begin(), zs.begin() + static_cast<long>(k), zs.end());
  const double height = zs[k] - r.surface_z;

  // 시선(카메라 → 물체) 수평 방향과 그에 수직인 방향
  Eigen::Vector2d view = mean - camera.head<2>();
  if (view.norm() < 1e-6) {
    view = Eigen::Vector2d(1.0, 0.0);
  }
  view.normalize();
  const Eigen::Vector2d side(-view.y(), view.x());
  double lo = 1e9, hi = -1e9;
  Eigen::Matrix2d cov = Eigen::Matrix2d::Zero();
  for (const auto & p : pts) {
    const double t = side.dot(p.head<2>());
    lo = std::min(lo, t);
    hi = std::max(hi, t);
    const Eigen::Vector2d d = p.head<2>() - mean;
    cov += d * d.transpose();
  }

  // 주축: xy 공분산의 가장 큰 고유값의 고유벡터 (고유값은 오름차순)
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> eig(cov);
  const Eigen::Vector2d axis = eig.eigenvectors().col(1);
  double alo = 1e9, ahi = -1e9;
  for (const auto & p : pts) {
    const double t = axis.dot(p.head<2>());
    alo = std::min(alo, t);
    ahi = std::max(ahi, t);
  }

  RegionItem it;
  it.region = r.name;
  it.kind = r.kind;
  it.class_name = "unknown";
  it.height = height;
  it.width = hi - lo;
  it.axis_yaw = wrap_axis(std::atan2(axis.y(), axis.x()));
  it.length = ahi - alo;
  it.points = static_cast<int>(pts.size());
  double offset = 0.0;
  for (const auto & c : classes) {
    if (height >= c.lo && height < c.hi) {
      it.class_name = c.name;
      offset = c.center_offset;
      break;
    }
  }
  if (r.kind == "floor") {
    // 바닥: 군집 xy 무게중심 (누운 물체는 보이는 면 보정이 맞지 않으므로 하지 않는다)
    it.center = Eigen::Vector3d(mean.x(), mean.y(), r.surface_z + height / 2.0);
    return it;
  }
  // 수평 중심: 보이는 면의 가로 중간 + 시선 방향으로 offset (보이는 면은 물체 앞쪽)
  const double mid = (lo + hi) / 2.0;
  const Eigen::Vector2d on_side = mean + side * (mid - side.dot(mean));
  const Eigen::Vector2d c2 = on_side + view * offset;
  it.center = Eigen::Vector3d(c2.x(), c2.y(), r.surface_z + height / 2.0);
  return it;
}

std::vector<RegionItem> RegionAccumulator::items(
  const std::vector<HeightClass> & classes, const Eigen::Vector3d & camera) const
{
  std::vector<RegionItem> out;
  for (size_t i = 0; i < regions_.size(); ++i) {
    const auto & pts = points_[i];
    if (static_cast<int>(pts.size()) < p_.min_points) {
      continue;
    }
    const Region & r = regions_[i];
    if (r.kind != "floor") {
      out.push_back(make_item(r, pts, classes, camera));
      continue;
    }
    // 바닥: 격자 칸에 점을 나누고, 점이 있는 칸을 8-이웃으로 이어 군집을 만든다
    const double cell = std::max(1e-3, p_.floor_cluster_cell);
    std::map<std::pair<long, long>, std::vector<size_t>> grid;  // 칸 → 점 번호 (map 이라 순서가 일정)
    for (size_t j = 0; j < pts.size(); ++j) {
      grid[{static_cast<long>(std::floor(pts[j].x() / cell)), static_cast<long>(std::floor(pts[j].y() / cell))}]
      .push_back(j);
    }
    std::set<std::pair<long, long>> seen;
    for (const auto & kv : grid) {
      if (seen.count(kv.first)) {
        continue;
      }
      std::vector<Eigen::Vector3d> cluster;
      std::vector<std::pair<long, long>> stack{kv.first};
      seen.insert(kv.first);
      while (!stack.empty()) {
        const auto c = stack.back();
        stack.pop_back();
        for (const size_t j : grid.at(c)) {
          cluster.push_back(pts[j]);
        }
        for (long dx = -1; dx <= 1; ++dx) {
          for (long dy = -1; dy <= 1; ++dy) {
            const std::pair<long, long> n{c.first + dx, c.second + dy};
            if (grid.count(n) && seen.insert(n).second) {
              stack.push_back(n);
            }
          }
        }
      }
      if (static_cast<int>(cluster.size()) >= p_.min_points) {
        out.push_back(make_item(r, cluster, classes, camera));
      }
    }
  }
  return out;
}

std::optional<Region> parse_region(const std::string & spec)
{
  // 이름:종류:cx,cy,yaw_deg,half_x,half_y,surface_z
  const auto a = spec.find(':');
  const auto b = a == std::string::npos ? std::string::npos : spec.find(':', a + 1);
  if (b == std::string::npos) {
    return std::nullopt;
  }
  Region r;
  r.name = spec.substr(0, a);
  r.kind = spec.substr(a + 1, b - a - 1);
  std::stringstream ss(spec.substr(b + 1));
  std::vector<double> v;
  std::string tok;
  while (std::getline(ss, tok, ',')) {
    try {
      v.push_back(std::stod(tok));
    } catch (const std::exception &) {
      return std::nullopt;
    }
  }
  if (v.size() != 6 || r.name.empty() || (r.kind != "stand" && r.kind != "bin" && r.kind != "floor")) {
    return std::nullopt;
  }
  r.cx = v[0];
  r.cy = v[1];
  r.yaw = v[2] * M_PI / 180.0;
  r.half_x = v[3];
  r.half_y = v[4];
  r.surface_z = v[5];
  return r;
}

std::optional<HeightClass> parse_height_class(const std::string & spec)
{
  std::stringstream ss(spec);
  std::vector<std::string> parts;
  std::string tok;
  while (std::getline(ss, tok, ':')) {
    parts.push_back(tok);
  }
  if (parts.size() < 3 || parts.size() > 4 || parts[0].empty()) {
    return std::nullopt;
  }
  try {
    HeightClass c{parts[0], std::stod(parts[1]), std::stod(parts[2]), parts.size() == 4 ? std::stod(parts[3]) : 0.0};
    return c.hi > c.lo ? std::optional<HeightClass>(c) : std::nullopt;
  } catch (const std::exception &) {
    return std::nullopt;
  }
}

}  // namespace recycle_perception

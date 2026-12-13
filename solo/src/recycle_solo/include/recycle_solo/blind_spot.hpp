// 쓰레기를 못 찾았을 때 갈 사각지대 한 곳: 이번 미션에서 스캔한 자리들이 카메라로 본 바닥을 지도 위에 칠하고,
// 못 본 바닥 덩어리 중 가장 큰 것을 가장 잘 보는 설 자리를 고른다. mission_node 와 시험(blind_spot_test)이 같은 코드를 쓴다.
#pragma once

#include <cmath>
#include <cstdint>
#include <algorithm>
#include <optional>
#include <vector>

namespace recycle_solo
{
namespace blind
{

// OccupancyGrid 값 (0~100, -1 모름). 100·99 는 벽(시선을 가림), 0~98 은 바닥
struct Grid
{
  int w = 0, h = 0;
  double res = 0.05, ox = 0.0, oy = 0.0;
  std::vector<int8_t> data;
  bool in(int u, int v) const {return u >= 0 && v >= 0 && u < w && v < h;}
  int at(int u, int v) const {return data[v * w + u];}
  bool wall(int u, int v) const {return !in(u, v) || at(u, v) < 0 || at(u, v) >= 99;}
  double x(int u) const {return ox + (u + 0.5) * res;}
  double y(int v) const {return oy + (v + 0.5) * res;}
};

struct Pose {double x, y, yaw;};

struct Params
{
  double fov_half = 120.0 * M_PI / 180.0;  // 스캔은 팔을 앞 ±120° 로 돌며 본다
  double min_r = 0.36;                      // 차체 앞 0.36 m 안은 못 본다
  double max_r = 1.5;                       // 이보다 먼 바닥은 본 것으로 치지 않는다
  double stand_clear = 0.30;                // 설 자리: 벽에서 이만큼 (차체 뒤 모서리 0.26 m + 여유, turn_clearance 와 같게)
  double min_area = 0.04;                   // 못 본 덩어리가 이보다 작으면 (m², 0.2 m 사방) 갈 필요 없음
  double step = 0.10;                       // 설 자리 후보 간격
};

struct Result
{
  Pose stand;           // 설 자리 (yaw = 덩어리 가운데를 봄)
  double cx, cy;        // 못 본 덩어리 가운데
  int cells, visible;   // 덩어리 칸 수, 설 자리에서 보이는 칸 수
};

// (x0,y0) 에서 칸 (u,v) 가 벽에 안 가리고 보이는지 (바닥 칸이면 그 칸 자체는 통과)
inline bool sight(const Grid & g, double x0, double y0, int u, int v)
{
  const double x1 = g.x(u), y1 = g.y(v);
  const int n = static_cast<int>(std::ceil(std::hypot(x1 - x0, y1 - y0) / (0.5 * g.res)));
  for (int i = 1; i < n; ++i) {
    const double t = static_cast<double>(i) / n;
    const int cu = static_cast<int>(std::floor((x0 + t * (x1 - x0) - g.ox) / g.res));
    const int cv = static_cast<int>(std::floor((y0 + t * (y1 - y0) - g.oy) / g.res));
    if ((cu != u || cv != v) && g.wall(cu, cv)) {
      return false;
    }
  }
  return true;
}

inline bool sees(const Grid & g, const Pose & p, int u, int v, const Params & q)
{
  const double dx = g.x(u) - p.x, dy = g.y(v) - p.y, r = std::hypot(dx, dy);
  if (r < q.min_r || r > q.max_r) {
    return false;
  }
  if (std::abs(std::remainder(std::atan2(dy, dx) - p.yaw, 2 * M_PI)) > q.fov_half) {
    return false;
  }
  return sight(g, p.x, p.y, u, v);
}

// 못 본 가장 큰 바닥 덩어리와 그걸 가장 많이 보는 설 자리 (같으면 robot 에 가까운 곳). 갈 곳이 없으면 nullopt
inline std::optional<Result> find(const Grid & g, const std::vector<Pose> & scans, const Pose & robot, const Params & q = {})
{
  const int n = g.w * g.h;
  std::vector<uint8_t> unseen(n, 0);
  for (int v = 0; v < g.h; ++v) {
    for (int u = 0; u < g.w; ++u) {
      if (g.wall(u, v)) {continue;}
      bool seen = false;
      for (const auto & s : scans) {
        if (sees(g, s, u, v, q)) {seen = true; break;}
      }
      unseen[v * g.w + u] = !seen;
    }
  }
  // 4 이웃 덩어리 중 가장 큰 것
  std::vector<int> label(n, -1), best;
  for (int i = 0; i < n; ++i) {
    if (!unseen[i] || label[i] >= 0) {continue;}
    std::vector<int> comp{i};
    label[i] = i;
    for (size_t k = 0; k < comp.size(); ++k) {
      const int u = comp[k] % g.w, v = comp[k] / g.w;
      const int nb[4][2] = {{u + 1, v}, {u - 1, v}, {u, v + 1}, {u, v - 1}};
      for (const auto & c : nb) {
        if (!g.in(c[0], c[1])) {continue;}
        const int j = c[1] * g.w + c[0];
        if (unseen[j] && label[j] < 0) {label[j] = i; comp.push_back(j);}
      }
    }
    if (comp.size() > best.size()) {best.swap(comp);}
  }
  if (best.size() * g.res * g.res < q.min_area) {
    return std::nullopt;
  }
  double cx = 0, cy = 0;
  for (int i : best) {cx += g.x(i % g.w); cy += g.y(i / g.w);}
  cx /= best.size();
  cy /= best.size();
  // 벽에서 stand_clear 안 칸은 설 자리로 안 쓴다
  const int rc = static_cast<int>(std::ceil(q.stand_clear / g.res));
  const auto clear = [&](double x, double y) {
      const int u0 = static_cast<int>(std::floor((x - g.ox) / g.res)), v0 = static_cast<int>(std::floor((y - g.oy) / g.res));
      for (int dv = -rc; dv <= rc; ++dv) {
        for (int du = -rc; du <= rc; ++du) {
          if (std::hypot(du, dv) * g.res <= q.stand_clear && g.wall(u0 + du, v0 + dv)) {return false;}
        }
      }
      return true;
    };
  std::vector<Result> cand;
  int most = 0;
  for (double y = g.oy + q.step / 2; y < g.oy + g.h * g.res; y += q.step) {
    for (double x = g.ox + q.step / 2; x < g.ox + g.w * g.res; x += q.step) {
      if (!clear(x, y)) {continue;}
      const Pose p{x, y, std::atan2(cy - y, cx - x)};
      int vis = 0;
      for (int i : best) {vis += sees(g, p, i % g.w, i / g.w, q);}
      if (vis > 0) {
        cand.push_back(Result{p, cx, cy, static_cast<int>(best.size()), vis});
        most = std::max(most, vis);
      }
    }
  }
  // 주행 시간을 줄이려고 가장 많이 보는 자리의 80 % 이상 보는 자리 중 로봇에 가장 가까운 곳
  std::optional<Result> out;
  double out_d = 0;
  for (const auto & c : cand) {
    const double d = std::hypot(c.stand.x - robot.x, c.stand.y - robot.y);
    if (c.visible >= 0.8 * most && (!out || d < out_d)) {
      out = c;
      out_d = d;
    }
  }
  return out;
}

}  // namespace blind
}  // namespace recycle_solo

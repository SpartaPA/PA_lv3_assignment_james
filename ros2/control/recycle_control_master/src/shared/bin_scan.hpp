// 수거함 입구를 라이다로 다시 맞춘다 (12-09 실물: 태그로 구한 가운데가 몇 cm 어긋나면 수거함 벽에 떨어뜨림).
// 넣기 점 t (base_footprint) 쪽을 바라보는 방향 u 에서, t 앞쪽 창 안의 스캔 점 중 가장 가까운 면 = 수거함 앞면.
// 앞면 점들의 좌우 끝 (양 끝면) 가운데로 좌우를 고치고, 앞뒤는 앞면 + half_depth 로 하되 ±max_shift_along 로 제한.
// 앞면 점이 적거나 폭이 수거함답지 않으면 그대로 (found = false)
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

namespace recycle_mission
{

struct BinScanFit
{
  bool found = false;
  double x = 0.0, y = 0.0;   // 고친 넣기 점 (base_footprint)
  double width = 0.0;        // 앞면 폭
  std::string note;
};

struct BinScanParams
{
  double lateral_window = 0.30;   // t 좌우 이만큼 안의 점
  double ahead = 0.30;            // t 보다 이만큼 앞 (로봇 쪽) 까지
  double behind = 0.05;           // t 보다 이만큼 뒤까지
  double face_band = 0.03;        // 앞면으로 볼 두께
  double min_width = 0.15, max_width = 0.50;
  int min_points = 6;
  double half_depth = 0.11;       // 앞면 → 입구 가운데
  double max_shift_along = 0.05;
  double max_shift_lateral = 0.12;
};

inline BinScanFit fit_bin_from_scan(const std::vector<std::pair<double, double>> & pts, double tx, double ty,
  const BinScanParams & q = BinScanParams{})
{
  BinScanFit f;
  f.x = tx;
  f.y = ty;
  const double n = std::hypot(tx, ty);
  if (n < 1e-6) {
    f.note = "넣기 점이 차체 위";
    return f;
  }
  const double ux = tx / n, uy = ty / n, vx = -uy, vy = ux;
  std::vector<std::pair<double, double>> win;  // (along, lateral) — along < 0 = 로봇 쪽
  for (const auto & p : pts) {
    const double dx = p.first - tx, dy = p.second - ty;
    const double a = ux * dx + uy * dy, l = vx * dx + vy * dy;
    if (std::abs(l) <= q.lateral_window && a >= -q.ahead && a <= q.behind) {
      win.push_back({a, l});
    }
  }
  if (static_cast<int>(win.size()) < q.min_points) {
    f.note = "라이다 점 " + std::to_string(win.size()) + " 개 — 그대로";
    return f;
  }
  std::vector<double> along;
  for (const auto & w : win) {along.push_back(w.first); }
  std::nth_element(along.begin(), along.begin() + along.size() / 5, along.end());
  const double face = along[along.size() / 5];  // 가장 가까운 면 (튀는 점 20 % 무시)
  double lmin = 1e9, lmax = -1e9;
  int k = 0;
  for (const auto & w : win) {
    if (std::abs(w.first - face) <= q.face_band) {
      lmin = std::min(lmin, w.second);
      lmax = std::max(lmax, w.second);
      ++k;
    }
  }
  f.width = lmax - lmin;
  char buf[200];
  if (k < q.min_points || f.width < q.min_width || f.width > q.max_width) {
    std::snprintf(buf, sizeof(buf), "앞면 점 %d 개, 폭 %.2f m — 수거함 아님, 그대로", k, f.width);
    f.note = buf;
    return f;
  }
  const double dl = std::clamp((lmin + lmax) / 2.0, -q.max_shift_lateral, q.max_shift_lateral);
  const double da = std::clamp(face + q.half_depth, -q.max_shift_along, q.max_shift_along);
  f.found = true;
  f.x = tx + ux * da + vx * dl;
  f.y = ty + uy * da + vy * dl;
  std::snprintf(buf, sizeof(buf), "라이다 수거함 앞면 %.2f m 앞, 폭 %.2f m (%d 점) → 넣기 점 좌우 %+.3f, 앞뒤 %+.3f m", -face, f.width,
    k, dl, da);
  f.note = buf;
  return f;
}

}  // namespace recycle_mission

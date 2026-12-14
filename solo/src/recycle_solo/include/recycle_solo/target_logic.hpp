// 미션의 대상 고르기 판단 (Lens-0 탐지 ↔ 깊이 덩어리, 장애물 목록). mission_node 와 시험(target_logic_test)이 같은 코드를 쓴다.
// 점 타입은 .x .y 가 있으면 된다 (mission_node 의 Item 등).
#pragma once

#include <algorithm>
#include <cmath>
#include <optional>
#include <string>
#include <vector>

namespace recycle_solo
{
namespace target
{

template<typename P, typename Q>
double dist(const P & a, const Q & b) {return std::hypot(a.x - b.x, a.y - b.y);}

// 같은 종류가 이미 받은 것과 radius 안이면 같은 물체 (12-12 22:30: 페트 하나를 0.16 m 떨어진 두 대상으로 셈)
template<typename P>
bool sameObject(
  const P & p, const std::string & cls, const std::vector<P> & accepted, const std::vector<std::string> & classes,
  double radius = 0.3)
{
  for (size_t k = 0; k < accepted.size(); ++k) {
    if (classes[k] == cls && dist(accepted[k], p) < radius) {
      return true;
    }
  }
  return false;
}

// Lens-0 대상 v 가 쓸 깊이 덩어리: radius 안에서 v 에 가장 가까운 것, 단 그 덩어리에 v 보다 가까운 다른 Lens-0 탐지가
// (종류 상관없이) 있으면 그 탐지의 것이라 안 붙인다 (12-13 01:52: 페트 덩어리를 0.36 m 떨어진 캔 탐지에 붙임)
template<typename P, typename L>
std::optional<P> snapToDepth(const P & v, const std::vector<P> & known, const std::vector<L> & lens_all, double radius)
{
  std::optional<P> near;
  for (const auto & k : known) {
    const double d = dist(k, v);
    if (d >= radius || (near && d >= dist(*near, v))) {
      continue;
    }
    const bool closest = std::none_of(lens_all.begin(), lens_all.end(),
        [&](const L & o) {return dist(k, o) < d - 1e-6;});
    if (closest) {
      near = k;
    }
  }
  return near;
}

// 장애물로 쓸 목록: 물체마다 위치 하나. 깊이로 잰 것(known) 우선, 주행 중 본 것(seen)은 0.15 m 안 겹치면 빼고,
// Lens-0 기록(대상·합친 탐지)은 0.3 m 안에 이미 있으면 뺌 (12-13 01:27: 같은 페트가 두 점으로 들어가 접근 자리를 막음)
template<typename P>
std::vector<P> oneItemPerObject(
  const std::vector<P> & known, const std::vector<P> & seen, const std::vector<P> & lens_targets,
  const std::vector<P> & lens_dups)
{
  std::vector<P> all = known;
  const auto add = [&](const std::vector<P> & list, double radius) {
      for (const auto & v : list) {
        if (std::none_of(all.begin(), all.end(), [&](const P & k) {return dist(k, v) < radius;})) {
          all.push_back(v);
        }
      }
    };
  add(seen, 0.15);
  add(lens_targets, 0.3);
  add(lens_dups, 0.3);
  return all;
}

// 수거함 입구 앞(radius 안)인가 — 수거함 상자 아래쪽을 쓰레기로 본 적 있음 (12-13 01:54)
template<typename P, typename B>
bool nearBin(const P & p, const std::vector<B> & bins, double radius = 0.35)
{
  return std::any_of(bins.begin(), bins.end(), [&](const B & b) {return dist(p, b) < radius;});
}

}  // namespace target
}  // namespace recycle_solo

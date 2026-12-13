// 차체 외곽은 여기 한 곳 (base_footprint 기준 [m], 실측 + kPad). kPad 는 navigation.launch.py footprint_padding 과 같게. 회전·직진 감시, 접근 방향 고르기가 같이 쓴다.
// Nav2 는 nav2_params.yaml footprint (consider_footprint=false 라 원으로 근사: 반지름 = 반폭).
#pragma once
#include <cmath>

namespace recycle_control
{
constexpr double kPad = 0.01;
constexpr double kFront = 0.15 + kPad, kRear = 0.19 + kPad, kHalf = 0.15 + kPad, kLidarX = -0.024;
inline bool in_body(double x, double y, double front_extra = 0.0)
{
  return x > -kRear && x < kFront + front_extra && std::abs(y) < kHalf;
}
}  // namespace recycle_control

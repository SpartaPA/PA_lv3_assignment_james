#include <gtest/gtest.h>

#include <cmath>

#include "shared/turn_direction.hpp"

using recycle_control::kTurnNearRad;
using recycle_control::turn_direction;

namespace
{
double wrap(double a) {return std::atan2(std::sin(a), std::cos(a));}

// base_motion 과 같은 규칙으로 제자리 회전을 흉내 낸다: 제어기는 짧은 쪽 부호 × min(|err|·k, w_max), 한 tick dt.
// 돌아간 누적 각을 돌려준다
double simulate(double yaw, double target, double first_dir, double w_max, double dt)
{
  double turned = 0.0, turn_dir = first_dir;
  bool near = false;
  for (int k = 0; k < 2000; ++k) {
    const double err = wrap(target - yaw);
    if (std::abs(err) < 0.02) {break;}
    const double cmd_w = std::copysign(std::min(std::abs(err) * 3.0, w_max), err);
    if (std::abs(err) < kTurnNearRad) {near = true;}
    const double w = turn_direction(turn_dir, near, cmd_w) * std::abs(cmd_w);
    // 큰 tick 한 번에 목표를 지나치게: 실제 회전량을 1.5 배 (odom 지연·관성 흉내)
    yaw = wrap(yaw + w * dt * 1.5);
    turned += std::abs(w * dt * 1.5);
  }
  return turned;
}
}  // namespace

TEST(TurnDirection, FollowsFixedDirectionUntilNear)
{
  EXPECT_EQ(turn_direction(-1.0, false, +0.5), -1.0);  // 벽 때문에 고른 긴 쪽 유지
  EXPECT_EQ(turn_direction(+1.0, true, -0.5), -1.0);   // 근처에 닿은 뒤 지나침 → 되돌아감
}

// 12-10 시뮬: 시작 0.39 rad, 목표 +35° 쪽, 1 rad/s 에서 지나친 뒤 같은 방향으로 +395° 돌았다
TEST(TurnDirection, OvershootDoesNotSpinFullTurn)
{
  const double yaw0 = 0.39, target = yaw0 + 35.0 * M_PI / 180.0;
  const double turned = simulate(yaw0, target, +1.0, 1.0, 0.3);
  EXPECT_LT(turned, M_PI) << "누적 회전 " << turned << " rad";
}

// 벽 때문에 긴 쪽을 고르면 근처에 갈 때까지 긴 쪽으로 돈다 (짧은 쪽으로 바로 돌아오지 않음)
TEST(TurnDirection, ForcedLongWayStaysLong)
{
  const double yaw0 = 0.0, target = 0.6;  // 짧은 쪽 +0.6, 긴 쪽 −(2π−0.6)
  const double turned = simulate(yaw0, target, -1.0, 1.0, 0.05);
  EXPECT_GT(turned, 2.0 * M_PI - 0.6 - 0.1);
  EXPECT_LT(turned, 2.0 * M_PI);
}

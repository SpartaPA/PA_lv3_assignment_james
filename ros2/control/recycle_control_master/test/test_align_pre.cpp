#include <gtest/gtest.h>

#include <cmath>

#include "shared/align_pre.hpp"

using recycle_control::pre_leg;
using recycle_control::PreLeg;

// 12-10 시뮬: 물체 앞 0.30 m 에 섬, 목표 g 는 앞 0.11 m, pre = g 에서 0.4 m 뒤 → 지금보다 0.29 m 뒤
TEST(AlignPre, PreBehindIsReverse)
{
  EXPECT_EQ(pre_leg(0.0, 0.0, 0.11 - 0.4, 0.0, 0.0), PreLeg::REVERSE);
}

TEST(AlignPre, PreAheadIsForward)
{
  EXPECT_EQ(pre_leg(0.0, 0.0, 0.3, 0.05, 0.0), PreLeg::FORWARD);
}

TEST(AlignPre, PreAtHereIsSkipped)
{
  EXPECT_EQ(pre_leg(1.0, 1.0, 1.01, 1.01, M_PI / 2), PreLeg::SKIP);
}

TEST(AlignPre, BehindAlongGoalHeadingNotWorldX)
{
  // 목표 방향 +y (90°): pre 가 y 로 뒤면 후진, x 로 비켜 있어도 앞뒤는 목표 방향 기준
  EXPECT_EQ(pre_leg(0.0, 0.0, 0.2, -0.3, M_PI / 2), PreLeg::REVERSE);
  EXPECT_EQ(pre_leg(0.0, 0.0, -0.2, 0.3, M_PI / 2), PreLeg::FORWARD);
}

#include <gtest/gtest.h>

#include <array>
#include <cmath>

#include "turtlebot3_manipulation_hardware/startup_recover.hpp"

using robotis::turtlebot3_manipulation_hardware::JointBounds;
using robotis::turtlebot3_manipulation_hardware::plan_startup_recover;
using robotis::turtlebot3_manipulation_hardware::RecoverParams;

namespace
{
// open_manipulator_x.urdf.xacro 의 한계 (joint4 하한은 매크로 기본값)
const std::array<JointBounds, 4> kBounds{{
  {true, -M_PI * 0.9, M_PI * 0.9},
  {true, -M_PI * 0.57, M_PI * 0.5},
  {true, -M_PI * 0.3, M_PI * 0.44},
  {true, -M_PI * 0.57, M_PI * 0.65},
}};
}  // namespace

TEST(StartupRecover, InBoundsDoesNothing)
{
  const auto plan = plan_startup_recover({0.0, -1.0, 0.7, 0.3}, kBounds, RecoverParams{});
  EXPECT_TRUE(plan.error.empty());
  EXPECT_TRUE(plan.steps.empty());
}

TEST(StartupRecover, MeasuredRestPoseLiftsJoint2ThenJoint3)
{
  // 12-02 실물 /joint_states (토크 OFF 휴식 자세)
  const auto plan = plan_startup_recover(
    {-0.073631, -2.066272, 1.517107, 0.719437}, kBounds, RecoverParams{});
  ASSERT_TRUE(plan.error.empty()) << plan.error;
  ASSERT_EQ(plan.steps.size(), 2u);
  EXPECT_EQ(plan.steps[0].joint, 1u);
  EXPECT_NEAR(plan.steps[0].target, -M_PI * 0.57 + 0.10, 1e-9);
  EXPECT_EQ(plan.steps[1].joint, 2u);
  EXPECT_NEAR(plan.steps[1].target, M_PI * 0.44 - 0.10, 1e-9);
}

TEST(StartupRecover, TargetsAreInsideLimitsByMargin)
{
  RecoverParams p;
  p.margin = 0.05;
  const auto plan = plan_startup_recover({3.0, -2.0, 1.5, 2.2}, kBounds, p);
  ASSERT_TRUE(plan.error.empty()) << plan.error;
  for (const auto & s : plan.steps) {
    EXPECT_GE(s.target, kBounds[s.joint].lower + p.margin - 1e-12);
    EXPECT_LE(s.target, kBounds[s.joint].upper - p.margin + 1e-12);
  }
}

TEST(StartupRecover, OrderIsJoint2Joint3Joint4Joint1)
{
  const auto plan = plan_startup_recover({3.0, -2.0, 1.5, 2.2}, kBounds, RecoverParams{});
  ASSERT_TRUE(plan.error.empty()) << plan.error;
  ASSERT_EQ(plan.steps.size(), 4u);
  EXPECT_EQ(plan.steps[0].joint, 1u);
  EXPECT_EQ(plan.steps[1].joint, 2u);
  EXPECT_EQ(plan.steps[2].joint, 3u);
  EXPECT_EQ(plan.steps[3].joint, 0u);
}

TEST(StartupRecover, LargeExcursionRefusesWithoutSteps)
{
  // joint2 가 한계보다 0.6 rad 밖: 영점·센서 이상일 수 있으므로 아무것도 움직이지 않음
  const auto plan = plan_startup_recover(
    {0.0, -M_PI * 0.57 - 0.6, 1.5, 0.0}, kBounds, RecoverParams{});
  EXPECT_FALSE(plan.error.empty());
  EXPECT_TRUE(plan.steps.empty());
}

TEST(StartupRecover, NonFiniteRefuses)
{
  const auto plan = plan_startup_recover({0.0, NAN, 0.0, 0.0}, kBounds, RecoverParams{});
  EXPECT_TRUE(plan.steps.empty());
  // NaN 은 범위 비교가 false 라 범위 밖으로 잡혀 거부되어야 함
  EXPECT_FALSE(plan.error.empty());
}

TEST(StartupRecover, MissingLimitsAreSkipped)
{
  std::array<JointBounds, 4> b = kBounds;
  b[1].valid = false;
  const auto plan = plan_startup_recover({0.0, -2.07, 0.0, 0.0}, b, RecoverParams{});
  EXPECT_TRUE(plan.error.empty());
  EXPECT_TRUE(plan.steps.empty());
}

TEST(StartupRecover, BadParamsRefuse)
{
  RecoverParams p;
  p.margin = -0.1;
  EXPECT_FALSE(plan_startup_recover({0.0, -2.07, 0.0, 0.0}, kBounds, p).error.empty());
  p.margin = 2.0;  // joint3 범위 (≈2.32 rad) 보다 두 배 여유가 큼
  EXPECT_FALSE(plan_startup_recover({0.0, 0.0, 1.5, 0.0}, kBounds, p).error.empty());
}

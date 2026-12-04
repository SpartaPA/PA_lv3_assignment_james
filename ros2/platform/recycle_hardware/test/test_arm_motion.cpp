#include <gtest/gtest.h>

#include <cmath>

#include "recycle_hardware/arm_motion.hpp"

using robotis::recycle_hardware::ArmPose;
using robotis::recycle_hardware::find_wrapped_joint;
using robotis::recycle_hardware::kReturnLimit;
using robotis::recycle_hardware::lift_target;
using robotis::recycle_hardware::LiftBounds;
using robotis::recycle_hardware::max_joint_error;
using robotis::recycle_hardware::return_target;
using robotis::recycle_hardware::smooth_pose;
using robotis::recycle_hardware::smooth_step_count;

TEST(ArmMotion, WrappedJointFound)
{
  EXPECT_EQ(find_wrapped_joint({0.0, -2.0, 1.5, 0.7}), -1);
  // 12-02 실물: joint1 3.24 rad
  EXPECT_EQ(find_wrapped_joint({3.24, 0.0, 0.0, 0.0}), 0);
  EXPECT_EQ(find_wrapped_joint({0.0, 0.0, 0.0, -3.2}), 3);
}

TEST(ArmMotion, ReturnTargetClampsOnlyBeyondLimit)
{
  const ArmPose start{3.12, -2.085, 1.517, -3.13};
  const ArmPose target = return_target(start);
  EXPECT_DOUBLE_EQ(target[0], kReturnLimit);
  EXPECT_DOUBLE_EQ(target[1], -2.085);
  EXPECT_DOUBLE_EQ(target[2], 1.517);
  EXPECT_DOUBLE_EQ(target[3], -kReturnLimit);
}

TEST(ArmMotion, LiftRaisesOnlyFoldedJoints)
{
  // 12-04 실물 휴식 자세: joint2·joint3 만 기준까지 옮기고 joint1·joint4 는 그대로
  const ArmPose rest{-3.116, -2.065, 1.485, 0.726};
  const ArmPose lifted = lift_target(rest, LiftBounds{});
  EXPECT_DOUBLE_EQ(lifted[0], -3.116);
  EXPECT_DOUBLE_EQ(lifted[1], -1.74);
  EXPECT_DOUBLE_EQ(lifted[2], 1.33);
  EXPECT_DOUBLE_EQ(lifted[3], 0.726);

  // 이미 들려 있으면 움직이지 않는다
  const ArmPose raised{0.0, -1.0, 0.5, 0.0};
  EXPECT_EQ(lift_target(raised, LiftBounds{}), raised);
}

TEST(ArmMotion, StepCountFollowsLargestMove)
{
  const ArmPose zero{};
  // 움직일 필요 없음
  EXPECT_EQ(smooth_step_count(zero, zero), 0);
  EXPECT_EQ(smooth_step_count(zero, {0.0005, 0.0, 0.0, 0.0}), 0);
  // 작은 이동도 최소 1.5 s (75 걸음)
  EXPECT_EQ(smooth_step_count(zero, {0.1, 0.0, 0.0, 0.0}), 75);
  // 0.6 rad / 0.3 rad/s = 2.0 s (100 걸음)
  EXPECT_EQ(smooth_step_count(zero, {0.2, -0.6, 0.0, 0.0}), 100);
  // 큰 이동도 최대 3.0 s (150 걸음)
  EXPECT_EQ(smooth_step_count(zero, {0.0, 0.0, 2.0, 0.0}), 150);
}

TEST(ArmMotion, SmoothPoseStartsSlowAndEndsAtTarget)
{
  const ArmPose from{0.0, -2.0, 1.5, 0.0};
  const ArmPose to{0.5, -1.0, 0.5, 1.0};
  const int steps = smooth_step_count(from, to);
  ASSERT_GT(steps, 0);

  const ArmPose last = smooth_pose(from, to, steps, steps);
  EXPECT_LT(max_joint_error(last, to), 1e-12);

  const ArmPose middle = smooth_pose(from, to, steps / 2, steps);
  EXPECT_NEAR(middle[1], -1.5, 0.02);

  // 첫 걸음은 가운데 걸음보다 훨씬 작게 움직인다 (코사인 보간)
  const double first_move = max_joint_error(from, smooth_pose(from, to, 1, steps));
  const double middle_move = max_joint_error(
    smooth_pose(from, to, steps / 2, steps), smooth_pose(from, to, steps / 2 + 1, steps));
  EXPECT_LT(first_move, middle_move * 0.1);
}

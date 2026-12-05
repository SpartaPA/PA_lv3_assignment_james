#include <gtest/gtest.h>

#include <memory>

#include "recycle_kinematics/arm_kinematics.hpp"
#include "recycle_manipulation/grasp_state.hpp"

using namespace recycle_manipulation;
using recycle_kinematics::RobotModel;
using recycle_kinematics::finger_gap;

namespace
{
// arm_task_server 기본값과 같게 (URDF gripper_left_joint 한계 −0.010 ~ 0.019)
constexpr double kLower = -0.003;  // 팀 URDF(12-02) gripper_left_joint 한계
constexpr double kUpper = 0.020;
constexpr double kOpen = kUpper - 0.001;
constexpr double kClose = kLower + 0.001;
const EmptyHandParams kParams{kLower, 0.004, 0.008};
}  // namespace

TEST(GripperStillOpen, OpenAndClosed)
{
  EXPECT_TRUE(gripper_still_open(kOpen, kOpen, kClose));    // 완전히 열림
  EXPECT_TRUE(gripper_still_open(kUpper, kOpen, kClose));
  EXPECT_FALSE(gripper_still_open(kClose, kOpen, kClose));  // 끝까지 닫힘
  EXPECT_FALSE(gripper_still_open(0.0, kOpen, kClose));     // 물체에 막혀 중간에 멈춤
}

TEST(GripperStillOpen, ThresholdEdge)
{
  const double edge = kOpen - 0.1 * (kOpen - kClose);  // 열기·닫기 거리의 10 %
  EXPECT_TRUE(gripper_still_open(edge, kOpen, kClose));
  EXPECT_TRUE(gripper_still_open(edge + 1e-6, kOpen, kClose));
  EXPECT_FALSE(gripper_still_open(edge - 1e-6, kOpen, kClose));
}

TEST(MirrorGripper, ReversedRobotMapsToUrdfConvention)
{
  // pa05 (2026-12-05 실측, 한계 −0.015 ~ 0.020): −0.014 = 끝까지 열림, 0.014 = 빈손으로 끝까지 닫힘
  constexpr double lo = -0.015, hi = 0.020;
  EXPECT_DOUBLE_EQ(mirror_gripper(0.007, lo, hi, false), 0.007);           // 안 뒤집으면 그대로
  EXPECT_NEAR(mirror_gripper(-0.014, lo, hi, true), 0.019, 1e-12);         // 실물 열림 → URDF 상한 쪽(열림)
  EXPECT_NEAR(mirror_gripper(0.014, lo, hi, true), -0.009, 1e-12);         // 실물 닫힘 → URDF 하한 쪽(닫힘)
  EXPECT_NEAR(mirror_gripper(mirror_gripper(0.003, lo, hi, true), lo, hi, true), 0.003, 1e-12);  // 두 번 = 원래
  // 열기 명령(URDF 상한 − 0.001)은 실물 하한 + 0.001 로 나간다 → 한계 안
  EXPECT_NEAR(mirror_gripper(hi - 0.001, lo, hi, true), lo + 0.001, 1e-12);
}

TEST(FingerFace, DepthBands)
{
  // 팀 URDF Onshape 손가락 (CAD): 패드 −37.6 mm, 4.5 cm 부터 −43.4 mm, 5.5 cm 부터(뿌리) −51 mm
  EXPECT_DOUBLE_EQ(finger_face_offset(0.0), -0.0376);
  EXPECT_DOUBLE_EQ(finger_face_offset(0.0449), -0.0376);
  EXPECT_DOUBLE_EQ(finger_face_offset(0.045), -0.0434);
  EXPECT_DOUBLE_EQ(finger_face_offset(0.0549), -0.0434);
  EXPECT_DOUBLE_EQ(finger_face_offset(0.055), -0.051);
}

TEST(EmptyHand, UnknownWidthUsesClosedPosition)
{
  // 폭을 모르면 하한 + empty_threshold 이하일 때 빈손
  EXPECT_TRUE(check_empty_hand(kLower, 0.0, 0.0, std::nullopt, kParams).empty);
  EXPECT_TRUE(check_empty_hand(kLower + 0.004, 0.0, 0.0, std::nullopt, kParams).empty);
  EXPECT_FALSE(check_empty_hand(kLower + 0.004 + 1e-6, 0.0, 0.0, std::nullopt, kParams).empty);
  EXPECT_FALSE(check_empty_hand(kOpen, 0.0, 0.0, std::nullopt, kParams).empty);
  // 폭이 있어도 모델(간격)이 없으면 같은 판정
  const auto r = check_empty_hand(kLower, 0.05, 0.0, std::nullopt, kParams);
  EXPECT_TRUE(r.empty);
  EXPECT_FALSE(r.by_width);
  // 간격이 있어도 폭이 0 이면 같은 판정
  EXPECT_FALSE(check_empty_hand(0.0, 0.0, 0.0, 0.1, kParams).by_width);
}

TEST(EmptyHand, WidthEdge)
{
  // 깊이 0 → 손끝 패드 −37.6 mm. 안쪽 간격 = gap − 0.0376, 빈손 = 안쪽 간격 < 폭 − 0.008
  const double width = 0.05;
  const double edge_gap = width - 0.008 + 0.0376;  // 안쪽 간격이 정확히 폭 − 허용치
  auto r = check_empty_hand(0.0, width, 0.0, edge_gap, kParams);
  EXPECT_TRUE(r.by_width);
  EXPECT_NEAR(r.inner_gap, width - 0.008, 1e-12);
  EXPECT_FALSE(r.empty);  // 경계는 쥠 (엄격한 <)
  EXPECT_TRUE(check_empty_hand(0.0, width, 0.0, edge_gap - 1e-6, kParams).empty);
  EXPECT_FALSE(check_empty_hand(0.0, width, 0.0, edge_gap + 1e-6, kParams).empty);
  // 깊이에 따라 안쪽 면이 바뀐다: 같은 간격이라도 뿌리 쪽(−51 mm)이면 빈손
  EXPECT_TRUE(check_empty_hand(0.0, width, 0.06, edge_gap, kParams).empty);
}

class EmptyHandModel : public ::testing::Test
{
protected:
  void SetUp() override {model = std::make_unique<RobotModel>(RobotModel::from_urdf_file(TEST_URDF));}
  // 안쪽 간격(깊이 depth)이 inner 가 되는 그리퍼 값 (이분법, 간격은 q 에 대해 단조)
  double grip_for_inner_gap(double inner, double depth) const
  {
    double lo = kLower, hi = kUpper;
    for (int i = 0; i < 60; ++i) {
      const double mid = 0.5 * (lo + hi);
      (finger_gap(*model, mid) + finger_face_offset(depth) < inner ? lo : hi) = mid;
    }
    return 0.5 * (lo + hi);
  }
  std::unique_ptr<RobotModel> model;
};

TEST_F(EmptyHandModel, GapGrowsWithOpening)
{
  EXPECT_LT(finger_gap(*model, kLower), finger_gap(*model, kUpper));
}

TEST_F(EmptyHandModel, FullyOpenIsNotEmpty)
{
  // 완전히 열린 채: 빈손 판정은 아님 (닫히지 않음은 gripper_still_open 이 따로 잡는다)
  EXPECT_TRUE(gripper_still_open(kOpen, kOpen, kClose));
  EXPECT_FALSE(check_empty_hand(kOpen, 0.03, 0.0, model.get(), kParams).empty);
}

TEST_F(EmptyHandModel, ClosedOnObjectIsHolding)
{
  // 폭 30 mm 물체를 손가락 중간(깊이 30 mm)으로 쥐고 2 mm 눌림
  const double width = 0.03, depth = 0.03;
  const double grip = grip_for_inner_gap(width - 0.002, depth);
  ASSERT_GT(grip, kLower + 0.001);
  ASSERT_LT(grip, kUpper - 0.001);
  EXPECT_FALSE(gripper_still_open(grip, kOpen, kClose));
  const auto r = check_empty_hand(grip, width, depth, model.get(), kParams);
  EXPECT_TRUE(r.by_width);
  EXPECT_NEAR(r.inner_gap, width - 0.002, 1e-6);
  EXPECT_FALSE(r.empty);
}

TEST_F(EmptyHandModel, ClosedFullyIsEmpty)
{
  // 물체 없이 끝까지 닫힘: 폭을 알든 모르든 빈손
  EXPECT_FALSE(gripper_still_open(kLower, kOpen, kClose));
  EXPECT_TRUE(check_empty_hand(kLower, 0.03, 0.03, model.get(), kParams).empty);
  EXPECT_TRUE(check_empty_hand(kLower, 0.0, 0.0, model.get(), kParams).empty);
  EXPECT_TRUE(check_empty_hand(kLower, 0.03, 0.03, nullptr, kParams).empty);
}

TEST_F(EmptyHandModel, WidthToleranceEdgeWithModel)
{
  const double width = 0.03, depth = 0.03;
  const double edge = grip_for_inner_gap(width - kParams.width_tolerance, depth);
  EXPECT_FALSE(check_empty_hand(edge + 1e-5, width, depth, model.get(), kParams).empty);
  EXPECT_TRUE(check_empty_hand(edge - 1e-5, width, depth, model.get(), kParams).empty);
}

TEST(HoldingTracker, Debounce)
{
  HoldingTracker t(3);
  EXPECT_FALSE(t.holding());
  EXPECT_FALSE(t.update(true));  // 쥐지 않았으면 아무 일 없음
  EXPECT_FALSE(t.holding());

  t.grasped(0.03, 0.02);
  EXPECT_TRUE(t.holding());
  EXPECT_DOUBLE_EQ(t.width(), 0.03);
  EXPECT_DOUBLE_EQ(t.depth(), 0.02);
  EXPECT_FALSE(t.update(true));
  EXPECT_FALSE(t.update(true));
  EXPECT_FALSE(t.update(false));  // 연속이 끊기면 처음부터
  EXPECT_EQ(t.empty_count(), 0);
  EXPECT_FALSE(t.update(true));
  EXPECT_FALSE(t.update(true));
  EXPECT_TRUE(t.holding());
  EXPECT_TRUE(t.update(true));  // 3 번 연속 → false 로 바뀜
  EXPECT_FALSE(t.holding());
  EXPECT_FALSE(t.update(true));  // 이미 false
}

TEST(HoldingTracker, ReleaseAndMinimumDebounce)
{
  HoldingTracker t(0);  // 1 미만은 1 로
  t.grasped(0.0, 0.0);
  EXPECT_TRUE(t.update(true));
  t.grasped(0.0, 0.0);
  t.released();
  EXPECT_FALSE(t.holding());
}

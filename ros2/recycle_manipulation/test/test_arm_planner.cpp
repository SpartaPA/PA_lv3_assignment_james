#include <gtest/gtest.h>

#include <cmath>

#include "recycle_manipulation/arm_planner.hpp"

using namespace recycle_manipulation;
using recycle_kinematics::RobotModel;
using recycle_kinematics::kArmJoints;

class Planner : public ::testing::Test
{
protected:
  void SetUp() override
  {
    model = std::make_unique<RobotModel>(RobotModel::from_urdf_file(TEST_URDF));
    planner = std::make_unique<ArmPlanner>(*model, PlannerConfig{});
  }
  void expect_valid(const std::vector<Waypoint> & wps, JointValues from)
  {
    for (const auto & wp : wps) {
      EXPECT_TRUE(model->within_limits(wp.joints, planner->config().limit_margin)) << wp.label;
      for (const auto & name : kArmJoints) {
        EXPECT_LE(std::abs(wp.joints.at(name) - from.at(name)) / wp.duration,
          planner->config().max_speed + 1e-9) << wp.label << " " << name;
      }
      from = wp.joints;
    }
  }
  std::unique_ptr<RobotModel> model;
  std::unique_ptr<ArmPlanner> planner;
  JointValues home{{"joint1", 0.0}, {"joint2", -1.0}, {"joint3", 0.7}, {"joint4", 0.3}};
};

TEST_F(Planner, PickBesideRobotTopDown)
{
  // reach_fov 분석에서 집을 수 있는 차체 옆 지점 (누운 캔 높이)
  const Eigen::Vector3d target(0.0, 0.21, 0.033);
  auto plan = planner->plan_pick(home, target, M_PI / 2);
  ASSERT_TRUE(plan.ok()) << plan.error;
  ASSERT_GE(plan.approach.size(), 6u);
  EXPECT_EQ(plan.approach[0].label, "fold");
  EXPECT_EQ(plan.approach[1].label, "turn");
  // 돌기 구간에서는 joint1 만 움직인다
  for (const auto & name : {"joint2", "joint3", "joint4"}) {
    EXPECT_DOUBLE_EQ(plan.approach[1].joints.at(name), plan.approach[0].joints.at(name));
  }
  const auto & grasp = plan.approach.back();
  EXPECT_EQ(grasp.label, "grasp");
  const auto t = model->fk("base_footprint", "end_effector_link", grasp.joints);
  EXPECT_LT((t.translation() - target).norm(), 1e-4);
  // pregrasp 는 위에 (수직 파지), 내려가는 중간점은 같은 수직선 위
  const Waypoint * pre = nullptr;
  for (const auto & wp : plan.approach) {
    if (wp.label == "pregrasp") {pre = &wp;}
  }
  ASSERT_NE(pre, nullptr);
  const auto tp = model->fk("base_footprint", "end_effector_link", pre->joints);
  EXPECT_NEAR(tp.translation().z(), target.z() + planner->config().pregrasp_offset, 1e-4);
  for (const auto & wp : plan.approach) {
    if (wp.label == "descend") {
      const auto td = model->fk("base_footprint", "end_effector_link", wp.joints).translation();
      EXPECT_NEAR(td.x(), target.x(), 1e-3);
      EXPECT_NEAR(td.y(), target.y(), 1e-3);
    }
  }
  expect_valid(plan.approach, home);
  expect_valid(plan.retreat, grasp.joints);
  EXPECT_EQ(plan.retreat.back().label, "carry");
}

TEST_F(Planner, PlaceDefaultDrop)
{
  auto plan = planner->plan_place(home, {0.0, 0.26, 0.20}, M_PI / 4);
  ASSERT_TRUE(plan.ok()) << plan.error;
  expect_valid(plan.approach, home);
}

TEST_F(Planner, UnreachableExplains)
{
  auto plan = planner->plan_pick(home, {0.6, 0.0, 0.03}, M_PI / 2);
  EXPECT_FALSE(plan.ok());
  EXPECT_NE(plan.error.find("IK"), std::string::npos) << plan.error;
}

TEST_F(Planner, RejectsGraspInsideCamera)
{
  // 카메라 바로 앞 위쪽: IK 는 되더라도 충돌 근사로 막혀야 한다
  auto plan = planner->plan_pick(home, {0.12, 0.0, 0.09}, M_PI / 2);
  EXPECT_FALSE(plan.ok());
}

TEST_F(Planner, CarryFromFoldedRestOutsideLimits)
{
  // 실제 휴식 자세 (9fbf0c1 한계 밖). 운반 자세로 펴는 계획 자체는 한계 안의 점만 쓴다
  JointValues rest{{"joint1", 0.0}, {"joint2", -2.06}, {"joint3", 1.54}, {"joint4", -1.84}};
  auto wps = planner->plan_carry(rest, 0.0);
  ASSERT_EQ(wps.size(), 2u);
  for (const auto & wp : wps) {
    EXPECT_TRUE(model->within_limits(wp.joints, planner->config().limit_margin));
  }
}

TEST_F(Planner, LiftFallsBackWhenHighPointUnreachable)
{
  // 시뮬레이션에서 실제로 실패했던 점: 차체 옆 뒤쪽 낮은 곳 (8 cm 위로는 IK 불가)
  auto plan = planner->plan_pick(home, {-0.089, 0.238, 0.033}, M_PI / 2);
  ASSERT_TRUE(plan.ok()) << plan.error;
  EXPECT_EQ(plan.retreat.front().label, "lift");
  const auto t = model->fk("base_footprint", "end_effector_link", plan.retreat.front().joints).translation();
  EXPECT_GE(t.z(), 0.033 + 0.045 - 1e-4);
}

// ---------------------------------------------------------------- 발제: 받침대 옆 파지 · 바닥 파지
// 계획 전체(돌기 → 위 → pregrasp → 내려감 → 파지 → 들기 → 운반)를 Safety Gate 와 같은 방식으로 다시 본다:
// 관절 보간 0.02 rad 간격, Gate keepout margin 0.02, 같은 충돌 함수 (safety_gate.yaml 기본값).
class PlannerVsGate : public Planner
{
protected:
  std::string gate_path(const Plan & plan, const JointValues & start)
  {
    const recycle_kinematics::KeepOut gate_keep(*model, {"base_link", "camera_link"}, 0.02);
    recycle_kinematics::ArmCollisionConfig cfg;  // = safety_gate.yaml arm.*
    JointValues from = start;
    for (const auto * part : {&plan.approach, &plan.retreat}) {
      for (const auto & wp : *part) {
        double delta = 0.0;
        for (const auto & n : kArmJoints) {
          delta = std::max(delta, std::abs(wp.joints.at(n) - from.at(n)));
        }
        const int steps = std::max(1, static_cast<int>(std::ceil(delta / 0.02)));
        for (int s = 1; s <= steps; ++s) {
          JointValues q;
          for (const auto & n : kArmJoints) {
            q[n] = from.at(n) + (wp.joints.at(n) - from.at(n)) * s / steps;
          }
          const std::string why = planner->kinematics().collision(q, &gate_keep, cfg);
          if (!why.empty()) {
            return wp.label + ": " + why;
          }
        }
        from = wp.joints;
      }
    }
    return "";
  }
};

TEST_F(PlannerVsGate, StationSideGraspFullSequence)
{
  // sim/p3_assets.py stations: EE x=-0.03, 받침대 물품 높이 0.145, 수평 접근. pregrasp 는 y-0.06 (차체 위)
  for (double y : {0.26, 0.27}) {
    const auto plan = planner->plan_pick(home, {-0.03, y, 0.145}, 0.0);
    ASSERT_TRUE(plan.ok()) << y << ": " << plan.error;
    bool has_pregrasp = false, has_lift = false;
    for (const auto & wp : plan.approach) {has_pregrasp |= wp.label == "pregrasp";}
    for (const auto & wp : plan.retreat) {has_lift |= wp.label == "lift";}
    EXPECT_TRUE(has_pregrasp && has_lift) << y;
    EXPECT_EQ(gate_path(plan, home), "") << y;
    expect_valid(plan.approach, home);
  }
}

TEST_F(PlannerVsGate, FloorTopDownGraspPasses)
{
  // 바닥에 누운 물품을 위에서 (mission.yaml 0.030~0.033, sim FLOOR_GRASP 최저 0.028)
  for (double z : {0.028, 0.030, 0.033}) {
    const auto plan = planner->plan_pick(home, {-0.06, 0.23, z}, M_PI / 2);
    ASSERT_TRUE(plan.ok()) << z << ": " << plan.error;
    EXPECT_EQ(gate_path(plan, home), "") << z;
  }
}

TEST_F(PlannerVsGate, TooLowGraspRejected)
{
  // tip 0.02 는 지키지만 손끝(약 2 cm 아래)이 바닥 여유 0.005 아래 → 계획 단계에서 거부 (Gate 로 보내지 않음)
  auto plan = planner->plan_pick(home, {-0.06, 0.23, 0.022}, M_PI / 2);
  EXPECT_FALSE(plan.ok());
  EXPECT_NE(plan.error.find("손가락"), std::string::npos) << plan.error;
  // tip 자체가 여유 아래
  plan = planner->plan_pick(home, {-0.06, 0.23, 0.01}, M_PI / 2);
  EXPECT_FALSE(plan.ok());
}

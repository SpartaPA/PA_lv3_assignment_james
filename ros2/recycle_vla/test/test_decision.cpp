// recycle_vla::decide 단위 테스트. 검사기는 Safety Gate 와 같은 TrajectoryChecker · safety_gate.yaml 기본값.
// 기준: docs/mission_spec_v1.md §8
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>

#include "recycle_vla/decision.hpp"

using namespace recycle_vla;
using recycle_kinematics::ArmKinematics;
using recycle_kinematics::JointValues;
using recycle_kinematics::KeepOut;
using recycle_kinematics::RobotModel;
using recycle_safety_gate::TrajectoryChecker;
using recycle_safety_gate::TrajectoryLimits;

class Decide : public ::testing::Test
{
protected:
  void SetUp() override
  {
    model = std::make_unique<RobotModel>(RobotModel::from_urdf_file(TEST_URDF));
    kin = std::make_unique<ArmKinematics>(*model);
    keepout = std::make_unique<KeepOut>(*model, std::vector<std::string>{"base_link"}, 0.02);
    TrajectoryLimits arm_lim;  // safety_gate.yaml arm.* 와 같은 값
    arm_lim.limit_margin = 0.05;
    arm_lim.max_velocity = 0.6;
    arm_lim.min_first_point_time = 0.5;
    arm_lim.floor_clearance = 0.01;
    arm = std::make_unique<TrajectoryChecker>(*model, kArmJoints, arm_lim, keepout.get(), kin.get());
    TrajectoryLimits grip_lim;  // gripper.*
    grip_lim.limit_margin = 0.0;
    grip_lim.max_velocity = 0.03;
    grip_lim.min_first_point_time = 0.3;
    grip_lim.max_duration = 10.0;
    grip_lim.check_collision = false;
    gripper = std::make_unique<TrajectoryChecker>(*model, std::vector<std::string>{kGripperJoint}, grip_lim);
  }

  // home 자세에서 모델이 (바퀴 v, w, 관절 5) 를 낸 경우
  DecisionInput input(std::vector<double> values, bool grasp = false)
  {
    DecisionInput in;
    in.raw.stamp = 100.0;
    in.raw.names = kActionNames;
    in.raw.values = std::move(values);
    in.now = 100.1;
    in.window_open = true;
    in.role = grasp ? "grasp" : "approach";
    in.role_joints = {"joint1", "joint2", "joint3", "joint4"};
    if (grasp) {
      in.role_joints.push_back(kGripperJoint);
    }
    in.current = home;
    in.joint_state_age = 0.05;
    return in;
  }

  Decision run(const DecisionInput & in) { return decide(in, arm.get(), gripper.get(), kin.get(), cfg); }

  JointValues home{{"joint1", 0.0}, {"joint2", -1.0}, {"joint3", 0.7}, {"joint4", 0.3},
    {"gripper_left_joint", 0.015}};
  DecisionConfig cfg;
  std::unique_ptr<RobotModel> model;
  std::unique_ptr<ArmKinematics> kin;
  std::unique_ptr<KeepOut> keepout;
  std::unique_ptr<TrajectoryChecker> arm, gripper;
};

TEST_F(Decide, InRangeAcceptsAndConvertsToStep)
{
  // 절대 목표 joint1 = 0.3 → 한 걸음 0.07 (형식 변환), 나머지는 그대로
  const auto d = run(input({0.0, 0.0, 0.3, -1.0, 0.7, 0.3, 0.015}));
  ASSERT_EQ(d.verdict, "accept") << d.reason;
  EXPECT_TRUE(d.send);
  EXPECT_EQ(d.arm_part.verdict, "accepted");
  ASSERT_TRUE(d.arm.has_value());
  EXPECT_NEAR(d.arm->target[0], 0.3, 1e-12);       // 모델 목표는 그대로 기록
  EXPECT_NEAR(d.arm->step[0], cfg.arm_max_step, 1e-12);
  EXPECT_NEAR(d.arm->step[1], -1.0, 1e-12);
  EXPECT_FALSE(d.gripper.has_value());             // approach: 그리퍼는 명령하지 않음
  EXPECT_EQ(d.gripper_part.verdict, "not_commanded");
  EXPECT_EQ(d.base.verdict, "ignored");
  EXPECT_FALSE(d.notes.empty());                   // 변환을 기록
  ASSERT_TRUE(d.target_ee.has_value());
  // 보낼 걸음은 Gate 기본 첫 점 하한(0.5 s)으로 그대로 통과해야 한다 (스트림 모드 불필요)
  recycle_safety_gate::Trajectory t;
  t.joint_names = d.arm->joints;
  t.points.push_back({d.arm->step, {}, cfg.step_time});
  EXPECT_TRUE(arm->check(t, home).ok);
}

TEST_F(Decide, SmallMoveIsSentAsIs)
{
  const auto d = run(input({0.0, 0.0, 0.03, -1.0, 0.7, 0.3, 0.015}));
  ASSERT_EQ(d.verdict, "accept") << d.reason;
  EXPECT_NEAR(d.arm->step[0], 0.03, 1e-12);
}

TEST_F(Decide, OutOfRangeRejectedNotClipped)
{
  // joint1 상한 2.827 - 0.05 = 2.777 밖 → 거부. 범위 안으로 잘라서 보내지 않는다
  const auto d = run(input({0.0, 0.0, 2.8, -1.0, 0.7, 0.3, 0.015}));
  EXPECT_EQ(d.verdict, "reject");
  EXPECT_EQ(d.check, "target");
  EXPECT_EQ(d.arm_part.verdict, "rejected");
  EXPECT_FALSE(d.send);
  EXPECT_FALSE(d.arm.has_value());
  EXPECT_FALSE(d.gripper.has_value());
  EXPECT_NE(d.reason.find("joint1"), std::string::npos) << d.reason;
  EXPECT_NE(d.reason.find("한계"), std::string::npos) << d.reason;
  ASSERT_TRUE(d.limits.count("joint1"));
  EXPECT_NEAR(d.limits.at("joint1").second, 2.827433388230814 - 0.05, 1e-9);
}

TEST_F(Decide, FloorTargetRejectedAtTargetCheck)
{
  // 옆으로 돌린 자세에서 숙인 목표: 손끝 z ≈ -0.033 (Gate 테스트와 같은 자세) → 목표 검사(바닥)에서 거부
  auto in = input({0.0, 0.0, 1.5, 1.4, 0.2, 0.8, 0.015});
  in.current = {{"joint1", 1.5}, {"joint2", 0.0}, {"joint3", 0.0}, {"joint4", 0.0}, {"gripper_left_joint", 0.015}};
  const auto d = run(in);
  EXPECT_EQ(d.verdict, "reject");
  EXPECT_EQ(d.check, "target");
  EXPECT_FALSE(d.send);
  EXPECT_NE(d.reason.find("바닥"), std::string::npos) << d.reason;
}

TEST_F(Decide, KeepoutRejectedAtStepCheck)
{
  GTEST_SKIP() << "차체 앞 카메라 없음 (손목 D435, 팀 URDF 12-02) — 이 시나리오의 keepout 상자(camera_link)가 없다";
  // 카메라 상자 바로 위 자세(손끝 z 0.09 > 바닥)는 목표 검사(한계·바닥)를 통과한다.
  // 관절 공간 경로(keepout) 는 실제로 보낼 걸음에만 검사 → 상자 경계 근처에서 걸음이 상자로 들어가면 "step" 거부
  auto sols = kin->solve({0.12, 0.0, 0.09}, M_PI / 2, 0.0, true, 1e-4, 1e-3);
  if (sols.empty()) {
    GTEST_SKIP() << "이 URDF 에서 해당 자세가 IK 불가";
  }
  const auto q = sols.front().q;
  const std::vector<double> h{0.0, -1.0, 0.7, 0.3};
  bool step_rejected = false;
  for (int s = 0; s <= 100 && !step_rejected; ++s) {
    auto in = input({0.0, 0.0, q[0], q[1], q[2], q[3], 0.015});
    for (int i = 0; i < 4; ++i) {
      in.current[kArmJoints[i]] = h[i] + s / 100.0 * (q[i] - h[i]);
    }
    const auto d = run(in);
    if (d.verdict == "reject") {
      EXPECT_EQ(d.check, "step") << d.reason;  // 목표 검사가 아니라 걸음 검사에서 거부
      EXPECT_EQ(d.arm_part.check, "step");
      EXPECT_NE(d.reason.find("충돌"), std::string::npos) << d.reason;
      EXPECT_FALSE(d.send);
      step_rejected = true;
    }
  }
  EXPECT_TRUE(step_rejected) << "keepout 상자로 들어가는 걸음이 한 번도 거부되지 않음";
}

TEST_F(Decide, OvershootBelowPregraspRejected)
{
  const Eigen::Vector3d ee_home = ee_position(*kin, home);
  auto in = input({0.0, 0.0, 0.03, -1.0, 0.7, 0.3, 0.015});
  // pre-grasp 가 지금 손끝보다 5 cm 위 → 지금 높이의 목표는 15 mm 넘게 아래 = 지나침
  in.pregrasp = Eigen::Vector3d(ee_home.x(), ee_home.y(), ee_home.z() + 0.05);
  in.pos_tolerance = 0.015;
  auto d = run(in);
  EXPECT_EQ(d.verdict, "reject");
  EXPECT_EQ(d.check, "target");
  EXPECT_NE(d.reason.find("overshoot"), std::string::npos) << d.reason;
  EXPECT_FALSE(d.send);
  // pre-grasp 가 같은 높이면 통과
  in.pregrasp = ee_home;
  d = run(in);
  EXPECT_EQ(d.verdict, "accept") << d.reason;
}

TEST_F(Decide, ReachedViaFK)
{
  const Eigen::Vector3d ee_home = ee_position(*kin, home);
  auto err = ee_error(*kin, home, ee_home);
  ASSERT_TRUE(err.has_value());
  EXPECT_NEAR(*err, 0.0, 1e-9);
  err = ee_error(*kin, home, ee_home + Eigen::Vector3d(0.010, 0.0, 0.0));
  EXPECT_NEAR(*err, 0.010, 1e-9);
  EXPECT_LE(*err, 0.015);  // spec 15 mm 안 → reached
  err = ee_error(*kin, home, ee_home + Eigen::Vector3d(0.0, 0.0, 0.020));
  EXPECT_GT(*err, 0.015);
  // 관절을 움직이면 FK 위치가 바뀐다 (joint1 회전 → y 변화)
  JointValues turned = home;
  turned["joint1"] = 0.5;
  EXPECT_GT(*ee_error(*kin, turned, ee_home), 0.015);
  // 관절 값이 없으면 판정하지 않음
  EXPECT_FALSE(ee_error(*kin, {{"joint1", 0.0}}, ee_home).has_value());
}

TEST_F(Decide, NaNRejected)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  auto d = run(input({0.0, 0.0, nan, -1.0, 0.7, 0.3, 0.015}));
  EXPECT_EQ(d.verdict, "reject");
  EXPECT_EQ(d.check, "format");
  EXPECT_FALSE(d.send);
  // 보내지 않는 바퀴 값이라도 NaN 이면 모델 출력이 깨진 것 → 거부
  d = run(input({std::numeric_limits<double>::infinity(), 0.0, 0.1, -1.0, 0.7, 0.3, 0.015}));
  EXPECT_EQ(d.verdict, "reject");
}

TEST_F(Decide, BadFormatRejected)
{
  EXPECT_EQ(run(input({0.0, 0.0, 0.1, -1.0, 0.7, 0.3})).verdict, "reject");  // 6 값
  auto in = input({0.0, 0.0, 0.1, -1.0, 0.7, 0.3, 0.015});
  std::swap(in.raw.names[2], in.raw.names[3]);  // 순서가 다르면 거부
  EXPECT_EQ(run(in).verdict, "reject");
}

TEST_F(Decide, EmptyNamesRejected)
{
  auto in = input({0.0, 0.0, 0.1, -1.0, 0.7, 0.3, 0.015});
  in.raw.names.clear();  // 순서를 가정하지 않는다
  const auto d = run(in);
  EXPECT_EQ(d.verdict, "reject");
  EXPECT_EQ(d.check, "format");
  EXPECT_FALSE(d.send);
}

TEST_F(Decide, StaleRejected)
{
  auto in = input({0.0, 0.0, 0.1, -1.0, 0.7, 0.3, 0.015});
  in.now = in.raw.stamp + 0.5;  // 경계: 0.5 이상이면 거부 (spec §8)
  auto d = run(in);
  EXPECT_EQ(d.verdict, "reject");
  EXPECT_FALSE(d.send);
  EXPECT_NE(d.reason.find("나이"), std::string::npos);
  in.now = in.raw.stamp - 0.5;  // 미래 stamp
  EXPECT_EQ(run(in).verdict, "reject");
  in.now = in.raw.stamp + 0.49;
  EXPECT_EQ(run(in).verdict, "accept");
}

TEST_F(Decide, DuplicateOrOlderStampRejected)
{
  auto in = input({0.0, 0.0, 0.1, -1.0, 0.7, 0.3, 0.015});
  in.last_stamp = in.raw.stamp;  // 같은 관측이 다시 옴 (중복)
  auto d = run(in);
  EXPECT_EQ(d.verdict, "reject");
  EXPECT_FALSE(d.send);
  EXPECT_NE(d.reason.find("중복·역순"), std::string::npos);
  in.last_stamp = in.raw.stamp + 0.05;  // 더 옛 관측이 나중에 옴 (역순)
  EXPECT_EQ(run(in).verdict, "reject");
  in.last_stamp = in.raw.stamp - 0.05;  // 새 관측
  EXPECT_EQ(run(in).verdict, "accept");
  in.last_stamp.reset();  // 창의 첫 관측
  EXPECT_EQ(run(in).verdict, "accept");
}

TEST_F(Decide, StaleJointStatesRejected)
{
  auto in = input({0.0, 0.0, 0.1, -1.0, 0.7, 0.3, 0.015});
  in.joint_state_age = 0.6;
  EXPECT_EQ(run(in).verdict, "reject");
}

TEST_F(Decide, WheelComponentRejectedWhileArmAccepted)
{
  // 바퀴 성분은 거부로 기록(보내지 않음), 팔 성분은 따로 판정해 보낸다
  const auto d = run(input({5.0, -9.0, 0.1, -1.0, 0.7, 0.3, 0.015}));
  EXPECT_EQ(d.verdict, "accept") << d.reason;
  EXPECT_TRUE(d.send);
  EXPECT_EQ(d.base.verdict, "rejected");
  EXPECT_EQ(d.base.reason, "base_not_allowed_in_approach");
  EXPECT_EQ(d.arm_part.verdict, "accepted");
}

TEST_F(Decide, GripperCloseRejectedInApproach)
{
  // 접근 중 닫기 후보 (-0.009 m) → 그리퍼 성분 거부, 절대 보내지 않음. 팔은 따로 수락
  auto d = run(input({0.0, 0.0, 0.1, -1.0, 0.7, 0.3, -0.009}));
  EXPECT_EQ(d.verdict, "accept") << d.reason;
  EXPECT_EQ(d.gripper_part.verdict, "rejected");
  EXPECT_NE(d.gripper_part.reason.find("gripper_close_not_allowed_in_approach"), std::string::npos);
  EXPECT_FALSE(d.gripper.has_value());
  EXPECT_TRUE(d.arm.has_value());
  // 열림 후보는 명령하지 않음 (열림 유지)
  d = run(input({0.0, 0.0, 0.1, -1.0, 0.7, 0.3, 0.015}));
  EXPECT_EQ(d.gripper_part.verdict, "not_commanded");
}

TEST_F(Decide, WindowClosedNeverSends)
{
  auto in = input({0.0, 0.0, 0.3, -1.0, 0.7, 0.3, 0.015});
  in.window_open = false;
  const auto d = run(in);
  EXPECT_EQ(d.verdict, "window_closed");
  EXPECT_FALSE(d.send);
  EXPECT_FALSE(d.arm.has_value());
}

TEST_F(Decide, GraspRoleCommandsGripper)
{
  auto in = input({0.0, 0.0, 0.0, -1.0, 0.7, 0.3, -0.002}, true);  // 팀 URDF 그리퍼 하한 -0.003
  in.current["gripper_left_joint"] = 0.01;
  const auto d = run(in);
  ASSERT_EQ(d.verdict, "accept") << d.reason;
  EXPECT_FALSE(d.arm.has_value());  // 팔은 이미 목표 (hold)
  ASSERT_TRUE(d.gripper.has_value());
  EXPECT_NEAR(d.gripper->step[0], 0.01 - cfg.gripper_max_step, 1e-12);
  // 그리퍼 목표가 범위 밖이면 그 성분만 거부 (자르지 않음)
  auto bad_in = input({0.0, 0.0, 0.0, -1.0, 0.7, 0.3, 0.05}, true);
  const auto bad = run(bad_in);
  EXPECT_EQ(bad.gripper_part.verdict, "rejected");
  EXPECT_EQ(bad.gripper_part.check, "target");
  EXPECT_FALSE(bad.send);
}

TEST_F(Decide, HoldWhenAtTarget)
{
  const auto d = run(input({0.0, 0.0, 0.0, -1.0, 0.7, 0.3, 0.015}));
  EXPECT_EQ(d.verdict, "hold") << d.reason;
  EXPECT_EQ(d.arm_part.verdict, "hold");
  EXPECT_FALSE(d.send);
}

TEST_F(Decide, NoCheckerRejects)
{
  const auto d = decide(input({0.0, 0.0, 0.1, -1.0, 0.7, 0.3, 0.015}), nullptr, nullptr, nullptr, cfg);
  EXPECT_EQ(d.verdict, "reject");
  EXPECT_FALSE(d.send);
}

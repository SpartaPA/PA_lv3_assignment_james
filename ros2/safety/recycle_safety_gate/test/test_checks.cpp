#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "recycle_safety_gate/checks.hpp"

using namespace recycle_safety_gate;
using recycle_kinematics::ArmKinematics;
using recycle_kinematics::JointValues;
using recycle_kinematics::KeepOut;
using recycle_kinematics::RobotModel;

// ---------------------------------------------------------------- 바퀴
TEST(Base, ClipsSpeed)
{
  BaseLimits lim;
  auto d = limit_base({1.0, -3.0}, {lim.max_linear, -lim.max_angular}, 0.1, lim);
  EXPECT_TRUE(d.clipped);
  EXPECT_DOUBLE_EQ(d.command.linear, lim.max_linear);
  EXPECT_DOUBLE_EQ(d.command.angular, -lim.max_angular);
}

TEST(Base, LimitsAcceleration)
{
  BaseLimits lim;
  auto d = limit_base({0.1, 0.0}, {0.0, 0.0}, 0.1, lim);
  EXPECT_NEAR(d.command.linear, lim.max_linear_accel * 0.1, 1e-12);
  EXPECT_TRUE(d.clipped);
}

TEST(Base, RejectsNaN)
{
  BaseLimits lim;
  auto d = limit_base({std::numeric_limits<double>::quiet_NaN(), 0.0}, {0.1, 0.0}, 0.1, lim);
  EXPECT_TRUE(d.rejected);
  EXPECT_TRUE(std::isfinite(d.command.linear));
  EXPECT_LT(d.command.linear, 0.1);  // 감속 중
}

TEST(Base, DecayReachesZero)
{
  BaseLimits lim;
  Twist2D t{0.15, 0.8};
  for (int i = 0; i < 100; ++i) {
    t = decay_to_zero(t, 0.05, lim);
  }
  EXPECT_DOUBLE_EQ(t.linear, 0.0);
  EXPECT_DOUBLE_EQ(t.angular, 0.0);
}

// ---------------------------------------------------------------- 운용 판정
TEST(Heartbeat, EdgeOnlyOnTransition)
{
  EXPECT_EQ(heartbeat_edge(true, false), HeartbeatEdge::lost);
  EXPECT_EQ(heartbeat_edge(false, true), HeartbeatEdge::restored);
  EXPECT_EQ(heartbeat_edge(true, true), HeartbeatEdge::none);
  EXPECT_EQ(heartbeat_edge(false, false), HeartbeatEdge::none);  // 끊긴 동안 매 주기 다시 취소하지 않음
}

TEST(Heartbeat, LostFiresOncePerOutage)
{
  // 정상 → 끊김 3주기 → 복구 → 다시 끊김: lost 는 끊길 때마다 한 번씩
  const bool seq[] = {true, true, false, false, false, true, true, false, false};
  bool was = true;
  int lost = 0, restored = 0;
  for (bool ok : seq) {
    const auto e = heartbeat_edge(was, ok);
    lost += e == HeartbeatEdge::lost;
    restored += e == HeartbeatEdge::restored;
    was = ok;
  }
  EXPECT_EQ(lost, 2);
  EXPECT_EQ(restored, 1);
}

TEST(StreamPolicy, AllowedOnlyInSimOrExplicitHardware)
{
  EXPECT_FALSE(stream_allowed(false, true, true));   // 꺼져 있으면 언제나 꺼짐
  EXPECT_TRUE(stream_allowed(true, true, false));    // Isaac (use_sim_time)
  EXPECT_FALSE(stream_allowed(true, false, false));  // 실물에서 켜려 하면 거부
  EXPECT_TRUE(stream_allowed(true, false, true));    // 실물 허용을 명시했을 때만
}

// ---------------------------------------------------------------- 궤적
class Arm : public ::testing::Test
{
protected:
  void SetUp() override
  {
    model = std::make_unique<RobotModel>(RobotModel::from_urdf_file(TEST_URDF));
    arm = std::make_unique<ArmKinematics>(*model);
    keep = std::make_unique<KeepOut>(*model, std::vector<std::string>{"base_link"}, 0.02);
    checker = std::make_unique<TrajectoryChecker>(*model, joints, TrajectoryLimits{}, keep.get(), arm.get());
  }
  Trajectory traj(std::vector<std::vector<double>> pts, std::vector<double> times)
  {
    Trajectory t;
    t.joint_names = joints;
    for (size_t i = 0; i < pts.size(); ++i) {
      t.points.push_back({pts[i], {}, times[i]});
    }
    return t;
  }
  std::vector<std::string> joints{"joint1", "joint2", "joint3", "joint4"};
  JointValues home{{"joint1", 0.0}, {"joint2", -1.0}, {"joint3", 0.7}, {"joint4", 0.3}};  // SRDF home
  std::unique_ptr<RobotModel> model;
  std::unique_ptr<ArmKinematics> arm;
  std::unique_ptr<KeepOut> keep;
  std::unique_ptr<TrajectoryChecker> checker;
};

TEST_F(Arm, AcceptsSlowMoveNearHome)
{
  auto d = checker->check(traj({{0.3, -1.0, 0.7, 0.3}}, {2.0}), home);
  EXPECT_TRUE(d.ok) << d.reason;
}

TEST_F(Arm, RejectsOutsideMargin)
{
  const double hi = *model->joint("joint1").upper;
  auto d = checker->check(traj({{hi - 0.01, -1.0, 0.7, 0.3}}, {30.0}), home);
  EXPECT_FALSE(d.ok);
  EXPECT_NE(d.reason.find("안전 한계"), std::string::npos) << d.reason;
}

TEST_F(Arm, RejectsTooFast)
{
  auto d = checker->check(traj({{1.0, -1.0, 0.7, 0.3}}, {0.5}), home);  // 2 rad/s
  EXPECT_FALSE(d.ok);
  EXPECT_NE(d.reason.find("구간 속도"), std::string::npos) << d.reason;
}

TEST_F(Arm, RejectsNaNAndBadTiming)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(checker->check(traj({{nan, -1.0, 0.7, 0.3}}, {2.0}), home).ok);
  EXPECT_FALSE(checker->check(traj({{0.1, -1.0, 0.7, 0.3}, {0.2, -1.0, 0.7, 0.3}}, {2.0, 2.0}), home).ok);
  EXPECT_FALSE(checker->check(traj({{0.0, -1.0, 0.7, 0.3}}, {0.0}), home).ok);
}

TEST_F(Arm, RejectsUnknownJointAndMissingState)
{
  Trajectory t = traj({{0.0}}, {2.0});
  t.joint_names = {"wheel_left_joint"};
  EXPECT_FALSE(checker->check(t, home).ok);
  EXPECT_FALSE(checker->check(traj({{0.0, -1.0, 0.7, 0.3}}, {2.0}), {}).ok);
}

TEST_F(Arm, PartialJointsKeepCurrent)
{
  Trajectory t;
  t.joint_names = {"joint1"};
  t.points.push_back({{0.4}, {}, 2.0});
  EXPECT_TRUE(checker->check(t, home).ok);
}

TEST_F(Arm, RejectsFloorCollision)
{
  // 옆으로 돌려 숙인 자세: end_effector_link z ≈ -0.033 (URDF FK, analysis 로 확인).
  // home 에서 가는 길에 차체 상자를 먼저 지나므로 충돌 판정이면 된다.
  auto d = checker->check(traj({{1.5, 1.4, 0.2, 0.8}}, {30.0}), home);
  EXPECT_FALSE(d.ok);
  EXPECT_NE(d.reason.find("충돌"), std::string::npos) << d.reason;
  // 이미 옆으로 돌아 있는 자세에서 숙이면 바닥 판정
  JointValues side{{"joint1", 1.5}, {"joint2", 0.0}, {"joint3", 0.0}, {"joint4", 0.0}};
  d = checker->check(traj({{1.5, 1.4, 0.2, 0.8}}, {30.0}), side);
  EXPECT_FALSE(d.ok);
  EXPECT_NE(d.reason.find("바닥"), std::string::npos) << d.reason;
}

TEST_F(Arm, RejectsCameraCollisionAlongPath)
{
  GTEST_SKIP() << "차체 앞 카메라 없음 (손목 D435, 팀 URDF 12-02) — camera_link 는 keepout 이 아님";
}

TEST_F(Arm, GripperChannelUsesOwnLimits)
{
  TrajectoryLimits lim;
  lim.limit_margin = 0.0;
  lim.max_velocity = 0.03;
  TrajectoryChecker g(*model, {"gripper_left_joint"}, lim);
  Trajectory t;
  t.joint_names = {"gripper_left_joint"};
  t.points.push_back({{-0.003}, {}, 1.5});  // 팀 URDF 하한 -0.003 (0.022 m / 1.5 s ≈ 0.015 m/s)
  EXPECT_TRUE(g.check(t, {{"gripper_left_joint", 0.019}}).ok);
  t.points[0].time_from_start = 0.3;  // 0.073 m/s
  EXPECT_FALSE(g.check(t, {{"gripper_left_joint", 0.019}}).ok);
  t.points[0] = {{0.05}, {}, 5.0};
  EXPECT_FALSE(g.check(t, {{"gripper_left_joint", 0.019}}).ok);
}

// ---------------------------------------------------------------- 연속 스트림 모드
// safety_gate.yaml 처럼 팔 첫 점 하한 0.5 s 인 채널에 VLA 식 걸음 (점 1개, 0.25 s)
class Stream : public Arm
{
protected:
  void SetUp() override
  {
    Arm::SetUp();
    TrajectoryLimits lim;
    lim.min_first_point_time = 0.5;
    strict = std::make_unique<TrajectoryChecker>(*model, joints, lim, keep.get(), arm.get());
  }
  std::unique_ptr<TrajectoryChecker> strict;
};

TEST_F(Stream, SmallStepIsStreamStep)
{
  EXPECT_TRUE(strict->is_small_step(traj({{0.07, -1.0, 0.7, 0.3}}, {0.25}), home, 0.1));
  // 정확히 max_step 인 걸음은 부동소수점 오차가 있어도 스트림 걸음
  JointValues odd = home;
  odd["joint1"] = 0.123456789;
  EXPECT_TRUE(strict->is_small_step(traj({{0.123456789 + 0.1, -1.0, 0.7, 0.3}}, {0.25}), odd, 0.1));
  // 한 관절이라도 크면 아님
  EXPECT_FALSE(strict->is_small_step(traj({{0.07, -1.0, 0.7, 0.45}}, {0.25}), home, 0.1));
  // 점 2개면 아님 (기본 max_points = 1)
  EXPECT_FALSE(strict->is_small_step(traj({{0.05, -1.0, 0.7, 0.3}, {0.07, -1.0, 0.7, 0.3}}, {0.25, 0.5}), home, 0.1));
  // max_points 를 늘리면 여러 점도 걸음: 각 점이 앞 점 대비 max_step 이내여야 한다
  EXPECT_TRUE(strict->is_small_step(
      traj({{0.05, -1.0, 0.7, 0.3}, {0.14, -1.0, 0.7, 0.3}, {0.23, -1.0, 0.7, 0.3}}, {0.1, 0.2, 0.3}), home, 0.1, 10));
  EXPECT_FALSE(strict->is_small_step(
      traj({{0.05, -1.0, 0.7, 0.3}, {0.20, -1.0, 0.7, 0.3}}, {0.1, 0.2}), home, 0.1, 10));
  EXPECT_FALSE(strict->is_small_step(
      traj({{0.05, -1.0, 0.7, 0.3}, {0.07, -1.0, 0.7, 0.3}, {0.09, -1.0, 0.7, 0.3}}, {0.1, 0.2, 0.3}), home, 0.1, 2));
  // NaN · 모르는 관절 · 현재값 없음이면 아님 (일반 검사로 가서 거부)
  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(strict->is_small_step(traj({{nan, -1.0, 0.7, 0.3}}, {0.25}), home, 0.1));
  Trajectory t = traj({{0.0}}, {0.25});
  t.joint_names = {"wheel_left_joint"};
  EXPECT_FALSE(strict->is_small_step(t, home, 0.1));
  EXPECT_FALSE(strict->is_small_step(traj({{0.05, -1.0, 0.7, 0.3}}, {0.25}), {}, 0.1));
  EXPECT_FALSE(strict->is_small_step(traj({{0.05, -1.0, 0.7, 0.3}}, {0.25}), home, 0.0));
  // 일부 관절만 담으면 아님
  Trajectory part;
  part.joint_names = {"joint1"};
  part.points.push_back({{0.05}, {}, 0.25});
  EXPECT_FALSE(strict->is_small_step(part, home, 0.1));
}

TEST_F(Stream, LowerFirstPointOnlyWhenOverridden)
{
  const auto step = traj({{0.07, -1.0, 0.7, 0.3}}, {0.25});
  auto d = strict->check(step, home);  // 지금(스트림 모드 꺼짐)과 같은 판정
  EXPECT_FALSE(d.ok);
  EXPECT_NE(d.reason.find("첫 점"), std::string::npos) << d.reason;
  d = strict->check(step, home, 0.2);
  EXPECT_TRUE(d.ok) << d.reason;
  // 하한 0.2 s 보다 짧으면 여전히 거부
  EXPECT_FALSE(strict->check(traj({{0.07, -1.0, 0.7, 0.3}}, {0.1}), home, 0.2).ok);
}

TEST_F(Stream, OtherChecksStillApply)
{
  // 구간 속도: 0.1 rad / 0.2 s = 0.5 rad/s 는 통과, 0.1 rad / 0.15 s 는 하한에서 걸림,
  // 하한을 0.1 로 낮춰도 0.1 rad / 0.1 s = 1 rad/s 는 속도 상한(0.6) 에서 거부
  EXPECT_TRUE(strict->check(traj({{0.1, -1.0, 0.7, 0.3}}, {0.2}), home, 0.2).ok);
  auto d = strict->check(traj({{0.1, -1.0, 0.7, 0.3}}, {0.1}), home, 0.1);
  EXPECT_FALSE(d.ok);
  EXPECT_NE(d.reason.find("구간 속도"), std::string::npos) << d.reason;
  // 관절 한계 근처의 작은 걸음도 한계 밖이면 거부
  const double hi = *model->joint("joint1").upper;
  JointValues edge = home;
  edge["joint1"] = hi - 0.06;
  ASSERT_TRUE(strict->is_small_step(traj({{hi - 0.01, -1.0, 0.7, 0.3}}, {0.25}), edge, 0.1));
  d = strict->check(traj({{hi - 0.01, -1.0, 0.7, 0.3}}, {0.25}), edge, 0.2);
  EXPECT_FALSE(d.ok);
  EXPECT_NE(d.reason.find("안전 한계"), std::string::npos) << d.reason;
  // 충돌 상자: 이미 숙인 자세에서 바닥 쪽으로 작은 걸음
  JointValues low{{"joint1", 1.5}, {"joint2", 1.35}, {"joint3", 0.2}, {"joint4", 0.8}};
  const auto down = traj({{1.5, 1.4, 0.2, 0.8}}, {0.25});
  const auto same = strict->check(down, low, 0.2);
  const auto slow = strict->check(traj({{1.5, 1.4, 0.2, 0.8}}, {30.0}), low);
  EXPECT_EQ(same.ok, slow.ok) << same.reason << " / " << slow.reason;  // 스트림이라고 충돌 판정이 달라지지 않음
  // 경로 중간에 차체 상자를 지나는 걸음은 작아도 거부 (RejectsFloorCollision 과 같은 판정)
  JointValues side{{"joint1", 1.5}, {"joint2", 0.0}, {"joint3", 0.0}, {"joint4", 0.0}};
  d = strict->check(traj({{1.5, 1.4, 0.2, 0.8}}, {30.0}), side);
  ASSERT_FALSE(d.ok);
}

// ---------------------------------------------------------------- 바닥 · 선분 (발제: 바닥 물품 파지)
TEST_F(Arm, AcceptsHome)
{
  EXPECT_TRUE(checker->check(traj({{0.0, -1.0, 0.7, 0.3}}, {2.0}), home).ok);
  JointValues side = home;
  side["joint1"] = 1.5;
  auto d = checker->check(traj({{0.0, -1.0, 0.7, 0.3}}, {5.0}), side);  // 운반 자세 옆 → HOME
  EXPECT_TRUE(d.ok) << d.reason;
}

TEST_F(Arm, RejectsPathThroughFloorBetweenSafeWaypoints)
{
  // 두 자세는 모든 점(손가락 윤곽 포함)이 바닥 위 3 cm 이상이고 충돌도 없지만,
  // 관절 보간 중간에 tip 이 바닥 아래(약 -0.05 m)로 내려간다 (가는 길에 먼저 걸리는 것도 바닥)
  // b 의 joint3 은 1.25 → 1.55: 1.25 면 손끝이 차체 쪽을 볼 때 손목 D435 가 차체 상자 안 (z 0.097, 상자 위 0.104)
  const std::vector<double> a{1.5, 1.3, -0.25, -0.95}, b{1.5, 0.85, 1.55, 1.6};
  const JointValues qa{{"joint1", a[0]}, {"joint2", a[1]}, {"joint3", a[2]}, {"joint4", a[3]}};
  const JointValues qb{{"joint1", b[0]}, {"joint2", b[1]}, {"joint3", b[2]}, {"joint4", b[3]}};
  for (const auto * q : {&qa, &qb}) {
    for (const auto & [name, p] : arm->link_points(*q)) {
      if (name != "link2") {
        ASSERT_GT(p.z(), 0.03) << name;
      }
    }
  }
  EXPECT_TRUE(checker->check(traj({a}, {2.0}), qa).ok);  // 끝점 자체는 허용
  EXPECT_TRUE(checker->check(traj({b}, {2.0}), qb).ok);
  auto d = checker->check(traj({b}, {30.0}), qa);
  EXPECT_FALSE(d.ok);
  EXPECT_NE(d.reason.find("바닥"), std::string::npos) << d.reason;
}

TEST_F(Arm, RejectsTipBelowClearance)
{
  // 손가락 끝 검사를 끄고 tip 여유(0.02 m)만 본다
  TrajectoryLimits lim;
  lim.finger_floor_clearance = -1.0;
  TrajectoryChecker tip_only(*model, joints, lim, keep.get(), arm.get());
  auto solve = [this](double z) {
      const auto s = arm->solve({-0.06, 0.23, z}, M_PI / 2, 0.05);
      EXPECT_FALSE(s.empty()) << z;
      return s.empty() ? std::vector<double>{} : std::vector<double>(s.front().q.begin(), s.front().q.end());
    };
  const auto up = solve(0.06), low = solve(0.01), ok = solve(0.028);
  ASSERT_FALSE(up.empty() || low.empty() || ok.empty());
  const JointValues start{{"joint1", up[0]}, {"joint2", up[1]}, {"joint3", up[2]}, {"joint4", up[3]}};
  auto d = tip_only.check(traj({low}, {10.0}), start);
  EXPECT_FALSE(d.ok);
  EXPECT_NE(d.reason.find("end_effector_link"), std::string::npos) << d.reason;
  // 기본값(손가락 끝 0.005 포함)으로도 바닥 파지 높이 0.028 은 허용, 0.01 은 거부
  d = checker->check(traj({ok}, {10.0}), start);
  EXPECT_TRUE(d.ok) << d.reason;
  EXPECT_FALSE(checker->check(traj({low}, {10.0}), start).ok);
}

TEST_F(Arm, RejectsLinkSegmentThroughKeepOut)
{
  // 링크 원점·tip 은 상자 밖이지만 link4→link5 선분이 차체 상자를 지나는 자세 (test_arm_kinematics 참고)
  const JointValues q{{"joint1", -1.18}, {"joint2", 1.44}, {"joint3", -0.29}, {"joint4", -1.28}};
  JointValues near = q;
  near["joint2"] = 1.2;  // 충돌 없는 자세에서 출발해 그 자세로 들어가는 궤적
  recycle_kinematics::ArmCollisionConfig cfg;
  ASSERT_EQ(arm->collision(near, keep.get(), cfg), "");
  ASSERT_NE(arm->collision(q, keep.get(), cfg).find("선분"), std::string::npos);
  auto d = checker->check(traj({{-1.18, 1.44, -0.29, -1.28}}, {5.0}), near);
  EXPECT_FALSE(d.ok);
  // 팀 URDF: joint4 하한 -1.30 (+여유 0.05) 이라 이 자세는 충돌 판정 전에 관절 한계로 거부된다
  // (한계 안에서는 link4→link5 선분이 차체 상자를 지나는 자세를 찾지 못함, tools/analysis 로 확인)
  EXPECT_NE(d.reason.find("한계"), std::string::npos) << d.reason;
}

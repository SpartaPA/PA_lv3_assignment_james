// tools/analysis/test_analysis.py 와 같은 검증을 C++ 구현에 대해 한다.
#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <fstream>
#include <random>
#include <sstream>

#include "recycle_kinematics/arm_kinematics.hpp"

using recycle_kinematics::ArmKinematics;
using recycle_kinematics::JointValues;
using recycle_kinematics::RobotModel;
using recycle_kinematics::kArmJoints;

class Kinematics : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { model = new RobotModel(RobotModel::from_urdf_file(TEST_URDF)); }
  static void TearDownTestSuite() { delete model; }
  static RobotModel * model;
};
RobotModel * Kinematics::model = nullptr;

TEST_F(Kinematics, LimitsMatchPinnedMain)
{
  // b2d407c + 팀 URDF(12-02). joint4 하한은 손목 D435 브라켓 때문에 -1.30 (이전 -pi*0.57)
  // joint2 하한·joint3 상한은 12-03 토크 OFF 휴식 자세(-2.085, 1.517)까지 넓힘 (KNOWN_ISSUES #4)
  EXPECT_NEAR(*model->joint("joint1").lower, -M_PI * 0.9, 1e-9);
  EXPECT_NEAR(*model->joint("joint2").lower, -2.15, 1e-9);
  EXPECT_NEAR(*model->joint("joint2").upper, M_PI * 0.5, 1e-9);
  EXPECT_NEAR(*model->joint("joint3").lower, -M_PI * 0.3, 1e-9);
  EXPECT_NEAR(*model->joint("joint3").upper, 1.65, 1e-9);
  EXPECT_NEAR(*model->joint("joint4").lower, -1.30, 1e-9);
  EXPECT_NEAR(*model->joint("joint4").upper, M_PI * 0.65, 1e-9);
}

TEST_F(Kinematics, LinkLengthsMatchSimTeacher)
{
  ArmKinematics arm(*model);
  EXPECT_TRUE(arm.a.isApprox(Eigen::Vector2d(0.024, 0.128)));
  EXPECT_TRUE(arm.b.isApprox(Eigen::Vector2d(0.124, 0.0)));
  // 팀 URDF end_effector (link5 기준 x 135.3 mm, z -1.6 mm, CAD 값). 이전 9fbf0c1 은 (0.126, 0)
  EXPECT_TRUE(arm.c.isApprox(Eigen::Vector2d(0.135289393, -0.001558486)));
}

TEST_F(Kinematics, RoundTripRandom)
{
  ArmKinematics arm(*model);
  std::mt19937 rng(1);
  for (int n = 0; n < 2000; ++n) {
    JointValues q;
    for (const auto & name : kArmJoints) {
      const auto & j = model->joint(name);
      q[name] = std::uniform_real_distribution<double>(*j.lower, *j.upper)(rng);
    }
    const auto t = model->fk("base_footprint", "end_effector_link", q);
    const Eigen::Vector3d tool = t.linear().col(0);
    const double pitch = std::atan2(-tool.z(), std::hypot(tool.x(), tool.y()));
    bool found = false;
    for (const auto & sol : arm.solve(t.translation(), pitch, 0.0, false)) {
      double worst = 0;
      for (size_t i = 0; i < 4; ++i) {
        worst = std::max(worst, std::abs(std::remainder(sol.q[i] - q[kArmJoints[i]], 2 * M_PI)));
      }
      found |= worst < 1e-6;
    }
    ASSERT_TRUE(found) << "sample " << n;
  }
}

TEST_F(Kinematics, SolutionsRespectMargin)
{
  ArmKinematics arm(*model);
  for (double x = -0.3; x <= 0.4; x += 0.05) {
    for (const auto & sol : arm.solve({x, 0.2, 0.03}, M_PI / 2, 0.05)) {
      EXPECT_TRUE(model->within_limits(sol.values(), 0.05));
      EXPECT_LT(sol.position_error, 1e-4);
    }
  }
}

TEST_F(Kinematics, FarPointUnreachable)
{
  ArmKinematics arm(*model);
  EXPECT_TRUE(arm.solve({1.0, 0.0, 0.03}, M_PI / 2).empty());
}

TEST_F(Kinematics, FingerGapFromUrdf)
{
  // 관절 프레임 간격 (손가락 원점 y +0.0283 / -0.0285). 안쪽 면은 finger_face_offset 으로 (grasp_state)
  EXPECT_NEAR(recycle_kinematics::finger_gap(*model, -0.003), 0.050800506, 1e-9);
  EXPECT_NEAR(recycle_kinematics::finger_gap(*model, 0.020), 0.096800506, 1e-9);
}

TEST_F(Kinematics, KeepOutContainsBase)
{
  recycle_kinematics::KeepOut keep(*model, {"base_link"}, 0.0);
  EXPECT_EQ(keep.hit({-0.05, 0.0, 0.05}), "base_link");
  EXPECT_EQ(keep.hit({0.5, 0.0, 0.05}), "");
}

TEST_F(Kinematics, KeepOutRejectsMovingOrBoxlessLink)
{
  // 팔을 따라 움직이는 링크는 영점 자세 상자가 틀리므로 조용히 쓰지 않고 throw
  EXPECT_THROW(recycle_kinematics::KeepOut(*model, {"base_link", "link5"}, 0.0), std::runtime_error);
  // box 충돌형상이 없는 링크도 보호되지 않으므로 throw
  EXPECT_THROW(recycle_kinematics::KeepOut(*model, {"camera_bottom_screw_frame"}, 0.0), std::runtime_error);
  // 손목 D435 (팀 URDF 12-02): camera_link 는 joint1~4 를 따라 움직이므로 keepout 으로 쓸 수 없다
  EXPECT_THROW(recycle_kinematics::KeepOut(*model, {"base_link", "camera_link"}, 0.02), std::runtime_error);
  EXPECT_NO_THROW(recycle_kinematics::KeepOut(*model, {"base_link"}, 0.02));
}

// 충돌 근사 (Safety Gate · arm_planner 공용)
class Collision : public Kinematics
{
protected:
  void SetUp() override
  {
    arm = std::make_unique<ArmKinematics>(*model);
    keep = std::make_unique<recycle_kinematics::KeepOut>(*model, std::vector<std::string>{"base_link"},
      0.02);
  }
  std::string at(const Eigen::Vector3d & target, double pitch_deg)
  {
    const auto sols = arm->solve(target, pitch_deg * M_PI / 180.0, 0.05);
    EXPECT_FALSE(sols.empty()) << target.transpose();
    return sols.empty() ? "IK 없음" : arm->collision(sols.front().values(), keep.get(), cfg);
  }
  std::unique_ptr<ArmKinematics> arm;
  std::unique_ptr<recycle_kinematics::KeepOut> keep;
  recycle_kinematics::ArmCollisionConfig cfg;  // 기본값 = safety_gate.yaml
};

TEST_F(Collision, HomeAndCarryClear)
{
  for (double yaw : {0.0, 1.57, -1.57}) {
    JointValues q{{"joint1", yaw}, {"joint2", -1.0}, {"joint3", 0.7}, {"joint4", 0.3}};
    EXPECT_EQ(arm->collision(q, keep.get(), cfg), "") << yaw;
  }
}

TEST_F(Collision, ExistingGraspPosesClear)
{
  EXPECT_EQ(at({-0.06, 0.23, 0.028}, 90.0), "");  // 바닥 다시 집기 (sim FLOOR_GRASP 최저 높이)
  EXPECT_EQ(at({-0.06, 0.23, 0.033}, 90.0), "");  // mission.yaml 누운 캔
  // stations 옆 파지 (수평). 팀 URDF joint4 하한 -1.30 (+여유 0.05) 때문에 y 0.26 은 IK 없음 → 수평 최소 y ≈ 0.27
  EXPECT_EQ(at({-0.03, 0.27, 0.145}, 0.0), "");
  EXPECT_EQ(at({-0.03, 0.36, 0.145}, 0.0), "");
  EXPECT_EQ(at({0.0, 0.30, 0.25}, 0.0), "");      // place bin
  EXPECT_EQ(at({0.0, 0.24, 0.20}, 60.0), "");     // place drop
}

TEST_F(Collision, TipAndFingerFloorClearance)
{
  // tip z=0.01 < tip_floor_clearance 0.02 → tip 이 걸린다
  EXPECT_NE(at({-0.06, 0.23, 0.01}, 90.0).find("end_effector_link"), std::string::npos);
  // 팀 URDF: 손끝이 tip 보다 약 1 cm 아래 (이전 2.1 cm). tip 여유 0.02 를 지키면 손끝은 0.01 이상 → tip 여유가 먼저 걸린다
  EXPECT_EQ(at({-0.06, 0.23, 0.022}, 90.0), "");
  // 손가락 바닥 여유를 키우면 손가락 판정이 걸린다 (윤곽 판정 자체는 살아 있음)
  {
    auto strict = cfg;
    strict.finger_floor_clearance = 0.015;
    const auto s = arm->solve({-0.06, 0.23, 0.022}, M_PI / 2, 0.05);
    ASSERT_FALSE(s.empty());
    EXPECT_NE(arm->collision(s.front().values(), keep.get(), strict).find("손가락"), std::string::npos);
  }
  // 손끝 위치는 URDF + 메시 길이: 위에서 내려갈 때 tip 보다 (손가락 원점 x + finger_tip) - tip x 아래
  const auto sols = arm->solve({-0.06, 0.23, 0.05}, M_PI / 2, 0.05);
  ASSERT_FALSE(sols.empty());
  double lowest = 1.0;
  for (const auto & line : arm->finger_outline(sols.front().values(), cfg)) {
    for (const auto & p : line) {
      lowest = std::min(lowest, p.z());
    }
  }
  EXPECT_NEAR(lowest, 0.05 - (0.070595812 + 0.0747 - 0.135289393), 1e-6);
}

TEST_F(Collision, StationSideGraspPregraspClear)
{
  // 받침대(stations) 옆 파지 전제 시험. 발제가 바닥 수거로 바뀌어 받침대가 없어졌고 (#20), #15 손끝 길이·
  // joint4 하한 -1.30 으로 pitch 0 의 y 0.26 은 도달 불가 → 건너뜀. 바닥 파지는 Config.GraspCellsReachable 이 검사.
  GTEST_SKIP() << "받침대 옆 파지 (발제에서 받침대 없어짐)";
  // stations 옆 파지 y=0.26 의 pregrasp (EE y 0.20, 수평). 예전 link5→손가락 모서리 대각선 모델은 존재하지 않는
  // 선을 차체 상자에 넣어 거부했다. 실제 윤곽(뿌리 블록 아래 모서리는 차체 위 약 12 mm) 으로는 통과해야 한다.
  recycle_kinematics::KeepOut planner_keep(*model, {"base_link"}, 0.025);
  const auto sols = arm->solve({-0.03, 0.20, 0.145}, 0.0, 0.06);
  ASSERT_FALSE(sols.empty());
  EXPECT_EQ(arm->collision(sols.front().values(), &planner_keep, cfg), "");
  // 손가락 윤곽을 차체 상자 안으로 넣으면 여전히 거부 (finger_keepout_margin 을 크게)
  auto strict = cfg;
  strict.finger_keepout_margin = 0.03;
  EXPECT_NE(arm->collision(sols.front().values(), &planner_keep, strict).find("손가락"), std::string::npos);
}

TEST_F(Collision, LinkSegmentThroughKeepOut)
{
  // link3·link4·link5·tip·손가락 끝 점은 모두 상자 밖이고 바닥 위인데, link4→link5 선분이 차체 상자 위 모서리를 지난다
  // (예전 점 검사로는 통과하던 자세)
  JointValues q{{"joint1", -1.18}, {"joint2", 1.44}, {"joint3", -0.29}, {"joint4", -1.28}};
  for (const auto & [name, p] : arm->link_points(q)) {
    if (name != "link2") {
      EXPECT_EQ(keep->hit(p), "") << name;
    }
  }
  for (const auto & line : arm->finger_outline(q, cfg)) {
    for (const auto & p : line) {
      EXPECT_EQ(keep->hit(p), "");
    }
  }
  const std::string why = arm->collision(q, keep.get(), cfg);
  EXPECT_NE(why.find("선분"), std::string::npos) << why;
  EXPECT_NE(why.find("base_link"), std::string::npos) << why;
  // keepout 없이 보면 바닥은 통과
  EXPECT_EQ(arm->collision(q, nullptr, cfg), "");
}

// 손목 D435 + 브라켓 (팀 URDF 12-02). 링크 중심선·손가락 윤곽만 보던 판정은 link5 위 약 6 cm 의 카메라를 몰랐다.
class WristCollision : public Collision
{
protected:
  // 손목 윤곽 검사만 끈 설정 (바닥 여유 음수, keepout radius 를 크게 음수) — 다른 판정은 그대로
  recycle_kinematics::ArmCollisionConfig no_wrist() const
  {
    auto off = cfg;
    off.wrist_floor_clearance = -1.0;
    off.wrist_keepout_margin = -1.0;
    return off;
  }
  static JointValues pose(double q1, double q2, double q3, double q4)
  {
    return {{"joint1", q1}, {"joint2", q2}, {"joint3", q3}, {"joint4", q4}};
  }
};

TEST_F(WristCollision, OutlineFromUrdf)
{
  // camera_link 의 box 충돌형상 (URDF) 과 wrist_bracket 경계 상자, 두 개
  const auto wrist = arm->wrist_outline(pose(0, -1.0, 0.7, 0.3), cfg);
  ASSERT_EQ(wrist.size(), 2u);
  EXPECT_EQ(wrist[0].first, "camera_link");
  EXPECT_EQ(wrist[1].first, "wrist_bracket");
  // 카메라 상자 표면 점 사이 최대 거리 = 상자 대각선 (d435.urdf.xacro 25.05 x 90 x 25 mm)
  double diag = 0.0;
  for (const auto & p : wrist[0].second) {
    for (const auto & r : wrist[0].second) {
      diag = std::max(diag, (p - r).norm());
    }
  }
  EXPECT_NEAR(diag, Eigen::Vector3d(0.02505, 0.09, 0.025).norm(), 1e-9);
}

TEST_F(WristCollision, BracketBoxMatchesStl)
{
  // ArmCollisionConfig 의 브라켓 경계 상자는 URDF 충돌 메시 project3_wrist.stl (이진 STL, mm) 꼭짓점 min/max
  std::ifstream in(TEST_WRIST_STL, std::ios::binary);
  ASSERT_TRUE(in.good()) << TEST_WRIST_STL;
  char header[80];
  uint32_t n = 0;
  in.read(header, 80);
  in.read(reinterpret_cast<char *>(&n), 4);
  ASSERT_GT(n, 0u);
  Eigen::Vector3d lo = Eigen::Vector3d::Constant(1e9), hi = Eigen::Vector3d::Constant(-1e9);
  for (uint32_t t = 0; t < n; ++t) {
    float f[12];
    uint16_t attr = 0;
    in.read(reinterpret_cast<char *>(f), sizeof(f));
    in.read(reinterpret_cast<char *>(&attr), 2);
    ASSERT_TRUE(in.good());
    for (int v = 1; v <= 3; ++v) {  // f[0..2] 은 법선
      const Eigen::Vector3d p(f[3 * v], f[3 * v + 1], f[3 * v + 2]);
      lo = lo.cwiseMin(p * 0.001);
      hi = hi.cwiseMax(p * 0.001);
    }
  }
  EXPECT_TRUE(lo.isApprox(cfg.wrist_bracket_lo, 1e-6)) << lo.transpose();
  EXPECT_TRUE(hi.isApprox(cfg.wrist_bracket_hi, 1e-6)) << hi.transpose();
}

TEST_F(WristCollision, NormalPosesClear)
{
  // 운반 자세·바닥 보기 자세: 손목은 차체·바닥과 멀다 (손목 판정을 켜도 통과)
  for (double yaw : {0.0, 1.57, -1.57}) {
    EXPECT_EQ(arm->collision(pose(yaw, -1.0, 0.7, 0.3), keep.get(), cfg), "") << yaw;
    EXPECT_EQ(arm->collision(pose(yaw, -0.6, 0.3, 0.8), keep.get(), cfg), "") << yaw;
  }
}

TEST_F(WristCollision, CameraIntoBodyRejected)
{
  // 손목을 안쪽으로 꺾어 (joint4 1.6~2.0) 손끝이 차체 쪽을 보는 자세: 링크 선분·손가락은 keepout 밖인데
  // link5 위 카메라가 차체 상자 안으로 들어간다 (전에는 통과). planner 여유(0.025)로도 손목 외 판정은 통과
  recycle_kinematics::KeepOut planner_keep(*model, {"base_link"}, 0.025);
  for (const auto & q : {pose(0, 0.5, 0.96, 1.6), pose(0, -0.7, 1.56, 2.0)}) {
    EXPECT_EQ(arm->collision(q, keep.get(), no_wrist()), "");
    EXPECT_EQ(arm->collision(q, &planner_keep, no_wrist()), "");
    const std::string why = arm->collision(q, keep.get(), cfg);
    EXPECT_NE(why.find("손목 camera_link"), std::string::npos) << why;
    EXPECT_NE(why.find("base_link"), std::string::npos) << why;
  }
}

TEST_F(WristCollision, CameraBelowFloorRejected)
{
  // 앞으로 숙이고 손목을 꺾은 자세: link2~tip·손가락은 바닥 위인데 카메라 아래 모서리가 바닥 밑 (z < 0).
  // (이 자세는 link4→link5 가 차체 상자에도 걸려, keepout 을 켜면 그쪽이 먼저 걸린다 — 바닥 판정만 보려고 keepout 없이)
  const auto q = pose(0, 1.3, 0.06, 1.5);
  EXPECT_EQ(arm->collision(q, nullptr, no_wrist()), "");
  const std::string why = arm->collision(q, nullptr, cfg);
  EXPECT_NE(why.find("손목 camera_link"), std::string::npos) << why;
  EXPECT_NE(why.find("바닥"), std::string::npos) << why;
}

TEST_F(WristCollision, NoWristCameraNoExtraPoints)
{
  // 손목 카메라가 팔에 없으면 (wrist_d435:=false 처럼 차체에 단 경우) 추가 점 없이 기존 동작
  std::ifstream in(TEST_URDF);
  std::stringstream ss;
  ss << in.rdbuf();
  std::string xml = ss.str();
  const std::string from = "<parent link=\"link5\"/>\n    <child link=\"wrist_bracket\"/>";
  const auto at = xml.find(from);
  ASSERT_NE(at, std::string::npos);
  xml.replace(at, from.size(), "<parent link=\"base_link\"/>\n    <child link=\"wrist_bracket\"/>");
  const RobotModel body_cam = RobotModel::from_urdf_string(xml);
  ArmKinematics plain(body_cam);
  const auto q = pose(0, 0.5, 0.96, 1.6);
  EXPECT_TRUE(plain.wrist_outline(q, cfg).empty());
  EXPECT_EQ(plain.collision(q, keep.get(), cfg), "");
}

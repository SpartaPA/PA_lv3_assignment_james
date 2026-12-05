// VLA 접근 (mission_spec §7 6단계·§8): pre-grasp 목표 계산, outcome → 사이클 처리, 평가 회차 시작 거부
#include <gtest/gtest.h>

#include <cmath>
#include <fstream>
#include <iostream>
#include <regex>
#include <sstream>

#include "recycle_mission_core/logic/mission_logic.hpp"
#include "recycle_mission_core/logic/vla_approach_logic.hpp"

using namespace recycle_mission;
using recycle_kinematics::JointValues;
using recycle_kinematics::RobotModel;
using recycle_manipulation::ArmPlanner;
using recycle_manipulation::Plan;
using recycle_manipulation::PlannerConfig;
using recycle_manipulation::PregraspStart;

namespace
{

// manipulation.yaml 의 arm_task_server 값 (실행 때 mission 이 그 노드에서 읽어 오는 값과 같은 파일)
double yaml_number(const std::string & key)
{
  std::ifstream f(MANIPULATION_YAML);
  std::stringstream ss;
  ss << f.rdbuf();
  std::smatch m;
  const std::string text = ss.str();
  if (!std::regex_search(text, m, std::regex("\\n\\s+" + key + ":\\s*([-0-9.eE]+)"))) {
    throw std::runtime_error(key + " 이 manipulation.yaml 에 없음");
  }
  return std::stod(m[1]);
}

const recycle_manipulation::Waypoint * find(const std::vector<recycle_manipulation::Waypoint> & wps,
  const std::string & label)
{
  for (const auto & wp : wps) {
    if (wp.label == label) {
      return &wp;
    }
  }
  return nullptr;
}

}  // namespace

class VlaTarget : public ::testing::Test
{
protected:
  void SetUp() override
  {
    model = std::make_unique<RobotModel>(RobotModel::from_urdf_file(TEST_URDF));
    PlannerConfig c;
    c.pregrasp_offset = yaml_number("pregrasp_offset");
    c.limit_margin = yaml_number("limit_margin");
    c.keepout_margin = yaml_number("keepout_margin");
    c.floor_clearance = yaml_number("floor_clearance");
    c.tip_floor_clearance = yaml_number("tip_floor_clearance");
    c.finger_floor_clearance = yaml_number("finger_floor_clearance");
    c.finger_keepout_margin = yaml_number("finger_keepout_margin");
    c.wrist_floor_clearance = yaml_number("wrist_floor_clearance");
    c.wrist_keepout_margin = yaml_number("wrist_keepout_margin");
    planner = std::make_unique<ArmPlanner>(*model, c);
  }
  static PregraspStart yaml_start()
  {
    PregraspStart st;
    st.tolerance = yaml_number("pregrasp_start_tolerance");
    st.max_axis_err = yaml_number("pregrasp_start_max_axis_err_deg") * M_PI / 180;
    st.max_joint_step = yaml_number("pregrasp_align_max_joint_step");
    return st;
  }
  Eigen::Vector3d ee(const JointValues & q) const
  {
    return model->fk("base_footprint", "end_effector_link", q).translation();
  }
  std::unique_ptr<RobotModel> model;
  std::unique_ptr<ArmPlanner> planner;
  JointValues home{{"joint1", 0.0}, {"joint2", -1.0}, {"joint3", 0.7}, {"joint4", 0.3}};
};

struct Case
{
  Eigen::Vector3d object;
  double pitch;
  double depth;
};

// 바닥에 누운 물품을 위에서 파지 (mission.yaml grasp_cell·grasp_inward_m·grasp_height_m: 캔·페트·종이팩), 깊이를 준 경우.
// 받침대 옆 수평 파지(-0.03, 0.26, 0.145, pitch 0)는 발제에서 받침대가 없어지고 손목 D435 URDF(#15)로 도달 불가라 뺐다
// (test_arm_planner StationSideGraspFullSequence 와 같은 이유)
const std::vector<Case> kCases{
  {{-0.06, 0.23, 0.025}, M_PI / 2, 0.0},
  {{-0.06, 0.23, 0.024}, M_PI / 2, 0.0},    // 페트: grasp_cell y 0.27 에서 grasp_inward_m 0.04 안쪽
  {{-0.06, 0.225, 0.022}, M_PI / 2, 0.0},
  {{-0.06, 0.23, 0.04}, M_PI / 2, 0.01},   // 깊이: 접근 방향(아래)으로 0.01 m
};

// arm_task_server PICK 과 같은 순서로 계산한 "pregrasp" 경유점의 손끝 위치와 미션이 VLA 에 주는 목표가 같다
TEST_F(VlaTarget, MatchesArmTaskServerPregrasp)
{
  for (const auto & c : kCases) {
    // arm_task_server::execute: target = grasp_point(물품, pitch, depth) → plan_pick
    const Eigen::Vector3d grasp = planner->grasp_point(c.object, c.pitch, c.depth);
    const Plan plan = planner->plan_pick(home, grasp, c.pitch);
    ASSERT_TRUE(plan.ok()) << c.object.transpose() << ": " << plan.error;
    const auto * pre = find(plan.approach, "pregrasp");
    ASSERT_NE(pre, nullptr);
    std::string why;
    const auto t = vla_pregrasp_target(*planner, c.object, c.pitch, c.depth, &why);
    ASSERT_TRUE(t) << why;
    EXPECT_LT((ee(pre->joints) - *t).norm(), 2e-4) << c.object.transpose();
    // pregrasp_offset 만큼 파지점에서 떨어져 있다
    EXPECT_NEAR((*t - grasp).norm(), planner->config().pregrasp_offset, 1e-9);
  }
}

TEST_F(VlaTarget, DepthPushesAlongApproach)
{
  // 위에서 (pitch 90°) 깊이 0.02 → 파지점이 0.02 m 아래 (IK 와 무관한 순수 계산)
  const Eigen::Vector3d o(-0.06, 0.27, 0.06);
  const Eigen::Vector3d g = planner->grasp_point(o, M_PI / 2, 0.02);
  EXPECT_NEAR(g.z(), o.z() - 0.02, 1e-9);
  EXPECT_NEAR(g.x(), o.x(), 1e-9);
  EXPECT_EQ(planner->grasp_point(o, M_PI / 2, 0.0), o);
}

TEST_F(VlaTarget, UnreachableTargetExplains)
{
  std::string why;
  EXPECT_FALSE(vla_pregrasp_target(*planner, {0.9, 0.0, 0.03}, M_PI / 2, 0.0, &why));
  EXPECT_NE(why.find("IK"), std::string::npos) << why;
}

// VLA 가 pregrasp 에 데려다 놓은 뒤의 PICK (ArmTask start_from_pregrasp)
TEST_F(VlaTarget, PickFromPregraspSkipsApproach)
{
  const PregraspStart st = yaml_start();
  for (const auto & c : kCases) {
    const Eigen::Vector3d grasp = planner->grasp_point(c.object, c.pitch, c.depth);
    const Plan full = planner->plan_pick(home, grasp, c.pitch);
    ASSERT_TRUE(full.ok()) << full.error;
    const JointValues at_pre = find(full.approach, "pregrasp")->joints;
    const Plan p = planner->plan_pick_from_pregrasp(at_pre, grasp, c.pitch, st);
    ASSERT_TRUE(p.ok()) << c.object.transpose() << ": " << p.error;
    ASSERT_FALSE(p.approach.empty());
    EXPECT_EQ(p.approach.front().label, "pregrasp_align");
    for (const char * skipped : {"fold", "turn", "above", "pregrasp"}) {
      EXPECT_EQ(find(p.approach, skipped), nullptr) << skipped;
    }
    EXPECT_EQ(p.approach.back().label, "grasp");
    EXPECT_LT((ee(p.approach.back().joints) - grasp).norm(), 2e-4);
    // 정렬 이동은 작다 (손끝이 이미 pregrasp 에 있음)
    EXPECT_LT((ee(p.approach.front().joints) - ee(at_pre)).norm(), 1e-3);
    EXPECT_EQ(p.retreat.back().label, "carry");
  }
}

TEST_F(VlaTarget, PickFromPregraspRefusesFarStart)
{
  const Eigen::Vector3d grasp = planner->grasp_point(kCases[0].object, kCases[0].pitch, 0.0);
  // 접힌 운반 자세에서 바로 내려가지 않는다
  const Plan p = planner->plan_pick_from_pregrasp(home, grasp, kCases[0].pitch, yaml_start());
  EXPECT_FALSE(p.ok());
  EXPECT_NE(p.error.find("pregrasp 에서 시작"), std::string::npos) << p.error;
  EXPECT_TRUE(p.approach.empty());
}

// 정렬 이동이 관절 상한(pregrasp_align_max_joint_step)을 넘으면 움직이지 않는다 (IK 가지 바뀜과 같은 처리)
TEST_F(VlaTarget, PickFromPregraspRefusesLargeJointStep)
{
  const auto & c = kCases[0];
  const Eigen::Vector3d grasp = planner->grasp_point(c.object, c.pitch, c.depth);
  const Plan full = planner->plan_pick(home, grasp, c.pitch);
  ASSERT_TRUE(full.ok()) << full.error;
  JointValues cur = find(full.approach, "pregrasp")->joints;
  cur["joint4"] += 0.01;  // 손끝 약 1 mm·축 0.6° → 위치·축 검사는 통과
  PregraspStart st = yaml_start();
  ASSERT_TRUE(planner->plan_pick_from_pregrasp(cur, grasp, c.pitch, st).ok());
  st.max_joint_step = 0.005;
  const Plan p = planner->plan_pick_from_pregrasp(cur, grasp, c.pitch, st);
  EXPECT_FALSE(p.ok());
  EXPECT_NE(p.error.find("IK 가지"), std::string::npos) << p.error;
  EXPECT_TRUE(p.approach.empty());
}

// VLA 가 다른 IK 가지(팔꿈치 위/아래)로 pregrasp 에 왔으면 계획은 그 가지(현재에 가장 가까운 해)로 내려간다.
// plan_pick 의 가지로 바꾸며 크게 도는 정렬 이동을 만들지 않는다. 충돌 근사를 끈 계획기로 (가지 선택만 보려고)
TEST_F(VlaTarget, PickFromPregraspKeepsCurrentBranch)
{
  PlannerConfig loose = planner->config();
  loose.keepout_links.clear();
  loose.floor_clearance = loose.tip_floor_clearance = loose.finger_floor_clearance = -1.0;
  loose.wrist_floor_clearance = -1.0;
  const ArmPlanner lp(*model, loose);
  const PregraspStart st = yaml_start();
  int other_branch = 0;
  for (const auto & c : kCases) {
    const Eigen::Vector3d grasp = lp.grasp_point(c.object, c.pitch, c.depth);
    std::string why;
    const auto pre = lp.pregrasp_point(grasp, c.pitch, &why);
    ASSERT_TRUE(pre) << why;
    const auto sols = lp.kinematics().solve(*pre, c.pitch, loose.limit_margin);
    std::cout << c.object.transpose() << ": pregrasp IK 해 " << sols.size() << " 개\n";
    for (const auto & sol : sols) {
      const JointValues q = sol.values();
      const Plan p = lp.plan_pick_from_pregrasp(q, grasp, c.pitch, st);
      if (!p.ok()) {
        // 이 가지로는 내려갈 수 없음 → 다른 가지로 바꾸지 않고 거부해야 한다 (움직임 없음)
        EXPECT_TRUE(p.approach.empty());
        continue;
      }
      double d = 0.0;
      for (const auto & n : recycle_kinematics::kArmJoints) {
        d = std::max(d, std::abs(p.approach.front().joints.at(n) - q.at(n)));
      }
      EXPECT_LE(d, st.max_joint_step) << c.object.transpose();
      EXPECT_LT(d, 1e-3) << "현재 자세가 곧 pregrasp IK 해이므로 정렬은 거의 0";
      ++other_branch;
    }
  }
  EXPECT_GT(other_branch, 0);
}

// 현재 자세가 충돌 근사(바닥·차체)에 걸리면 움직이지 않는다
TEST_F(VlaTarget, PickFromPregraspRefusesCollidingCurrent)
{
  const Eigen::Vector3d grasp = planner->grasp_point(kCases[2].object, kCases[2].pitch, 0.0);
  PregraspStart st = yaml_start();
  st.tolerance = 10.0;     // 위치·축 검사를 지나 충돌 검사까지 가게
  st.max_axis_err = M_PI;
  const JointValues down{{"joint1", 0.0}, {"joint2", 1.5}, {"joint3", 0.0}, {"joint4", 0.0}};  // 앞으로 뻗어 바닥 아래
  const Plan p = planner->plan_pick_from_pregrasp(down, grasp, kCases[2].pitch, st);
  EXPECT_FALSE(p.ok());
  EXPECT_NE(p.error.find("충돌"), std::string::npos) << p.error;
  EXPECT_TRUE(p.approach.empty());
}

// ---------------- outcome → 사이클 처리 ----------------
TEST(VlaDecision, ReachedGoesToPickInBothKinds)
{
  for (const char * kind : {"eval", "practice"}) {
    const auto d = decide_vla_approach("reached", "", kind, 1, ApproachPolicy{});
    EXPECT_EQ(d.action, ApproachAction::PICK_FROM_PREGRASP) << kind;
  }
}

TEST(VlaDecision, TimeoutRetriesOnceThenEvalFails)
{
  ApproachPolicy p;  // max_attempts 2 = 재시도 1회 (spec §7)
  EXPECT_EQ(decide_vla_approach("timeout", "", "eval", 1, p).action, ApproachAction::RETRY);
  const auto d = decide_vla_approach("timeout", "", "eval", 2, p);
  EXPECT_EQ(d.action, ApproachAction::FAIL);
  EXPECT_NE(d.reason.find("대신하지 않음"), std::string::npos) << d.reason;
  // 거부·멈춤은 다시 열지 않는다
  EXPECT_EQ(decide_vla_approach("rejected", "", "eval", 1, p).action, ApproachAction::FAIL);
  EXPECT_EQ(decide_vla_approach("stopped", "", "eval", 1, p).action, ApproachAction::FAIL);
}

TEST(VlaDecision, EvalNeverFallsBackEvenIfAllowed)
{
  ApproachPolicy p;
  p.fallback_in_practice = true;
  for (const char * o : {"timeout", "rejected", "stopped", "enable_refused", "no_result", "target_error"}) {
    const auto d = decide_vla_approach(o, "why", "eval", p.max_attempts, p);
    EXPECT_EQ(d.action, ApproachAction::FAIL) << o;
    EXPECT_NE(d.reason.find(o), std::string::npos) << d.reason;  // 원인을 남긴다
  }
}

TEST(VlaDecision, PracticeFallbackOnlyWhenEnabled)
{
  ApproachPolicy off;
  ApproachPolicy on;
  on.fallback_in_practice = true;
  for (const char * o : {"timeout", "rejected", "enable_refused", "no_result"}) {
    EXPECT_EQ(decide_vla_approach(o, "", "practice", 2, off).action, ApproachAction::FAIL) << o;
    EXPECT_EQ(decide_vla_approach(o, "", "practice", 2, on).action, ApproachAction::FALLBACK) << o;
  }
  // 멈춤(E-stop)·목표 계산 실패는 연습이라도 대신하지 않는다
  EXPECT_EQ(decide_vla_approach("stopped", "", "practice", 2, on).action, ApproachAction::FAIL);
  EXPECT_EQ(decide_vla_approach("target_error", "", "practice", 2, on).action, ApproachAction::FAIL);
  // 첫 timeout 은 연습도 VLA 로 한 번 더
  EXPECT_EQ(decide_vla_approach("timeout", "", "practice", 1, on).action, ApproachAction::RETRY);
}

TEST(VlaDecision, RunPlanEvalForcesVla)
{
  // 평가 회차는 use_vla_approach=false 여도 켠다. 어댑터가 없으면 시작 거부
  auto r = plan_vla_run(false, "eval", true, "");
  EXPECT_TRUE(r.use);
  EXPECT_EQ(r.refuse, "");
  EXPECT_NE(r.warning, "");
  r = plan_vla_run(false, "eval", false, "");
  EXPECT_NE(r.refuse.find("/vla/enable"), std::string::npos) << r.refuse;
  r = plan_vla_run(true, "eval", true, "robot_description 대기");
  EXPECT_NE(r.refuse.find("준비 안 됨"), std::string::npos) << r.refuse;
  // 연습: 기본(false) 이면 VLA 없이, true 인데 어댑터가 없으면 경고만
  r = plan_vla_run(false, "practice", false, "아무거나");
  EXPECT_FALSE(r.use);
  EXPECT_EQ(r.refuse, "");
  r = plan_vla_run(true, "practice", false, "");
  EXPECT_TRUE(r.use);
  EXPECT_EQ(r.refuse, "");
  EXPECT_NE(r.warning.find("/vla/enable"), std::string::npos);
  r = plan_vla_run(true, "practice", true, "");
  EXPECT_TRUE(r.use && r.refuse.empty() && r.warning.empty());
}

TEST(VlaDecision, SettleNeedsFreshIdleStatusAndStillJoints)
{
  SettleParams p;
  EXPECT_EQ(judge_settle(0.1, false, false, 1.0, p), Settle::WAIT);  // 창이 닫힌 뒤 상태를 아직 못 받음
  EXPECT_EQ(judge_settle(0.1, true, true, 1.0, p), Settle::WAIT);    // Gate 가 아직 궤적 실행 중
  EXPECT_EQ(judge_settle(0.1, true, false, 0.1, p), Settle::WAIT);   // 관절이 멈춘 지 hold_s 안 됨
  EXPECT_EQ(judge_settle(0.1, true, false, p.hold_s, p), Settle::OK);
  EXPECT_EQ(judge_settle(p.timeout_s + 0.1, true, true, 0.0, p), Settle::TIMEOUT);
}

TEST(VlaDecision, ActionNames)
{
  EXPECT_STREQ(to_string(ApproachAction::FALLBACK), "fallback");
  EXPECT_STREQ(kVlaFailStage, "Pick/MOVE_ARM_TO_PREGRASP");
  EXPECT_EQ(stage_name(Task::PICK, Action::MOVE_ARM_TO_PREGRASP), kVlaFailStage);  // 미션이 쓰는 이름과 같게
  EXPECT_STREQ(kVlaFallbackKind, "vla_fallback");
}

// recycle_vla 기록 재계산 단위 테스트: decide() 로 만든 step 줄을 노드와 같은 필드로 적고, 재계산이 일치·불일치·부분을
// 올바르게 내는지. 파라미터는 설치 전 소스의 vla_adapter.yaml · safety_gate.yaml 을 그대로 읽는다.
#include <gtest/gtest.h>

#include <cmath>
#include <fstream>
#include <limits>
#include <sstream>
#include <string>

#include "recycle_vla/recompute.hpp"

using namespace recycle_vla;
using nlohmann::json;

namespace
{
std::string read_file(const std::string & p)
{
  std::ifstream f(p);
  std::stringstream ss;
  ss << f.rdbuf();
  return ss.str();
}

// vla_adapter_node.cpp on_action 이 쓰는 필드와 같게 (+ 재계산용 joint_state · joint_state_age_s)
json step_json(const DecisionInput & in, const Decision & d, long long seq, const std::string & run_id,
  bool with_state = true)
{
  json j;
  j["type"] = "step";
  j["run_id"] = run_id;
  j["seq"] = seq;
  const long long sec = static_cast<long long>(std::floor(in.raw.stamp));
  j["image_stamp"] = in.raw.stamp;
  j["image_stamp_sec"] = sec;
  j["image_stamp_nanosec"] = static_cast<long long>(std::llround((in.raw.stamp - sec) * 1e9));
  j["now"] = in.now;
  j["latency_s"] = in.now - in.raw.stamp;
  j["role"] = in.role;
  j["raw_names"] = in.raw.names;
  std::vector<std::string> text;
  for (double v : in.raw.values) {
    std::ostringstream o;
    o.precision(9);
    if (std::isfinite(v)) {
      o << v;
    } else {
      o << std::to_string(v);  // 노드와 같은 "nan" / "inf"
    }
    text.push_back(o.str());
  }
  j["raw_text"] = text;
  j["verdict"] = d.verdict;
  j["reason"] = d.reason;
  j["check"] = d.check;
  auto comp = [](const Component & c) {return json{{"verdict", c.verdict}, {"reason", c.reason}, {"check", c.check}};};
  j["components"] = {{"base", comp(d.base)}, {"arm", comp(d.arm_part)}, {"gripper", comp(d.gripper_part)}};
  j["sent"] = d.send;
  if (d.send) {
    json st = json::array({nullptr, nullptr, nullptr, nullptr, nullptr});
    if (d.arm) {
      for (size_t i = 0; i < d.arm->joints.size(); ++i) {
        for (size_t k = 0; k < kArmJoints.size(); ++k) {
          if (kArmJoints[k] == d.arm->joints[i]) {
            st[k] = d.arm->step[i];
          }
        }
      }
    }
    if (d.gripper && !d.gripper->step.empty()) {
      st[4] = d.gripper->step.front();
    }
    j["sent_target"] = st;
  } else {
    j["sent_target"] = nullptr;
  }
  if (with_state) {
    j["joint_state"] = in.current;
    j["joint_state_age_s"] = in.joint_state_age;
  }
  return j;
}
}  // namespace

class Recompute : public ::testing::Test
{
protected:
  void SetUp() override
  {
    params = load_adapter_params(ADAPTER_YAML, GATE_YAML);
    rc = std::make_unique<Recomputer>(read_file(TEST_URDF), params);
    // 노드와 같은 검사기 (Recomputer 내부와 별도로 만든 것으로 기록을 만든다)
    model = std::make_unique<recycle_kinematics::RobotModel>(recycle_kinematics::RobotModel::from_urdf_file(TEST_URDF));
    kin = std::make_unique<recycle_kinematics::ArmKinematics>(*model);
    keepout = std::make_unique<recycle_kinematics::KeepOut>(*model, params.keepout_links, params.keepout_margin);
    arm = std::make_unique<recycle_safety_gate::TrajectoryChecker>(
      *model, params.arm_joints, params.arm_limits, keepout.get(), kin.get());
    gripper = std::make_unique<recycle_safety_gate::TrajectoryChecker>(*model, params.gripper_joints,
      params.gripper_limits);
  }

  DecisionInput input(std::vector<double> values, double age = 0.1)
  {
    DecisionInput in;
    in.raw.stamp = 1765000000.25;  // 실물 벽시계 크기 (유효숫자 9 자리 now 로는 안 되는 값)
    in.raw.names = kActionNames;
    in.raw.values = std::move(values);
    in.now = in.raw.stamp + age;
    in.window_open = true;
    in.role = "approach";
    in.role_joints = kArmJoints;
    in.current = home;
    in.joint_state_age = 0.05;
    return in;
  }

  Decision decide_(const DecisionInput & in) { return decide(in, arm.get(), gripper.get(), kin.get(), params.cfg); }

  json window() const
  {
    return json{{"type", "window_open"}, {"run_id", "w1"}, {"role", "approach"}, {"role_joints", kArmJoints},
      {"step_time", params.cfg.step_time}, {"arm_max_step", params.cfg.arm_max_step},
      {"max_stamp_age", params.cfg.max_stamp_age}, {"limit_margin_arm", params.arm_limits.limit_margin}};
  }

  RecomputeSummary run(const std::vector<json> & steps)
  {
    std::vector<json> recs{window()};
    recs.insert(recs.end(), steps.begin(), steps.end());
    return rc->run(recs);
  }

  recycle_kinematics::JointValues home{{"joint1", 0.0}, {"joint2", -1.0}, {"joint3", 0.7}, {"joint4", 0.3},
    {"gripper_left_joint", 0.015}};
  AdapterParams params;
  std::unique_ptr<Recomputer> rc;
  std::unique_ptr<recycle_kinematics::RobotModel> model;
  std::unique_ptr<recycle_kinematics::ArmKinematics> kin;
  std::unique_ptr<recycle_kinematics::KeepOut> keepout;
  std::unique_ptr<recycle_safety_gate::TrajectoryChecker> arm, gripper;
};

TEST_F(Recompute, LoadsSameValuesAsLaunch)
{
  // safety_gate.yaml 의 tip_floor_clearance 0.02 가 노드 기본값 0.0 을 덮어써야 한다 (launch gate_params 와 같게)
  EXPECT_DOUBLE_EQ(params.arm_limits.tip_floor_clearance, 0.02);
  EXPECT_DOUBLE_EQ(params.cfg.tip_floor_clearance, 0.02);
  EXPECT_DOUBLE_EQ(params.cfg.arm_max_step, 0.07);
  EXPECT_EQ(params.sources.size(), 2u);
}

TEST_F(Recompute, AcceptRejectHoldAllMatch)
{
  std::vector<json> steps;
  const std::vector<std::vector<double>> cases = {
    {0.0, 0.0, 0.3, -1.0, 0.7, 0.3, 0.015},      // accept (걸음 변환)
    {0.0, 0.0, 5.0, -1.0, 0.7, 0.3, 0.015},      // 관절 한계 밖 → target reject
    {0.2, 0.0, 0.0, -1.0, 0.7, 0.3, 0.015},      // 바퀴 성분 거부 (팔은 hold)
    {0.0, 0.0, 0.0, -1.0, 0.7, 0.3, 0.001},      // 접근 중 그리퍼 닫기 후보 거부
    {0.0, 0.0, std::nan(""), -1.0, 0.7, 0.3, 0.015},  // NaN → format reject
  };
  long long seq = 0;
  for (const auto & v : cases) {
    const auto in = input(v);
    steps.push_back(step_json(in, decide_(in), ++seq, "w1"));
  }
  const auto old_in = input({0.0, 0.0, 0.3, -1.0, 0.7, 0.3, 0.015}, 0.8);  // 관측 나이 0.8 s → format reject
  steps.push_back(step_json(old_in, decide_(old_in), ++seq, "w1"));
  const auto s = run(steps);
  ASSERT_EQ(s.steps.size(), steps.size());
  for (const auto & r : s.steps) {
    EXPECT_EQ(r.status, "match") << "seq " << r.seq << ": " << (r.diffs.empty() ? r.note : r.diffs.front());
  }
  EXPECT_EQ(s.steps[0].logged_verdict, "accept");
  EXPECT_EQ(s.steps[1].logged_verdict, "reject");
  EXPECT_FALSE(s.any_mismatch());
}

TEST_F(Recompute, TamperedRecordIsMismatch)
{
  const auto in = input({0.0, 0.0, 5.0, -1.0, 0.7, 0.3, 0.015});
  json j = step_json(in, decide_(in), 1, "w1");
  j["verdict"] = "accept";  // 거부된 후보를 보낸 것처럼 기록
  j["sent"] = true;
  const auto in2 = input({0.0, 0.0, 0.3, -1.0, 0.7, 0.3, 0.015});
  json k = step_json(in2, decide_(in2), 2, "w1");
  k["sent_target"][0] = 0.2;  // 보낸 값이 걸음 한도(0.07)를 넘음
  const auto s = run({j, k});
  ASSERT_EQ(s.steps.size(), 2u);
  EXPECT_EQ(s.steps[0].status, "mismatch");
  EXPECT_EQ(s.steps[1].status, "mismatch");
  EXPECT_NE(s.steps[1].diffs.front().find("sent_target[0]"), std::string::npos);
  EXPECT_TRUE(s.any_mismatch());
}

TEST_F(Recompute, WithoutJointStateIsPartialButFormatStillChecked)
{
  const auto ok = input({0.0, 0.0, 0.3, -1.0, 0.7, 0.3, 0.015});
  const auto nan = input({0.0, 0.0, std::nan(""), -1.0, 0.7, 0.3, 0.015});
  json a = step_json(ok, decide_(ok), 1, "w1", false);
  json b = step_json(nan, decide_(nan), 2, "w1", false);
  json c = step_json(ok, decide_(ok), 3, "w1", false);
  c["verdict"] = "reject";  // 형식이 멀쩡한데 형식 거부로 기록 → 불일치
  c["check"] = "format";
  c["reason"] = "joint1 가 NaN/Inf";
  const auto s = run({a, b, c});
  EXPECT_EQ(s.steps[0].status, "partial");
  EXPECT_EQ(s.steps[1].status, "match");  // NaN 은 관절 상태 없이도 재계산 가능
  EXPECT_EQ(s.steps[2].status, "mismatch");
}

TEST_F(Recompute, WindowClosedBusyAndMissingWindow)
{
  auto closed_in = input({0.0, 0.0, 0.3, -1.0, 0.7, 0.3, 0.015});
  closed_in.window_open = false;
  json closed = step_json(closed_in, decide_(closed_in), 1, "");
  json busy = closed;
  busy["run_id"] = "w1";
  busy["verdict"] = "busy";
  json orphan = closed;
  orphan["run_id"] = "w9";
  const auto s = run({closed, busy, orphan});
  EXPECT_EQ(s.steps[0].status, "match");
  EXPECT_EQ(s.steps[1].status, "skipped");
  EXPECT_EQ(s.steps[2].status, "skipped");
}

TEST_F(Recompute, WindowRecordedSettingOverridesFile)
{
  // 창에 기록된 arm_max_step 이 파일과 다르면 기록값으로 재계산하고 경고
  DecisionConfig cfg = params.cfg;
  cfg.arm_max_step = 0.03;
  const auto in = input({0.0, 0.0, 0.3, -1.0, 0.7, 0.3, 0.015});
  const auto d = decide(in, arm.get(), gripper.get(), kin.get(), cfg);
  json w = window();
  w["arm_max_step"] = 0.03;
  const auto s = rc->run({w, step_json(in, d, 1, "w1")});
  EXPECT_EQ(s.steps[0].status, "match");
  ASSERT_FALSE(s.warnings.empty());
  EXPECT_NE(s.warnings.front().find("arm_max_step"), std::string::npos);
}

TEST_F(Recompute, NowSecNanosecPreferredOverLatency)
{
  // 노드는 decide() 에 넣은 받은 시각을 now_sec/now_nanosec 로 남긴다 → latency_s 가 틀려도 그 값으로 재계산
  const auto in = input({0.0, 0.0, 0.3, -1.0, 0.7, 0.3, 0.015}, 0.8);  // 영상 나이 0.8 s > max_stamp_age
  const auto d = decide_(in);
  ASSERT_EQ(d.verdict, "reject");
  json j = step_json(in, d, 1, "w1");
  const long long ns = std::llround(in.now * 1e9);
  j["now_sec"] = ns / 1000000000LL;
  j["now_nanosec"] = ns % 1000000000LL;
  j["latency_s"] = 0.0;  // now_sec 가 없으면 이 값으로 "신선함" → 불일치가 나야 함
  EXPECT_EQ(run({j}).steps[0].status, "match");
  j.erase("now_sec");
  j.erase("now_nanosec");
  EXPECT_EQ(run({j}).steps[0].status, "mismatch");
}

TEST_F(Recompute, WindowRecordedGateValuesOverrideFile)
{
  // 노드가 window_open 에 남긴 검사값 (tip_floor_clearance·keepout_links 등) 이 파일과 다르면 기록값으로
  AdapterParams p = params;
  p.arm_limits.tip_floor_clearance = 0.0;
  p.cfg.tip_floor_clearance = 0.0;
  const auto in = input({0.0, 0.0, 0.3, -1.0, 0.7, 0.3, 0.015});
  recycle_safety_gate::TrajectoryChecker arm0(*model, p.arm_joints, p.arm_limits, keepout.get(), kin.get());
  const auto d = decide(in, &arm0, gripper.get(), kin.get(), p.cfg);
  json w = window();
  w["tip_floor_clearance"] = 0.0;
  w["keepout_links"] = params.keepout_links;
  w["arm_check_collision"] = params.arm_limits.check_collision;
  const auto s = rc->run({w, step_json(in, d, 1, "w1")});
  EXPECT_EQ(s.steps[0].status, "match");
  ASSERT_EQ(s.warnings.size(), 1u);  // 같은 값(keepout_links·arm_check_collision)은 경고 없음
  EXPECT_NE(s.warnings.front().find("tip_floor_clearance"), std::string::npos);
}

TEST(RecomputeText, ParseRawText)
{
  EXPECT_TRUE(std::isnan(parse_raw_text("nan")));
  EXPECT_TRUE(std::isnan(parse_raw_text("-nan")));
  EXPECT_EQ(parse_raw_text("-inf"), -std::numeric_limits<double>::infinity());
  EXPECT_DOUBLE_EQ(parse_raw_text("0.25"), 0.25);
}

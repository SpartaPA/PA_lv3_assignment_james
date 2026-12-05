// VLM 대상 선택 단계 (ROS): 가짜 SelectTarget 서비스로 보류·진행·시간 초과·서비스 없음·TF 없음을 확인한다.
// perception_master SearchServer 는 poll() 결과가 GO 일 때만 이동을 시작하므로, 여기서 "HOLD 면 대상이 없다" 를 보면
// 보류 때 Nav·팔 명령이 나갈 길이 없음을 확인하는 셈이다 (Master 노드 자체의 시험은 아님).
#include <gtest/gtest.h>

#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <unistd.h>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.hpp>

#include "recycle_mission_core/select/target_select_step.hpp"

using namespace recycle_mission;
using SelectTarget = recycle_interfaces::srv::SelectTarget;
using namespace std::chrono_literals;

namespace
{
bool has(const std::string & s, const std::string & part) { return s.find(part) != std::string::npos; }

class StepTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void SetUp() override
  {
    static int n = 0;
    service_ = "/test_vlm_select_" + std::to_string(getpid()) + "_" + std::to_string(++n);
  }

  // timeout_s, arena 켬 (4×4 m), map→odom = (+1, +1)
  void make_step(double timeout_s = 5.0, bool with_tf = true, bool guard = true, double robot_odom_x = 1.0)
  {
    rclcpp::NodeOptions opt;
    opt.parameter_overrides({
        rclcpp::Parameter("vlm_select.service", service_),
        rclcpp::Parameter("vlm_select.timeout_s", timeout_s),
        rclcpp::Parameter("vlm_select.detector_guard", guard),
        rclcpp::Parameter("vlm_select.arena.enabled", true),
        rclcpp::Parameter("vlm_select.arena.polygon", std::vector<double>{0, 0, 4, 0, 4, 4, 0, 4}),
        rclcpp::Parameter("vlm_select.arena.margin_m", 0.05),
      });
    node_ = std::make_shared<rclcpp::Node>("perception_master_test", opt);
    tf_ = std::make_unique<tf2_ros::Buffer>(node_->get_clock());
    if (with_tf) {
      geometry_msgs::msg::TransformStamped t;
      t.header.frame_id = "map";
      t.child_frame_id = "odom";
      t.transform.translation.x = 1.0;
      t.transform.translation.y = 1.0;
      t.transform.rotation.w = 1.0;
      tf_->setTransform(t, "test", true);
      t.header.frame_id = "odom";
      t.child_frame_id = "base_footprint";
      t.transform.translation.x = robot_odom_x;  // 기본: 로봇 map (2, 2) — 경기장 안
      t.transform.translation.y = 1.0;
      tf_->setTransform(t, "test", true);
    }
    step_ = std::make_unique<TargetSelectStep>(*node_, *tf_, "odom", "map", "base_footprint");
    exec_.add_node(node_);
  }

  // 가짜 VLM. handler 가 응답을 채운다. 받은 요청은 last_ 에
  void make_service(std::function<void(const SelectTarget::Request &, SelectTarget::Response &)> handler)
  {
    server_node_ = std::make_shared<rclcpp::Node>("fake_vlm");
    srv_ = server_node_->create_service<SelectTarget>(service_,
        [this, handler](SelectTarget::Request::ConstSharedPtr q, SelectTarget::Response::SharedPtr r) {
          last_ = *q;
          ++calls_;
          handler(*q, *r);
        });
    exec_.add_node(server_node_);
  }

  // 바로 응답하지 않는 서비스 (시간 초과·늦은 응답 시험). 받은 요청은 held_ 에 두고 나중에 send_response
  void make_silent_service()
  {
    server_node_ = std::make_shared<rclcpp::Node>("fake_vlm_silent");
    silent_ = server_node_->create_service<SelectTarget>(service_,
        [this](std::shared_ptr<rclcpp::Service<SelectTarget>>, std::shared_ptr<rmw_request_id_t> h,
        std::shared_ptr<SelectTarget::Request> q) {
          ++calls_;
          held_.emplace_back(h, *q);
        });
    exec_.add_node(server_node_);
  }

  // 관측 한 프레임 (촬영 시각 = 100 s)
  void observe(std::vector<std::string> no_depth = {}, double stamp_s = 100.0)
  {
    step_->note_frame(rclcpp::Time(static_cast<int64_t>(stamp_s * 1e9), RCL_ROS_TIME),
      {{"can", 1.0, 1.0, 10, 20, 30, 40}}, no_depth);
  }

  void wait_service()
  {
    auto client = node_->create_client<SelectTarget>(service_);
    const auto until = std::chrono::steady_clock::now() + 5s;
    while (!client->service_is_ready() && std::chrono::steady_clock::now() < until) {
      exec_.spin_some(50ms);
      std::this_thread::sleep_for(10ms);
    }
    ASSERT_TRUE(client->service_is_ready());
  }

  std::optional<TargetSelectStep::Result> run(double max_s = 5.0)
  {
    const auto until = std::chrono::steady_clock::now() + std::chrono::duration<double>(max_s);
    while (std::chrono::steady_clock::now() < until) {
      exec_.spin_some(20ms);
      if (auto r = step_->poll()) {
        return r;
      }
      std::this_thread::sleep_for(5ms);
    }
    return std::nullopt;
  }

  // odom 좌표 묶음: 캔 (1,1) → map (2,2), 캔 (-1.5, 1) → map (-0.5, 2) 경기장 밖 (반사), 페트 (0.5, 2) → map (1.5, 3)
  std::vector<Cluster> scene()
  {
    ObservationMerger m(0.1);
    m.add({"can", 1.0, 1.0, 0.07, 0.9});
    m.add({"can", -1.5, 1.0, 0.07, 0.9});
    m.add({"pet", 0.5, 2.0, 0.10, 0.9});
    return m.clusters();
  }

  TargetSelectStep::Request request(std::vector<std::string> requested = {"can"})
  {
    TargetSelectStep::Request q;
    q.run_id = "r1";
    q.instruction = "캔 수거해줘";
    q.requested = std::move(requested);
    q.quality.min_observations = 1;
    q.quality.min_score = 0.0;
    return q;
  }

  std::string service_;
  rclcpp::executors::SingleThreadedExecutor exec_;
  rclcpp::Node::SharedPtr node_, server_node_;
  std::unique_ptr<tf2_ros::Buffer> tf_;
  std::unique_ptr<TargetSelectStep> step_;
  rclcpp::Service<SelectTarget>::SharedPtr srv_, silent_;
  std::vector<std::pair<std::shared_ptr<rmw_request_id_t>, SelectTarget::Request>> held_;
  SelectTarget::Request last_;
  int calls_ = 0;
  RetryBook retries_{0.15};
};

void mark_all(const SelectTarget::Request & q, SelectTarget::Response & r)
{
  for (const auto & c : q.candidates) {
    r.marked_ids.push_back(c.id);
  }
}
}  // namespace

TEST_F(StepTest, ReflectionDroppedBeforeVlmAndSelectGoes)
{
  make_step();
  make_service([](const SelectTarget::Request & q, SelectTarget::Response & r) {
      mark_all(q, r);
      r.verdict = "select";
      r.selected_id = 1;
      r.raw_output = "{\"verdict\":\"select\",\"id\":1}";
    });
  wait_service();
  observe();
  step_->start(scene(), retries_, request());
  EXPECT_TRUE(step_->busy());
  const auto res = run();
  ASSERT_TRUE(res);
  EXPECT_FALSE(step_->busy());
  // 반사 상 (map -0.5, 2) 은 VLM 에 보내지 않는다
  ASSERT_EQ(last_.candidates.size(), 2u);
  EXPECT_EQ(last_.candidates_in, 3u);
  ASSERT_EQ(last_.dropped_ids.size(), 1u);
  EXPECT_EQ(last_.dropped_reasons[0], "outside_arena");
  EXPECT_EQ(last_.frame_id, "map");
  EXPECT_EQ(last_.candidates[0].class_name, "can");
  EXPECT_NEAR(last_.candidates[0].position.x, 2.0, 1e-9);  // odom (1,1) + (1,1)
  EXPECT_EQ(last_.candidates[1].class_name, "pet");
  EXPECT_EQ(last_.instruction, "캔 수거해줘");
  EXPECT_EQ(rclcpp::Time(last_.capture_stamp).nanoseconds(), 100000000000LL);  // 촬영 시각
  EXPECT_EQ(last_.candidates[0].u_min, 10);  // 촬영 프레임의 탐지 상자
  EXPECT_EQ(res->decision.action, SelectAction::GO);
  EXPECT_EQ(res->decision.cluster, 0u);
  EXPECT_TRUE(has(res->log_json, "\"reason\":\"outside_arena\""));
  EXPECT_TRUE(has(res->log_json, "\"final_action\":\"go\""));
  EXPECT_TRUE(has(res->log_json, "\"vlm_verdict\":\"select\""));
  EXPECT_TRUE(has(res->log_json, "\"detector_count_verdict\":\"select\""));  // 반사를 빼고 센 정상
  EXPECT_TRUE(has(res->log_json, "\"edge_dist_m\":"));
}

TEST_F(StepTest, AmbiguousAndAbsentHold)
{
  make_step();
  std::string verdict = "ambiguous";
  make_service([&verdict](const SelectTarget::Request & q, SelectTarget::Response & r) {
      mark_all(q, r);
      r.verdict = verdict;
      r.selected_id = -1;
    });
  wait_service();
  observe();
  step_->start(scene(), retries_, request());
  auto res = run();
  ASSERT_TRUE(res);
  EXPECT_EQ(res->decision.action, SelectAction::HOLD);
  EXPECT_EQ(res->decision.hold_reason, "ambiguous");
  EXPECT_EQ(res->decision.id, -1);
  EXPECT_TRUE(has(res->log_json, "\"final_action\":\"hold\""));

  verdict = "absent";
  observe();
  step_->start(scene(), retries_, request());  // first_selection 기본 true
  res = run();
  ASSERT_TRUE(res);
  EXPECT_EQ(res->decision.action, SelectAction::HOLD);
  EXPECT_EQ(res->decision.hold_reason, "absent");
}

TEST_F(StepTest, GarbageAndUnmarkedSelectHold)
{
  make_step();
  int mode = 0;
  make_service([&mode](const SelectTarget::Request & q, SelectTarget::Response & r) {
      if (mode == 0) {
        mark_all(q, r);
        r.verdict = "error";  // vlm_verifier 가 원출력을 읽지 못함
        r.reason = "JSON 아님";
        r.raw_output = "number two please";
      } else {
        r.verdict = "select";  // 그리지 않은 번호
        r.selected_id = 1;
      }
    });
  wait_service();
  observe();
  step_->start(scene(), retries_, request());
  auto res = run();
  ASSERT_TRUE(res);
  EXPECT_EQ(res->decision.action, SelectAction::HOLD);
  EXPECT_EQ(res->decision.hold_reason, "vlm_error");
  EXPECT_TRUE(has(res->log_json, "number two please"));

  mode = 1;
  observe();
  step_->start(scene(), retries_, request());
  res = run();
  ASSERT_TRUE(res);
  EXPECT_EQ(res->decision.action, SelectAction::HOLD);
  EXPECT_EQ(res->decision.hold_reason, "invalid_id");
}

TEST_F(StepTest, NoServiceHoldsImmediately)
{
  make_step();
  observe();
  step_->start(scene(), retries_, request());
  const auto res = step_->poll();  // 기다리지 않고 바로
  ASSERT_TRUE(res);
  EXPECT_EQ(res->decision.action, SelectAction::HOLD);
  EXPECT_EQ(res->decision.hold_reason, "vlm_error");
  EXPECT_TRUE(has(res->decision.detail, "서비스 없음"));
  EXPECT_FALSE(step_->busy());
}

TEST_F(StepTest, NoMapTfHolds)
{
  make_step(5.0, false);
  make_service([](const SelectTarget::Request &, SelectTarget::Response & r) {r.verdict = "select";});
  wait_service();
  observe();
  step_->start(scene(), retries_, request());
  const auto res = step_->poll();
  ASSERT_TRUE(res);
  EXPECT_EQ(res->decision.action, SelectAction::HOLD);
  EXPECT_EQ(res->decision.hold_reason, "vlm_error");
  EXPECT_TRUE(has(res->decision.detail, "TF"));
  EXPECT_EQ(calls_, 0);  // VLM 에 묻지도 않는다
}

TEST_F(StepTest, TimeoutHoldsAndNeverGoes)
{
  make_step(0.5);
  make_silent_service();
  wait_service();
  observe();
  step_->start(scene(), retries_, request());
  const auto res = run(5.0);
  ASSERT_TRUE(res);
  EXPECT_EQ(res->decision.action, SelectAction::HOLD);
  EXPECT_EQ(res->decision.hold_reason, "vlm_error");
  EXPECT_TRUE(has(res->decision.detail, "시간 초과"));
  EXPECT_EQ(calls_, 1);
}

TEST_F(StepTest, CancelDropsPending)
{
  make_step();
  make_silent_service();
  wait_service();
  observe();
  step_->start(scene(), retries_, request());
  EXPECT_TRUE(step_->busy());
  step_->cancel();
  EXPECT_FALSE(step_->busy());
  EXPECT_FALSE(step_->poll());
}

TEST_F(StepTest, BadPolygonRejected)
{
  rclcpp::NodeOptions opt;
  opt.parameter_overrides({rclcpp::Parameter("vlm_select.arena.enabled", true),
      rclcpp::Parameter("vlm_select.arena.polygon", std::vector<double>{0, 0, 1, 0})});
  auto node = std::make_shared<rclcpp::Node>("bad_polygon", opt);
  tf2_ros::Buffer tf(node->get_clock());
  EXPECT_THROW(TargetSelectStep(*node, tf, "odom", "map", "base_footprint"), std::invalid_argument);
}

TEST_F(StepTest, LateResponseAfterCancelIgnored)
{
  make_step();
  make_silent_service();
  wait_service();
  observe();
  step_->start(scene(), retries_, request());
  const auto until = std::chrono::steady_clock::now() + 5s;
  while (held_.size() < 1 && std::chrono::steady_clock::now() < until) {
    exec_.spin_some(20ms);
  }
  ASSERT_EQ(held_.size(), 1u);
  step_->cancel();
  observe();
  step_->start(scene(), retries_, request());
  while (held_.size() < 2 && std::chrono::steady_clock::now() < until) {
    exec_.spin_some(20ms);
  }
  ASSERT_EQ(held_.size(), 2u);
  // 앞 요청에 select 를 늦게 답하고, 새 요청에 ambiguous 를 답한다
  SelectTarget::Response old_res, new_res;
  old_res.verdict = "select";
  old_res.selected_id = 1;
  old_res.marked_ids = {1, 2};
  new_res.verdict = "ambiguous";
  new_res.selected_id = -1;
  new_res.marked_ids = {1, 2};
  silent_->send_response(*held_[0].first, old_res);
  for (int i = 0; i < 20; ++i) {
    exec_.spin_some(10ms);
  }
  EXPECT_FALSE(step_->poll());  // 늦은 앞 응답은 결과가 아니다
  silent_->send_response(*held_[1].first, new_res);
  const auto res = run();
  ASSERT_TRUE(res);
  EXPECT_EQ(res->decision.action, SelectAction::HOLD);
  EXPECT_EQ(res->decision.hold_reason, "ambiguous");
}

TEST_F(StepTest, RobotOutsidePolygonHolds)
{
  make_step(5.0, true, true, 10.0);  // 로봇 map (11, 2): 4×4 경기장 밖 → 다각형 좌표계가 지도와 안 맞음
  make_service([](const SelectTarget::Request &, SelectTarget::Response & r) {r.verdict = "select";});
  wait_service();
  observe();
  step_->start(scene(), retries_, request());
  const auto res = step_->poll();
  ASSERT_TRUE(res);
  EXPECT_EQ(res->decision.action, SelectAction::HOLD);
  EXPECT_EQ(res->decision.hold_reason, "arena_map_mismatch");
  EXPECT_EQ(calls_, 0);
}

TEST_F(StepTest, NoDepthFramesOfRequestedClassHold)
{
  make_step();
  make_service([](const SelectTarget::Request & q, SelectTarget::Response & r) {
      mark_all(q, r);
      r.verdict = "select";
      r.selected_id = 1;
    });
  wait_service();
  observe({"can"}, 99.8);
  observe({"can", "can"}, 99.9);  // 같은 프레임 중복은 1 프레임
  observe({"can"}, 100.0);
  step_->start(scene(), retries_, request());
  const auto res = run();
  ASSERT_TRUE(res);
  EXPECT_EQ(res->decision.action, SelectAction::HOLD);
  EXPECT_EQ(res->decision.hold_reason, "filter_conflict");
  EXPECT_TRUE(has(res->log_json, "\"no_depth_frames\":{\"can\":3}"));
  EXPECT_EQ(calls_, 1);  // VLM 답은 기록용으로 받는다
}

TEST_F(StepTest, NoObservationHolds)
{
  make_step();
  make_service([](const SelectTarget::Request &, SelectTarget::Response & r) {r.verdict = "select";});
  wait_service();
  step_->start(scene(), retries_, request());  // note_frame 없음
  const auto res = step_->poll();
  ASSERT_TRUE(res);
  EXPECT_EQ(res->decision.hold_reason, "vlm_error");
}

TEST_F(StepTest, EmptyFrameKeepsPreviousBoxes)
{
  make_step();
  make_service([](const SelectTarget::Request & q, SelectTarget::Response & r) {
      mark_all(q, r);
      r.verdict = "ambiguous";
    });
  wait_service();
  observe();  // 상자 있는 프레임 (100 s)
  step_->note_frame(rclcpp::Time(101, 0, RCL_ROS_TIME), {}, {});  // 상자 없는 프레임
  step_->start(scene(), retries_, request());
  ASSERT_TRUE(run());
  EXPECT_EQ(last_.candidates[0].u_min, 10);
  EXPECT_EQ(rclcpp::Time(last_.capture_stamp).nanoseconds(), 100000000000LL);  // 상자를 쓴 프레임 시각
}

// VlaApproach (control_master 의 VLA 접근 클라이언트, R8: 창은 control_master 만 연다) 를 가짜 /vla/enable 서버·가짜 arm_task_server 파라미터와 함께.
// 한 프로세스 안에서 노드 셋을 같은 executor 로 돌린다 (외부 프로세스·시뮬레이션 없음).
#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <fstream>
#include <sstream>
#include <thread>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.hpp>

#include "recycle_mission/vla_approach.hpp"

using namespace recycle_mission;
using namespace std::chrono_literals;
using VlaEnable = recycle_interfaces::srv::VlaEnable;
using VlaResult = recycle_interfaces::msg::VlaResult;
using SafetyStatus = recycle_interfaces::msg::SafetyStatus;

namespace
{

std::string read_file(const char * path)
{
  std::ifstream f(path);
  std::stringstream ss;
  ss << f.rdbuf();
  return ss.str();
}

class VlaNode : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void SetUp() override
  {
    const std::string ns = "/t" + std::to_string(++n_);
    rclcpp::NodeOptions o;
    o.parameter_overrides({
        {"use_vla_approach", true},
        {"vla_approach.enable_service", ns + "/vla/enable"},
        {"vla_approach.result_topic", ns + "/vla/result"},
        {"vla_approach.status_topic", ns + "/safety/status"},
        {"vla_approach.joint_states_topic", ns + "/joint_states"},
        {"vla_approach.arm_server_node", ns + "/arm_task_server"},
        {"vla_approach.enable_response_timeout_s", 0.3},
        {"vla_approach.timeout_s", 1.0},
        {"vla_approach.result_grace_s", 0.5},
        {"vla_approach.settle_hold_s", 0.1},
        {"vla_approach.settle_timeout_s", 2.0},
      });
    node = std::make_shared<rclcpp::Node>("control_master", ns, o);
    // 가짜 arm_task_server: control_master 가 읽어 가는 이름 그대로 (기본값 = PlannerConfig 기본값)
    arm = std::make_shared<rclcpp::Node>("arm_task_server", ns);
    const recycle_manipulation::PlannerConfig c;
    arm->declare_parameter("carry_pose", c.carry);
    arm->declare_parameter("pregrasp_offset", c.pregrasp_offset);
    arm->declare_parameter("lift_height", c.lift_height);
    arm->declare_parameter("max_speed", c.max_speed);
    arm->declare_parameter("carry_speed", c.carry_speed);
    arm->declare_parameter("min_segment_time", c.min_segment_time);
    arm->declare_parameter("limit_margin", c.limit_margin);
    arm->declare_parameter("floor_clearance", c.floor_clearance);
    arm->declare_parameter("tip_floor_clearance", c.tip_floor_clearance);
    arm->declare_parameter("finger_floor_clearance", c.finger_floor_clearance);
    arm->declare_parameter("finger_keepout_margin", c.finger_keepout_margin);
    arm->declare_parameter("wrist_floor_clearance", c.wrist_floor_clearance);
    arm->declare_parameter("wrist_keepout_margin", c.wrist_keepout_margin);
    arm->declare_parameter("segment_step", c.segment_step);
    arm->declare_parameter("keepout_links", c.keepout_links);
    arm->declare_parameter("keepout_margin", c.keepout_margin);
    arm->declare_parameter("base_frame", std::string("base_footprint"));
    // 가짜 어댑터: /vla/enable (열기 응답은 테스트가 정할 때 보낸다), /vla/result·/safety/status·/joint_states 발행
    fake = std::make_shared<rclcpp::Node>("fake_vla", ns);
    srv = fake->create_service<VlaEnable>(ns + "/vla/enable",
        [this](std::shared_ptr<rclcpp::Service<VlaEnable>> s, std::shared_ptr<rmw_request_id_t> h,
        std::shared_ptr<VlaEnable::Request> req) {
          requests.push_back(*req);
          VlaEnable::Response r;
          if (!req->enable) {
            r.success = true;
            s->send_response(*h, r);
            return;
          }
          if (defer_open) {
            deferred.push_back({h, req->run_id});
            return;
          }
          r.success = true;
          r.run_id = echo_run_id.empty() ? req->run_id : echo_run_id;
          s->send_response(*h, r);
        });
    result_pub = fake->create_publisher<VlaResult>(ns + "/vla/result", rclcpp::QoS(10).reliable());
    status_pub = fake->create_publisher<SafetyStatus>(ns + "/safety/status", 10);
    joint_pub = fake->create_publisher<sensor_msgs::msg::JointState>(ns + "/joint_states", rclcpp::SensorDataQoS());

    tf = std::make_unique<tf2_ros::Buffer>(node->get_clock());
    set_tf(node->now());
    vla = std::make_unique<VlaApproach>(*node, *tf, declare_vla_approach(*node));
    vla->set_robot_description(read_file(TEST_URDF));
    exec.add_node(node);
    exec.add_node(arm);
    exec.add_node(fake);
    // arm_task_server 파라미터를 받아 계산기가 준비될 때까지
    ASSERT_TRUE(spin_until([this] {return vla->prepare_run("practice").refuse.empty();}, 5.0));
  }

  void TearDown() override
  {
    exec.remove_node(node);
    exec.remove_node(arm);
    exec.remove_node(fake);
  }

  void set_tf(const rclcpp::Time & stamp)
  {
    geometry_msgs::msg::TransformStamped t;
    t.header.stamp = stamp;
    t.header.frame_id = "base_footprint";
    t.child_frame_id = "odom";
    t.transform.rotation.w = 1.0;
    tf->setTransform(t, "test", false);
  }

  template<class F>
  bool spin_until(F f, double sec)
  {
    const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(sec);
    while (std::chrono::steady_clock::now() < end) {
      exec.spin_some(10ms);
      if (f()) {
        return true;
      }
      std::this_thread::sleep_for(5ms);
    }
    return false;
  }

  void spin_for(double sec) { spin_until([] {return false;}, sec); }

  VlaApproach::ArmTask::Goal pick() const
  {
    VlaApproach::ArmTask::Goal g;
    g.task = VlaApproach::ArmTask::Goal::PICK;
    g.target.header.frame_id = "odom";  // odom = base_footprint (항등 변환)
    g.target.point.x = -0.06;           // 바닥에 누운 캔을 위에서 (test_vla_approach kCases[0], mission.yaml can)
    g.target.point.y = 0.23;
    g.target.point.z = 0.025;
    g.approach_pitch_rad = M_PI / 2;
    return g;
  }

  size_t closes() const
  {
    size_t n = 0;
    for (const auto & r : requests) {n += !r.enable;}
    return n;
  }

  std::optional<VlaApproachResult> wait_result(double sec)
  {
    std::optional<VlaApproachResult> r;
    spin_until([&] {r = vla->poll(); return r.has_value();}, sec);
    return r;
  }

  void publish_still(double vel)
  {
    sensor_msgs::msg::JointState j;
    for (const auto & n : recycle_kinematics::kArmJoints) {
      j.name.push_back(n);
      j.position.push_back(0.0);
      j.velocity.push_back(vel);
    }
    joint_pub->publish(j);
  }

  static inline int n_ = 0;
  rclcpp::executors::SingleThreadedExecutor exec;
  rclcpp::Node::SharedPtr node, arm, fake;
  rclcpp::Service<VlaEnable>::SharedPtr srv;
  rclcpp::Publisher<VlaResult>::SharedPtr result_pub;
  rclcpp::Publisher<SafetyStatus>::SharedPtr status_pub;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub;
  std::unique_ptr<tf2_ros::Buffer> tf;
  std::unique_ptr<VlaApproach> vla;
  std::vector<VlaEnable::Request> requests;
  bool defer_open = false;
  std::string echo_run_id;
  std::vector<std::pair<std::shared_ptr<rmw_request_id_t>, std::string>> deferred;
};

}  // namespace

// 열기 응답이 시간 안에 안 오면 닫기를 보내고, 늦게 성공 응답이 오면 한 번 더 닫는다 (팔이 몰래 움직이지 않게)
TEST_F(VlaNode, EnableTimeoutClosesAndLateSuccessClosesAgain)
{
  defer_open = true;
  vla->start(pick(), "w1", "캔 수거해줘");
  const auto r = wait_result(3.0);
  ASSERT_TRUE(r);
  EXPECT_EQ(r->outcome, "enable_refused");
  EXPECT_NE(r->reason.find("응답 없음"), std::string::npos) << r->reason;
  ASSERT_TRUE(spin_until([&] {return closes() >= 1;}, 1.0)) << "응답 시간 초과 때 enable=false 를 보내야 함";
  EXPECT_TRUE(vla->settle_pending());
  ASSERT_EQ(deferred.size(), 1u);
  VlaEnable::Response late;
  late.success = true;
  late.run_id = deferred[0].second;
  srv->send_response(*deferred[0].first, late);
  EXPECT_TRUE(spin_until([&] {return closes() >= 2;}, 2.0)) << "늦게 열린 창도 닫아야 함";
  EXPECT_FALSE(vla->active());
}

// 창이 열린 뒤 다른 run_id 의 결과 = 우리 창 상태 모름 → no_result (사유 기록) + 닫기
TEST_F(VlaNode, MismatchedResultRunIdIsNoResult)
{
  vla->start(pick(), "w2", "캔 수거해줘");
  spin_for(0.3);  // 열기 응답
  VlaResult m;
  m.run_id = "someone_else";
  m.outcome = "reached";
  result_pub->publish(m);
  const auto r = wait_result(2.0);
  ASSERT_TRUE(r);
  EXPECT_EQ(r->outcome, "no_result");
  EXPECT_NE(r->reason.find("someone_else"), std::string::npos) << r->reason;
  EXPECT_TRUE(spin_until([&] {return closes() >= 1;}, 1.0));
}

// 열기 응답의 run_id 가 요청과 다르면 no_result + 닫기
TEST_F(VlaNode, MismatchedEnableRunIdIsNoResult)
{
  echo_run_id = "adapter_made_up";
  vla->start(pick(), "w3", "캔 수거해줘");
  const auto r = wait_result(2.0);
  ASSERT_TRUE(r);
  EXPECT_EQ(r->outcome, "no_result");
  EXPECT_NE(r->reason.find("adapter_made_up"), std::string::npos) << r->reason;
  EXPECT_TRUE(spin_until([&] {return closes() >= 1;}, 1.0));
}

// 정상: 목표·지시문을 보내고, 결과를 기록 줄로. 그 뒤 Gate 가 한가하고 관절이 멈출 때까지 기다린다
TEST_F(VlaNode, ReachedThenSettle)
{
  vla->start(pick(), "w4", "캔 수거해줘");
  spin_for(0.3);
  ASSERT_GE(requests.size(), 1u);
  const auto & q = requests.front();
  EXPECT_TRUE(q.enable);
  EXPECT_EQ(q.role, "approach");
  EXPECT_EQ(q.instruction, "pick_and_place");  // 정책 지시문 (회차 원문이 아님)
  EXPECT_TRUE(q.has_pregrasp_target);
  EXPECT_NEAR(q.pos_tolerance_m, 0.015, 1e-12);
  VlaResult m;
  m.run_id = "w4";
  m.outcome = "reached";
  m.final_ee_error_m = 0.012;
  result_pub->publish(m);
  const auto r = wait_result(2.0);
  ASSERT_TRUE(r);
  EXPECT_EQ(r->outcome, "reached");
  const std::string j = vla->result_json(*r, "run1", 1, 1, "pick_from_pregrasp", 0.0);
  EXPECT_NE(j.find("\"run_instruction\":\"캔 수거해줘\""), std::string::npos) << j;
  EXPECT_NE(j.find("\"policy_instruction\":\"pick_and_place\""), std::string::npos) << j;
  EXPECT_NE(j.find("\"final_ee_error_m\":0.0120"), std::string::npos) << j;
  EXPECT_NE(j.find("\"pregrasp_offset\""), std::string::npos) << j;  // 읽어 온 arm_task_server 값

  ASSERT_TRUE(vla->settle_pending());
  std::string sj;
  SafetyStatus busy;
  busy.arm_busy = true;
  status_pub->publish(busy);
  publish_still(0.0);
  spin_for(0.3);
  EXPECT_EQ(vla->settle("run1", &sj), Settle::WAIT);  // Gate 가 아직 걸음 실행 중
  publish_still(0.5);                                   // 움직이는 중
  SafetyStatus idle;
  idle.arm_busy = false;
  status_pub->publish(idle);
  spin_for(0.1);
  EXPECT_EQ(vla->settle("run1", &sj), Settle::WAIT);
  Settle s = Settle::WAIT;
  spin_until([&] {
      publish_still(0.0);
      status_pub->publish(idle);
      s = vla->settle("run1", &sj);
      return s != Settle::WAIT;
    }, 2.0);
  EXPECT_EQ(s, Settle::OK);
  EXPECT_NE(sj.find("\"settled\":true"), std::string::npos) << sj;
  EXPECT_NE(sj.find("ee_error_after_settle_m"), std::string::npos) << sj;
  EXPECT_FALSE(vla->settle_pending());
}

// 멈추지 않으면 시간 초과, 그 뒤에도 기다림은 남는다 (Retry 가 HOME 을 보내지 않게)
TEST_F(VlaNode, SettleTimeoutKeepsPending)
{
  vla->start(pick(), "w5", "");
  spin_for(0.3);
  VlaResult m;
  m.run_id = "w5";
  m.outcome = "timeout";
  result_pub->publish(m);
  ASSERT_TRUE(wait_result(2.0));
  std::string sj;
  Settle s = Settle::WAIT;
  spin_until([&] {
      publish_still(0.5);
      s = vla->settle("run1", &sj);
      return s != Settle::WAIT;
    }, 4.0);
  EXPECT_EQ(s, Settle::TIMEOUT);
  EXPECT_NE(sj.find("\"settled\":false"), std::string::npos) << sj;
  EXPECT_TRUE(vla->settle_pending());
}

// 오래된 TF 로는 목표를 만들지 않는다 (target_error, 창을 열지 않음)
TEST_F(VlaNode, StaleTfIsTargetError)
{
  geometry_msgs::msg::TransformStamped t;
  t.header.stamp = node->now() - rclcpp::Duration::from_seconds(2.0);
  t.header.frame_id = "base_footprint";
  t.child_frame_id = "stale_map";
  t.transform.rotation.w = 1.0;
  tf->setTransform(t, "test", false);
  auto g = pick();
  g.target.header.frame_id = "stale_map";
  vla->start(g, "w6", "");
  const auto r = wait_result(1.0);
  ASSERT_TRUE(r);
  EXPECT_EQ(r->outcome, "target_error");
  EXPECT_NE(r->reason.find("tf_max_age_s"), std::string::npos) << r->reason;
  EXPECT_TRUE(requests.empty());
  EXPECT_FALSE(vla->settle_pending());
}

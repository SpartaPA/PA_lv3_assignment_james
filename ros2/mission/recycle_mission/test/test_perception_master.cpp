// perception_master 서버 단위 시험 (같은 프로세스, 가짜 /recycle/objects · /recycle/bin_objects · /mission/status · TF).
//   SearchServer       OBSERVE 로 관측 묶음 → SELECT (규칙): 가장 가까운 것, 재시도 제외, 대상 없음
//   ObserveCheckServer TARGET 재관측 평균 · SPOT_EMPTY (아직 있음 / 비었음) · IN_BIN · goal 거부
//   lease (R6)         /mission/status 가 lease_s 넘게 없으면 LEASE_EXPIRED
//   R1                 perception_master 는 /cmd_vel 발행자가 아니다
//   물체 지도          확정 · /perception/object_map · 종류별 부저 횟수 · 전체 스캔 reset 뒤에도 기억 · 집은 자리 지움
#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <unistd.h>
#include <vector>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <tf2_ros/static_transform_broadcaster.hpp>

#include "recycle_interfaces/action/observe_check.hpp"
#include "recycle_interfaces/action/search_object.hpp"
#include "recycle_interfaces/msg/detected_object_array.hpp"
#include "recycle_interfaces/msg/failure_code.hpp"
#include "recycle_interfaces/msg/mission_status.hpp"
#include <std_msgs/msg/u_int8.hpp>

#include "recycle_perception_master/node/perception_master.hpp"

using namespace std::chrono_literals;
using SearchT = recycle_interfaces::action::SearchObject;
using CheckT = recycle_interfaces::action::ObserveCheck;
using Code = recycle_interfaces::msg::FailureCode;

namespace
{
struct Obj
{
  std::string cls;
  double x, y;
};

class Perception : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void SetUp() override
  {
    rclcpp::NodeOptions opt;
    opt.arguments({"--ros-args", "--params-file", MISSION_YAML});
    opt.parameter_overrides({
      rclcpp::Parameter("observe_settle_s", 0.0),
      rclcpp::Parameter("min_observations", 1),
      rclcpp::Parameter("vlm_select.enabled", false),
      rclcpp::Parameter("vlm_select.arena.enabled", false),
    });
    node_ = std::make_shared<recycle_mission::PerceptionMaster>(opt);
    fake_ = std::make_shared<rclcpp::Node>("fake_perception_world_" + std::to_string(getpid()));
    obj_pub_ = fake_->create_publisher<recycle_interfaces::msg::DetectedObjectArray>("/recycle/objects", 10);
    bin_pub_ = fake_->create_publisher<recycle_interfaces::msg::DetectedObjectArray>("/recycle/bin_objects", 10);
    status_pub_ = fake_->create_publisher<recycle_interfaces::msg::MissionStatus>("/mission/status", 10);
    tf_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(*fake_);
    geometry_msgs::msg::TransformStamped t;  // 차체 = odom 원점, +x 방향
    t.header.frame_id = "odom";
    t.child_frame_id = "base_footprint";
    t.header.stamp = fake_->now();
    t.transform.rotation.w = 1.0;
    auto mo = t;  // map → odom: x 로 0.5 m (물체 지도는 map 좌표)
    mo.header.frame_id = "map";
    mo.child_frame_id = "odom";
    mo.transform.translation.x = 0.5;
    tf_->sendTransform(std::vector<geometry_msgs::msg::TransformStamped>{t, mo});
    buzz_sub_ = fake_->create_subscription<std_msgs::msg::UInt8>("/recycle/buzzer", 10,
        [this](std_msgs::msg::UInt8::ConstSharedPtr m) {beeps_.push_back(m->data);});
    map_sub_ = fake_->create_subscription<recycle_interfaces::msg::DetectedObjectArray>("/perception/object_map",
        rclcpp::QoS(1).reliable().transient_local(),
        [this](recycle_interfaces::msg::DetectedObjectArray::ConstSharedPtr m) {map_ = *m;});
    search_ = rclcpp_action::create_client<SearchT>(fake_, "/perception/search_object");
    check_ = rclcpp_action::create_client<CheckT>(fake_, "/perception/observe_check");
    exec_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    exec_->add_node(node_);
    exec_->add_node(fake_);
    spin_for(500ms);
  }

  void TearDown() override
  {
    exec_->remove_node(node_);
    exec_->remove_node(fake_);
  }

  void world()
  {
    recycle_interfaces::msg::DetectedObjectArray a;
    a.header.stamp = fake_->now();
    a.header.frame_id = "odom";
    for (const auto & o : objects_) {
      recycle_interfaces::msg::DetectedObject d;
      d.class_name = o.cls;
      d.source_label = o.cls;
      d.score = 0.9;
      d.position.x = o.x;
      d.position.y = o.y;
      d.position.z = 0.03;
      a.objects.push_back(d);
    }
    obj_pub_->publish(a);
    recycle_interfaces::msg::DetectedObjectArray b;
    b.header = a.header;
    if (!bin_label_.empty()) {
      recycle_interfaces::msg::DetectedObject d;
      d.source_label = bin_label_;
      b.objects.push_back(d);
    }
    bin_pub_->publish(b);
    if (status_alive_) {
      status_pub_->publish(recycle_interfaces::msg::MissionStatus());
    }
  }

  void spin_for(std::chrono::milliseconds d)
  {
    const auto until = std::chrono::steady_clock::now() + d;
    while (std::chrono::steady_clock::now() < until) {
      world();
      exec_->spin_some(20ms);
      std::this_thread::sleep_for(20ms);
    }
  }

  // goal 하나를 보내고 결과까지 (수락 안 되면 nullopt, accepted=false)
  template<class ActionT>
  std::optional<typename ActionT::Result> run(typename rclcpp_action::Client<ActionT>::SharedPtr c,
    typename ActionT::Goal g, std::chrono::seconds limit = 10s, bool * accepted = nullptr)
  {
    if (g.lease_s == 0.0) {
      g.lease_s = 3.0;
    }
    auto until = std::chrono::steady_clock::now() + 5s;
    while (!c->action_server_is_ready() && std::chrono::steady_clock::now() < until) {
      spin_for(50ms);
    }
    auto gf = c->async_send_goal(g);
    until = std::chrono::steady_clock::now() + 5s;
    while (gf.wait_for(0s) != std::future_status::ready && std::chrono::steady_clock::now() < until) {
      spin_for(20ms);
    }
    auto gh = gf.get();
    if (accepted) {
      *accepted = static_cast<bool>(gh);
    }
    if (!gh) {
      return std::nullopt;
    }
    auto rf = c->async_get_result(gh);
    until = std::chrono::steady_clock::now() + limit;
    while (rf.wait_for(0s) != std::future_status::ready && std::chrono::steady_clock::now() < until) {
      spin_for(20ms);
    }
    if (rf.wait_for(0s) != std::future_status::ready) {
      return std::nullopt;
    }
    return *rf.get().result;
  }

  SearchT::Goal observe(bool reset, double s = 0.6)
  {
    SearchT::Goal g;
    g.mode = SearchT::Goal::OBSERVE;
    g.reset = reset;
    g.observe_s = s;
    return g;
  }

  SearchT::Goal select(const std::vector<std::string> & classes)
  {
    SearchT::Goal g;
    g.mode = SearchT::Goal::SELECT;
    g.classes = classes;
    g.retry_match_radius_m = 0.15;
    return g;
  }

  CheckT::Goal check(uint8_t mode, const std::string & cls, double x, double y)
  {
    CheckT::Goal g;
    g.mode = mode;
    g.target.class_name = cls;
    g.target.pose.header.frame_id = "odom";
    g.target.pose.pose.position.x = x;
    g.target.pose.pose.position.y = y;
    return g;
  }

  std::shared_ptr<recycle_mission::PerceptionMaster> node_;
  rclcpp::Node::SharedPtr fake_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> exec_;
  rclcpp::Publisher<recycle_interfaces::msg::DetectedObjectArray>::SharedPtr obj_pub_, bin_pub_;
  rclcpp::Publisher<recycle_interfaces::msg::MissionStatus>::SharedPtr status_pub_;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> tf_;
  rclcpp_action::Client<SearchT>::SharedPtr search_;
  rclcpp_action::Client<CheckT>::SharedPtr check_;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr buzz_sub_;
  rclcpp::Subscription<recycle_interfaces::msg::DetectedObjectArray>::SharedPtr map_sub_;
  std::vector<uint8_t> beeps_;
  recycle_interfaces::msg::DetectedObjectArray map_;
  std::vector<Obj> objects_{{"pet", 1.0, 0.0}, {"can", 2.0, 0.5}};
  std::string bin_label_;
  bool status_alive_ = true;
};
}  // namespace

TEST_F(Perception, SearchObserveThenRuleSelect)
{
  const auto o = run<SearchT>(search_, observe(true));
  ASSERT_TRUE(o);
  EXPECT_TRUE(o->success) << o->reason;
  EXPECT_EQ(o->clusters, 2u);
  objects_.clear();  // 선택 중에는 관측하지 않는다 (묶음은 그대로)

  auto s = run<SearchT>(search_, select({"pet", "can"}));
  ASSERT_TRUE(s);
  ASSERT_TRUE(s->found) << s->reason;
  EXPECT_EQ(s->code, Code::NONE);
  EXPECT_EQ(s->target.class_name, "pet");  // 가장 가까운 것
  EXPECT_NEAR(s->target.pose.pose.position.x, 1.0, 1e-6);
  EXPECT_EQ(s->target.pose.header.frame_id, "odom");
  EXPECT_GE(s->target.observations, 5u);
  EXPECT_TRUE(s->select_record.empty());  // 규칙 선택은 vlm_select 기록 없음
  ASSERT_EQ(s->steps.size(), 1u);
  EXPECT_EQ(s->steps[0].name, "SELECT");

  // mission 재시도 기록: pet 은 제외 → can
  auto g = select({"pet", "can"});
  geometry_msgs::msg::Point p;
  p.x = 1.02;
  g.retry_classes = {"pet"};
  g.retry_positions = {p};
  g.retry_excluded = {true};
  s = run<SearchT>(search_, g);
  ASSERT_TRUE(s);
  ASSERT_TRUE(s->found);
  EXPECT_EQ(s->target.class_name, "can");
  // 제외되지 않은 기록 (한도 안 실패) 은 그대로 후보
  g.retry_excluded = {false};
  s = run<SearchT>(search_, g);
  ASSERT_TRUE(s && s->found);
  EXPECT_EQ(s->target.class_name, "pet");

  // 고를 수 있는 종류에 없음 → 대상 없음 (성공, NO_TARGET)
  s = run<SearchT>(search_, select({"carton"}));
  ASSERT_TRUE(s);
  EXPECT_TRUE(s->success);
  EXPECT_FALSE(s->found);
  EXPECT_EQ(s->code, Code::NO_TARGET);
  EXPECT_EQ(s->reason, "물체 지도 확정 후보 2 개, 조건 통과 없음");

  // reset 이면 앞 묶음을 비운다
  const auto o2 = run<SearchT>(search_, observe(true, 0.3));
  ASSERT_TRUE(o2);
  EXPECT_EQ(o2->clusters, 0u);
}

TEST_F(Perception, ObjectMapConfirmsBeepsKeepsAndRemoves)
{
  ASSERT_TRUE(run<SearchT>(search_, observe(true)));
  spin_for(500ms);  // 지도 발행 (4 Hz)
  ASSERT_EQ(map_.objects.size(), 2u);
  EXPECT_EQ(map_.header.frame_id, "map");
  for (const auto & o : map_.objects) {  // odom (1.0, 0) → map (1.5, 0)
    if (o.class_name == "pet") {
      EXPECT_NEAR(o.position.x, 1.5, 1e-6);
      EXPECT_NEAR(o.position.y, 0.0, 1e-6);
    }
  }
  // 확정 부저: 페트 0×3, 캔 0×2 (묶음 사이 쉼, 순서는 확정 순)
  spin_for(4000ms);
  EXPECT_EQ(beeps_, std::vector<uint8_t>(5, 0));

  // 전체 스캔을 다시 시작해도 (reset, 이번엔 아무것도 안 보임) 지도는 기억 → 선택 가능
  objects_.clear();
  const auto o2 = run<SearchT>(search_, observe(true, 0.3));
  ASSERT_TRUE(o2);
  EXPECT_EQ(o2->clusters, 0u);
  auto s = run<SearchT>(search_, select({"pet"}));
  ASSERT_TRUE(s && s->found) << (s ? s->reason : "결과 없음");
  EXPECT_NEAR(s->target.pose.pose.position.x, 1.0, 1e-6);  // odom 으로 돌려줌
  EXPECT_EQ(s->target.pose.header.frame_id, "odom");

  // 집어 감 (원위치 비었음) → 지도에서 지움 → 대상 없음
  auto r = run<CheckT>(check_, check(CheckT::Goal::SPOT_EMPTY, "pet", 1.0, 0.0));
  ASSERT_TRUE(r && r->success);
  s = run<SearchT>(search_, select({"pet"}));
  ASSERT_TRUE(s);
  EXPECT_FALSE(s->found);
  EXPECT_EQ(s->code, Code::NO_TARGET);
  spin_for(500ms);
  EXPECT_EQ(map_.objects.size(), 1u);  // 캔만 남음
}

TEST_F(Perception, ObserveCheckTargetAndSpotEmpty)
{
  objects_ = {{"pet", 1.01, 0.02}};
  auto r = run<CheckT>(check_, check(CheckT::Goal::TARGET, "pet", 1.0, 0.0));
  ASSERT_TRUE(r);
  EXPECT_TRUE(r->success) << r->reason;
  ASSERT_TRUE(r->refined_valid);
  EXPECT_NEAR(r->refined.pose.pose.position.x, 1.01, 1e-6);
  EXPECT_NEAR(r->refined.pose.pose.position.y, 0.02, 1e-6);
  EXPECT_GE(r->hits, 10u);  // reobserve_frames (tick 사이에 프레임이 더 올 수 있음, 나누기 전과 같음)
  EXPECT_NE(r->reason.find("평균 (1.010, 0.020)"), std::string::npos) << r->reason;
  EXPECT_TRUE(r->vlm_answer.empty());  // use_vlm false

  // 원위치에 아직 있음 → NOT_IN_BIN
  r = run<CheckT>(check_, check(CheckT::Goal::SPOT_EMPTY, "pet", 1.0, 0.0));
  ASSERT_TRUE(r);
  EXPECT_FALSE(r->success);
  EXPECT_EQ(r->code, Code::NOT_IN_BIN);
  EXPECT_NE(r->reason.find("물체가 아직 원위치에 있음"), std::string::npos) << r->reason;
  EXPECT_EQ(r->failed_step, "OBSERVE");
  // 다른 곳 → 비었음
  r = run<CheckT>(check_, check(CheckT::Goal::SPOT_EMPTY, "pet", 0.5, -1.0));
  ASSERT_TRUE(r);
  EXPECT_TRUE(r->success) << r->reason;
  EXPECT_EQ(r->hits, 0u);
  EXPECT_GE(r->frames, 10u);

  // 재관측 대상이 안 보임 → 프레임 부족 (UNOBSERVED), reobserve_timeout_s 5 s
  r = run<CheckT>(check_, check(CheckT::Goal::TARGET, "can", 1.0, 0.0), 10s);
  ASSERT_TRUE(r);
  EXPECT_EQ(r->code, Code::UNOBSERVED);
  EXPECT_FALSE(r->refined_valid);
  EXPECT_NE(r->reason.find("재관측 프레임 부족 0/10"), std::string::npos) << r->reason;
}

TEST_F(Perception, ObserveCheckInBinAndInvalidGoal)
{
  bin_label_ = "bin_pet";
  CheckT::Goal g = check(CheckT::Goal::IN_BIN, "", 0.0, 0.0);
  g.bin_region = "bin_pet";
  auto r = run<CheckT>(check_, g);
  ASSERT_TRUE(r);
  EXPECT_TRUE(r->success) << r->reason;
  EXPECT_NE(r->reason.find("프레임에서 수거함 안에 보임"), std::string::npos);
  g.bin_region = "bin_can";
  r = run<CheckT>(check_, g);
  ASSERT_TRUE(r);
  EXPECT_EQ(r->code, Code::NOT_IN_BIN);
  // bin_region 없는 IN_BIN 은 거부
  g.bin_region = "";
  bool accepted = true;
  r = run<CheckT>(check_, g, 3s, &accepted);
  EXPECT_FALSE(accepted);
}

TEST_F(Perception, LeaseExpiresWithoutMissionStatus)
{
  status_alive_ = false;
  auto g = observe(true, 30.0);
  g.lease_s = 1.0;
  const auto t0 = std::chrono::steady_clock::now();
  const auto r = run<SearchT>(search_, g, 10s);
  ASSERT_TRUE(r);
  EXPECT_FALSE(r->success);
  EXPECT_EQ(r->code, Code::LEASE_EXPIRED);
  EXPECT_LT(std::chrono::steady_clock::now() - t0, 4s);
  // 생존 신호가 있으면 끝까지 관측
  status_alive_ = true;
  g.observe_s = 1.5;
  const auto r2 = run<SearchT>(search_, g, 10s);
  ASSERT_TRUE(r2);
  EXPECT_TRUE(r2->success) << r2->reason;
}

TEST_F(Perception, NoWheelCommands)
{
  // perception_master 자신이 만든 /cmd_vel 발행자 없음 (R1). 그래프 전체는 다른 시험 프로세스가 있을 수 있어 노드 이름으로 거른다
  for (const auto & info : node_->get_publishers_info_by_topic("/cmd_vel")) {
    EXPECT_NE(info.node_name(), node_->get_name());
  }
  for (const auto & info : node_->get_publishers_info_by_topic("/safety/heartbeat")) {
    EXPECT_NE(info.node_name(), node_->get_name());
  }
}

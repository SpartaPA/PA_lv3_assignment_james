// control_master 서버 단위 시험 (한 프로세스, 가짜 세상): 안전 검토 R1·R3·R4·R5·R6·R7·R8·R9.
//   가짜 세상 = /cmd_vel 을 적분해 /odom (twist 포함) 을 내는 차체, /arm_task 서버 (받은 시각 기록),
//   /mission/status (mission 생존 신호), /manipulation/holding, /safety/estop, odom→base_footprint TF.
//   R1  /cmd_vel 발행자는 control_master 하나 (mission_master·perception_master 를 같이 띄워도)
//   R3  주행 중 Pick·Place goal → REJECT, 주행 중 Drive → REJECT, 팔 goal 은 바퀴 0·odom 정지 interlock_still_s 뒤
//   R3  팔 단계 중 차체가 외부 명령으로 움직이면 (odom 속도 > 정지 임계) halt + abort (INTERLOCK)
//   R4  주행 중 /safety/estop → abort (SAFETY_STOP), 바퀴 0, E-stop 동안 새 goal REJECT, 해제 뒤 재개 없음.
//       해제는 Safety Gate /safety/status estop_latched=false 만 (/safety/estop false 로는 안 풀림)
//   든 채 (/manipulation/holding=true) Pick goal → REJECT
//   R5·R6 /mission/status 가 끊기면 abort (LEASE_EXPIRED) + 바퀴 0 + heartbeat 중단, 복구돼도 재개 없음
//   R7  cancel → 바로 바퀴 0, goal canceled
//   R8  VLA 창이 열린 동안·창 뒤 팔 멈춤 확인 전 Drive REJECT
//   R9  Drive carrying 과 /manipulation/holding 이 다르면 REJECT
// 3단계:
//   REJECT 사유가 /control/status 에 goal (action·seq·run_id) 과 같이 실림 (mission 이 실패 사유·code 로 씀)
//   VLA 기록 줄: Pick 을 취소해도 canceled 결과에 실리고, 만들자마자 /control/run_log 로도 나간다
//   footprint·Nav2 가속의 "회차 진행 중" 은 상태 문자열이 아니라 mission lease + 열린 회차 + 그 회차의 goal 을 받음
#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <fstream>
#include <functional>
#include <memory>
#include <sstream>
#include <string>
#include <thread>
#include <unistd.h>
#include <vector>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/empty.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2_ros/static_transform_broadcaster.hpp>
#include <tf2_ros/transform_broadcaster.hpp>
#include <geometry_msgs/msg/polygon.hpp>

#include "recycle_interfaces/action/arm_task.hpp"
#include "recycle_interfaces/action/drive.hpp"
#include "recycle_interfaces/action/pick.hpp"
#include "recycle_interfaces/action/place.hpp"
#include "recycle_interfaces/msg/control_status.hpp"
#include "recycle_interfaces/msg/failure_code.hpp"
#include "recycle_interfaces/msg/mission_status.hpp"
#include "recycle_interfaces/msg/safety_status.hpp"
#include "recycle_interfaces/msg/vla_result.hpp"
#include "recycle_interfaces/srv/vla_enable.hpp"
#include "recycle_manipulation/arm_planner.hpp"

#include "recycle_control_master/node/control_master.hpp"
#include "node/mission_master.hpp"
#include "recycle_perception_master/node/perception_master.hpp"

using namespace std::chrono_literals;
using DriveT = recycle_interfaces::action::Drive;
using PickT = recycle_interfaces::action::Pick;
using PlaceT = recycle_interfaces::action::Place;
using ArmTaskT = recycle_interfaces::action::ArmTask;
using Code = recycle_interfaces::msg::FailureCode;
using Clock = std::chrono::steady_clock;

namespace
{

std::string read_file(const char * path)
{
  std::ifstream f(path);
  std::stringstream ss;
  ss << f.rdbuf();
  return ss.str();
}

class ControlTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void SetUp() override
  {
    ++n_;
    rclcpp::NodeOptions o;
    o.arguments({"--ros-args", "--params-file", MISSION_YAML});
    o.parameter_overrides({
        {"require_scan", false},
        {"max_linear_mps", 0.25},
        {"max_angular_rps", 1.5},
        {"mission_lease_s", 1.5},
        {"interlock_still_s", 0.3},
        {"footprint_topics", std::vector<std::string>{"/test_footprint"}},
      });
    control_ = std::make_shared<recycle_mission::ControlMaster>(o);
    fake_ = std::make_shared<rclcpp::Node>("fake_world_" + std::to_string(n_));
    odom_pub_ = fake_->create_publisher<nav_msgs::msg::Odometry>("/odom", rclcpp::SensorDataQoS());
    status_pub_ = fake_->create_publisher<recycle_interfaces::msg::MissionStatus>("/mission/status", 10);
    estop_pub_ = fake_->create_publisher<std_msgs::msg::Bool>("/safety/estop", 10);
    holding_pub_ = fake_->create_publisher<std_msgs::msg::Bool>("/manipulation/holding",
        rclcpp::QoS(1).reliable().transient_local());
    cmd_sub_ = fake_->create_subscription<geometry_msgs::msg::TwistStamped>("/cmd_vel", 50,
        [this](geometry_msgs::msg::TwistStamped::ConstSharedPtr m) {
          v_ = m->twist.linear.x;
          w_ = m->twist.angular.z;
          cmd_at_ = Clock::now();
          ++cmds_;
          if (v_ != 0.0 || w_ != 0.0) {
            ++nonzero_;
            last_nonzero_ = Clock::now();
          } else {
            ++zeros_;
          }
        });
    hb_sub_ = fake_->create_subscription<std_msgs::msg::Empty>("/safety/heartbeat", 10,
        [this](std_msgs::msg::Empty::ConstSharedPtr) {++heartbeats_;});
    cstatus_sub_ = fake_->create_subscription<recycle_interfaces::msg::ControlStatus>("/control/status", 10,
        [this](recycle_interfaces::msg::ControlStatus::ConstSharedPtr m) {cstatus_ = *m;});
    footprint_sub_ = fake_->create_subscription<geometry_msgs::msg::Polygon>("/test_footprint", rclcpp::QoS(1).reliable(),
        [this](geometry_msgs::msg::Polygon::ConstSharedPtr) {++footprints_;});
    run_log_sub_ = fake_->create_subscription<std_msgs::msg::String>("/control/run_log", rclcpp::QoS(50).reliable(),
        [this](std_msgs::msg::String::ConstSharedPtr m) {run_log_.push_back(m->data);});
    arm_srv_ = rclcpp_action::create_server<ArmTaskT>(fake_, "/arm_task",
        [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const ArmTaskT::Goal> g) {
          arm_goals_.push_back(g->task);
          arm_goal_at_ = Clock::now();
          return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },
        [](std::shared_ptr<rclcpp_action::ServerGoalHandle<ArmTaskT>>) {return rclcpp_action::CancelResponse::ACCEPT;},
        [this](std::shared_ptr<rclcpp_action::ServerGoalHandle<ArmTaskT>> gh) {arm_active_ = gh;});
    drive_ = rclcpp_action::create_client<DriveT>(fake_, recycle_mission::kDriveAction);
    pick_ = rclcpp_action::create_client<PickT>(fake_, recycle_mission::kPickAction);
    place_ = rclcpp_action::create_client<PlaceT>(fake_, recycle_mission::kPlaceAction);
    exec_.add_node(control_);
    exec_.add_node(fake_);
    // 가짜 차체: 50 Hz 로 /cmd_vel 을 적분 (명령이 0.2 s 넘게 없으면 멈춤)
    sim_timer_ = fake_->create_wall_timer(20ms, [this] {sim_step(0.02);});
    status_timer_ = fake_->create_wall_timer(500ms, [this] {
          if (mission_alive_) {
            recycle_interfaces::msg::MissionStatus s;
            s.header.stamp = fake_->now();
            s.state = "RUN";  // footprint 판단은 이 문자열을 쓰지 않는다 (run_active·run_id·lease)
            s.run_id = "test-run";
            s.run_active = run_active_;
            status_pub_->publish(s);
          }
        });
    std_msgs::msg::Bool h;
    h.data = false;
    holding_pub_->publish(h);
    ASSERT_TRUE(spin_until([this] {
        return drive_->action_server_is_ready() && pick_->action_server_is_ready() &&
        place_->action_server_is_ready() && cstatus_.mission_alive && cstatus_.odom_ok && cstatus_.holding_known;
      }, 10.0)) << "control_master 준비 안 됨";
  }

  void TearDown() override
  {
    exec_.remove_node(control_);
    exec_.remove_node(fake_);
    for (auto & n : extra_nodes_) {
      exec_.remove_node(n);
    }
  }

  void sim_step(double dt)
  {
    const bool stale = std::chrono::duration<double>(Clock::now() - cmd_at_).count() > 0.2;
    const double v = (stale ? 0.0 : v_) + ext_v_;  // ext_v_ = 바퀴 명령 밖의 움직임 (teleop·RViz goal 흉내)
    const double w = stale ? 0.0 : w_;
    x_ += v * std::cos(yaw_) * dt;
    y_ += v * std::sin(yaw_) * dt;
    yaw_ += w * dt;
    nav_msgs::msg::Odometry o;
    o.header.stamp = fake_->now();
    o.header.frame_id = "odom";
    o.child_frame_id = "base_footprint";
    o.pose.pose.position.x = x_;
    o.pose.pose.position.y = y_;
    tf2::Quaternion q;
    q.setRPY(0, 0, yaw_);
    o.pose.pose.orientation.x = q.x();
    o.pose.pose.orientation.y = q.y();
    o.pose.pose.orientation.z = q.z();
    o.pose.pose.orientation.w = q.w();
    o.twist.twist.linear.x = v;
    o.twist.twist.angular.z = w;
    odom_pub_->publish(o);
  }

  bool spin_until(const std::function<bool()> & f, double sec)
  {
    const auto end = Clock::now() + std::chrono::duration<double>(sec);
    while (Clock::now() < end) {
      exec_.spin_some(10ms);
      if (f()) {
        return true;
      }
      std::this_thread::sleep_for(2ms);
    }
    return false;
  }
  void spin_for(double sec) { spin_until([] {return false;}, sec); }

  // goal 을 보내고 수락 여부 (응답 대기). gh 는 수락이면 채운다
  template<class A>
  bool send(typename rclcpp_action::Client<A>::SharedPtr c, const typename A::Goal & g,
    typename rclcpp_action::ClientGoalHandle<A>::SharedPtr & gh)
  {
    auto fut = c->async_send_goal(g);
    if (!spin_until([&] {return fut.wait_for(0s) == std::future_status::ready;}, 5.0)) {
      ADD_FAILURE() << "goal 응답 없음";
      return false;
    }
    gh = fut.get();
    return static_cast<bool>(gh);
  }

  template<class A>
  std::optional<typename rclcpp_action::ClientGoalHandle<A>::WrappedResult> result(
    typename rclcpp_action::Client<A>::SharedPtr c, typename rclcpp_action::ClientGoalHandle<A>::SharedPtr gh,
    double sec)
  {
    auto fut = c->async_get_result(gh);
    if (!spin_until([&] {return fut.wait_for(0s) == std::future_status::ready;}, sec)) {
      return std::nullopt;
    }
    return fut.get();
  }

  DriveT::Goal drive_goal(double x, double y, bool carrying = false) const
  {
    DriveT::Goal g;
    g.run_id = "test-run";
    g.cycle = 1;
    g.seq = 1;
    g.lease_s = 1.5;
    g.drive_target = DriveT::Goal::OBJECT;
    g.target.header.frame_id = "odom";
    g.target.pose.position.x = x;
    g.target.pose.position.y = y;
    g.target.pose.orientation.w = 1.0;
    g.standoff_m = 0.55;
    g.carrying = carrying;
    return g;
  }

  PickT::Goal pick_goal() const
  {
    PickT::Goal g;
    g.run_id = "test-run";
    g.seq = 7;
    g.lease_s = 1.5;
    g.target.class_name = "can";
    g.target.pose.header.frame_id = "odom";
    g.target.pose.pose.position.x = 1.0;
    g.grasp_cell.x = -0.06;
    g.grasp_cell.y = 0.23;
    g.grasp_height_m = 0.025;
    g.approach_pitch_rad = M_PI / 2;
    g.align_pre_m = 0.4;
    return g;
  }

  PlaceT::Goal place_goal() const
  {
    PlaceT::Goal g;
    g.run_id = "test-run";
    g.lease_s = 1.5;
    g.class_name = "can";
    g.place_pose = "drop";
    return g;
  }

  // 앞으로 가는 Drive 를 걸어 차체가 움직이기 시작할 때까지
  rclcpp_action::ClientGoalHandle<DriveT>::SharedPtr start_driving(double x = 2.0)
  {
    rclcpp_action::ClientGoalHandle<DriveT>::SharedPtr gh;
    EXPECT_TRUE(send<DriveT>(drive_, drive_goal(x, 0.0), gh)) << "Drive 거부: " << cstatus_.last_reject_reason;
    EXPECT_TRUE(spin_until([this] {return std::abs(v_) > 0.05;}, 5.0)) << "차체가 움직이지 않음";
    return gh;
  }

  static inline int n_ = 0;
  rclcpp::executors::SingleThreadedExecutor exec_;
  std::shared_ptr<recycle_mission::ControlMaster> control_;
  rclcpp::Node::SharedPtr fake_;
  std::vector<rclcpp::Node::SharedPtr> extra_nodes_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<recycle_interfaces::msg::MissionStatus>::SharedPtr status_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr estop_pub_, holding_pub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_sub_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr hb_sub_;
  rclcpp::Subscription<recycle_interfaces::msg::ControlStatus>::SharedPtr cstatus_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Polygon>::SharedPtr footprint_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr run_log_sub_;
  int footprints_ = 0;
  bool run_active_ = true;
  std::vector<std::string> run_log_;
  rclcpp_action::Server<ArmTaskT>::SharedPtr arm_srv_;
  std::shared_ptr<rclcpp_action::ServerGoalHandle<ArmTaskT>> arm_active_;
  rclcpp_action::Client<DriveT>::SharedPtr drive_;
  rclcpp_action::Client<PickT>::SharedPtr pick_;
  rclcpp_action::Client<PlaceT>::SharedPtr place_;
  rclcpp::TimerBase::SharedPtr sim_timer_, status_timer_;
  recycle_interfaces::msg::ControlStatus cstatus_;
  bool mission_alive_ = true;
  double x_ = 0.0, y_ = 0.0, yaw_ = 0.0, v_ = 0.0, w_ = 0.0, ext_v_ = 0.0;
  Clock::time_point cmd_at_{}, last_nonzero_{}, arm_goal_at_{};
  int cmds_ = 0, nonzero_ = 0, zeros_ = 0, heartbeats_ = 0;
  std::vector<std::string> arm_goals_;
};

}  // namespace

// R1: mission_master · perception_master 를 같은 프로세스에 띄워도 /cmd_vel 발행자는 control_master 하나
TEST_F(ControlTest, R1_OnlyControlPublishesCmdVel)
{
  rclcpp::NodeOptions mo;
  mo.arguments({"--ros-args", "--params-file", MISSION_YAML});
  mo.parameter_overrides({{"check_grasp_ik", false}, {"log_dir", "/tmp/test_control_master_" + std::to_string(getpid())}});
  auto mission = std::make_shared<recycle_mission::MissionMaster>(mo);
  rclcpp::NodeOptions po;
  po.arguments({"--ros-args", "--params-file", MISSION_YAML});
  auto perception = std::make_shared<recycle_mission::PerceptionMaster>(po);
  extra_nodes_ = {mission, perception};
  exec_.add_node(mission);
  exec_.add_node(perception);
  spin_for(1.5);
  const auto pubs = fake_->get_publishers_info_by_topic("/cmd_vel");
  ASSERT_FALSE(pubs.empty());
  for (const auto & p : pubs) {
    EXPECT_EQ(p.node_name(), "control_master");
  }
  // heartbeat 도 control 만 (R5)
  for (const auto & p : fake_->get_publishers_info_by_topic("/safety/heartbeat")) {
    EXPECT_EQ(p.node_name(), "control_master");
  }
  EXPECT_GT(heartbeats_, 0);  // mission 생존 신호가 있으면 낸다
}

// R3 (T6): 주행 중 Pick·Place·Drive goal → REJECT. 주행은 그대로 끝난다
TEST_F(ControlTest, R3_ArmGoalRejectedWhileDriving)
{
  auto gh = start_driving(1.2);
  rclcpp_action::ClientGoalHandle<PickT>::SharedPtr pgh;
  EXPECT_FALSE(send<PickT>(pick_, pick_goal(), pgh));
  EXPECT_EQ(cstatus_.active_goal, "Drive");
  spin_for(0.3);
  EXPECT_EQ(cstatus_.last_reject_code, Code::INTERLOCK) << cstatus_.last_reject_reason;
  // 3단계: 어느 goal 의 거부인지 (mission 이 seq·run_id 로 찾아 실패 사유로)
  EXPECT_EQ(cstatus_.last_reject_action, "Pick");
  EXPECT_EQ(cstatus_.last_reject_run_id, "test-run");
  EXPECT_EQ(cstatus_.last_reject_seq, pick_goal().seq);
  const uint32_t rejects = cstatus_.reject_count;
  EXPECT_GT(rejects, 0u);
  rclcpp_action::ClientGoalHandle<PlaceT>::SharedPtr plgh;
  EXPECT_FALSE(send<PlaceT>(place_, place_goal(), plgh));
  rclcpp_action::ClientGoalHandle<DriveT>::SharedPtr dgh;
  EXPECT_FALSE(send<DriveT>(drive_, drive_goal(0.0, 1.0), dgh));
  spin_for(0.3);
  EXPECT_EQ(cstatus_.last_reject_code, Code::BUSY) << cstatus_.last_reject_reason;
  EXPECT_EQ(cstatus_.last_reject_action, "Drive");
  EXPECT_EQ(cstatus_.reject_count, rejects + 2);
  EXPECT_TRUE(arm_goals_.empty());
  const auto r = result<DriveT>(drive_, gh, 30.0);
  ASSERT_TRUE(r);
  EXPECT_EQ(r->code, rclcpp_action::ResultCode::SUCCEEDED) << r->result->reason;
  EXPECT_EQ(r->result->route, "ODOM");
  EXPECT_NEAR(x_, 1.2 - 0.55, 0.05);
  EXPECT_FALSE(r->result->steps.empty());
}

// R3: 팔 goal 은 바퀴 명령 0 · odom 정지가 interlock_still_s 이어진 뒤에만 /arm_task 를 보낸다
TEST_F(ControlTest, R3_ArmWaitsUntilBaseStill)
{
  auto gh = start_driving(1.0);
  const auto r = result<DriveT>(drive_, gh, 30.0);
  ASSERT_TRUE(r);
  ASSERT_EQ(r->code, rclcpp_action::ResultCode::SUCCEEDED);
  rclcpp_action::ClientGoalHandle<PlaceT>::SharedPtr pgh;
  ASSERT_TRUE(send<PlaceT>(place_, place_goal(), pgh)) << cstatus_.last_reject_reason;  // 주행 끝 = 슬롯 빔
  ASSERT_TRUE(spin_until([this] {return !arm_goals_.empty();}, 5.0)) << "팔 goal 이 안 감";
  const double gap = std::chrono::duration<double>(arm_goal_at_ - last_nonzero_).count();
  EXPECT_GE(gap, 0.3) << "마지막 바퀴 명령 뒤 " << gap << " s 만에 팔 명령";
  EXPECT_EQ(arm_goals_.front(), ArmTaskT::Goal::PLACE);
  // 팔 작업 중에는 Drive REJECT (INTERLOCK)
  rclcpp_action::ClientGoalHandle<DriveT>::SharedPtr dgh;
  EXPECT_FALSE(send<DriveT>(drive_, drive_goal(2.0, 0.0), dgh));
  ASSERT_TRUE(arm_active_);
  auto res = std::make_shared<ArmTaskT::Result>();
  res->success = true;
  res->message = "놓음";
  arm_active_->succeed(res);
  const auto pr = result<PlaceT>(place_, pgh, 5.0);
  ASSERT_TRUE(pr);
  EXPECT_EQ(pr->code, rclcpp_action::ResultCode::SUCCEEDED) << pr->result->reason;
  EXPECT_NE(pr->result->reason.find("놓음"), std::string::npos);
}

// R4 (T4): 주행 중 E-stop → abort (SAFETY_STOP), 바퀴 0, E-stop 동안 새 goal REJECT, 해제 뒤에도 재개 없음
TEST_F(ControlTest, R4_EstopAbortsWithoutResume)
{
  auto gh = start_driving(3.0);
  std_msgs::msg::Bool e;
  e.data = true;
  estop_pub_->publish(e);
  const auto r = result<DriveT>(drive_, gh, 2.0);
  ASSERT_TRUE(r) << "E-stop 뒤 goal 이 끝나지 않음";
  EXPECT_EQ(r->code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_EQ(r->result->code, Code::SAFETY_STOP);
  EXPECT_TRUE(spin_until([this] {return v_ == 0.0 && w_ == 0.0;}, 0.5));
  rclcpp_action::ClientGoalHandle<DriveT>::SharedPtr dgh;
  EXPECT_FALSE(send<DriveT>(drive_, drive_goal(3.0, 0.0), dgh));  // E-stop 이 걸린 동안
  // /safety/estop false 만으로는 풀리지 않는다 (해제 = Safety Gate /safety/reset)
  e.data = false;
  estop_pub_->publish(e);
  spin_for(1.2);
  EXPECT_TRUE(cstatus_.estop_latched) << "/safety/estop false 로 풀림";
  EXPECT_FALSE(send<DriveT>(drive_, drive_goal(3.0, 0.0), dgh)) << "Gate reset 전 새 goal 을 받음";
  // Gate 가 latch 를 풂 (/safety/reset 뒤 /safety/status estop_latched=false)
  auto gate_pub = fake_->create_publisher<recycle_interfaces::msg::SafetyStatus>("/safety/status", 10);
  recycle_interfaces::msg::SafetyStatus g;
  g.estop_latched = false;
  const int before = nonzero_;
  ASSERT_TRUE(spin_until([&] {
      gate_pub->publish(g);
      return !cstatus_.estop_latched;
    }, 3.0)) << "Gate estop_latched=false 로 풀리지 않음";
  spin_for(1.5);
  EXPECT_EQ(nonzero_, before) << "E-stop 해제 뒤 바퀴가 다시 움직임 (재개 금지)";
  EXPECT_EQ(cstatus_.active_goal, "");
  EXPECT_TRUE(send<DriveT>(drive_, drive_goal(3.0, 0.0), dgh)) << "해제 뒤 새 goal 은 받아야 함";
}

// R3: 팔 단계 (Place 의 /arm_task 진행 중) 에 차체가 바퀴 명령 밖으로 움직이면 (teleop·RViz goal) 멈추고 abort (INTERLOCK)
TEST_F(ControlTest, R3_BaseMotionDuringArmPhaseAborts)
{
  spin_for(0.5);  // 정지 interlock_still_s
  rclcpp_action::ClientGoalHandle<PlaceT>::SharedPtr pgh;
  ASSERT_TRUE(send<PlaceT>(place_, place_goal(), pgh)) << cstatus_.last_reject_reason;
  ASSERT_TRUE(spin_until([this] {return arm_active_ != nullptr;}, 5.0)) << "팔 goal 이 안 감";
  spin_for(0.3);
  EXPECT_EQ(cstatus_.active_goal, "Place");
  ext_v_ = 0.08;  // 외부 명령으로 차체가 움직임
  const auto r = result<PlaceT>(place_, pgh, 3.0);
  ext_v_ = 0.0;
  ASSERT_TRUE(r) << "팔 단계 중 차체가 움직였는데 goal 이 끝나지 않음";
  EXPECT_EQ(r->code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_EQ(r->result->code, Code::INTERLOCK);
  EXPECT_NE(r->result->reason.find("차체가 움직임"), std::string::npos) << r->result->reason;
  EXPECT_TRUE(spin_until([this] {return arm_active_->is_canceling();}, 1.0)) << "/arm_task 취소 안 됨";
  EXPECT_EQ(v_, 0.0);
  EXPECT_EQ(cstatus_.active_goal, "");
}

// 든 채 (/manipulation/holding=true) 다른 물체를 집지 않는다 — Pick goal REJECT (사유 명시)
TEST_F(ControlTest, PickRejectedWhileHolding)
{
  std_msgs::msg::Bool h;
  h.data = true;
  holding_pub_->publish(h);
  ASSERT_TRUE(spin_until([this] {return cstatus_.holding;}, 2.0));
  rclcpp_action::ClientGoalHandle<PickT>::SharedPtr pgh;
  EXPECT_FALSE(send<PickT>(pick_, pick_goal(), pgh));
  spin_for(0.3);
  EXPECT_EQ(cstatus_.last_reject_code, Code::INVALID_GOAL);
  EXPECT_EQ(cstatus_.last_reject_action, "Pick");
  EXPECT_NE(cstatus_.last_reject_reason.find("그리퍼에 물건이 있음"), std::string::npos) << cstatus_.last_reject_reason;
  EXPECT_TRUE(arm_goals_.empty());
  h.data = false;
  holding_pub_->publish(h);
  ASSERT_TRUE(spin_until([this] {return !cstatus_.holding;}, 2.0));
  EXPECT_TRUE(send<PickT>(pick_, pick_goal(), pgh)) << cstatus_.last_reject_reason;
}

// R5·R6 (T2): mission 생존 신호가 끊기면 abort (LEASE_EXPIRED) + 바퀴 0 + heartbeat 중단. 복구돼도 재개 없음
TEST_F(ControlTest, R5_LeaseExpiryAbortsAndStopsHeartbeat)
{
  auto gh = start_driving(3.0);
  mission_alive_ = false;
  const auto r = result<DriveT>(drive_, gh, 4.0);
  ASSERT_TRUE(r) << "lease 만료로 goal 이 끝나지 않음";
  EXPECT_EQ(r->code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_EQ(r->result->code, Code::LEASE_EXPIRED);
  EXPECT_TRUE(spin_until([this] {return v_ == 0.0 && w_ == 0.0;}, 0.5));
  spin_for(0.3);
  const int hb = heartbeats_;
  spin_for(1.0);
  EXPECT_EQ(heartbeats_, hb) << "lease 만료 뒤에도 heartbeat";
  EXPECT_FALSE(cstatus_.heartbeat_active);
  rclcpp_action::ClientGoalHandle<DriveT>::SharedPtr dgh;
  EXPECT_FALSE(send<DriveT>(drive_, drive_goal(3.0, 0.0), dgh));  // 생존 신호 없이는 새 goal 도 거부
  mission_alive_ = true;
  const int before = nonzero_;
  spin_for(1.5);
  EXPECT_GT(heartbeats_, hb) << "생존 신호 복구 뒤 heartbeat 다시";
  EXPECT_EQ(nonzero_, before) << "복구 뒤 이전 goal 재개 금지";
  EXPECT_EQ(cstatus_.active_goal, "");
}

// R7: cancel → 하위 취소를 기다리지 않고 바로 바퀴 0, goal 은 canceled
TEST_F(ControlTest, R7_CancelStopsWheelsImmediately)
{
  auto gh = start_driving(3.0);
  const int zeros = zeros_;
  auto fut = drive_->async_cancel_goal(gh);
  ASSERT_TRUE(spin_until([&] {return fut.wait_for(0s) == std::future_status::ready;}, 2.0));
  EXPECT_GT(zeros_, zeros) << "cancel 응답 전에 0 명령이 나가야 함";
  EXPECT_EQ(v_, 0.0);
  const auto r = result<DriveT>(drive_, gh, 2.0);
  ASSERT_TRUE(r);
  EXPECT_EQ(r->code, rclcpp_action::ResultCode::CANCELED);
  const int before = nonzero_;
  spin_for(0.5);
  EXPECT_EQ(nonzero_, before);
}

// R9: Drive carrying 과 /manipulation/holding 이 다르면 REJECT
TEST_F(ControlTest, R9_CarryingMustMatchHolding)
{
  rclcpp_action::ClientGoalHandle<DriveT>::SharedPtr gh;
  EXPECT_FALSE(send<DriveT>(drive_, drive_goal(1.0, 0.0, true), gh));  // holding=false
  spin_for(0.3);
  EXPECT_EQ(cstatus_.last_reject_code, Code::INVALID_GOAL);
  EXPECT_NE(cstatus_.last_reject_reason.find("carrying=true"), std::string::npos) << cstatus_.last_reject_reason;
  std_msgs::msg::Bool h;
  h.data = true;
  holding_pub_->publish(h);
  ASSERT_TRUE(spin_until([this] {return cstatus_.holding;}, 2.0));
  EXPECT_FALSE(send<DriveT>(drive_, drive_goal(1.0, 0.0, false), gh));
  EXPECT_TRUE(send<DriveT>(drive_, drive_goal(1.0, 0.0, true), gh)) << cstatus_.last_reject_reason;
  // 운반 중 떨어뜨림 (holding false) → DROPPED (R2: 바퀴 루프 안에서 판단)
  ASSERT_TRUE(spin_until([this] {return std::abs(v_) > 0.0;}, 3.0));
  h.data = false;
  holding_pub_->publish(h);
  const auto r = result<DriveT>(drive_, gh, 3.0);
  ASSERT_TRUE(r);
  EXPECT_EQ(r->result->code, Code::DROPPED);
  EXPECT_NE(r->result->reason.find("떨어뜨림"), std::string::npos) << r->result->reason;
}

// R8: VLA 창이 열린 동안 (열기 응답 대기·열림)·창 뒤 팔 멈춤 확인 전 Drive REJECT
TEST_F(ControlTest, R8_DriveRejectedWhileVlaWindow)
{
  // pre-grasp 계산기 준비: arm_task_server 파라미터 · robot_description · odom→base_footprint TF
  auto arm = std::make_shared<rclcpp::Node>("arm_task_server");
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
  extra_nodes_ = {arm};
  exec_.add_node(arm);
  auto desc = fake_->create_publisher<std_msgs::msg::String>("/robot_description",
      rclcpp::QoS(1).transient_local().reliable());
  std_msgs::msg::String d;
  d.data = read_file(TEST_URDF);
  desc->publish(d);
  tf2_ros::StaticTransformBroadcaster tfb(*fake_);
  geometry_msgs::msg::TransformStamped t;
  t.header.stamp = fake_->now();
  t.header.frame_id = "base_footprint";
  t.child_frame_id = "odom";
  t.transform.rotation.w = 1.0;
  tfb.sendTransform(t);
  // 가짜 어댑터: 열기 요청은 붙잡아 두고 (창 열기 응답 대기), 닫기 요청은 바로 성공
  using VlaEnable = recycle_interfaces::srv::VlaEnable;
  std::vector<std::pair<std::shared_ptr<rmw_request_id_t>, std::string>> deferred;
  rclcpp::Service<VlaEnable>::SharedPtr srv = fake_->create_service<VlaEnable>("/vla/enable",
      [&deferred](std::shared_ptr<rclcpp::Service<VlaEnable>> s, std::shared_ptr<rmw_request_id_t> h,
      std::shared_ptr<VlaEnable::Request> req) {
        if (!req->enable) {
          VlaEnable::Response r;
          r.success = true;
          s->send_response(*h, r);
          return;
        }
        deferred.push_back({h, req->run_id});
      });
  ASSERT_TRUE(spin_until([this] {return cstatus_.vla_not_ready.empty() && cstatus_.vla_enable_ready;}, 10.0))
    << "VLA 계산기 준비 안 됨: " << cstatus_.vla_not_ready;
  recycle_interfaces::action::ArmTask::Goal pg;
  pg.task = recycle_interfaces::action::ArmTask::Goal::PICK;
  pg.target.header.frame_id = "odom";
  pg.target.point.x = -0.06;
  pg.target.point.y = 0.23;
  pg.target.point.z = 0.025;
  pg.approach_pitch_rad = M_PI / 2;
  control_->vla().start(pg, "test-run-c1-a1", "pick_and_place");  // PickServer 가 여는 것과 같은 창
  ASSERT_TRUE(spin_until([&deferred] {return !deferred.empty();}, 3.0)) << "창 열기 요청이 안 감";
  ASSERT_TRUE(control_->vla().active());
  rclcpp_action::ClientGoalHandle<DriveT>::SharedPtr gh;
  EXPECT_FALSE(send<DriveT>(drive_, drive_goal(1.0, 0.0), gh));
  spin_for(0.3);
  EXPECT_EQ(cstatus_.last_reject_code, Code::INTERLOCK);
  EXPECT_NE(cstatus_.last_reject_reason.find("VLA"), std::string::npos) << cstatus_.last_reject_reason;
  EXPECT_TRUE(cstatus_.vla_window_open);
  // 창을 열어 준 뒤 (OPEN) 에도 거부
  VlaEnable::Response ok;
  ok.success = true;
  ok.run_id = deferred.front().second;
  srv->send_response(*deferred.front().first, ok);
  spin_for(0.3);
  EXPECT_FALSE(send<DriveT>(drive_, drive_goal(1.0, 0.0), gh));
  // 창을 닫아도 팔 멈춤 확인 (settle) 전에는 거부
  control_->vla().cancel("시험");
  EXPECT_TRUE(control_->vla().settle_pending());
  EXPECT_FALSE(send<DriveT>(drive_, drive_goal(1.0, 0.0), gh));
  spin_for(0.3);
  EXPECT_NE(cstatus_.last_reject_reason.find("멈춤"), std::string::npos) << cstatus_.last_reject_reason;
  EXPECT_EQ(nonzero_, 0);
}

// 3단계: footprint·Nav2 가속의 회차 진행 판단은 /mission/status 문자열 ("RUN") 이 아니라
// mission lease + 열린 회차 (run_active) + 이 control 이 그 회차의 goal 을 받았는지
TEST_F(ControlTest, FootprintFollowsRunGoalNotStateString)
{
  spin_for(2.5);  // state "RUN" 을 받고 있어도 그 회차의 goal 을 받기 전에는 footprint 를 건드리지 않음
  EXPECT_EQ(footprints_, 0);
  auto gh = start_driving(1.0);
  ASSERT_TRUE(spin_until([this] {return footprints_ > 0;}, 1.0)) << "goal 을 받았는데 footprint 를 안 냄";
  ASSERT_TRUE(result<DriveT>(drive_, gh, 30.0));
  run_active_ = false;  // 회차가 닫힘 (state 문자열은 그대로 "RUN")
  spin_for(0.8);
  const int n = footprints_;
  spin_for(2.5);  // footprint 타이머 (2 s) 가 한 번 넘게 돌아도
  EXPECT_EQ(footprints_, n) << "회차가 닫힌 뒤에도 footprint 를 다시 냄";
  // 같은 run_id 의 회차가 다시 열리면 (그 회차의 goal 을 이미 받았으므로) 이어서
  run_active_ = true;
  spin_for(2.5);
  EXPECT_GT(footprints_, n) << "같은 run_id 의 회차가 다시 열리면 이어서 냄";
  // lease 만료 (mission 죽음) → 멈춤
  mission_alive_ = false;
  spin_for(2.0);
  const int m = footprints_;
  spin_for(2.5);
  EXPECT_EQ(footprints_, m) << "mission lease 만료 뒤에도 footprint 를 냄";
}

// 3단계: VLA 접근 기록 줄은 Pick 을 취소해도 (정지·E-stop·Task 실패) canceled 결과에 실리고, 만들자마자 /control/run_log 로
TEST_F(ControlTest, VlaRecordLinesSurvivePickCancel)
{
  auto arm = std::make_shared<rclcpp::Node>("arm_task_server");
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
  extra_nodes_ = {arm};
  exec_.add_node(arm);
  auto desc = fake_->create_publisher<std_msgs::msg::String>("/robot_description",
      rclcpp::QoS(1).transient_local().reliable());
  std_msgs::msg::String d;
  d.data = read_file(TEST_URDF);
  desc->publish(d);
  // 가짜 차체 pose 를 TF (odom → base_footprint) 로도 (VLA pre-grasp 목표 = PICK 점을 base 로)
  tf2_ros::TransformBroadcaster tfb(*fake_);
  auto tf_timer = fake_->create_wall_timer(20ms, [&] {
        geometry_msgs::msg::TransformStamped t;
        t.header.stamp = fake_->now();
        t.header.frame_id = "odom";
        t.child_frame_id = "base_footprint";
        t.transform.translation.x = x_;
        t.transform.translation.y = y_;
        tf2::Quaternion q;
        q.setRPY(0, 0, yaw_);
        t.transform.rotation.x = q.x();
        t.transform.rotation.y = q.y();
        t.transform.rotation.z = q.z();
        t.transform.rotation.w = q.w();
        tfb.sendTransform(t);
      });
  // 가짜 어댑터: 창 열기·닫기 바로 성공
  using VlaEnable = recycle_interfaces::srv::VlaEnable;
  std::vector<std::string> opened;
  rclcpp::Service<VlaEnable>::SharedPtr srv = fake_->create_service<VlaEnable>("/vla/enable",
      [&opened](const std::shared_ptr<VlaEnable::Request> req, std::shared_ptr<VlaEnable::Response> res) {
        res->success = true;
        res->run_id = req->run_id;
        if (req->enable) {
          opened.push_back(req->run_id);
        }
      });
  auto vla_result = fake_->create_publisher<recycle_interfaces::msg::VlaResult>("/vla/result",
      rclcpp::QoS(10).reliable());
  ASSERT_TRUE(spin_until([this] {return cstatus_.vla_not_ready.empty() && cstatus_.vla_enable_ready;}, 10.0))
    << "VLA 계산기 준비 안 됨: " << cstatus_.vla_not_ready;
  PickT::Goal g = pick_goal();
  g.use_vla = true;
  g.run_kind = "practice";
  g.cycle = 3;
  rclcpp_action::ClientGoalHandle<PickT>::SharedPtr gh;
  ASSERT_TRUE(send<PickT>(pick_, g, gh)) << cstatus_.last_reject_reason;
  ASSERT_TRUE(spin_until([&opened] {return !opened.empty();}, 40.0)) << "정렬 뒤 VLA 창이 안 열림";
  EXPECT_EQ(opened.front(), "test-run-c3-a1");
  spin_for(0.2);
  recycle_interfaces::msg::VlaResult m;
  m.run_id = opened.front();
  m.outcome = "reached";
  m.final_ee_error_m = 0.01;
  vla_result->publish(m);
  // 결과 → 기록 줄 (vla_approach) → 창 뒤 멈춤 확인 대기 (/safety/status 를 안 내므로 기다림)
  ASSERT_TRUE(spin_until([this] {return !run_log_.empty();}, 3.0)) << "/control/run_log 에 VLA 기록 줄이 안 옴";
  EXPECT_NE(run_log_.front().find("\"type\":\"vla_approach\""), std::string::npos) << run_log_.front();
  EXPECT_NE(run_log_.front().find("test-run"), std::string::npos) << run_log_.front();
  EXPECT_TRUE(arm_goals_.empty()) << "멈춤 확인 전에 팔 PICK 이 감";
  // 정지 (mission 이 Pick 을 취소) → canceled 결과에도 기록 줄
  auto cf = pick_->async_cancel_goal(gh);
  ASSERT_TRUE(spin_until([&] {return cf.wait_for(0s) == std::future_status::ready;}, 2.0));
  const auto r = result<PickT>(pick_, gh, 3.0);
  ASSERT_TRUE(r);
  EXPECT_EQ(r->code, rclcpp_action::ResultCode::CANCELED);
  ASSERT_FALSE(r->result->record_lines.empty()) << "취소된 Pick 결과에 VLA 기록 줄이 없음";
  EXPECT_EQ(r->result->record_lines.front(), run_log_.front());
  EXPECT_TRUE(r->result->used_vla);
  EXPECT_EQ(r->result->vla_outcome, "reached");
  tf_timer->cancel();
}

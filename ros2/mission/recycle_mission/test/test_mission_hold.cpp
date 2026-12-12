// mission_master + perception_master + control_master 시험 (같은 프로세스 = launch masters:=container 와 같음,
// 가짜 서비스·액션 서버).
// VLM 이 보류하면 (perception_master SearchObject SELECT → HOLD)
//   - /mission/status 가 COMPLETE · run_outcome hold 가 되고 (그 전에 RUN 의 Search/DETECT_ITEMS → Search/SELECT_TARGET 을 지남)
//   - 그 뒤 Nav2 목표 · /arm_task 목표 · 0 아닌 /cmd_vel 이 하나도 나가지 않는다.
//   - 회차 기록에 vlm_select 줄이 남는다 (perception 이 만든 줄을 mission 이 같은 형식으로).
// 평가 회차에서 반사 필터를 끄면 시작을 거부하는지 (perception_master 설정을 mission 이 읽음),
// VLM 응답을 기다리는 중 /mission/stop 이면 perception goal 이 취소되는지도 본다.
// 노드는 실행 파일과 같은 컴포넌트 라이브러리. 실물·시뮬레이션은 아님.
#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <memory>
#include <set>
#include <string>
#include <thread>
#include <unistd.h>
#include <vector>

#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <rclcpp/rclcpp.hpp>
#include <action_msgs/msg/goal_status_array.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "recycle_interfaces/action/arm_task.hpp"
#include "recycle_interfaces/msg/detected_object_array.hpp"
#include "recycle_interfaces/msg/mission_status.hpp"
#include "recycle_interfaces/srv/select_target.hpp"

#include "recycle_control_master/node/control_master.hpp"
#include "node/mission_master.hpp"
#include "recycle_perception_master/node/perception_master.hpp"

using namespace std::chrono_literals;
using ArmTaskT = recycle_interfaces::action::ArmTask;
using NavT = nav2_msgs::action::NavigateToPose;
using SelectTargetT = recycle_interfaces::srv::SelectTarget;

namespace
{
class MissionHold : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  // extra = mission_master 파라미터 (perception_master·control_master 는 고정). answer = false 면 가짜 VLM 이 응답하지 않는다
  void make(const std::vector<rclcpp::Parameter> & extra, bool answer = true, bool vlm = true)
  {
    const std::string svc = "/test_mission_hold_select_" + std::to_string(getpid()) + "_" + std::to_string(++n_);
    log_dir_ = "/tmp/test_mission_hold_runs_" + std::to_string(getpid()) + "_" + std::to_string(n_);
    rclcpp::NodeOptions opt;
    opt.arguments({"--ros-args", "--params-file", MISSION_YAML});
    std::vector<rclcpp::Parameter> p{
      rclcpp::Parameter("check_grasp_ik", false),
      rclcpp::Parameter("search_max_deg", 0.0),   // 회전 없이 제자리 관측 1회
      rclcpp::Parameter("search_dwell_s", 0.6),
      rclcpp::Parameter("log_dir", log_dir_),
    };
    for (const auto & e : extra) {
      p.push_back(e);
    }
    opt.parameter_overrides(p);
    mission_ = std::make_shared<recycle_mission::MissionMaster>(opt);
    rclcpp::NodeOptions copt;
    copt.arguments({"--ros-args", "--params-file", MISSION_YAML});
    copt.parameter_overrides({
      rclcpp::Parameter("require_scan", false),
      rclcpp::Parameter("arm_look_q234", std::vector<double>{0.0, 0.0, 0.0}),
    });
    control_ = std::make_shared<recycle_mission::ControlMaster>(copt);
    rclcpp::NodeOptions popt;
    popt.arguments({"--ros-args", "--params-file", MISSION_YAML});
    popt.parameter_overrides({
      rclcpp::Parameter("observe_settle_s", 0.0),
      rclcpp::Parameter("min_observations", 1),
      rclcpp::Parameter("vlm_select.enabled", vlm),
      rclcpp::Parameter("vlm_select.service", svc),
      rclcpp::Parameter("vlm_select.timeout_s", 5.0),
      rclcpp::Parameter("vlm_select.arena.enabled", false),  // map TF 없음 (연습 회차만 허용)
    });
    perception_ = std::make_shared<recycle_mission::PerceptionMaster>(popt);

    fake_ = std::make_shared<rclcpp::Node>("fake_world_" + std::to_string(n_));
    odom_pub_ = fake_->create_publisher<nav_msgs::msg::Odometry>("/odom", rclcpp::SensorDataQoS());
    joints_pub_ = fake_->create_publisher<sensor_msgs::msg::JointState>("/joint_states", rclcpp::SensorDataQoS());
    obj_pub_ = fake_->create_publisher<recycle_interfaces::msg::DetectedObjectArray>("/recycle/objects", 10);
    cmd_sub_ = fake_->create_subscription<geometry_msgs::msg::TwistStamped>("/cmd_vel", 10,
        [this](geometry_msgs::msg::TwistStamped::ConstSharedPtr m) {
          if (held_ && (std::abs(m->twist.linear.x) > 0.0 || std::abs(m->twist.angular.z) > 0.0)) {
            ++cmd_after_hold_;
          }
        });
    status_sub_ = fake_->create_subscription<recycle_interfaces::msg::MissionStatus>("/mission/status", 10,
        [this](recycle_interfaces::msg::MissionStatus::ConstSharedPtr m) {
          last_status_ = *m;
          messages_.insert(m->message);
          if (m->state == "RUN") {
            seen_.insert(m->task + "/" + m->action);
          }
          if (m->state == "COMPLETE" && m->run_outcome == "hold") {
            held_ = true;
          }
        });
    arm_srv_ = rclcpp_action::create_server<ArmTaskT>(fake_, "/arm_task",
        [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const ArmTaskT::Goal>) {
          ++arm_goals_;
          return rclcpp_action::GoalResponse::REJECT;
        },
        [](std::shared_ptr<rclcpp_action::ServerGoalHandle<ArmTaskT>>) {return rclcpp_action::CancelResponse::ACCEPT;},
        [](std::shared_ptr<rclcpp_action::ServerGoalHandle<ArmTaskT>>) {});
    nav_srv_ = rclcpp_action::create_server<NavT>(fake_, "navigate_to_pose",
        [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const NavT::Goal>) {
          ++nav_goals_;
          return rclcpp_action::GoalResponse::REJECT;
        },
        [](std::shared_ptr<rclcpp_action::ServerGoalHandle<NavT>>) {return rclcpp_action::CancelResponse::ACCEPT;},
        [](std::shared_ptr<rclcpp_action::ServerGoalHandle<NavT>>) {});
    if (answer) {
      vlm_srv_ = fake_->create_service<SelectTargetT>(svc,
          [this](SelectTargetT::Request::ConstSharedPtr q, SelectTargetT::Response::SharedPtr r) {
            ++vlm_calls_;
            for (const auto & c : q->candidates) {
              r->marked_ids.push_back(c.id);
            }
            r->verdict = "ambiguous";  // 캔 2개 → 모호
            r->selected_id = -1;
            r->raw_output = "{\"verdict\":\"ambiguous\",\"id\":0}";
          });
    } else {  // 응답하지 않는 VLM (요청만 센다): mission 이 SELECT_TARGET 에서 기다리게
      vlm_srv_ = fake_->create_service<SelectTargetT>(svc,
          [this](std::shared_ptr<rmw_request_id_t>, SelectTargetT::Request::SharedPtr) {++vlm_calls_;});
    }
    search_status_sub_ = fake_->create_subscription<action_msgs::msg::GoalStatusArray>(
      "/perception/search_object/_action/status", rclcpp::QoS(10).transient_local(),
      [this](action_msgs::msg::GoalStatusArray::ConstSharedPtr m) {
        for (const auto & st : m->status_list) {
          if (st.status == action_msgs::msg::GoalStatus::STATUS_CANCELED) {
            search_canceled_ = true;
          }
        }
      });
    start_client_ = fake_->create_client<std_srvs::srv::Trigger>("/mission/start");
    exec_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    exec_->add_node(mission_);
    exec_->add_node(perception_);
    exec_->add_node(control_);
    exec_->add_node(fake_);
  }

  void TearDown() override
  {
    if (exec_) {
      exec_->remove_node(mission_);
      exec_->remove_node(perception_);
      exec_->remove_node(control_);
      exec_->remove_node(fake_);
    }
  }

  // 회차 기록 파일 (mission.jsonl) 전부
  std::string run_log() const
  {
    std::string all;
    for (const auto & e : std::filesystem::recursive_directory_iterator(log_dir_)) {
      if (e.path().filename() == "mission.jsonl") {
        std::ifstream f(e.path());
        all += std::string(std::istreambuf_iterator<char>(f), {});
      }
    }
    return all;
  }

  // 가짜 세상 한 걸음: odom 과 캔 2개 (odom 좌표, 지금 시각)
  void world()
  {
    nav_msgs::msg::Odometry o;
    o.header.stamp = fake_->now();
    o.header.frame_id = "odom";
    o.pose.pose.orientation.w = 1.0;
    odom_pub_->publish(o);
    sensor_msgs::msg::JointState joints;
    joints.header.stamp = o.header.stamp;
    joints.name = {"joint1", "joint2", "joint3", "joint4"};
    joints.position = {0.0, 0.0, 0.0, 0.0};
    joints_pub_->publish(joints);
    recycle_interfaces::msg::DetectedObjectArray a;
    a.header.stamp = fake_->now();
    a.header.frame_id = "odom";
    for (const double y : {0.25, -0.25}) {
      recycle_interfaces::msg::DetectedObject d;
      d.class_name = "can";
      d.source_label = "can";
      d.score = 0.9;
      d.position.x = 0.6;
      d.position.y = y;
      d.position.z = 0.07;
      a.objects.push_back(d);
    }
    obj_pub_->publish(a);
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

  // /mission/start 호출 (서버 준비를 기다리며 world 를 돌린다)
  std::shared_ptr<std_srvs::srv::Trigger::Response> start()
  {
    spin_for(2500ms);  // odom 신선·액션 서버 발견·perception_master 설정 읽기 (1 s 주기)·/control/status
    auto fut = start_client_->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
    const auto until = std::chrono::steady_clock::now() + 5s;
    while (fut.wait_for(0s) != std::future_status::ready && std::chrono::steady_clock::now() < until) {
      world();
      exec_->spin_some(20ms);
    }
    return fut.wait_for(0s) == std::future_status::ready ? fut.get() : nullptr;
  }

  static int n_;
  std::shared_ptr<recycle_mission::MissionMaster> mission_;
  std::shared_ptr<recycle_mission::ControlMaster> control_;
  std::shared_ptr<recycle_mission::PerceptionMaster> perception_;
  std::string log_dir_;
  rclcpp::Subscription<action_msgs::msg::GoalStatusArray>::SharedPtr search_status_sub_;
  std::atomic<bool> search_canceled_{false};
  rclcpp::Node::SharedPtr fake_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> exec_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joints_pub_;
  rclcpp::Publisher<recycle_interfaces::msg::DetectedObjectArray>::SharedPtr obj_pub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_sub_;
  rclcpp::Subscription<recycle_interfaces::msg::MissionStatus>::SharedPtr status_sub_;
  rclcpp_action::Server<ArmTaskT>::SharedPtr arm_srv_;
  rclcpp_action::Server<NavT>::SharedPtr nav_srv_;
  rclcpp::Service<SelectTargetT>::SharedPtr vlm_srv_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr start_client_;
  recycle_interfaces::msg::MissionStatus last_status_;
  std::set<std::string> seen_;  // RUN 중 받은 "task/action"
  std::set<std::string> messages_;  // 받은 status message 전부
  std::atomic<bool> held_{false};
  int cmd_after_hold_ = 0, arm_goals_ = 0, nav_goals_ = 0, vlm_calls_ = 0;
};
int MissionHold::n_ = 0;
}  // namespace

TEST_F(MissionHold, AmbiguousHoldsAndBlocksNavArmAndWheels)
{
  make({});
  const auto r = start();
  ASSERT_TRUE(r);
  ASSERT_TRUE(r->success) << r->message;
  const auto until = std::chrono::steady_clock::now() + 15s;
  while (!held_ && std::chrono::steady_clock::now() < until) {
    spin_for(100ms);
  }
  ASSERT_TRUE(held_) << "COMPLETE(hold) 가 안 됨. 마지막 상태: " << last_status_.state << " / " << last_status_.message;
  EXPECT_EQ(vlm_calls_, 1);
  // 3계층 상태: 시작 바로 Search(DETECT_ITEMS → … → SELECT_TARGET). 수거함 위치 준비는 시작 처리 안 (Task 아님)
  EXPECT_TRUE(seen_.count("Search/DETECT_ITEMS")) << seen_.size();
  EXPECT_TRUE(seen_.count("Search/SELECT_TARGET"));
  for (const auto & t : seen_) {  // 보류 전에 이동·팔 Task 로 가지 않았다
    EXPECT_TRUE(t.rfind("Search/", 0) == 0) << t;
  }
  spin_for(2000ms);  // 보류 뒤에도 계속 관측·odom 이 들어온다
  EXPECT_EQ(last_status_.state, "COMPLETE");
  EXPECT_EQ(last_status_.task, "");
  EXPECT_EQ(last_status_.action, "");
  EXPECT_EQ(last_status_.drive_target, "");
  EXPECT_EQ(last_status_.run_outcome, "hold");
  EXPECT_FALSE(last_status_.run_active);
  EXPECT_NE(last_status_.message.find("ambiguous"), std::string::npos) << last_status_.message;
  EXPECT_EQ(nav_goals_, 0);
  EXPECT_EQ(arm_goals_, 0);
  EXPECT_EQ(cmd_after_hold_, 0);
  EXPECT_EQ(vlm_calls_, 1);  // 다시 묻지 않는다 (새 지시를 기다림)
  // VLM 대상 선택 기록 줄: perception_master 가 만든 vlm_select 줄을 mission 회차 기록에 그대로 (tools/metrics 가 읽음)
  const std::string log = run_log();
  EXPECT_NE(log.find("\"type\":\"vlm_select\""), std::string::npos) << log;
  EXPECT_NE(log.find("\"vlm_verdict\":\"ambiguous\""), std::string::npos) << log;
}

// VLM 응답을 기다리는 중 /mission/stop → mission 은 IDLE, perception 의 SearchObject goal 은 취소된다
TEST_F(MissionHold, StopCancelsPerceptionGoal)
{
  make({}, false);
  const auto r = start();
  ASSERT_TRUE(r);
  ASSERT_TRUE(r->success) << r->message;
  auto until = std::chrono::steady_clock::now() + 10s;
  while (vlm_calls_ == 0 && std::chrono::steady_clock::now() < until) {
    spin_for(100ms);
  }
  ASSERT_EQ(vlm_calls_, 1) << "VLM 대상 선택 요청이 안 감: " << last_status_.message;
  EXPECT_EQ(last_status_.action, "SELECT_TARGET");
  auto stop = fake_->create_client<std_srvs::srv::Trigger>("/mission/stop");
  auto fut = stop->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
  until = std::chrono::steady_clock::now() + 5s;
  while (!search_canceled_ && std::chrono::steady_clock::now() < until) {
    spin_for(50ms);
  }
  EXPECT_TRUE(search_canceled_) << "SearchObject goal 이 취소되지 않음";
  spin_for(500ms);
  EXPECT_EQ(last_status_.state, "IDLE");
  EXPECT_EQ(nav_goals_, 0);
  EXPECT_EQ(arm_goals_, 0);
}

TEST_F(MissionHold, EvalWithArenaDisabledRefused)
{
  make({rclcpp::Parameter("run_kind", std::string("eval"))});
  const auto r = start();
  ASSERT_TRUE(r);
  EXPECT_FALSE(r->success);
  EXPECT_NE(r->message.find("arena.enabled"), std::string::npos) << r->message;
  EXPECT_EQ(vlm_calls_, 0);
  EXPECT_EQ(nav_goals_, 0);
  EXPECT_EQ(arm_goals_, 0);
}

// center_view_once: presearch 에서 대상이 보였어도 고르기 전에 중앙 관측 자리로 (Drive BIN) 먼저 간다 (12-10 사용자 흐름).
// 가짜 Nav2 는 거부 → "중앙 관측 자리로 못 감" → 본 것으로 고름. 중앙 이동을 시도했는지만 본다
TEST_F(MissionHold, CenterViewOnceDrivesToCenterBeforeSelecting)
{
  make({rclcpp::Parameter("center_view_once", true),
        rclcpp::Parameter("center_view_pose", std::vector<double>{1.0, 0.0, 0.0})}, true, false);
  const auto r = start();
  ASSERT_TRUE(r);
  ASSERT_TRUE(r->success) << r->message;
  const auto until = std::chrono::steady_clock::now() + 20s;
  auto tried = [&] {
      return std::any_of(messages_.begin(), messages_.end(),
               [](const std::string & m) {return m.find("중앙 관측 자리로") != std::string::npos;});
    };
  while (!tried() && std::chrono::steady_clock::now() < until) {
    spin_for(100ms);
  }
  EXPECT_TRUE(tried()) << "중앙 관측 자리로 가지 않음. 마지막: " << last_status_.task << "/" << last_status_.action << " "
                       << last_status_.message;
  EXPECT_EQ(arm_goals_, 0);  // 고르기 (집기) 전에 중앙부터
}

// 끄면 (기본) 중앙으로 가지 않는다
TEST_F(MissionHold, CenterViewOffByDefault)
{
  make({}, true, false);
  const auto r = start();
  ASSERT_TRUE(r);
  ASSERT_TRUE(r->success) << r->message;
  spin_for(8000ms);
  for (const auto & m : messages_) {
    EXPECT_EQ(m.find("중앙 관측 자리로"), std::string::npos) << m;
  }
}

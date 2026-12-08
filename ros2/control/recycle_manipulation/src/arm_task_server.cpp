// ArmTask 액션 서버. 궤적은 모두 Safety Gate 의 액션(/safety/arm, /safety/gripper)으로만 보낸다.
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <future>
#include <memory>
#include <mutex>
#include <optional>
#include <thread>

#include "control_msgs/action/follow_joint_trajectory.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "recycle_interfaces/action/arm_task.hpp"
#include "recycle_interfaces/msg/safety_status.hpp"
#include "recycle_manipulation/arm_planner.hpp"
#include "recycle_manipulation/grasp_state.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"

namespace recycle_manipulation
{

using ArmTask = recycle_interfaces::action::ArmTask;
using FollowJT = control_msgs::action::FollowJointTrajectory;
using ServerHandle = rclcpp_action::ServerGoalHandle<ArmTask>;
using ClientHandle = rclcpp_action::ClientGoalHandle<FollowJT>;
using recycle_kinematics::kArmJoints;
using namespace std::chrono_literals;

class ArmTaskServer : public rclcpp::Node
{
public:
  ArmTaskServer()
  : Node("arm_task_server")
  {
    auto & c = config_;
    c.carry = declare_parameter("carry_pose", c.carry);
    c.pregrasp_offset = declare_parameter("pregrasp_offset", c.pregrasp_offset);
    c.lift_height = declare_parameter("lift_height", c.lift_height);
    c.max_speed = declare_parameter("max_speed", c.max_speed);
    c.carry_speed = declare_parameter("carry_speed", c.carry_speed);
    c.min_segment_time = declare_parameter("min_segment_time", c.min_segment_time);
    c.limit_margin = declare_parameter("limit_margin", c.limit_margin);
    c.floor_clearance = declare_parameter("floor_clearance", c.floor_clearance);
    c.tip_floor_clearance = declare_parameter("tip_floor_clearance", c.tip_floor_clearance);
    c.finger_floor_clearance = declare_parameter("finger_floor_clearance", c.finger_floor_clearance);
    c.finger_keepout_margin = declare_parameter("finger_keepout_margin", c.finger_keepout_margin);
    c.wrist_floor_clearance = declare_parameter("wrist_floor_clearance", c.wrist_floor_clearance);
    c.wrist_keepout_margin = declare_parameter("wrist_keepout_margin", c.wrist_keepout_margin);
    c.segment_step = declare_parameter("segment_step", c.segment_step);
    c.keepout_links = declare_parameter("keepout_links", c.keepout_links);
    c.keepout_margin = declare_parameter("keepout_margin", c.keepout_margin);
    // start_from_pregrasp (VLA 접근 뒤) 허용 오차. 값은 manipulation.yaml
    pregrasp_start_.tolerance = declare_parameter("pregrasp_start_tolerance", pregrasp_start_.tolerance);
    pregrasp_start_.max_axis_err = declare_parameter("pregrasp_start_max_axis_err_deg", 20.0) * M_PI / 180.0;
    pregrasp_start_.max_joint_step = declare_parameter("pregrasp_align_max_joint_step",
      pregrasp_start_.max_joint_step);
    base_frame_ = declare_parameter("base_frame", std::string("base_footprint"));
    open_position_ = declare_parameter("gripper.open_position", std::nan(""));
    close_position_ = declare_parameter("gripper.close_position", std::nan(""));
    gripper_time_ = declare_parameter("gripper.time", 1.5);
    empty_threshold_ = declare_parameter("gripper.empty_threshold", 0.004);
    // 빈손으로 끝까지 닫았을 때 실제로 멈추는 위치 (실측). 없으면 URDF 하한 — 실물은 하한까지 못 닫혀 빈손을 못 알아볼 수 있다
    empty_closed_position_ = declare_parameter("gripper.empty_closed_position", std::nan(""));
    width_tolerance_ = declare_parameter("gripper.width_tolerance", 0.008);  // 손가락 패드 두께 미실측 (todo #6)
    // 이 로봇 그리퍼가 값이 커질수록 닫히면 true (pa05, 2026-12-05). 위 값들(열기·닫기·빈손 위치)은 그대로
    // URDF 규약(상한 = 열림)으로 적고, 관절 값을 읽고 보낼 때만 뒤집는다 (mirror_gripper)
    gripper_reversed_ = declare_parameter("gripper.reversed", false);
    holding_ = HoldingTracker(static_cast<int>(declare_parameter("holding_debounce", 3)));
    joint_state_timeout_ = declare_parameter("holding_joint_state_timeout", 0.5);
    for (const auto & name : declare_parameter("place_poses", std::vector<std::string>{"drop"})) {
      place_[name] = declare_parameter("place." + name, std::vector<double>{0.0, 0.26, 0.20, 45.0});
    }

    group_ = create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    rclcpp::SubscriptionOptions opts;
    opts.callback_group = group_;
    joint_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::JointState::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        for (size_t i = 0; i < msg->name.size() && i < msg->position.size(); ++i) {
          joints_[msg->name[i]] = msg->position[i];
          if (msg->name[i] == "gripper_left_joint") {
            gripper_stamp_ = now();  // 받은 시각 (holding 판정의 오래됨 검사용)
            ++gripper_seq_;
            gripper_seen_ = true;
          }
        }
      }, opts);
    desc_sub_ = create_subscription<std_msgs::msg::String>(
      "/robot_description", rclcpp::QoS(1).transient_local().reliable(),
      [this](std_msgs::msg::String::ConstSharedPtr msg) {load_model(msg->data);}, opts);
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    arm_client_ = rclcpp_action::create_client<FollowJT>(this,
        declare_parameter("arm_action", std::string("/safety/arm/follow_joint_trajectory")), group_);
    gripper_client_ = rclcpp_action::create_client<FollowJT>(this,
        declare_parameter("gripper_action", std::string("/safety/gripper/follow_joint_trajectory")), group_);
    server_ = rclcpp_action::create_server<ArmTask>(
      this, "/arm_task",
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const ArmTask::Goal> goal) {
        if (busy_.exchange(true)) {
          RCLCPP_WARN(get_logger(), "이미 작업 중이라 %s 거부", goal->task.c_str());
          return rclcpp_action::GoalResponse::REJECT;
        }
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [this](std::shared_ptr<ServerHandle>) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (active_) {
          active_client_->async_cancel_goal(active_);
        }
        return rclcpp_action::CancelResponse::ACCEPT;
      },
      [this](std::shared_ptr<ServerHandle> handle) {
        std::thread([this, handle]() {execute(handle);}).detach();
      },
      rcl_action_server_get_default_options(), group_);

    // 운반 중 물체를 쥐고 있는지. 늦게 구독해도 마지막 값을 받게 transient_local
    holding_pub_ = create_publisher<std_msgs::msg::Bool>(
      "/manipulation/holding", rclcpp::QoS(1).reliable().transient_local());
    publish_holding();  // 시작 때 false
    holding_timer_ = create_wall_timer(100ms, [this]() {holding_tick();});

    // 수동 집기 (VLA 개발 중 실물 연습, 2026-12-05): PICK 이면 팔을 운반 자세로 올려 그리퍼를 열고, 사람이 물건을
    // 쥐여 준 뒤 /manipulation/handover_done (true = 쥐여 줌, false = 포기) 을 보내면 닫는다. 그 뒤 빈손 판정은 같다
    manual_grasp_ = declare_parameter("manual_grasp.enabled", false);
    handover_timeout_ = declare_parameter("manual_grasp.timeout_s", 300.0);
    handover_pub_ = create_publisher<std_msgs::msg::String>(
      "/manipulation/handover_request", rclcpp::QoS(1).reliable().transient_local());
    rclcpp::SubscriptionOptions sub_opts;
    sub_opts.callback_group = group_;
    handover_sub_ = create_subscription<std_msgs::msg::Bool>(
      "/manipulation/handover_done", rclcpp::QoS(5).reliable(),
      [this](const std_msgs::msg::Bool::SharedPtr m) {handover_answer_ = m->data ? 1 : 2;}, sub_opts);
    if (manual_grasp_) {
      RCLCPP_WARN(get_logger(), "수동 집기 켬: PICK 은 사람이 그리퍼에 쥐여 줌 (/manipulation/handover_done)");
    }
    // Gate 가 앞 팔 궤적(둘러보기 등 토픽 명령)을 아직 실행 중이면, 작업을 계획하기 전에 끝나기를 최대 이만큼 기다린다.
    // 12-08 20:02 실물: 9 s 짜리 둘러보기 궤적이 끝나는 순간 PICK 준비 자세가 "이전 arm 궤적 실행 중" 으로 거부돼 회차가 끝남
    gate_busy_wait_s_ = declare_parameter("gate_busy_wait_s", 15.0);
    gate_response_timeout_s_ = declare_parameter("gate_response_timeout_s", 15.0);
    gate_status_sub_ = create_subscription<recycle_interfaces::msg::SafetyStatus>(
      "/safety/status", 10, [this](recycle_interfaces::msg::SafetyStatus::ConstSharedPtr m) {
        gate_arm_busy_.store(m->arm_busy);
        gate_status_ns_.store(now().nanoseconds());
      }, sub_opts);
  }

  // Gate 가 최근(1.5 s 안) 상태에서 팔 궤적을 실행 중이라고 알렸는가
  bool gate_arm_busy() const
  {
    return gate_arm_busy_.load() && (now().nanoseconds() - gate_status_ns_.load()) * 1e-9 < 1.5;
  }

  // Gate 팔 채널이 빌 때까지 최대 gate_busy_wait_s. 비었으면 true. 끝난 뒤 joint_states 가 새 자세를 내도록 조금 더 기다림
  bool wait_gate_idle(const std::shared_ptr<ServerHandle> & handle)
  {
    if (!gate_arm_busy()) {
      return true;
    }
    feedback(handle, "Gate 가 앞 팔 궤적 실행 중 — 끝나기를 기다림");
    RCLCPP_WARN(get_logger(), "Gate 가 앞 팔 궤적 실행 중 — 끝날 때까지 최대 %.0f s 기다린 뒤 계획", gate_busy_wait_s_);
    const rclcpp::Time start = now();
    while (gate_arm_busy()) {
      if (handle->is_canceling() || (now() - start).seconds() > gate_busy_wait_s_) {
        return false;
      }
      std::this_thread::sleep_for(100ms);
    }
    std::this_thread::sleep_for(200ms);
    RCLCPP_INFO(get_logger(), "Gate 앞 팔 궤적 끝남 (%.1f s 기다림)", (now() - start).seconds());
    return true;
  }

private:
  void load_model(const std::string & xml)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    try {
      model_ = std::make_unique<recycle_kinematics::RobotModel>(
        recycle_kinematics::RobotModel::from_urdf_string(xml));
      planner_ = std::make_unique<ArmPlanner>(*model_, config_);
      const auto & g = model_->joint("gripper_left_joint");
      grip_lower_limit_ = *g.lower;
      grip_upper_limit_ = *g.upper;
      if (std::isnan(open_position_)) {open_position_ = *g.upper - 0.001;}
      if (std::isnan(close_position_)) {close_position_ = *g.lower + 0.001;}
      gripper_lower_ = std::isnan(empty_closed_position_) ? *g.lower : std::max(*g.lower, empty_closed_position_);
      recycle_kinematics::JointValues carry;
      for (size_t i = 0; i < kArmJoints.size(); ++i) {
        carry[kArmJoints[i]] = config_.carry[i];
      }
      for (const auto & [name, p] : place_) {  // 시작 때 놓기 자세가 가능한지 확인
        std::string why = "값은 [x, y, z, pitch_deg] 4개";
        if (p.size() != 4 || !planner_->best_ik({p[0], p[1], p[2]}, p[3] * M_PI / 180.0, carry, &why)) {
          RCLCPP_ERROR(get_logger(), "place.%s 자세 불가: %s", name.c_str(), why.c_str());
        }
      }
      RCLCPP_INFO(get_logger(), "팔 모델 준비. 그리퍼 열기 %.4f / 닫기 %.4f m%s", to_robot_grip(open_position_),
        to_robot_grip(close_position_), gripper_reversed_ ? " (gripper.reversed: 값이 커질수록 닫힘)" : "");
    } catch (const std::exception & e) {
      planner_.reset();
      RCLCPP_ERROR(get_logger(), "robot_description 처리 실패: %s", e.what());
    }
  }

  std::optional<recycle_kinematics::JointValues> current()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    recycle_kinematics::JointValues q;
    for (const auto & name : kArmJoints) {
      if (!joints_.count(name)) {
        return std::nullopt;
      }
      q[name] = joints_.at(name);
    }
    return q;
  }

  // 궤적 하나를 Gate 로 보내고 끝날 때까지 기다린다. 빈 문자열 = 성공
  // stages: (시작 시각 [s], 이름). 궤적 진행에 맞춰 feedback 으로 알린다
  std::string run(rclcpp_action::Client<FollowJT>::SharedPtr client, const FollowJT::Goal & goal,
    double duration, const std::shared_ptr<ServerHandle> & handle,
    const std::vector<std::pair<double, std::string>> & stages = {})
  {
    if (!client->wait_for_action_server(2s)) {
      return "Safety Gate 액션 서버 없음";
    }
    auto goal_future = client->async_send_goal(goal);
    // Gate 답(검사 결과)을 gate_response_timeout_s 까지 기다린다. 바쁜 Pi 에서 Gate 검사가 수 초 걸려 3 s 에 포기하면,
    // 여기서는 실패로 끝났는데 Gate 는 뒤늦게 궤적을 통과시켜 팔이 움직였다 (12-08 20:47 실물: 14.2 s 포기 → 16.6 s accept).
    // 시간 안에 답이 없으면 늦게 수락된 goal 을 바로 취소하도록 콜백을 남긴다
    if (goal_future.wait_for(std::chrono::duration<double>(gate_response_timeout_s_)) != std::future_status::ready) {
      std::thread([client, goal_future]() {
          if (goal_future.wait_for(60s) == std::future_status::ready && goal_future.get()) {
            client->async_cancel_goal(goal_future.get());
          }
        }).detach();
      return "Safety Gate 가 답하지 않음 (" + std::to_string(static_cast<int>(gate_response_timeout_s_)) + " s, 늦게 수락되면 취소)";
    }
    if (!goal_future.get()) {
      return "Safety Gate 가 궤적을 거부 (/safety/events 확인)";
    }
    auto gh = goal_future.get();
    {
      std::lock_guard<std::mutex> lock(mutex_);
      active_ = gh;
      active_client_ = client;
    }
    auto result_future = client->async_get_result(gh);
    // 궤적 시간은 컨트롤러가 ROS 시계로 잰다 → 기다리는 시간도 ROS 시계 (시뮬레이션은 실시간보다 느릴 수 있음)
    const rclcpp::Time started = now();
    size_t next_stage = 0;
    while (result_future.wait_for(50ms) != std::future_status::ready) {
      const double elapsed = (now() - started).seconds();
      while (next_stage < stages.size() && elapsed >= stages[next_stage].first) {
        feedback(handle, stages[next_stage++].second);
      }
      if (handle->is_canceling()) {
        client->async_cancel_goal(gh);
      }
      if (elapsed > duration + 5.0) {
        client->async_cancel_goal(gh);
        return "궤적 시간 초과";
      }
    }
    {
      std::lock_guard<std::mutex> lock(mutex_);
      active_.reset();
    }
    const auto r = result_future.get();
    if (r.code != rclcpp_action::ResultCode::SUCCEEDED) {
      return "궤적 실패: " + (r.result ? r.result->error_string : std::string("결과 없음"));
    }
    return {};
  }

  std::string move(const std::vector<Waypoint> & wps, const std::shared_ptr<ServerHandle> & handle)
  {
    FollowJT::Goal goal;
    goal.trajectory.joint_names.assign(kArmJoints.begin(), kArmJoints.end());
    double t = 0.0;
    std::vector<std::pair<double, std::string>> stages;
    for (const auto & wp : wps) {
      stages.emplace_back(t, wp.label);  // 이 점을 향해 움직이기 시작하는 시각
      t += wp.duration;
      trajectory_msgs::msg::JointTrajectoryPoint p;
      for (const auto & name : kArmJoints) {
        p.positions.push_back(wp.joints.at(name));
      }
      p.time_from_start = rclcpp::Duration::from_seconds(t);
      goal.trajectory.points.push_back(p);
    }
    return run(arm_client_, goal, t, handle, stages);
  }

  std::string gripper(double position, const std::shared_ptr<ServerHandle> & handle)
  {
    if (recycle_manipulation::gripper_still_open(position, open_position_, close_position_)) {
      set_holding(false, 0.0, 0.0, "그리퍼 열기");  // PICK 시작·PLACE 놓기 모두 여기로 연다
    }
    FollowJT::Goal goal;
    goal.trajectory.joint_names = {"gripper_left_joint"};
    trajectory_msgs::msg::JointTrajectoryPoint p;
    p.positions = {to_robot_grip(position)};  // position 은 URDF 규약 → 이 로봇 값
    p.time_from_start = rclcpp::Duration::from_seconds(gripper_time_);
    goal.trajectory.points.push_back(p);
    return run(gripper_client_, goal, gripper_time_, handle);
  }

  void feedback(const std::shared_ptr<ServerHandle> & handle, const std::string & stage)
  {
    auto fb = std::make_shared<ArmTask::Feedback>();
    fb->stage = stage;
    handle->publish_feedback(fb);
  }

  void execute(const std::shared_ptr<ServerHandle> handle)
  {
    auto result = std::make_shared<ArmTask::Result>();
    auto done = [&](bool ok, const std::string & msg) {
        result->success = ok;
        result->message = msg;
        {
          std::lock_guard<std::mutex> lock(mutex_);
          result->gripper_position = joints_.count("gripper_left_joint") ? joints_.at("gripper_left_joint") : NAN;
        }
        if (handle->get_goal()->task == ArmTask::Goal::PICK) {
          // 집기 성공(닫은 뒤·들어 올린 뒤 검사 통과) → 쥠, 실패 → 안 쥠. 결과보다 먼저 알린다
          if (ok) {
            // 수동 집기는 쥐여 준 방향이 매번 달라 폭을 모름 → 0 (끝까지 닫혔을 때만 빈손)
            set_holding(true, manual_grasp_ ? 0.0 : handle->get_goal()->object_width_m,
              handle->get_goal()->grasp_depth_m, "집음");
          } else {
            set_holding(false, 0.0, 0.0, "집기 실패");
          }
        }
        if (handle->is_canceling()) {
          handle->canceled(result);
        } else if (ok) {
          handle->succeed(result);
        } else {
          handle->abort(result);
        }
        if (ok) {
          RCLCPP_INFO(get_logger(), "%s 성공: %s", handle->get_goal()->task.c_str(), msg.c_str());
        } else {
          RCLCPP_WARN(get_logger(), "%s 실패: %s", handle->get_goal()->task.c_str(), msg.c_str());
        }
        busy_ = false;
      };
    const auto goal = handle->get_goal();
    if (!planner_) {
      return done(false, "robot_description 미수신");
    }
    // Gate 가 앞 팔 궤적(둘러보기 등 토픽 명령)을 아직 실행 중이면 끝날 때까지 기다린 뒤 지금 자세에서 계획한다.
    // 같은 궤적을 다시 보내면 앞 궤적이 끝난 자세와 맞지 않아 (구간 속도 초과 등) 다시 거부된다
    if (!wait_gate_idle(handle)) {
      return done(false, handle->is_canceling() ? "취소됨 (Gate 앞 궤적 기다리는 중)" :
               "Gate 가 앞 팔 궤적을 끝내지 않음 (gate_busy_wait_s 초과)");
    }
    auto q = current();
    if (!q) {
      return done(false, "joint_states 없음");
    }

    std::string err;
    if (goal->task == ArmTask::Goal::HOME || goal->task == ArmTask::Goal::CARRY) {
      if (goal->task == ArmTask::Goal::HOME && gripper_still_open()) {
        set_holding(false, 0.0, 0.0, "HOME, 그리퍼 열림");
      }
      err = move(planner_->plan_carry(*q, goal->task == ArmTask::Goal::HOME ?
        std::optional<double>(0.0) : std::nullopt), handle);
      return done(err.empty(), err.empty() ? "운반 자세" : err);
    }

    Eigen::Vector3d target;
    double pitch = goal->approach_pitch_rad;
    // PLACE 도 place_pose 를 비우고 target(frame 있음)을 주면 그 점에 놓는다 (approach_pitch_rad 사용).
    // mission 이 라이다로 잰 수거함 안쪽 점을 겨냥할 때 쓴다 (2026-12-05). 둘 다 비면 예전처럼 "drop"
    const bool place_at_target = goal->task == ArmTask::Goal::PLACE && goal->place_pose.empty() &&
      !goal->target.header.frame_id.empty();
    if (goal->task == ArmTask::Goal::PICK || place_at_target) {
      geometry_msgs::msg::PointStamped in = goal->target, out;
      in.header.stamp = rclcpp::Time(0, 0, get_clock()->get_clock_type());  // 최신 TF
      try {
        out = tf_buffer_->transform(in, base_frame_, tf2::durationFromSec(0.5));
      } catch (const tf2::TransformException & e) {
        return done(false, std::string("TF 변환 실패: ") + e.what());
      }
      target << out.point.x, out.point.y, out.point.z;
    } else if (goal->task == ArmTask::Goal::PLACE) {
      auto it = place_.find(goal->place_pose.empty() ? "drop" : goal->place_pose);
      if (it == place_.end() || it->second.size() != 4) {
        return done(false, "정의되지 않은 place_pose: " + goal->place_pose);
      }
      target << it->second[0], it->second[1], it->second[2];
      pitch = it->second[3] * M_PI / 180.0;
    } else {
      return done(false, "알 수 없는 task: " + goal->task);
    }

    if (goal->task == ArmTask::Goal::PICK && manual_grasp_) {
      return done_manual(handle, *q, done);
    }
    if (goal->task == ArmTask::Goal::PICK) {
      // 물체를 손가락 안쪽 깊이 넣는다 (mission VLA 접근 목표도 같은 함수로 계산)
      target = planner_->grasp_point(target, pitch, goal->grasp_depth_m);
    }
    if (goal->task != ArmTask::Goal::PICK && goal->start_from_pregrasp) {
      return done(false, "start_from_pregrasp 는 pick 에만");
    }
    const Plan plan = goal->task != ArmTask::Goal::PICK ? planner_->plan_place(*q, target, pitch) :
      goal->start_from_pregrasp ?
      planner_->plan_pick_from_pregrasp(*q, target, pitch, pregrasp_start_) :
      planner_->plan_pick(*q, target, pitch);
    if (!plan.ok()) {
      return done(false, plan.error);
    }
    if (goal->task == ArmTask::Goal::PICK) {
      feedback(handle, "open");
      if (!(err = gripper(open_position_, handle)).empty()) {return done(false, "그리퍼 열기: " + err);}
      if (!(err = move(plan.approach, handle)).empty()) {return done(false, err);}
      feedback(handle, "close");
      if (!(err = gripper(close_position_, handle)).empty()) {
        // 물체에 막혀 목표까지 못 닫으면 컨트롤러가 abort 할 수 있다 → 위치로 판단
        RCLCPP_INFO(get_logger(), "그리퍼 닫기 결과: %s (위치로 판정)", err.c_str());
      }
      std::this_thread::sleep_for(300ms);
      if (gripper_still_open()) {
        // 닫기 명령이 Gate·컨트롤러에서 거부되면 열린 채로 남는다. 폭 판정만으로는 "쥠" 으로 보이므로 따로 막는다
        move(plan.retreat, handle);
        return done(false, "그리퍼가 닫히지 않음" + (err.empty() ? std::string() : " (" + err + ")"));
      }
      if (empty_hand(goal->object_width_m, goal->grasp_depth_m, "닫은 뒤")) {
        move(plan.retreat, handle);
        return done(false, "빈손 (그리퍼가 끝까지 닫힘)");
      }
      if (!(err = move(plan.retreat, handle)).empty()) {return done(false, err);}
      // 들어 올리는 동안 미끄러져 빠지는 경우가 있다 (Isaac: 운반 중 떨어뜨림을 성공으로 보고)
      std::this_thread::sleep_for(300ms);
      return empty_hand(goal->object_width_m, goal->grasp_depth_m, "들어 올린 뒤") ?
             done(false, "들어 올린 뒤 빈손 (물체가 빠짐)") : done(true, "집음");
    }
    // PLACE: 운반 중 떨어뜨렸으면 놓을 것이 없다 (물체 폭을 줄 때만 검사)
    // 수동 집기로 받은 물건은 방향을 몰라 폭으로 판정하지 않는다
    if (!manual_grasp_ && goal->object_width_m > 0.0 && empty_hand(goal->object_width_m, goal->grasp_depth_m, "놓기 전")) {
      set_holding(false, 0.0, 0.0, "놓기 전 빈손");
      return done(false, "운반 중 떨어뜨림 (놓기 전 빈손)");
    }
    if (!(err = move(plan.approach, handle)).empty()) {return done(false, err);}
    feedback(handle, "release");
    if (!(err = gripper(open_position_, handle)).empty()) {return done(false, "그리퍼 열기: " + err);}
    if (!(err = move(plan.retreat, handle)).empty()) {return done(false, err);}
    done(true, "놓음");
  }

  // 수동 집기: 운반 자세 → 그리퍼 열기 → 사람 확인 기다림 → 닫기 → 빈손 판정
  template<typename Done>
  void done_manual(const std::shared_ptr<ServerHandle> & handle, const recycle_kinematics::JointValues & q, Done & done)
  {
    const auto goal = handle->get_goal();
    std::string err = move(planner_->plan_carry(q, std::nullopt), handle);
    if (!err.empty()) {return done(false, "받는 자세: " + err);}
    feedback(handle, "open");
    if (!(err = gripper(open_position_, handle)).empty()) {return done(false, "그리퍼 열기: " + err);}
    handover_answer_ = 0;
    std_msgs::msg::String req;
    req.data = "waiting";
    handover_pub_->publish(req);
    RCLCPP_WARN(get_logger(), "수동 집기: 그리퍼에 물건을 쥐여 주고 확인을 보내세요 (%.0f s)", handover_timeout_);
    const auto t0 = std::chrono::steady_clock::now();
    auto finish_request = [this]() {
        std_msgs::msg::String r;
        r.data = "idle";
        handover_pub_->publish(r);
      };
    while (handover_answer_ == 0) {
      if (handle->is_canceling() || !rclcpp::ok()) {
        finish_request();
        return done(false, "수동 집기 취소");
      }
      if (std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() > handover_timeout_) {
        finish_request();
        return done(false, "수동 집기 시간 초과 (쥐여 준다는 확인 없음)");
      }
      std::this_thread::sleep_for(100ms);
    }
    finish_request();
    if (handover_answer_ == 2) {
      return done(false, "수동 집기 포기 (사람이 거부)");
    }
    feedback(handle, "close");
    if (!(err = gripper(close_position_, handle)).empty()) {
      RCLCPP_INFO(get_logger(), "그리퍼 닫기 결과: %s (위치로 판정)", err.c_str());
    }
    std::this_thread::sleep_for(300ms);
    if (gripper_still_open()) {
      return done(false, "그리퍼가 닫히지 않음" + (err.empty() ? std::string() : " (" + err + ")"));
    }
    if (empty_hand(0.0, goal->grasp_depth_m, "받은 뒤")) {  // 쥐여 준 방향을 몰라 폭 대신 끝까지 닫혔나로
      feedback(handle, "open");
      gripper(open_position_, handle);
      return done(false, "빈손 (그리퍼가 끝까지 닫힘)");
    }
    feedback(handle, "lift");
    done(true, "받음 (수동 집기)");
  }

  // 닫으라고 했는데 아직 거의 열린 위치인가 (열기·닫기 거리의 10 % 안)
  bool gripper_still_open()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!joints_.count("gripper_left_joint")) {
      return false;  // 관절 값이 없으면 empty_hand 가 빈손으로 판정한다
    }
    return recycle_manipulation::gripper_still_open(to_urdf_grip(joints_.at("gripper_left_joint")), open_position_,
             close_position_);
  }

  // 그리퍼 관절 값: 이 로봇 값 ↔ URDF 규약 (gripper.reversed 일 때만 뒤집음. 모델을 받기 전에는 그대로)
  double to_urdf_grip(double robot_value) const
  {
    if (std::isnan(grip_lower_limit_)) {
      return robot_value;
    }
    return recycle_manipulation::mirror_gripper(robot_value, grip_lower_limit_, grip_upper_limit_, gripper_reversed_);
  }
  double to_robot_grip(double urdf_value) const {return to_urdf_grip(urdf_value);}  // 뒤집기는 같은 계산

  EmptyHandParams empty_params() const {return {gripper_lower_, empty_threshold_, width_tolerance_};}

  // 그리퍼가 비었나. 물체 폭을 알면 손가락 안쪽 간격이 폭보다 많이 작을 때, 모르면 끝까지 닫혔을 때
  bool empty_hand(double width, double depth, const char * when)
  {
    EmptyHandResult r;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      const double grip =
        joints_.count("gripper_left_joint") ? to_urdf_grip(joints_.at("gripper_left_joint")) : gripper_lower_;
      r = check_empty_hand(grip, width, depth, model_.get(), empty_params());
    }
    if (r.by_width) {
      RCLCPP_INFO(get_logger(), "%s 손가락 안쪽 간격 %.1f mm (물체 %.1f mm, 깊이 %.0f mm)", when, r.inner_gap * 1000,
        width * 1000, depth * 1000);
    }
    return r.empty;
  }

  // holding 상태를 바꾸고 바로 알린다 (true 면 쥔 물체의 폭·깊이를 기억)
  void set_holding(bool on, double width, double depth, const char * why)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const bool was = holding_.holding();
    if (on) {
      holding_.grasped(width, depth);
    } else {
      holding_.released();
    }
    if (was != on) {
      RCLCPP_INFO(get_logger(), "holding %s (%s)", on ? "true" : "false", why);
    }
    publish_holding_locked();
  }

  void publish_holding()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    publish_holding_locked();
  }

  // mutex_ 를 잡은 채로 부른다 (값 읽기와 발행 순서가 뒤바뀌지 않게)
  void publish_holding_locked()
  {
    std_msgs::msg::Bool msg;
    msg.data = holding_.holding();
    holding_pub_->publish(msg);
  }

  // 10 Hz: 쥐고 있는 동안 최신 그리퍼 값으로 빈손을 판정한다. 연속 holding_debounce 번이면 false
  void holding_tick()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (holding_.holding()) {
      const auto it = joints_.find("gripper_left_joint");
      const double age = gripper_seen_ ? (now() - gripper_stamp_).seconds() : INFINITY;
      if (it == joints_.end() || age > joint_state_timeout_) {
        // 그리퍼 값이 오래됐으면 그것만으로 false 로 바꾸지 않는다 (마지막 값 유지)
        RCLCPP_WARN_THROTTLE(get_logger(), steady_clock_, 2000,
          "joint_states 그리퍼 값이 오래됨 (%.2f s) → holding 판정 보류", age);
      } else {
        const double grip = to_urdf_grip(it->second);
        if (gripper_seq_ == holding_used_seq_) {
          return publish_holding_locked();
        }
        holding_used_seq_ = gripper_seq_;
        // 운반 중에는 "끝까지 닫힘" 기준만 (폭 기준은 쥔 물체가 조금 눌려도 빈손으로 나와, 쥔 채 떨어뜨림으로 오판할 수 있다.
        // 떨어지면 손가락이 끝까지 닫힌다 — Isaac 캔 낙하 직후 그리퍼 -0.009)
        const bool empty = check_empty_hand(grip, 0.0, 0.0, nullptr, empty_params()).empty;
        if (holding_.update(empty)) {
          RCLCPP_WARN(get_logger(), "운반 중 빈손 감지 (그리퍼 %.4f)", it->second);  // 로그는 joint_states 와 같은 값
        }
      }
    }
    publish_holding_locked();
  }

  PlannerConfig config_;
  std::string base_frame_;
  double open_position_, close_position_, gripper_time_, empty_threshold_, empty_closed_position_, gripper_lower_ = -0.01;
  double width_tolerance_ = 0.008;
  bool gripper_reversed_ = false;  // gripper.reversed
  bool manual_grasp_ = false;      // manual_grasp.enabled
  double handover_timeout_ = 300.0;
  std::atomic<int> handover_answer_{0};  // 0 = 기다림, 1 = 쥐여 줌, 2 = 포기
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr handover_pub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr handover_sub_;
  double grip_lower_limit_ = NAN, grip_upper_limit_ = NAN;  // URDF gripper_left_joint 한계 (모델을 받으면 채움)
  double joint_state_timeout_ = 0.5;
  PregraspStart pregrasp_start_;  // start_from_pregrasp 허용 범위 (manipulation.yaml)
  HoldingTracker holding_;  // mutex_ 로 보호
  rclcpp::Time gripper_stamp_;  // 마지막으로 gripper_left_joint 를 받은 시각 (노드 시계)
  bool gripper_seen_ = false;
  uint64_t gripper_seq_ = 0;       // 받은 그리퍼 샘플 수
  uint64_t holding_used_seq_ = 0;  // holding 판정에 마지막으로 쓴 샘플 (같은 샘플을 debounce 에 여러 번 세지 않음)
  rclcpp::Clock steady_clock_{RCL_STEADY_TIME};  // 로그 throttle 용 (시뮬레이션 시계가 멈춰도 동작)
  std::map<std::string, std::vector<double>> place_;
  std::mutex mutex_;
  std::atomic<bool> busy_{false};
  recycle_kinematics::JointValues joints_;
  std::unique_ptr<recycle_kinematics::RobotModel> model_;
  std::unique_ptr<ArmPlanner> planner_;
  ClientHandle::SharedPtr active_;
  rclcpp_action::Client<FollowJT>::SharedPtr active_client_;
  rclcpp::CallbackGroup::SharedPtr group_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr desc_sub_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp_action::Client<FollowJT>::SharedPtr arm_client_, gripper_client_;
  rclcpp_action::Server<ArmTask>::SharedPtr server_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr holding_pub_;
  rclcpp::TimerBase::SharedPtr holding_timer_;
  rclcpp::Subscription<recycle_interfaces::msg::SafetyStatus>::SharedPtr gate_status_sub_;
  std::atomic<bool> gate_arm_busy_{false};
  std::atomic<int64_t> gate_status_ns_{0};
  double gate_busy_wait_s_ = 15.0;
  double gate_response_timeout_s_ = 15.0;
};

}  // namespace recycle_manipulation

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<recycle_manipulation::ArmTaskServer>();
  rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 4);
  exec.add_node(node);
  exec.spin();
  rclcpp::shutdown();
  return 0;
}

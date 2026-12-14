#include "recycle_solo/arm_client.hpp"

#include <algorithm>
#include <unistd.h>
#include <chrono>
#include <cmath>
#include <limits>

namespace recycle_solo
{

namespace
{
const std::vector<std::string> kArmJointNames = {"joint1", "joint2", "joint3", "joint4"};
const std::string kGripperJointName = "gripper_left_joint";

// URDF 관절 한계 (팀 open_manipulator_x.urdf.xacro, joint4 하한은 손목 D435 때문에 -1.30)
constexpr double kPi = 3.14159265358979;
const ArmJoints kArmLower = {-0.9 * kPi, -2.15, -0.3 * kPi, -1.30};
const ArmJoints kArmUpper = {0.9 * kPi, kPi / 2.0, 1.65, 0.65 * kPi};
constexpr double kArmMargin = 0.06;  // 게이트 여유 0.05 rad 보다 조금 더
// 그리퍼 (m). pa05 는 값이 클수록 닫힘
constexpr double kGripperLower = -0.015;
constexpr double kGripperUpper = 0.020;

// 궤적 한 점에 거는 최소 시간 (s). 게이트 하한(팔 0.5 s·그리퍼 0.3 s)보다 넉넉하게
constexpr double kArmMinTime = 1.0;
constexpr double kGripperMinTime = 0.5;
}  // namespace

ArmJoints clampArm(const ArmJoints & joints)
{
  ArmJoints out{};
  for (size_t i = 0; i < joints.size(); ++i) {
    out[i] = std::clamp(joints[i], kArmLower[i] + kArmMargin, kArmUpper[i] - kArmMargin);
  }
  return out;
}

double clampGripper(double position)
{
  return std::clamp(position, kGripperLower, kGripperUpper);
}

ArmClient::ArmClient(rclcpp::Node & node)
: logger_(node.get_logger())
{
  arm_action_name_ = node.declare_parameter<std::string>(
    "arm_action", "/safety/arm/follow_joint_trajectory");
  gripper_action_name_ = node.declare_parameter<std::string>(
    "gripper_action", "/safety/gripper/follow_joint_trajectory");
  arm_speed_ = node.declare_parameter<double>("arm_speed", 1.1);           // 12-14 사용자: 최대로 (Gate 구간 평균 상한 1.2 rad/s 에 여유 0.1)
  gripper_speed_ = node.declare_parameter<double>("gripper_speed", 0.015);  // 게이트 상한 0.03 의 절반

  arm_action_ = rclcpp_action::create_client<FollowJointTrajectory>(&node, arm_action_name_);
  gripper_action_ = rclcpp_action::create_client<FollowJointTrajectory>(&node, gripper_action_name_);
  // /joint_states 는 Pi 가 best_effort(SensorData)로 보낸다
  joint_sub_ = node.create_subscription<sensor_msgs::msg::JointState>(
    "/joint_states", rclcpp::SensorDataQoS(),
    [this](const sensor_msgs::msg::JointState & msg) {onJointState(msg);});
}

void ArmClient::onJointState(const sensor_msgs::msg::JointState & msg)
{
  // 이름으로 찾는다 (순서는 보장되지 않음)
  auto positionOf = [&msg](const std::string & name) -> std::optional<double> {
      for (size_t i = 0; i < msg.name.size() && i < msg.position.size(); ++i) {
        if (msg.name[i] == name) {
          return msg.position[i];
        }
      }
      return std::nullopt;
    };

  ArmJoints arm{};
  bool arm_complete = true;
  for (size_t i = 0; i < kArmJointNames.size(); ++i) {
    const auto value = positionOf(kArmJointNames[i]);
    if (!value) {
      arm_complete = false;
      break;
    }
    arm[i] = *value;
  }
  const auto gripper = positionOf(kGripperJointName);

  std::lock_guard<std::mutex> lock(mutex_);
  joint_state_time_ = std::chrono::steady_clock::now();
  if (arm_complete) {
    arm_ = arm;
  }
  if (gripper) {
    gripper_ = gripper;
  }
}

double ArmClient::jointStateAge() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!joint_state_time_) {
    return std::numeric_limits<double>::infinity();
  }
  return std::chrono::duration<double>(std::chrono::steady_clock::now() - *joint_state_time_).count();
}

std::optional<ArmJoints> ArmClient::armPosition() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return arm_;
}

std::optional<double> ArmClient::gripperPosition() const
{
  std::optional<double> raw;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    raw = gripper_;
  }
  if (raw && mirrored()) {
    raw = kGripperLower + kGripperUpper - *raw;
  }
  return raw;
}

// 12-12 pa3: 미션의 열기 -0.014(pa05 값)가 pa3 에서는 닫기라 수거함에서 병을 못 놓았다 (Gate 가 -0.013 으로 자름).
// Pi 의 arm_task_server 가 쓰는 gripper.reversed (robot.launch gripper_reversed) 를 한 번 읽어 맞춘다
bool ArmClient::mirrored() const
{
  if (mirror_) {
    return *mirror_;
  }
  bool reversed = true;  // 못 읽으면 예전처럼 (solo 규약 그대로 보냄)
  try {
    auto probe = rclcpp::Node::make_shared("solo_gripper_probe_" + std::to_string(getpid()));
    rclcpp::SyncParametersClient params(probe, "/arm_task_server");
    if (params.wait_for_service(std::chrono::seconds(3))) {
      reversed = params.get_parameter<bool>("gripper.reversed", true);
      RCLCPP_INFO(logger_, "그리퍼 방향: gripper.reversed=%s%s", reversed ? "true" : "false",
        reversed ? "" : " → 열기·닫기 값을 뒤집어 보냄");
    } else {
      RCLCPP_WARN(logger_, "arm_task_server 의 gripper.reversed 를 못 읽음 — 그리퍼 값을 그대로 보냄");
    }
  } catch (const std::exception & e) {
    RCLCPP_WARN(logger_, "gripper.reversed 읽기 실패 (%s) — 그리퍼 값을 그대로 보냄", e.what());
  }
  mirror_ = !reversed;
  return *mirror_;
}

bool ArmClient::moveArm(const ArmJoints & target)
{
  const auto now = armPosition();
  if (!now) {
    RCLCPP_ERROR(logger_, "팔 관절 값(/joint_states)을 아직 못 받음");
    return false;
  }
  const ArmJoints goal = clampArm(target);
  return send(
    *arm_action_, arm_action_name_, kArmJointNames,
    std::vector<double>(now->begin(), now->end()),
    std::vector<double>(goal.begin(), goal.end()),
    arm_speed_, kArmMinTime);
}

bool ArmClient::moveGripper(double target)
{
  std::optional<double> now;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    now = gripper_;
  }
  if (!now) {
    RCLCPP_ERROR(logger_, "그리퍼 값(/joint_states)을 아직 못 받음");
    return false;
  }
  const double goal = mirrored() ? kGripperLower + kGripperUpper - target : target;
  return send(
    *gripper_action_, gripper_action_name_, {kGripperJointName}, {*now}, {clampGripper(goal)},
    gripper_speed_, kGripperMinTime);
}

bool ArmClient::send(
  ActionClient & client, const std::string & action_name, const std::vector<std::string> & names,
  const std::vector<double> & from, const std::vector<double> & to,
  double speed, double min_time)
{
  using namespace std::chrono_literals;
  if (!client.wait_for_action_server(2s)) {
    RCLCPP_ERROR(logger_, "액션 서버 없음: %s (Pi 드라이버가 켜져 있는지 확인)", action_name.c_str());
    return false;
  }

  // 걸리는 시간: 가장 많이 움직이는 관절 기준
  double max_distance = 0.0;
  for (size_t i = 0; i < from.size(); ++i) {
    max_distance = std::max(max_distance, std::abs(to[i] - from[i]));
  }
  const double duration = std::max(min_time, max_distance / speed);

  FollowJointTrajectory::Goal goal;
  goal.trajectory.joint_names = names;
  trajectory_msgs::msg::JointTrajectoryPoint point;
  point.positions = to;
  point.time_from_start = rclcpp::Duration::from_seconds(duration);
  goal.trajectory.points.push_back(point);

  // 목표 접수 → 결과까지 기다린다 (노드는 다른 스레드에서 spin 중)
  auto goal_future = client.async_send_goal(goal);
  // 접수 응답은 Wi-Fi 가 느리면 3 초를 넘기기도 했다 (12-07 실물: 3 초 기다림에서 '거부' 로 잘못 보고) → 10 초
  if (goal_future.wait_for(10s) != std::future_status::ready) {
    RCLCPP_ERROR(logger_, "목표 접수 응답이 10 초 안에 안 옴 (Wi-Fi 확인): %s", action_name.c_str());
    return false;
  }
  if (!goal_future.get()) {
    RCLCPP_ERROR(logger_, "목표 거부됨 (게이트 로그 /safety/events 확인): %s", action_name.c_str());
    return false;
  }
  auto result_future = client.async_get_result(goal_future.get());
  const auto timeout = std::chrono::duration<double>(duration + 5.0);
  if (result_future.wait_for(timeout) != std::future_status::ready) {
    RCLCPP_ERROR(logger_, "시간 안에 안 끝남: %s", action_name.c_str());
    return false;
  }
  const auto result = result_future.get();
  if (result.code != rclcpp_action::ResultCode::SUCCEEDED) {
    RCLCPP_WARN(
      logger_, "움직임 실패 (코드 %d, %s)", static_cast<int>(result.code),
      result.result ? result.result->error_string.c_str() : "");
    return false;
  }
  return true;
}

}  // namespace recycle_solo

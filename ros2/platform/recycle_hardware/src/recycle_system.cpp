// Copyright 2022 ROBOTIS CO., LTD.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
//
// Author: Darby Lim

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/rclcpp.hpp"

#include "recycle_hardware/recycle_system.hpp"

namespace robotis
{
namespace recycle_hardware
{
auto logger = rclcpp::get_logger("recycle_bot");
// 끌 때 마지막 목표를 보낸 뒤 모터가 실제로 도착할 때까지 기다리는 최대 시간과 허용 오차 [rad].
// 기다리지 않고 바로 토크를 끄면 팔이 덜 돌아온 채로 힘이 빠진다 (12-02, 예전 Pi 드라이버)
constexpr std::chrono::milliseconds kSettleTimeout{1000};
constexpr double kSettleTolerance = 0.05;
// heartbeat 를 보낸 뒤 펌웨어가 연결 상태를 갱신할 때까지 기다리는 시간
constexpr std::chrono::milliseconds kWakeUpWait{100};

hardware_interface::CallbackReturn RecycleSystemHardware::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (
    hardware_interface::SystemInterface::on_init(params) !=
    hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

  id_ = stoi(info_.hardware_parameters["opencr_id"]);
  usb_port_ = info_.hardware_parameters["opencr_usb_port"];
  baud_rate_ = stoi(info_.hardware_parameters["opencr_baud_rate"]);
  heartbeat_ = 0;

  joints_acceleration_[0] = stoi(info_.hardware_parameters["dxl_joints_profile_acceleration"]);
  joints_acceleration_[1] = stoi(info_.hardware_parameters["dxl_joints_profile_acceleration"]);
  joints_acceleration_[2] = stoi(info_.hardware_parameters["dxl_joints_profile_acceleration"]);
  joints_acceleration_[3] = stoi(info_.hardware_parameters["dxl_joints_profile_acceleration"]);

  joints_velocity_[0] = stoi(info_.hardware_parameters["dxl_joints_profile_velocity"]);
  joints_velocity_[1] = stoi(info_.hardware_parameters["dxl_joints_profile_velocity"]);
  joints_velocity_[2] = stoi(info_.hardware_parameters["dxl_joints_profile_velocity"]);
  joints_velocity_[3] = stoi(info_.hardware_parameters["dxl_joints_profile_velocity"]);

  gripper_acceleration_ = stoi(info_.hardware_parameters["dxl_gripper_profile_acceleration"]);
  gripper_velocity_ = stoi(info_.hardware_parameters["dxl_gripper_profile_velocity"]);
  // 2026-12-03: gripper grip force (current-based position mode). Optional; default keeps the old constant.
  {
    const auto it = info_.hardware_parameters.find("dxl_gripper_goal_current");
    gripper_goal_current_ = it == info_.hardware_parameters.end() ?
      opencr::grippers::GOAL_CURRENT : static_cast<int16_t>(stoi(it->second));
  }

  // 기동 복귀 파라미터 (없으면 기본값). 한계는 URDF 에서 읽은 info_.limits (joints[2..5] = joint1..joint4)
  const auto param = [this](const std::string & name, const std::string & fallback) {
      const auto it = info_.hardware_parameters.find(name);
      return it == info_.hardware_parameters.end() ? fallback : it->second;
    };
  recover_enabled_ = param("startup_recover", "true") == "true";
  recover_params_.margin = stod(param("startup_recover_margin_rad", "0.10"));
  recover_params_.max_excursion = stod(param("startup_recover_max_excursion_rad", "0.5"));
  recover_profile_velocity_ = stoi(param("startup_recover_profile_velocity", "20"));
  recover_profile_acceleration_ = stoi(param("startup_recover_profile_acceleration", "5"));
  recover_tolerance_ = stod(param("startup_recover_tolerance_rad", "0.03"));
  recover_timeout_s_ = stod(param("startup_recover_timeout_s", "8.0"));
  // 기동 때 살짝 들기 (없으면 하지 않음)
  lift_enabled_ = param("startup_lift", "false") == "true";
  lift_bounds_.joint2_min = stod(param("startup_lift_joint2_min", "-1.74"));
  lift_bounds_.joint3_max = stod(param("startup_lift_joint3_max", "1.33"));
  for (std::size_t j = 0; j < 4; ++j) {
    const auto it = info_.limits.find(info_.joints[j + 2].name);
    if (it != info_.limits.end() && it->second.has_position_limits) {
      joint_bounds_[j] = {true, it->second.min_position, it->second.max_position};
    }
  }

  max_comm_failures_ = std::max(1, std::stoi(param("max_comm_failures", "25")));  // 50 Hz 에서 0.5 s
  opencr_ = std::make_unique<OpenCR>(id_);
  opencr_->right_wheel_reversed = param("right_wheel_reversed", "false") == "true";
  if (opencr_->right_wheel_reversed) {
    RCLCPP_WARN(logger, "오른쪽 바퀴 방향 뒤집음 (right_wheel_reversed)");
  }
  if (opencr_->open_port(usb_port_)) {
    RCLCPP_INFO(logger, "Succeeded to open port");
  } else {
    RCLCPP_FATAL(logger, "Failed to open port");
    return hardware_interface::CallbackReturn::ERROR;
  }

  if (opencr_->set_baud_rate(baud_rate_)) {
    RCLCPP_INFO(logger, "Succeeded to set baudrate");
  } else {
    RCLCPP_FATAL(logger, "Failed to set baudrate");
    return hardware_interface::CallbackReturn::ERROR;
  }

  int32_t model_number = opencr_->ping();
  RCLCPP_INFO(logger, "OpenCR Model Number %d", model_number);

  if (opencr_->is_connect_manipulator()) {
    RCLCPP_INFO(logger, "Connected manipulator");
  } else {
    RCLCPP_FATAL(logger, "Not connected manipulator");
    return hardware_interface::CallbackReturn::ERROR;
  }

  if (opencr_->is_connect_wheels()) {
    RCLCPP_INFO(logger, "Connected wheels");
  } else {
    RCLCPP_FATAL(logger, "Not connected wheels");
    return hardware_interface::CallbackReturn::ERROR;
  }

  dxl_wheel_commands_.resize(2, 0.0);

  dxl_joint_commands_.resize(4, 0.0);
  dxl_joint_commands_[0] = 0.0;
  dxl_joint_commands_[1] = -1.05;
  dxl_joint_commands_[2] = 1.05;
  dxl_joint_commands_[3] = 0.0;

  dxl_gripper_commands_.resize(2, 0.0);

  dxl_positions_.resize(info_.joints.size(), 0.0);
  dxl_velocities_.resize(info_.joints.size(), 0.0);

  opencr_sensor_states_.resize(
    info_.sensors[0].state_interfaces.size() +
    info_.sensors[1].state_interfaces.size(),
    0.0);

  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface>
RecycleSystemHardware::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> state_interfaces;
  for (uint8_t i = 0; i < info_.joints.size(); i++) {
    state_interfaces.emplace_back(
      hardware_interface::StateInterface(
        info_.joints[i].name, hardware_interface::HW_IF_POSITION, &dxl_positions_[i]));
    state_interfaces.emplace_back(
      hardware_interface::StateInterface(
        info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &dxl_velocities_[i]));
  }

  for (uint8_t i = 0, k = 0; i < info_.sensors.size(); i++) {
    for (uint8_t j = 0; j < info_.sensors[i].state_interfaces.size(); j++) {
      state_interfaces.emplace_back(
        hardware_interface::StateInterface(
          info_.sensors[i].name,
          info_.sensors[i].state_interfaces[j].name,
          &opencr_sensor_states_[k++])
      );
    }
  }

  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface>
RecycleSystemHardware::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> command_interfaces;

  command_interfaces.emplace_back(
    hardware_interface::CommandInterface(
      info_.joints[0].name, hardware_interface::HW_IF_VELOCITY, &dxl_wheel_commands_[0]));
  command_interfaces.emplace_back(
    hardware_interface::CommandInterface(
      info_.joints[1].name, hardware_interface::HW_IF_VELOCITY, &dxl_wheel_commands_[1]));

  command_interfaces.emplace_back(
    hardware_interface::CommandInterface(
      info_.joints[2].name, hardware_interface::HW_IF_POSITION, &dxl_joint_commands_[0]));
  command_interfaces.emplace_back(
    hardware_interface::CommandInterface(
      info_.joints[3].name, hardware_interface::HW_IF_POSITION, &dxl_joint_commands_[1]));
  command_interfaces.emplace_back(
    hardware_interface::CommandInterface(
      info_.joints[4].name, hardware_interface::HW_IF_POSITION, &dxl_joint_commands_[2]));
  command_interfaces.emplace_back(
    hardware_interface::CommandInterface(
      info_.joints[5].name, hardware_interface::HW_IF_POSITION, &dxl_joint_commands_[3]));

  command_interfaces.emplace_back(
    hardware_interface::CommandInterface(
      info_.joints[6].name, hardware_interface::HW_IF_POSITION, &dxl_gripper_commands_[0]));

  return command_interfaces;
}

hardware_interface::CallbackReturn RecycleSystemHardware::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(logger, "Ready for start");
  opencr_->send_heartbeat(heartbeat_++);

  RCLCPP_INFO(logger, "Wait for IMU re-calibration");
  opencr_->imu_recalibration();
  rclcpp::sleep_for(std::chrono::seconds(3));

  if (!opencr_->read_all()) {
    return hardware_interface::CallbackReturn::ERROR;
  }
  const auto positions = opencr_->get_joint_positions();
  const int wrapped = find_wrapped_joint(positions);
  if (wrapped >= 0) {
    RCLCPP_FATAL(
      logger, "joint%d is at %.2f rad (beyond +-180 deg). Not starting: writing this as the goal "
      "would spin the joint almost a full turn. Turn the power off, rotate the arm by hand back "
      "inside +-160 deg and relaunch.", wrapped + 1, positions[wrapped]);
    return hardware_interface::CallbackReturn::ERROR;
  }
  start_joint_positions_ = positions;
  has_start_pose_ = true;
  RCLCPP_INFO(
    logger, "Start pose [%.2f %.2f %.2f %.2f] rad",
    positions[0], positions[1], positions[2], positions[3]);

  std::copy_n(positions.begin(), 4, dxl_joint_commands_.begin());
  dxl_gripper_commands_[0] = opencr_->get_gripper_position();
  std::fill(dxl_wheel_commands_.begin(), dxl_wheel_commands_.end(), 0.0);
  RCLCPP_INFO(logger, "Joints and wheels torque ON");
  if (!opencr_->set_wheel_velocities(dxl_wheel_commands_) ||
      !opencr_->set_joint_positions(dxl_joint_commands_) ||
      !opencr_->set_gripper_position(dxl_gripper_commands_[0]) ||
      !opencr_->joints_torque(opencr::ON) || !opencr_->wheels_torque(opencr::ON)) {
    opencr_->wheels_torque(opencr::OFF);
    opencr_->joints_torque(opencr::OFF);
    return hardware_interface::CallbackReturn::ERROR;
  }
  // IMU 보정으로 3 s 쉬는 동안 heartbeat 가 끊겼으므로, 이 아래 팔 쓰기(복귀·profile)가 무시되지 않게 한다
  wake_up_link();
  if (recover_enabled_ && !recover_joints_into_limits()) {
    // active_ 는 false 로 남겨 on_error → on_deactivate 가 토크를 끄지 않게 한다 (끄면 팔이 떨어짐)
    RCLCPP_FATAL(logger, "Startup recovery failed: joint torque kept ON, check the arm and restart");
    return hardware_interface::CallbackReturn::ERROR;
  }
  active_ = true;

  wake_up_link();
  RCLCPP_INFO(logger, "Set profile acceleration and velocity to joints");
  opencr_->set_joint_profile_acceleration(joints_acceleration_);
  opencr_->set_joint_profile_velocity(joints_velocity_);

  RCLCPP_INFO(logger, "Set profile acceleration and velocity to gripper");
  opencr_->set_gripper_profile_acceleration(gripper_acceleration_);
  opencr_->set_gripper_profile_velocity(gripper_velocity_);

  RCLCPP_INFO(logger, "Set goal current value to gripper");
  opencr_->set_gripper_current(gripper_goal_current_);
  RCLCPP_INFO(logger, "Gripper goal current %d (x2.69 mA)", gripper_goal_current_);

  if (lift_enabled_) {
    lift_arm_off_rest();
  }

  RCLCPP_INFO(logger, "System starting");
  opencr_->play_sound(opencr::SOUND::ASCENDING);
  {
    std::lock_guard<std::mutex> lock(buzzer_mutex_);
    buzzer_.played_directly(opencr::SOUND::ASCENDING,
      std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count());
  }

  if (!buzzer_sub_) {
    if (auto node = get_node()) {
      buzzer_sub_ = node->create_subscription<std_msgs::msg::UInt8>(
        "/recycle/buzzer", rclcpp::QoS(10).reliable(),
        [this](const std_msgs::msg::UInt8 & m) {
          bool ok = false;
          {
            std::lock_guard<std::mutex> lock(buzzer_mutex_);
            ok = buzzer_.push(m.data);
          }
          if (!ok) {
            RCLCPP_WARN(logger, "/recycle/buzzer: %u 무시 (값 0..%u, 대기 %zu 개까지)", m.data,
              BuzzerQueue::kMaxSound, BuzzerQueue::kMaxQueued);
          }
        });
      RCLCPP_INFO(logger, "Buzzer: listening on /recycle/buzzer (std_msgs/UInt8)");
    } else {
      RCLCPP_WARN(logger, "Buzzer: no hardware component node, /recycle/buzzer disabled");
    }
  }

  return hardware_interface::CallbackReturn::SUCCESS;
}

bool RecycleSystemHardware::recover_joints_into_limits()
{
  const auto q = opencr_->get_joint_positions();
  const RecoverPlan plan = plan_startup_recover(q, joint_bounds_, recover_params_);
  if (!plan.error.empty()) {
    RCLCPP_FATAL(logger, "Startup recovery refused: %s", plan.error.c_str());
    return false;
  }
  if (plan.steps.empty()) {
    return true;
  }

  // 전원 직후 모터 profile 은 0 (= 제한 없음) 일 수 있으므로 저속 profile 을 먼저 쓴다
  std::array<int32_t, 4> acc, vel;
  acc.fill(recover_profile_acceleration_);
  vel.fill(recover_profile_velocity_);
  if (!opencr_->set_joint_profile_acceleration(acc) || !opencr_->set_joint_profile_velocity(vel)) {
    RCLCPP_FATAL(logger, "Startup recovery: failed to set slow joint profile");
    return false;
  }

  ArmPose cmd = q;
  for (const RecoverStep & step : plan.steps) {
    RCLCPP_WARN(
      logger, "Startup recovery: joint%zu %.3f -> %.3f rad (out of URDF limits)",
      step.joint + 1, step.from, step.target);
    ArmPose next = cmd;
    next[step.joint] = step.target;
    if (!move_arm_smoothly(cmd, next)) {
      RCLCPP_FATAL(logger, "Startup recovery: failed to write joint goal");
      return false;
    }
    cmd = next;
    const std::vector<double> goal(cmd.begin(), cmd.end());
    const auto deadline = std::chrono::steady_clock::now() +
      std::chrono::duration<double>(recover_timeout_s_);
    while (true) {
      rclcpp::sleep_for(std::chrono::milliseconds(20));
      opencr_->send_heartbeat(heartbeat_++);
      // 연결이 잠깐 끊겨 목표가 무시됐을 수 있으므로 기다리는 동안에도 목표를 다시 보낸다
      opencr_->set_joint_positions(goal);
      if (!opencr_->read_all()) {
        RCLCPP_FATAL(logger, "Startup recovery: OpenCR feedback lost");
        return false;
      }
      const auto now_q = opencr_->get_joint_positions();
      if (std::fabs(now_q[step.joint] - step.target) <= recover_tolerance_) {
        break;
      }
      if (std::chrono::steady_clock::now() > deadline) {
        // 그 자리에서 멈춤 (현재 위치를 목표로)
        std::copy(now_q.begin(), now_q.end(), cmd.begin());
        opencr_->set_joint_positions(std::vector<double>(cmd.begin(), cmd.end()));
        RCLCPP_FATAL(
          logger, "Startup recovery: joint%zu timed out at %.3f rad (target %.3f)",
          step.joint + 1, now_q[step.joint], step.target);
        return false;
      }
    }
  }

  const auto final_q = opencr_->get_joint_positions();
  for (std::size_t j = 0; j < 4; ++j) {
    if (!within(final_q[j], joint_bounds_[j])) {
      RCLCPP_FATAL(logger, "Startup recovery: joint%zu still out of limits (%.3f)", j + 1, final_q[j]);
      return false;
    }
  }
  std::copy(cmd.begin(), cmd.end(), dxl_joint_commands_.begin());
  RCLCPP_INFO(logger, "Startup recovery done");
  return true;
}

hardware_interface::CallbackReturn RecycleSystemHardware::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  if (!active_) {
    return hardware_interface::CallbackReturn::SUCCESS;
  }
  RCLCPP_INFO(logger, "Ready for stop");
  opencr_->set_wheel_velocities({0.0, 0.0});
  return_arm_to_start_pose();
  opencr_->wheels_torque(opencr::OFF);
  opencr_->joints_torque(opencr::OFF);
  opencr_->play_sound(opencr::SOUND::DESCENDING);

  active_ = false;
  RCLCPP_INFO(logger, "System stopped");

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn RecycleSystemHardware::on_error(
  const rclcpp_lifecycle::State & state)
{
  return on_deactivate(state);
}

hardware_interface::CallbackReturn RecycleSystemHardware::on_shutdown(
  const rclcpp_lifecycle::State & previous_state)
{
  return on_deactivate(previous_state);
}

void RecycleSystemHardware::wake_up_link()
{
  opencr_->send_heartbeat(heartbeat_++);
  rclcpp::sleep_for(kWakeUpWait);
  opencr_->send_heartbeat(heartbeat_++);
}

bool RecycleSystemHardware::move_arm_smoothly(const ArmPose & from, const ArmPose & to)
{
  const int steps = smooth_step_count(from, to);
  // 움직일 필요가 없으면(steps == 0) 아래 반복을 건너뛰고 to 가 그대로 명령값이 된다
  std::vector<double> goal(to.begin(), to.end());
  for (int step = 1; step <= steps; ++step) {
    const ArmPose pose = smooth_pose(from, to, step, steps);
    goal.assign(pose.begin(), pose.end());
    // 펌웨어가 연결 끊김으로 보지 않게 5 걸음(5 x 20 ms = 100 ms)마다 heartbeat 를 보낸다
    if (step % 5 == 1) {
      opencr_->send_heartbeat(heartbeat_++);
    }
    if (!opencr_->set_joint_positions(goal)) {
      return false;
    }
    rclcpp::sleep_for(std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(kSmoothStepSec)));
  }
  dxl_joint_commands_ = goal;
  return true;
}

double RecycleSystemHardware::wait_arm_settled(const ArmPose & target)
{
  double error = max_joint_error(opencr_->get_joint_positions(), target);
  const auto deadline = std::chrono::steady_clock::now() + kSettleTimeout;
  while (std::chrono::steady_clock::now() < deadline) {
    opencr_->send_heartbeat(heartbeat_++);
    if (!opencr_->read_all()) {
      break;
    }
    error = max_joint_error(opencr_->get_joint_positions(), target);
    if (error < kSettleTolerance) {
      break;
    }
    rclcpp::sleep_for(std::chrono::milliseconds(100));
  }
  return error;
}

void RecycleSystemHardware::lift_arm_off_rest()
{
  const ArmPose ready = lift_target(start_joint_positions_, lift_bounds_);
  if (max_joint_error(ready, start_joint_positions_) < kSmoothSkip) {
    return;
  }
  RCLCPP_INFO(
    logger, "Lift arm off rest [%.2f %.2f %.2f %.2f] -> [%.2f %.2f %.2f %.2f] rad",
    start_joint_positions_[0], start_joint_positions_[1], start_joint_positions_[2],
    start_joint_positions_[3], ready[0], ready[1], ready[2], ready[3]);
  if (!move_arm_smoothly(start_joint_positions_, ready)) {
    RCLCPP_ERROR(logger, "Can't lift arm off rest");
  }
}

void RecycleSystemHardware::return_arm_to_start_pose()
{
  // 통신이 끊긴 상태(on_error)면 읽기가 실패하므로 옮기지 않고 바로 토크를 끈다
  if (!has_start_pose_ || !opencr_->read_all()) {
    return;
  }
  // Ctrl+C 로 제어 루프가 먼저 멈췄으면 heartbeat 가 끊겨 있을 수 있다
  wake_up_link();
  const ArmPose target = return_target(start_joint_positions_);
  RCLCPP_INFO(
    logger, "Return arm to start pose [%.2f %.2f %.2f %.2f] rad before torque OFF",
    target[0], target[1], target[2], target[3]);
  if (!move_arm_smoothly(opencr_->get_joint_positions(), target)) {
    RCLCPP_ERROR(logger, "Can't return arm to start pose");
  }
  const double error = wait_arm_settled(target);
  RCLCPP_INFO(logger, "Arm settled (max error %.3f rad), torque OFF", error);
}

hardware_interface::return_type RecycleSystemHardware::read(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  RCLCPP_INFO_ONCE(logger, "Start to read wheels and manipulator states");

  // 패킷 하나가 깨지는 일은 흔하다 (12-12 pa3: 한 번 실패로 컨트롤러가 전부 꺼져 주행 중 멈춤, 직후 통신은 정상).
  // ROBOTIS 원본처럼 직전 값으로 계속 가고, max_comm_failures 번 연속일 때만 끊긴 것으로 본다
  if (opencr_->read_all() == false) {
    if (++read_failures_ >= max_comm_failures_) {
      RCLCPP_ERROR(logger, "OpenCR feedback lost (%d cycles in a row)", read_failures_);
      return hardware_interface::return_type::ERROR;
    }
    RCLCPP_WARN(logger, "OpenCR read failed %d/%d, using last state", read_failures_, max_comm_failures_);
  } else {
    read_failures_ = 0;
  }

  const auto wheel_positions = opencr_->get_wheel_positions();
  const auto wheel_velocities = opencr_->get_wheel_velocities();
  const auto arm_positions = opencr_->get_joint_positions();
  const auto arm_velocities = opencr_->get_joint_velocities();
  std::copy(wheel_positions.begin(), wheel_positions.end(), dxl_positions_.begin());
  std::copy(wheel_velocities.begin(), wheel_velocities.end(), dxl_velocities_.begin());
  std::copy(arm_positions.begin(), arm_positions.end(), dxl_positions_.begin() + 2);
  std::copy(arm_velocities.begin(), arm_velocities.end(), dxl_velocities_.begin() + 2);

  dxl_positions_[6] = opencr_->get_gripper_position();
  dxl_velocities_[6] = opencr_->get_gripper_velocity();

  dxl_positions_[7] = opencr_->get_gripper_position();
  dxl_velocities_[7] = opencr_->get_gripper_velocity();

  opencr_sensor_states_[0] = opencr_->get_imu().orientation.x;
  opencr_sensor_states_[1] = opencr_->get_imu().orientation.y;
  opencr_sensor_states_[2] = opencr_->get_imu().orientation.z;
  opencr_sensor_states_[3] = opencr_->get_imu().orientation.w;

  opencr_sensor_states_[4] = opencr_->get_imu().angular_velocity.x;
  opencr_sensor_states_[5] = opencr_->get_imu().angular_velocity.y;
  opencr_sensor_states_[6] = opencr_->get_imu().angular_velocity.z;

  opencr_sensor_states_[7] = opencr_->get_imu().linear_acceleration.x;
  opencr_sensor_states_[8] = opencr_->get_imu().linear_acceleration.y;
  opencr_sensor_states_[9] = opencr_->get_imu().linear_acceleration.z;

  opencr_sensor_states_[10] = opencr_->get_battery().voltage;
  opencr_sensor_states_[11] = opencr_->get_battery().percentage;
  opencr_sensor_states_[12] = opencr_->get_battery().design_capacity;
  opencr_sensor_states_[13] = opencr_->get_battery().present;

  return hardware_interface::return_type::OK;
}

hardware_interface::return_type RecycleSystemHardware::write(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  RCLCPP_INFO_ONCE(logger, "Start to write wheels and manipulator commands");
  opencr_->send_heartbeat(heartbeat_++);

  {
    std::unique_lock<std::mutex> lock(buzzer_mutex_, std::try_to_lock);  // 제어 루프는 기다리지 않는다
    if (lock.owns_lock()) {
      const double now_s = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
      if (const auto sound = buzzer_.poll(now_s)) {
        opencr_->play_sound(*sound);
      }
    }
  }

  // 읽기와 같이: 셋 다 보내 보고, 연속 max_comm_failures 번 실패할 때만 ERROR
  const bool wheels = opencr_->set_wheel_velocities(dxl_wheel_commands_);
  const bool joints = opencr_->set_joint_positions(dxl_joint_commands_);
  const bool gripper = opencr_->set_gripper_position(dxl_gripper_commands_[0]);
  if (wheels && joints && gripper) {
    write_failures_ = 0;
    return hardware_interface::return_type::OK;
  }
  const char * what = !wheels ? "wheels" : !joints ? "joints" : "gripper";
  if (++write_failures_ >= max_comm_failures_) {
    RCLCPP_ERROR(logger, "Can't control %s (%d cycles in a row)", what, write_failures_);
    return hardware_interface::return_type::ERROR;
  }
  RCLCPP_WARN(logger, "Write to %s failed %d/%d, retry next cycle", what, write_failures_, max_comm_failures_);
  return hardware_interface::return_type::OK;
}
}  // namespace recycle_hardware
}  // namespace robotis

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(
  robotis::recycle_hardware::RecycleSystemHardware,
  hardware_interface::SystemInterface)

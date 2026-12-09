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

#ifndef RECYCLE_HARDWARE__RECYCLE_SYSTEM_HPP_
#define RECYCLE_HARDWARE__RECYCLE_SYSTEM_HPP_

#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/clock.hpp"
#include "rclcpp/duration.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp/time.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "std_msgs/msg/u_int8.hpp"

#include "recycle_hardware/arm_motion.hpp"
#include "recycle_hardware/buzzer_queue.hpp"
#include "recycle_hardware/opencr.hpp"
#include "recycle_hardware/startup_recover.hpp"
#include "recycle_hardware/visibility_control.h"

namespace robotis
{
namespace recycle_hardware
{
class RecycleSystemHardware
  : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(RecycleSystemHardware);

  RECYCLE_HARDWARE_PUBLIC
  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override;

  RECYCLE_HARDWARE_PUBLIC
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;

  RECYCLE_HARDWARE_PUBLIC
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  RECYCLE_HARDWARE_PUBLIC
  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;

  RECYCLE_HARDWARE_PUBLIC
  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  RECYCLE_HARDWARE_PUBLIC
  hardware_interface::CallbackReturn on_error(const rclcpp_lifecycle::State & state) override;

  // launch 를 끄면(Ctrl+C) deactivate 없이 shutdown 이 오므로 여기서도 팔을 내려놓고 토크를 끈다
  RECYCLE_HARDWARE_PUBLIC
  hardware_interface::CallbackReturn on_shutdown(
    const rclcpp_lifecycle::State & previous_state) override;

  RECYCLE_HARDWARE_PUBLIC
  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  RECYCLE_HARDWARE_PUBLIC
  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  // 범위 밖 관절을 한계 안으로 옮긴다 (startup_recover.hpp). 실패하면 false, 토크는 켠 채로 둔다.
  bool recover_joints_into_limits();

  // 펌웨어는 heartbeat 가 500 ms 끊기면 팔 목표·profile 쓰기를 무시한다.
  // 오래 쉰 뒤(IMU 보정 3 s 등) 팔에 쓰기 전에 heartbeat 를 보내 연결 상태를 되살린다.
  void wake_up_link();

  // from → to 로 팔을 천천히 옮긴다 (arm_motion.hpp 의 코사인 보간, 걸음마다 목표를 다시 보냄)
  bool move_arm_smoothly(const ArmPose & from, const ArmPose & to);

  // 팔이 target 에 닿을 때까지 최대 kSettleTimeout 기다린다. 마지막 최대 오차 [rad] 를 돌려준다
  double wait_arm_settled(const ArmPose & target);

  // 기동 때 joint2·joint3 를 판에서 살짝 띄운다 (예전 Pi 드라이버와 같은 목표, arm_motion.hpp lift_target)
  void lift_arm_off_rest();

  // 토크를 끄기 전에 팔을 기동 때 놓여 있던 자세로 천천히 돌려놓는다 (팔이 떨어지지 않게)
  void return_arm_to_start_pose();

  uint8_t id_;
  std::string usb_port_;
  uint32_t baud_rate_;
  uint8_t heartbeat_;
  // 전원 전압 기록 (OpenCR battery_voltage). 시작 직후 "no status packet / Can't control wheels" 가 전원 강하 때문인지 보려고
  // 2 s 마다 그동안의 최소·최대를 INFO 로, 쓰기 실패 때는 마지막 전압을 ERROR 에 같이 남긴다 (12-09)
  double volt_last_ = 0.0;
  double volt_min_ = 1e9;
  double volt_max_ = 0.0;
  std::chrono::steady_clock::time_point volt_logged_{};
  void log_voltage();
  bool active_{false};

  std::array<int32_t, 4> joints_acceleration_;
  std::array<int32_t, 4> joints_velocity_;

  // 기동 복귀 (ros2_control 하드웨어 파라미터 startup_recover_*)
  bool recover_enabled_{true};
  RecoverParams recover_params_;
  int32_t recover_profile_velocity_{20};      // 0.229 rpm 단위, 20 ≈ 0.48 rad/s
  int32_t recover_profile_acceleration_{5};
  double recover_tolerance_{0.03};            // [rad]
  double recover_timeout_s_{8.0};             // 관절 하나당
  std::array<JointBounds, 4> joint_bounds_{};

  // 기동 때 읽은 팔 자세 (끌 때 여기로 돌아간다)
  ArmPose start_joint_positions_{};
  bool has_start_pose_{false};

  // 기동 때 살짝 들기 (하드웨어 파라미터 startup_lift*)
  bool lift_enabled_{false};
  LiftBounds lift_bounds_;

  int32_t gripper_acceleration_;
  int32_t gripper_velocity_;
  int16_t gripper_goal_current_;  // dxl_gripper_goal_current (unit ~2.69 mA), default opencr::grippers::GOAL_CURRENT

  std::unique_ptr<OpenCR> opencr_;

  // 부저 (2026-12-07): /recycle/buzzer (std_msgs/UInt8, opencr::SOUND 값) 를 차례로 쌓아 두었다가
  // write() 에서 앞 소리가 끝난 뒤 OpenCR sound 레지스터에 쓴다 (시리얼은 read/write 스레드 하나만 쓴다).
  // 같은 값을 n 번 보내면 n 번 울린다
  BuzzerQueue buzzer_;
  std::mutex buzzer_mutex_;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr buzzer_sub_;

  std::vector<double> dxl_wheel_commands_;
  std::vector<double> dxl_joint_commands_;
  std::vector<double> dxl_gripper_commands_;

  std::vector<double> dxl_positions_;
  std::vector<double> dxl_velocities_;

  std::vector<double> opencr_sensor_states_;
};
}  // namespace recycle_hardware
}  // namespace robotis
#endif  // RECYCLE_HARDWARE__RECYCLE_SYSTEM_HPP_

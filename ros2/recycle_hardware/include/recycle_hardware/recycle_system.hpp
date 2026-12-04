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

  RECYCLE_HARDWARE_PUBLIC
  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  RECYCLE_HARDWARE_PUBLIC
  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  // 범위 밖 관절을 한계 안으로 옮긴다 (startup_recover.hpp). 실패하면 false, 토크는 켠 채로 둔다.
  bool recover_joints_into_limits();

  uint8_t id_;
  std::string usb_port_;
  uint32_t baud_rate_;
  uint8_t heartbeat_;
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

  int32_t gripper_acceleration_;
  int32_t gripper_velocity_;
  int16_t gripper_goal_current_;  // dxl_gripper_goal_current (unit ~2.69 mA), default opencr::grippers::GOAL_CURRENT

  std::unique_ptr<OpenCR> opencr_;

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

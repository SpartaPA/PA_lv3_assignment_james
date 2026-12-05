// CarryGuard (control_master): 물품을 든 동안의 Nav2 설정과 운반 중 낙하 위치.
//   - Nav2 costmap footprint (빈손·운반), /speed_limit (carry_speed_scale), MPPI 가속 (az_max·ax_max·ax_min)
//   - 떨어뜨린 위치 (손끝, map) — DriveServer 가 운반 중 /manipulation/holding false 를 보면 사유에 남김 (R2)
// 옮겨 온 곳: mission_manager task_drive.cpp (publish_footprint·publish_speed_limit·apply_nav_accel·drop_point·set_picked).
// 든 상태 = /manipulation/holding (arm_task_server). 미션 밖에는 footprint 를 건드리지 않고 Nav2 가속은 빈손 값으로.
// 미션 진행 여부는 ControlMaster::update_mission_active 가 정한다 (상태 문자열 비교 없이): mission 생존 신호 (lease) 가
// 살아 있고, /mission/status 의 회차가 열려 있고 (run_active), 이 control 이 그 회차 (run_id) 의 goal 을 받은 뒤.
#pragma once

#include <optional>
#include <string>
#include <vector>

#include <geometry_msgs/msg/polygon.hpp>
#include <nav2_msgs/msg/speed_limit.hpp>
#include <rclcpp/rclcpp.hpp>

#include "recycle_mission_core/logic/mission_logic.hpp"

namespace recycle_mission
{

class ControlMaster;

class CarryGuard
{
public:
  explicit CarryGuard(ControlMaster & m);

  // 든 상태 (holding) · 미션 진행 여부 (footprint 를 보낼 때)
  void set_carrying(bool carrying);
  void set_mission_active(bool active);
  bool carrying() const { return carrying_; }
  // 지금 손끝 위치 (map). TF 가 없으면 nullopt
  std::optional<Vec2> drop_point();

private:
  void publish_footprint();
  void publish_speed_limit();
  void apply_nav_accel();
  bool effective_carry() const { return carrying_ && mission_active_; }

  ControlMaster & m_;
  bool carrying_ = false;
  bool mission_active_ = false;
  std::vector<rclcpp::Publisher<geometry_msgs::msg::Polygon>::SharedPtr> footprint_pubs_;
  rclcpp::Publisher<nav2_msgs::msg::SpeedLimit>::SharedPtr speed_limit_pub_;
  rclcpp::TimerBase::SharedPtr footprint_timer_;
  std::shared_ptr<rclcpp::AsyncParametersClient> nav_param_client_;
  struct NavAccel
  {
    std::string name;
    double carry;                 // 운반 중 값
    double fallback;              // 빈손 값을 controller_server 에서 못 읽을 때
    std::optional<double> base;   // 빈손일 때 되돌릴 값 (시작 때 controller_server 에서 읽음)
    std::optional<double> set;    // 마지막으로 성공한 값
  };
  std::vector<NavAccel> nav_accels_;
  bool nav_accel_pending_ = false;
  rclcpp::Clock steady_{RCL_STEADY_TIME};
  rclcpp::Time nav_accel_since_{0, 0, RCL_STEADY_TIME};
};

}  // namespace recycle_mission

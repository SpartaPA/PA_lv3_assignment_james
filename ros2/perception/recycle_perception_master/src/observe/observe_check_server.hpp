// ObserveCheckServer (perception_master): ObserveCheck action. 제자리 관측만 (보는 자세로 가기는 mission).
//   TARGET      재관측 (reobserve_frames 프레임에서 target 근처 같은 종류) → 위치 흔들림 (max_position_std_m)
//               → use_vlm 이면 VLM 종류 확인 (/recycle/vlm_check CheckObject, 1회)
//   SPOT_EMPTY  verify_frames 프레임 중 원위치(target)에 verify_min_hits 이상 보이면 "아직 있음"
//   IN_BIN      /recycle/bin_objects 에서 bin_region 이 verify_min_hits 이상 + 과반 프레임에 보이면 "들어감"
// 옮겨 온 곳: mission_manager task_pick.cpp (tick_confirm_target·tick_vlm 의 관측·VLM 부분),
//            task_place.cpp (tick_confirm_in_bin 의 OBSERVE 부분·on_bin_objects), mission_manager.cpp on_objects.
// 사유 문자열은 나누기 전과 같다 (회차 기록 reason·fail 사유).
#pragma once

#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include "recycle_interfaces/action/observe_check.hpp"
#include "recycle_interfaces/msg/detected_object_array.hpp"
#include "recycle_interfaces/srv/check_object.hpp"
#include "recycle_mission_core/logic/mission_logic.hpp"

namespace recycle_mission
{

class PerceptionMaster;

class ObserveCheckServer
{
public:
  using Action = recycle_interfaces::action::ObserveCheck;
  using GoalHandle = rclcpp_action::ServerGoalHandle<Action>;
  using CheckObject = recycle_interfaces::srv::CheckObject;

  ObserveCheckServer(PerceptionMaster & m, const std::string & action_name);

  void on_frame(const std::vector<Observation> & frame);                     // /recycle/objects (odom)
  void on_bin_frame(const recycle_interfaces::msg::DetectedObjectArray & m);  // /recycle/bin_objects
  void tick();
  bool active() const { return static_cast<bool>(active_); }
  // 집기 전 재관측(TARGET) 중이고 자리 잡힘 (이 프레임을 물체 지도에도 넣는다)
  bool observing_target() const;

private:
  rclcpp_action::GoalResponse on_goal(const Action::Goal & g);
  void on_accepted(const std::shared_ptr<GoalHandle> & gh);
  bool settled() const;
  void tick_target();
  void tick_vlm();
  void tick_spot_empty();
  void tick_in_bin();
  void feedback(const std::string & step, const std::string & detail);
  void finish(bool ok, uint16_t code, const std::string & reason);

  PerceptionMaster & m_;
  rclcpp_action::Server<Action>::SharedPtr server_;
  rclcpp::Client<CheckObject>::SharedPtr vlm_client_;
  std::shared_ptr<GoalHandle> active_;
  std::shared_ptr<const Action::Goal> goal_;
  std::shared_ptr<Action::Result> result_;
  rclcpp::Time accepted_steady_{0, 0, RCL_STEADY_TIME};
  rclcpp::Time since_{0, 0, RCL_ROS_TIME};  // 관측 시간은 ROS 시계 (나누기 전과 같음)
  std::string step_;
  int frames_ = 0;
  int hits_ = 0;
  std::vector<Observation> reobs_;
  Vec2 target_p_;
  std::string position_note_;  // TARGET: 재관측 결과 문장 (VLM 사유 앞에 붙임)
  std::optional<rclcpp::Client<CheckObject>::SharedFuture> vlm_pending_;
  int64_t vlm_request_id_ = 0;
  rclcpp::Time vlm_since_{0, 0, RCL_STEADY_TIME};
};

}  // namespace recycle_mission

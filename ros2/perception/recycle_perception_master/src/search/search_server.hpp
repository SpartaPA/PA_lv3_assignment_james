// SearchServer (perception_master): SearchObject action. 바퀴는 움직이지 않는다 — 방향 바꾸기는 mission 이 관측 사이에.
//   OBSERVE  observe_s 동안 /recycle/objects (odom) 를 관측 묶음(ObservationMerger)에 더한다. observe_settle_s 뒤 프레임만.
//            같은 프레임을 VLM 대상 선택 관측 기록(TargetSelectStep note_frame·note_tf_fail)에도 남긴다.
//   SELECT   묶음에서 대상 선택: use_vlm_select 면 TargetSelectStep (VLM, 보류 가능), 아니면 select_target (가장 가까운 것).
//   SEED     전체 스캔 기억을 도구 전체 스캔 물품 (map) 으로 채움
//   PLAN     전체 스캔 joint1 각도 (sweep_angles: 경기장 다각형 · 차체 map 위치 · 카메라 시야)
//   local    근처 다시 보기: 관측은 따로 둔 local_merger_ 에 (전체 스캔 기억 merger_ 는 그대로),
//            선택은 기억 위치(near) 가까이의 같은 종류 묶음
// 옮겨 온 곳: mission_manager task_search.cpp (begin_select·tick_select·select_and_finish 의 선택 부분)·
//            mission_manager.cpp on_objects (Search 관측 부분).
#pragma once

#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include "recycle_interfaces/action/search_object.hpp"
#include "recycle_mission_core/logic/mission_logic.hpp"
#include "recycle_mission_core/select/target_select_step.hpp"

namespace recycle_mission
{

class PerceptionMaster;

class SearchServer
{
public:
  using Action = recycle_interfaces::action::SearchObject;
  using GoalHandle = rclcpp_action::ServerGoalHandle<Action>;

  SearchServer(PerceptionMaster & m, const std::string & action_name);

  // OBSERVE 진행 중이고 settle 이 지났나 (이 프레임을 관측·VLM 선택 관측 기록에 쓴다)
  bool observing() const;
  // /recycle/objects 한 프레임 (odom 으로 바꾼 것). observing() 일 때만 쓴다
  void on_frame(const rclcpp::Time & stamp, const std::vector<Observation> & frame,
    std::vector<TargetSelectStep::Box> boxes, const std::vector<std::string> & no_depth);
  void on_tf_fail();
  void tick();
  bool active() const { return static_cast<bool>(active_); }

private:
  rclcpp_action::GoalResponse on_goal(const Action::Goal & g);
  void on_accepted(const std::shared_ptr<GoalHandle> & gh);
  void start_select();
  void start_local_select();
  void plan_scan();
  void seed_memory();
  void plan_view();        // VIEWPOINT
  void note_seen(const rclcpp::Time & stamp);
  ObservationMerger & merger() { return goal_->local ? local_merger_ : merger_; }
  void finish(const std::shared_ptr<Action::Result> & r, bool ok, uint16_t code, const std::string & reason);

  PerceptionMaster & m_;
  rclcpp_action::Server<Action>::SharedPtr server_;
  std::shared_ptr<GoalHandle> active_;
  std::shared_ptr<const Action::Goal> goal_;
  rclcpp::Time accepted_steady_{0, 0, RCL_STEADY_TIME};
  rclcpp::Time since_{0, 0, RCL_ROS_TIME};  // 관측 시간은 ROS 시계 (시뮬레이션 시간 기준, 나누기 전과 같음)
  ObservationMerger merger_;        // 전체 스캔 관측 (회차 안에서 기억, reset 으로만 비움)
  ObservationMerger local_merger_;  // 근처 다시 보기 관측
  bool selecting_ = false;
  std::vector<SeenView> seen_;   // 이번 회차에 관측한 카메라 시야 (map). VIEWPOINT 가 안 본 곳을 고를 때 뺀다
  std::string seen_run_;
  bool seen_noted_ = false;      // 이 OBSERVE goal 의 시야를 이미 기록함
  unsigned observe_frames_ = 0;
  unsigned completed_frames_ = 0;
};

}  // namespace recycle_mission

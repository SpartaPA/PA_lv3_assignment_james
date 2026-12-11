// PickServer (control_master): Pick action. Action 을 위에서 아래로 (feedback.step 이 mission 의 Pick Action 표시):
//   ALIGN_BASE            물체가 grasp_cell 에 오도록 차체 정렬 (pre-pose → 진행 방향 직진), cell 오차 검사
//   [인터록]              바퀴 명령 0 · odom 정지가 interlock_still_s 이어질 때까지 (R3, 넘으면 INTERLOCK 실패)
//   MOVE_ARM_TO_PREGRASP  VLA 접근 창 (VlaApproach, use_vla) 또는 팔 PICK 의 pre-grasp 구간 (계산 접근)
//   APPROACH_OBJECT · CLOSE_GRIPPER · LIFT_OBJECT  팔 PICK feedback 에 맞춰 (pick_action_for_arm_stage)
//   CHECK_GRASP_SUCCESS   팔 PICK 결과 (arm_task_server 빈손 판정)
// 옮겨 온 곳: mission_manager task_pick.cpp (begin_align_base·tick_align_base·begin_grasp·start_pick·open_vla_window·
//            tick_vla_approach·vla_settled), task_place.cpp on_arm_stage 의 Pick 부분.
// VLA 기록 줄 (vla_approach·vla_settle) 은 result.record_lines, 연습 회차 계산 접근 대신은 result.intervention_* 로
// mission 에 넘긴다 (회차 기록은 mission 이 쓴다). 사유 문자열은 나누기 전과 같다.
#pragma once

#include <deque>
#include <optional>
#include <string>
#include <utility>

#include "recycle_interfaces/action/arm_task.hpp"
#include "recycle_interfaces/action/pick.hpp"
#include "recycle_interfaces/msg/detected_object_array.hpp"
#include "recycle_mission_core/logic/vla_approach_logic.hpp"
#include "safety/goal_server.hpp"

namespace recycle_mission
{

class PickServer : public GoalServer<recycle_interfaces::action::Pick>
{
public:
  PickServer(ControlMaster & m, const std::string & action_name);

private:
  using ArmTask = recycle_interfaces::action::ArmTask;
  enum class Phase { MEASURE, ALIGN, WAIT_STILL, VLA_WINDOW, VLA_SETTLE, VLA_RESET, ARM };

  std::pair<uint16_t, std::string> check_goal(const Goal & g) override;
  void start() override;
  void step() override;
  void on_finish(bool ok) override;

  void tick_align();
  void tick_measure();
  void begin_align(std::optional<double> heading);
  void begin_grasp();
  void open_vla_window();
  void tick_vla_window();
  void tick_vla_settle();
  void tick_vla_reset();
  void tick_arm();
  void send_arm(const ArmTask::Goal & g);
  void on_arm_stage(const std::string & stage);

  Phase phase_ = Phase::ALIGN;
  // 도착 직후 재측정 (12-11): 새 탐지를 모아 위치·장축을 다시 구한 뒤 그 값으로 마지막 접근을 계산한다
  struct Sample { rclcpp::Time t; double x, y, axis, len; };
  rclcpp::Subscription<recycle_interfaces::msg::DetectedObjectArray>::SharedPtr obj_sub_;
  std::deque<Sample> samples_;
  rclcpp::Time measure_since_{0, 0, RCL_ROS_TIME};
  double measure_s_ = 14.0;  // 12-11: Lens 한 프레임이 4~8 s 라 1.5 s 에는 항상 0건 (재측정 안 됨)
  std::string measure_class_;
  Vec2 target_;
  Vec2 cell_;
  rclcpp::Time wait_since_{0, 0, RCL_ROS_TIME};
  std::string align_note_;
  ArmTask::Goal pick_goal_;
  int attempt_ = 0;
  ApproachDecision next_;
  bool used_vla_ = false;
  std::string vla_outcome_;
};

}  // namespace recycle_mission

// DriveTask (Task DRIVE). 같은 Task 를 목표만 바꿔 두 번 부른다 (MissionMaster 의 drive_target):
//   Drive(OBJECT): control_master Drive(OBJECT) — 물체 앞 standoff_m
//   Drive(BIN):    control_master Drive(BIN)    — 클래스 bin_pose (bin_frame, bin_locations 는 mission).
//                  bin_path_method=nav2_approach 면 target = 수거함 앞 (bin_approach_pose, 없으면 bin_pose 뒤 final_pre_m),
//                  final_pose = bin_pose (control: Nav2 → AMCL 재보정 → odom 직선)
// Action (SET_DRIVE_GOAL → PLAN_PATH → PATH_CHECK → FOLLOW_PATH [→ RELOCALIZE] → ARRIVE_CHECK) 은 control 의
// feedback.step 을 그대로 표시한다. 전방 장애물·odom/scan 끊김·운반 중 낙하 판단은 control 의 바퀴 루프 안 (R2).
// OBJECT 도착 → Pick, BIN 도착 → Place (next_task). 실패 → Fail (fail_stage "Drive/<ACTION>", FailureCode 그대로).
#pragma once

#include "tasks/task_base.hpp"

namespace recycle_mission
{

class DriveTask : public TaskBase
{
public:
  DriveTask(MissionContext & c, const DriveTarget & target) : TaskBase(c), target_(target) {}
  Task id() const override { return Task::DRIVE; }
  void cancel() override { c_.drive->cancel(); }

protected:
  void enter() override;
  std::optional<TaskResult> tick() override;

private:
  const DriveTarget & target_;  // MissionMaster 의 drive_target (Task 에 들어갈 때 정해짐)
};

}  // namespace recycle_mission

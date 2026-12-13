// DriveTask (Task DRIVE). 같은 Task 를 목표만 바꿔 두 번 부른다 (MissionMaster 의 drive_target):
//   Drive(OBJECT): control_master Drive(OBJECT) — 물체 앞 standoff_m
//   Drive(BIN):    control_master Drive(BIN)    — 클래스 bin_pose (bin_frame, bin_locations 는 mission).
//                  bin_path_method=nav2_approach 면 target = 수거함 앞 (bin_approach_pose, 없으면 bin_pose 뒤 final_pre_m),
//                  final_pose = bin_pose (control: Nav2 → AMCL 재보정 → odom 직선)
//                  bin_path_method=around 면 수거함 가운데(bin_pose, live 관측) 둘레 방향 중 유리한 자리부터 (bin_drop.hpp
//                  plan_bin_spots) nav2_approach 처럼 접근: 막히거나 (NAV_FAILED·BLOCKED·STALLED·TIMEOUT) 도착한 자리에서
//                  팔이 못 닿으면 다음 자리. 다 안 되면 마지막 실패 코드
// Action (SET_DRIVE_GOAL → PLAN_PATH → PATH_CHECK → FOLLOW_PATH [→ RELOCALIZE] → ARRIVE_CHECK) 은 control 의
// feedback.step 을 그대로 표시한다. 전방 장애물·odom/scan 끊김·운반 중 낙하 판단은 control 의 바퀴 루프 안 (R2).
// OBJECT 도착 → Pick, BIN 도착 → Place (next_task). 실패 → Fail (fail_stage "Drive/<ACTION>", FailureCode 그대로).
#pragma once

#include <vector>

#include "tasks/place/bin_drop.hpp"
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
  void send(const DriveA::Goal & g);
  // bin_path_method: around
  void begin_around(const ClassParams & cp);
  void send_spot();
  std::optional<TaskResult> tick_around();
  std::optional<TaskResult> next_spot(const std::string & why, uint16_t code);

  const DriveTarget & target_;  // MissionMaster 의 drive_target (Task 에 들어갈 때 정해짐)
  bool around_ = false;
  std::vector<BinSpot> spots_;  // 후보 자리 (bin_frame), 비용 순
  std::size_t spot_ = 0;
  bool settling_ = false;       // 도착 뒤 AMCL 갱신 기다림 → 팔 도달 검사
  rclcpp::Time arrived_at_;
  std::string arrive_note_;
};

}  // namespace recycle_mission

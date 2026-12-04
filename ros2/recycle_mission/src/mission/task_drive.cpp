// Task Drive (MissionMaster 멤버, 선언은 mission_master.hpp). 같은 Task 를 목표만 바꿔 두 번 부른다.
//   Drive(OBJECT): control_master Drive(OBJECT) — 물체 앞 standoff_m
//   Drive(BIN):    control_master Drive(BIN)    — 클래스 bin_pose (bin_frame, bin_locations 는 mission).
//                  bin_path_method=nav2_approach 면 target = 수거함 앞 (bin_approach_pose, 없으면 bin_pose 뒤 final_pre_m),
//                  final_pose = bin_pose (control: Nav2 → AMCL 재보정 → odom 직선)
// Action (SET_DRIVE_GOAL → PLAN_PATH → PATH_CHECK → FOLLOW_PATH [→ RELOCALIZE] → ARRIVE_CHECK) 은 control 의
// feedback.step 을 그대로 표시한다. 전방 장애물·odom/scan 끊김·운반 중 낙하 판단은 control 의 바퀴 루프 안 (R2).
// OBJECT 도착 → Pick, BIN 도착 → Place (next_task). 실패 → Fail → Retry (fail_stage "Drive/<ACTION>").
#include "mission_master.hpp"

namespace recycle_mission
{

void MissionMaster::enter_drive()
{
  set_action(Action::SET_DRIVE_GOAL);
  DriveA::Goal g;
  fill_master_goal(g);
  g.carrying = picked_;  // R9: control 이 /manipulation/holding 과 대조 (다르면 REJECT)
  if (drive_target_ == DriveTarget::OBJECT) {
    g.drive_target = DriveA::Goal::OBJECT;
    g.target = stamped(p_.odom_frame, Pose2d{target_.p.x, target_.p.y, 0.0});
    g.standoff_m = p_.standoff_m;
  } else if (drive_target_ == DriveTarget::BIN) {
    const ClassParams & cp = *p_.find(target_.cls);
    if (cp.bin_pose.size() != 3) {
      pending_fail_ = cp.name + ".bin_pose 가 비어 있음 — 수거함 위치를 측정해 넣을 것";
      return;
    }
    const Pose2d bin{cp.bin_pose[0], cp.bin_pose[1], cp.bin_pose[2]};
    g.drive_target = DriveA::Goal::BIN;
    if (p_.bin_path_method == "nav2_approach") {
      // Nav2 로 수거함 앞까지 (이웃 수거함 옆이면 footprint 가 걸리므로 옆으로 떨어진 bin_approach_pose), 마지막은 odom 직선
      const auto & a = cp.bin_approach_pose;
      g.target = stamped(p_.bin_frame, a.size() == 3 ? Pose2d{a[0], a[1], a[2]} : pre_pose(bin, p_.final_pre_m));
      g.final_pose = stamped(p_.bin_frame, bin);
    } else {
      g.target = stamped(p_.bin_frame, bin);
    }
  } else {
    pending_fail_ = "경로 목표 없음";
    return;
  }
  drive_client_->send(g, p_.master_lease_s, p_.control_goal_timeout_s,
    [this](const DriveA::Feedback & fb) {on_control_feedback(fb.step, fb.detail, true);});
}

void MissionMaster::tick_drive()
{
  const auto r = drive_client_->poll();
  if (!r) {
    return;
  }
  if (r->success) {
    set_action(Action::ARRIVE_CHECK);
    finish(true, r->reason);  // 단계 기록 reason = 경로 설명 (+ Nav2 도착 메모)
    return;
  }
  fail_at(r->failed_step, r->reason);
}

}  // namespace recycle_mission

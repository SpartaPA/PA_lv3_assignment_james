// Task Place (MissionMaster 멤버, 선언은 mission_master.hpp). Action 을 위에서 아래로:
//   MOVE_ARM_TO_PLACE_POSE · OPEN_GRIPPER · RETRACT_ARM  control_master Place (팔 PLACE 하나, feedback.step 그대로 표시)
//   CHECK_RELEASE_SUCCESS  Place 결과 ("놓음") → 빈손 상태.
//                          팔 결과는 거두기까지 끝난 뒤 오므로 설계 문서 순서(OPEN_GRIPPER 다음)와 달리 RETRACT_ARM 다음
//   CONFIRM_IN_BIN  수거 확인 (verify_method): 보는 자세로 가기는 control_master Drive(VIEW)
//                   (spot_empty = 원위치를 바라보는 거리 [verify_min, verify_max], bin_region = bin_verify_pose (map) → AMCL 재보정),
//                   관측 판정은 perception_master ObserveCheck(SPOT_EMPTY | IN_BIN). 표시는 CONFIRM_IN_BIN 그대로
// 성공 → 사이클 성공 → (한도 ? COMPLETE : Search). 실패 → Fail → Retry (fail_stage "Place/<ACTION>").
#include "mission_master.hpp"

namespace recycle_mission
{

void MissionMaster::enter_place()
{
  set_action(Action::MOVE_ARM_TO_PLACE_POSE);
  PlaceA::Goal g;
  fill_master_goal(g);
  g.class_name = target_.cls;
  g.place_pose = p_.find(target_.cls)->place_pose;
  place_client_->send(g, p_.master_lease_s, p_.control_goal_timeout_s,
    [this](const PlaceA::Feedback & fb) {on_control_feedback(fb.step, fb.detail, true);});
}

void MissionMaster::tick_place()
{
  if (action_ == Action::CONFIRM_IN_BIN) {
    tick_confirm_in_bin();
    return;
  }
  const auto r = place_client_->poll();
  if (!r) {
    return;
  }
  if (!r->success) {
    fail_at(r->failed_step, r->reason);  // 놓기 전 빈손 ("운반 중 떨어뜨림") 도 여기 → Retry 가 빈손으로 정리
    return;
  }
  set_action(Action::CHECK_RELEASE_SUCCESS, r->reason);  // 팔 PLACE 성공 (놓음) → 빈손
  set_picked(false);
  begin_confirm_in_bin(r->reason);
}

// ---------------- CONFIRM_IN_BIN ----------------
void MissionMaster::begin_confirm_in_bin(const std::string & note)
{
  set_action(Action::CONFIRM_IN_BIN, note);
  verify_phase_ = VerifyPhase::MOVE;
  DriveA::Goal g;
  fill_master_goal(g);
  g.drive_target = DriveA::Goal::VIEW;
  g.carrying = picked_;
  if (p_.verify_method == "bin_region") {  // 수거함 안을 볼 수 있는 자세로 가서 수거함 영역 탐지로 확인
    const ClassParams & cp = *p_.find(target_.cls);
    if (cp.bin_verify_pose.size() != 3) {
      pending_fail_ = cp.name + ".bin_verify_pose 없음 또는 " + p_.map_frame + "→" + p_.odom_frame + " TF 없음";
      return;
    }
    g.target = stamped(p_.map_frame, Pose2d{cp.bin_verify_pose[0], cp.bin_verify_pose[1], cp.bin_verify_pose[2]});
    g.view_max_m = 0.0;  // 자세 모드 (도착 뒤 AMCL 재보정)
  } else {
    g.target = stamped(p_.odom_frame, Pose2d{target_.p.x, target_.p.y, 0.0});
    g.view_min_m = p_.verify_min_distance_m;
    g.view_max_m = p_.verify_max_distance_m;
  }
  drive_client_->send(g, p_.master_lease_s, p_.control_goal_timeout_s,
    [this](const DriveA::Feedback & fb) {on_control_feedback(fb.step, fb.detail, false);});
}

void MissionMaster::tick_confirm_in_bin()
{
  if (verify_phase_ == VerifyPhase::MOVE) {
    const auto d = drive_client_->poll();
    if (!d) {
      return;
    }
    if (!d->success) {
      finish(false, d->reason);
      return;
    }
    send_confirm_in_bin();
    return;
  }
  const auto r = check_client_->poll();
  if (!r) {
    return;
  }
  if (r->code == recycle_interfaces::msg::FailureCode::UNOBSERVED) {
    verify_unobserved_ = true;  // 관측을 못 해 완료를 판단할 수 없음 (미확인)
  }
  finish(r->success, r->reason);
}

// 보는 자세에서 관측 판정 (perception_master ObserveCheck): spot_empty = 원위치, bin_region = 수거함 영역
void MissionMaster::send_confirm_in_bin()
{
  verify_phase_ = VerifyPhase::OBSERVE;
  ObserveCheck::Goal g;
  fill_master_goal(g);
  if (p_.verify_method == "bin_region") {
    g.mode = ObserveCheck::Goal::IN_BIN;
    g.bin_region = p_.find(target_.cls)->bin_region;
  } else {
    g.mode = ObserveCheck::Goal::SPOT_EMPTY;
  }
  g.target = object_target();
  check_client_->send(g, p_.master_lease_s, p_.perception_goal_timeout_s);
}

}  // namespace recycle_mission

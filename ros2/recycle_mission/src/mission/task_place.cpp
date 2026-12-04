// Task Place (MissionManager 멤버, 선언은 mission_manager.hpp). Action 을 위에서 아래로:
//   MOVE_ARM_TO_PLACE_POSE · OPEN_GRIPPER · RETRACT_ARM  팔 PLACE 하나 (arm_task_server). 표시는 팔 진행(feedback)에 맞춰 바꾼다
//   CHECK_RELEASE_SUCCESS  팔 PLACE 결과 확인 (arm_task_server "놓음") → 빈손 상태 (footprint·속도).
//                          팔 결과는 거두기까지 끝난 뒤 오므로 설계 문서 순서(OPEN_GRIPPER 다음)와 달리 RETRACT_ARM 다음
//   CONFIRM_IN_BIN  수거 확인 (verify_method): spot_empty = 원위치를 다시 봐서 없어졌는지 (기본),
//                   bin_region = bin_verify_pose (map) 에서 수거함 영역 탐지 (/recycle/bin_objects).
//                   보는 자세로 가기는 이 노드 (2단계: control_master Drive(VIEW)), 관측 판정은 perception_master
//                   ObserveCheck(SPOT_EMPTY | IN_BIN)
// 성공 → 사이클 성공 → (한도 ? COMPLETE : Search). 실패 → Fail → Retry (fail_stage "Place/<ACTION>").
#include "mission_manager.hpp"

namespace recycle_mission
{

namespace
{
// arm_task_server PLACE 의 feedback 단계 이름: 놓을 자세로 가는 경유점들 → "release" (그리퍼 열기) → 운반 자세로 거두기
constexpr const char * kArmReleaseStage = "release";
}  // namespace

void MissionManager::enter_place()
{
  set_action(Action::MOVE_ARM_TO_PLACE_POSE);
  ArmTask::Goal g;
  g.task = ArmTask::Goal::PLACE;
  g.place_pose = p_.find(target_.cls)->place_pose;
  send_arm(g);
}

// 팔 feedback → Pick·Place 의 Action 표시 (팔 작업은 PICK·PLACE 하나씩이라 여기서만 나눠 보인다)
void MissionManager::on_arm_stage(const std::string & stage)
{
  if (mission_ != Mission::RUN) {
    return;
  }
  if (task_ == Task::PICK) {
    if (vla_phase_ == VlaPhase::OFF) {  // VLA 재시도 전 관측 자세(HOME) 의 feedback 은 무시
      set_action(pick_action_for_arm_stage(action_, stage));  // 앞으로만, 팔 PICK 중일 때만
    }
    return;
  }
  // 결과보다 늦게 온 feedback 이 CONFIRM_IN_BIN 을 되돌리지 않게 팔 작업 중일 때만
  if (task_ != Task::PLACE || (action_ != Action::MOVE_ARM_TO_PLACE_POSE && action_ != Action::OPEN_GRIPPER)) {
    return;
  }
  if (stage == kArmReleaseStage) {
    set_action(Action::OPEN_GRIPPER);
  } else if (action_ == Action::OPEN_GRIPPER) {
    set_action(Action::RETRACT_ARM);
  }
}

void MissionManager::tick_place()
{
  if (action_ == Action::CONFIRM_IN_BIN) {
    tick_confirm_in_bin();
    return;
  }
  bool ok = false;
  std::string msg;
  if (!poll_arm("팔 작업", ok, msg)) {
    return;
  }
  if (!ok) {
    finish(false, msg);  // 놓기 전 빈손 ("운반 중 떨어뜨림") 도 여기 → Retry 가 빈손으로 정리
    return;
  }
  set_action(Action::CHECK_RELEASE_SUCCESS, msg);  // 팔 PLACE 성공 (놓음) → 빈손
  set_picked(false);
  begin_confirm_in_bin(msg);
}

// ---------------- CONFIRM_IN_BIN ----------------
void MissionManager::begin_confirm_in_bin(const std::string & note)
{
  set_action(Action::CONFIRM_IN_BIN, note);
  verify_phase_ = VerifyPhase::MOVE;
  if (!odom_fresh()) {
    pending_fail_ = odom_lost();
    return;
  }
  if (p_.verify_method == "bin_region") {  // 수거함 안을 볼 수 있는 자세로 가서 수거함 영역 탐지로 확인
    const ClassParams & cp = *p_.find(target_.cls);
    const auto g = cp.bin_verify_pose.size() == 3 ?
      to_odom(p_.map_frame, Pose2d{cp.bin_verify_pose[0], cp.bin_verify_pose[1], cp.bin_verify_pose[2]}) :
      std::nullopt;
    if (!g) {
      pending_fail_ = cp.name + ".bin_verify_pose 없음 또는 " + p_.map_frame + "→" + p_.odom_frame + " TF 없음";
      return;
    }
    start_motion({Segment{*g, false, p_.front_half_angle_deg * kDeg}});
    return;
  }
  const Pose2d g = verify_pose(*pose_, target_.p, p_.verify_min_distance_m, p_.verify_max_distance_m);
  const bool rotate_only = distance(position(*pose_), position(g)) < p_.go.position_tolerance;
  start_motion({Segment{g, rotate_only, p_.front_half_angle_deg * kDeg}});
}

void MissionManager::tick_confirm_in_bin()
{
  const bool bin_region = p_.verify_method == "bin_region";
  if (verify_phase_ == VerifyPhase::MOVE) {
    std::string why;
    switch (tick_motion(why)) {
      case MoveResult::DONE:
        if (bin_region) {  // 수거함 영역(map) 을 보기 전에 위치를 다시 맞춘다
          verify_phase_ = VerifyPhase::RELOCALIZE;
          start_relocalize();
          break;
        }
        send_confirm_in_bin();
        break;
      case MoveResult::FAILED: finish(false, why); break;
      default: break;
    }
    return;
  }
  if (verify_phase_ == VerifyPhase::RELOCALIZE) {
    if (tick_relocalize()) {
      send_confirm_in_bin();
    }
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
void MissionManager::send_confirm_in_bin()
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

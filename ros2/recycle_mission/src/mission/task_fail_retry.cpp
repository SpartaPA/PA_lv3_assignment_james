// Task Fail · Retry (MissionManager 멤버, 선언은 mission_manager.hpp). 어느 Task 든 실패하면 Fail 로 온다.
//   Fail / CLASSIFY_FAILURE  실패 원인·재시도 횟수 판단 (RetryBook: 같은 목표 실패 횟수, 한도 넘으면 이번 회차에서 제외),
//                            빈손 실패면 든 상태 해제. 바퀴 정지·Nav2/팔 취소. 들어간 호출 안에서 바로 Retry 로
//   Retry / SAFE_ARM         (VLA 창 뒤면 팔이 멈춘 다음) 팔 HOME (든 채면 CARRY)
//   Retry / SELECT_RETRY     다음 시도 준비: 목표가 카메라 시야 밖(standoff 보다 가까움)이면 물러난다. 지금은 항상 Search
// Retry 성공 → (한도 ? COMPLETE : Search). 실패 (팔 HOME 실패·odom 끊김·물러나기 실패) → ERROR (사람 확인).
#include "mission_manager.hpp"

namespace recycle_mission
{

// ---------------- Fail ----------------
// 원인 판단은 기다릴 것이 없어 들어간 호출 안에서 끝내고 Retry 로 간다 (finish → enter_task(RETRY)).
// 바퀴 정지·Nav2/팔 취소도 여기서 (실패 직후 같은 tick)
void MissionManager::enter_fail()
{
  set_action(Action::CLASSIFY_FAILURE, fail_reason_);
  classify_failure();
  motion_.clear();
  request_stop();
  cancel_nav();
  cancel_arm();
  // 팔 서버가 빈손을 확인한 실패(놓기 전 빈손·들어 올린 뒤 빈손 등)면 더는 들고 있지 않다
  if (picked_ && (fail_reason_.find("빈손") != std::string::npos ||
    fail_reason_.find("떨어뜨림") != std::string::npos))
  {
    set_picked(false);
  }
  finish(true, fail_stage_);
}

// ---------------- Retry ----------------
void MissionManager::enter_retry()
{
  set_action(Action::SAFE_ARM, fail_reason_);  // 상태 메시지는 실패 사유 그대로
  ArmTask::Goal g;
  // 물체를 든 채로 HOME(정면)으로 접으면 매달린 물체가 LiDAR 앞을 가린다 → 옆 운반 자세 유지
  g.task = picked_ ? ArmTask::Goal::CARRY : ArmTask::Goal::HOME;
  if (retry_after_vla(g)) {
    return;
  }
  retry_settling_ = false;
  send_arm(g);
}

// 실패한 목표의 재시도 기록. 같은 목표가 max_retries 를 넘게 실패하거나 제외(exclude)되면 남긴 목표로 센다
void MissionManager::classify_failure()
{
  const bool vlm_rejected = fail_vlm_rejected_;
  fail_vlm_rejected_ = false;
  if (!target_valid_) {
    return;
  }
  const int n = retries_.record_failure(target_.cls, target_.p);
  if (n > (1 << 19)) {  // retries_.exclude 로 이미 제외됨
    RCLCPP_WARN(get_logger(), "%s (%.2f, %.2f) 제외 (재시도해도 같은 이유)", target_.cls.c_str(), target_.p.x,
      target_.p.y);
    if (!vlm_rejected) {  // 갈 수 없는 자세 등으로 남김 (VLM 이 대상 아님으로 거른 것은 올바른 제외)
      ++remaining_;
    }
  } else if (n > p_.select.max_retries) {
    ++remaining_;
    RCLCPP_WARN(get_logger(), "%s (%.2f, %.2f) %d 회 실패 → 이번 미션에서 제외", target_.cls.c_str(),
      target_.p.x, target_.p.y, n);
  } else {
    RCLCPP_INFO(get_logger(), "%s (%.2f, %.2f) 실패 %d/%d 회 (%s) — 다시 시도 가능", target_.cls.c_str(), target_.p.x,
      target_.p.y, n, p_.select.max_retries + 1, fail_stage_.c_str());
  }
}

// VLA 창 뒤면 팔이 멈춘 다음에 HOME/CARRY
bool MissionManager::retry_after_vla(const ArmTask::Goal & g)
{
  if (!vla_->settle_pending()) {
    return false;
  }
  retry_goal_ = g;
  retry_settling_ = true;
  return true;
}

// 팔 HOME 이 끝난 뒤에만 바퀴를 움직인다. 목표가 카메라 시야 밖(standoff 보다 가까움)이면
// 물체를 바라보며 standoff 거리로 물러나 다음 Search 에서 다시 보이게 한다 (항상 전진 주행).
void MissionManager::tick_retry()
{
  if (retry_settling_) {
    if (vla_settled()) {
      retry_settling_ = false;
      send_arm(retry_goal_);
    }
    return;
  }
  if (action_ == Action::SAFE_ARM) {
    bool ok = false;
    std::string msg;
    if (!poll_arm("팔 HOME", ok, msg)) {
      return;
    }
    if (!ok) {
      finish(false, msg);
      return;
    }
    set_action(Action::SELECT_RETRY, msg);
    // odom 이 끊긴 채로 Search 로 돌아가면 Search 가 다시 odom 끊김으로 실패해 Retry ↔ Search 를 끝없이 돈다
    // → 복구 실패로 멈춘다 (ERROR)
    if (!odom_fresh()) {
      finish(false, "팔 정리 후에도 " + odom_lost());
      return;
    }
    if (!target_valid_ || distance(position(*pose_), target_.p) >= p_.standoff_m - p_.go.position_tolerance) {
      finish(true, msg);
      return;
    }
    const Pose2d g = verify_pose(*pose_, target_.p, p_.standoff_m, 1e9);
    start_motion({Segment{g, false, p_.front_half_angle_deg * kDeg}});
    return;
  }
  std::string why;
  switch (tick_motion(why)) {
    case MoveResult::DONE: finish(true, "HOME 후 목표에서 물러남"); break;
    case MoveResult::FAILED: finish(false, "물러나기 실패: " + why); break;
    default: break;
  }
}

}  // namespace recycle_mission

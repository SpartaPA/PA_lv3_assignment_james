// Task Fail · Retry (MissionMaster 멤버, 선언은 mission_master.hpp). 어느 Task 든 실패하면 Fail 로 온다.
//   Fail / CLASSIFY_FAILURE  실패 원인·재시도 횟수 판단 (RetryBook: 같은 목표 실패 횟수, 한도 넘으면 이번 회차에서 제외),
//                            빈손 실패면 든 상태 해제. 하위 Master goal 취소. 들어간 호출 안에서 바로 Retry 로
//   Retry / SAFE_ARM         control_master Recover: (VLA 창 뒤면 팔이 멈춘 다음) 팔 HOME (든 채면 CARRY_IF_HOLDING)
//   Retry / SELECT_RETRY     control_master Recover: 목표가 카메라 시야 밖(standoff 보다 가까움)이면 물러난다. 지금은 항상 Search
//                            (원인별 재시작 선택 RetryPolicy 는 지금처럼 항상 SEARCH — FailureCode 는 결과에 남아 다음에 쓸 수 있다)
// Retry 성공 → (한도 ? COMPLETE : Search). 실패 (팔 HOME 실패·odom 끊김·물러나기 실패) → ERROR (사람 확인).
#include "mission_master.hpp"

namespace recycle_mission
{

// ---------------- Fail ----------------
// 원인 판단은 기다릴 것이 없어 들어간 호출 안에서 끝내고 Retry 로 간다 (finish → enter_task(RETRY)).
// 하위 Master goal 취소도 여기서 (실패 직후 같은 tick, control 은 cancel 받는 즉시 바퀴 0)
void MissionMaster::enter_fail()
{
  set_action(Action::CLASSIFY_FAILURE, fail_reason_);
  classify_failure();
  cancel_control();
  // 팔 서버가 빈손을 확인한 실패(놓기 전 빈손·들어 올린 뒤 빈손·운반 중 떨어뜨림 등)면 더는 들고 있지 않다
  if (picked_ && (fail_reason_.find("빈손") != std::string::npos ||
    fail_reason_.find("떨어뜨림") != std::string::npos))
  {
    set_picked(false);
  }
  finish(true, fail_stage_);
}

// ---------------- Retry ----------------
void MissionMaster::enter_retry()
{
  set_action(Action::SAFE_ARM, fail_reason_);  // 상태 메시지는 실패 사유 그대로
  RecoverA::Goal g;
  fill_master_goal(g);
  // 물체를 든 채로 HOME(정면)으로 접으면 매달린 물체가 LiDAR 앞을 가린다 → 옆 운반 자세 유지
  g.arm_pose = picked_ ? RecoverA::Goal::CARRY_IF_HOLDING : RecoverA::Goal::HOME;
  if (target_valid_) {
    g.backoff_target.header.frame_id = p_.odom_frame;
    g.backoff_target.header.stamp = now();
    g.backoff_target.point.x = target_.p.x;
    g.backoff_target.point.y = target_.p.y;
  }
  g.standoff_m = p_.standoff_m;
  recover_client_->send(g, p_.master_lease_s, p_.control_goal_timeout_s,
    [this](const RecoverA::Feedback & fb) {on_control_feedback(fb.step, fb.detail, true);});
}

// 실패한 목표의 재시도 기록. 같은 목표가 max_retries 를 넘게 실패하거나 제외(exclude)되면 남긴 목표로 센다
void MissionMaster::classify_failure()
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

// control_master Recover 결과: 든 상태를 arm_task_server 값으로 맞추고 (R9 carrying 이 어긋나지 않게) 끝
void MissionMaster::tick_retry()
{
  const auto r = recover_client_->poll();
  if (!r) {
    return;
  }
  log_record_lines(r->record_lines);
  if (r->code != recycle_interfaces::msg::FailureCode::INVALID_GOAL || r->success) {
    set_picked(r->holding);
  }
  if (r->success) {
    finish(true, r->reason);
    return;
  }
  fail_at(r->failed_step, r->reason);
}

}  // namespace recycle_mission

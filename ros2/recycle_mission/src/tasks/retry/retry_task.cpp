#include "tasks/retry/retry_task.hpp"

namespace recycle_mission
{

void RetryTask::enter()
{
  c_.ops.set_action(Action::SAFE_ARM, c_.failure.reason);  // 상태 메시지는 실패 사유 그대로
  RecoverA::Goal g;
  c_.fill(g);
  // 물체를 든 채로 HOME(정면)으로 접으면 매달린 물체가 LiDAR 앞을 가린다 → 옆 운반 자세 유지.
  // ERROR 전 팔 안전 자세는 CARRY_IF_HOLDING (control 이 /manipulation/holding 으로 빈손이 확실하면 HOME)
  const bool to_error = c_.retry_target == RetryTarget::ERROR;
  g.arm_pose = c_.picked || to_error ? RecoverA::Goal::CARRY_IF_HOLDING : RecoverA::Goal::HOME;
  // 물러나기는 다음 Search 에서 그 물체를 다시 보려고. 수거함 앞에서 다시 놓기·수거함으로 다시 가기·ERROR 전에는 안 함
  if (c_.target_valid && (c_.retry_target == RetryTarget::SEARCH || c_.retry_target == RetryTarget::PICK)) {
    g.backoff_target.header.frame_id = c_.p.odom_frame;
    g.backoff_target.header.stamp = c_.node.now();
    g.backoff_target.point.x = c_.target.p.x;
    g.backoff_target.point.y = c_.target.p.y;
  }
  g.standoff_m = c_.p.standoff_m;
  c_.recover->send(g, c_.p.master_lease_s, c_.p.control_goal_timeout_s,
    [this](const RecoverA::Feedback & fb) {c_.ops.on_control_feedback(fb.step, fb.detail, true);});
}

// control_master Recover 결과: 든 상태를 arm_task_server 값으로 맞추고 (R9 carrying 이 어긋나지 않게) 끝
std::optional<TaskResult> RetryTask::tick()
{
  const auto r = c_.recover->poll();
  if (!r) {
    return std::nullopt;
  }
  for (const auto & l : r->record_lines) {
    c_.ops.log_line(l);
  }
  if (r->success || !r->steps.empty()) {  // 서버가 실제로 돌린 결과 (거부·시간 초과로 만든 결과가 아님)
    c_.picked = r->holding;
  }
  if (r->success) {
    const RetryTarget t = after_recover(c_.retry_target, c_.picked, c_.target_valid);
    if (t != c_.retry_target) {
      RCLCPP_WARN(c_.node.get_logger(), "Recover 뒤 %s: 다시 할 Task %s → %s", c_.picked ? "들고 있음" : "빈손",
        to_string(c_.retry_target), to_string(t));
      c_.retry_target = t;
      c_.rec.note_retry(t);
    }
    return TaskResult::ok(r->reason);
  }
  return TaskResult::fail(r->reason, r->code, r->failed_step);
}

}  // namespace recycle_mission

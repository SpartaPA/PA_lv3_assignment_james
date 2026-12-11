#include "tasks/fail/fail_task.hpp"

namespace recycle_mission
{

void FailTask::enter()
{
  auto & f = c_.failure;
  c_.ops.set_action(Action::CLASSIFY_FAILURE, f.reason);
  // 팔 계획이 도달 불가 (IK 해 없음) 면 같은 물체를 다시 집어도 같다 → 이번 미션에서 제외하고 다시 찾기
  const bool unreachable = f.task == Task::PICK && arm_unreachable(f.reason);
  if (unreachable && c_.target_valid) {
    RCLCPP_WARN(c_.node.get_logger(), "팔 도달 불가 (%s) — %s (%.2f, %.2f) 를 제외", f.reason.c_str(),
      c_.target.cls.c_str(), c_.target.p.x, c_.target.p.y);
    c_.retries.exclude(c_.target.cls, c_.target.p);
  }
  const int n = classify();
  // 팔 서버가 빈손을 확인한 실패 (놓기 전 빈손·들어 올린 뒤 빈손·운반 중 떨어뜨림 등) 면 더는 들고 있지 않다
  if (c_.picked && (f.code == fc::GRASP_EMPTY || f.code == fc::DROPPED || (f.holding && !*f.holding) ||
    f.reason.find("빈손") != std::string::npos || f.reason.find("떨어뜨림") != std::string::npos))
  {
    c_.picked = false;
  }
  // 실패 직후 든 상태: 서버 결과가 알려 주면 그 값, 아니면 지금 믿는 값
  const bool holding = f.holding.value_or(c_.picked);
  RetryInput in;
  in.enabled = c_.p.retry_policy_enabled;
  in.task = f.task;
  in.action = f.action;
  in.code = f.code;
  in.holding = holding;
  in.target_valid = c_.target_valid;
  in.target_failures = n;
  in.max_retries = c_.p.select.max_retries;
  in.place_retries = c_.place_retries;
  in.arm_unreachable = unreachable;
  c_.retry_target = retry_policy(in);
  ++c_.fails_in_row;
  if (c_.p.max_fails_in_row > 0 && c_.fails_in_row >= c_.p.max_fails_in_row && c_.retry_target != RetryTarget::ERROR) {
    RCLCPP_WARN(c_.node.get_logger(), "수거 성공 없이 %d 번 연속 실패 → 멈춤 (마지막: %s)", c_.fails_in_row, f.reason.c_str());
    c_.ops.set_message("연속 실패 " + std::to_string(c_.fails_in_row) + " 번 → 멈춤: " + f.reason);
    c_.retry_target = RetryTarget::ERROR;
  }
  // ERROR 로 가기 전 팔 안전 자세 (Recover CARRY_IF_HOLDING, 물러나기 없음) — E-stop 아님 + control 이 살아 있을 때 한 번
  const auto control_lost = c_.ops.control_lost();
  c_.recover_before_error = c_.retry_target == RetryTarget::ERROR &&
    recover_before_error(f.code, !control_lost.has_value());
  if (c_.retry_target == RetryTarget::PLACE) {
    ++c_.place_retries;
  }
  c_.rec.note_retry(c_.retry_target);
  RCLCPP_INFO(c_.node.get_logger(), "재시도 정책: %s 실패 [%s]%s → %s%s", f.stage.c_str(),
    failure_code_name(f.code).empty() ? "code 없음" : failure_code_name(f.code).c_str(), holding ? " (들고 있음)" : "",
    to_string(c_.retry_target), c_.p.retry_policy_enabled ? "" : " (retry_policy.enabled=false: 항상 SEARCH)");
  if (c_.retry_target == RetryTarget::ERROR) {
    if (c_.recover_before_error) {
      RCLCPP_WARN(c_.node.get_logger(), "ERROR 전에 팔 안전 자세 (Recover CARRY_IF_HOLDING, 물러나기 없음) 를 한 번 시도");
    } else {
      RCLCPP_WARN(c_.node.get_logger(), "팔 안전 자세 없이 ERROR (%s)", f.code == fc::SAFETY_STOP ? "E-stop" :
        control_lost ? control_lost->c_str() : "");
    }
  }
  c_.cancel_control();
  end_later(TaskResult::ok(f.stage));
}

// 실패한 목표의 재시도 기록. 같은 목표가 max_retries 를 넘게 실패하거나 제외(exclude)되면 남긴 목표로 센다
int FailTask::classify()
{
  const bool vlm_rejected = c_.failure.vlm_rejected;
  c_.failure.vlm_rejected = false;
  if (!c_.target_valid) {
    return 0;
  }
  const auto & t = c_.target;
  const int n = c_.retries.record_failure(t.cls, t.p);
  if (n > (1 << 19)) {  // retries.exclude 로 이미 제외됨
    RCLCPP_WARN(c_.node.get_logger(), "%s (%.2f, %.2f) 제외 (재시도해도 같은 이유)", t.cls.c_str(), t.p.x, t.p.y);
    if (!vlm_rejected) {  // 갈 수 없는 자세 등으로 남김 (VLM 이 대상 아님으로 거른 것은 올바른 제외)
      ++c_.remaining;
    }
  } else if (n > c_.p.select.max_retries) {
    ++c_.remaining;
    RCLCPP_WARN(c_.node.get_logger(), "%s (%.2f, %.2f) %d 회 실패 → 이번 미션에서 제외", t.cls.c_str(), t.p.x, t.p.y, n);
    if (c_.failure.task == Task::PICK && !vlm_rejected) {
      // Odom drift can move the same physical item outside retry_match_radius.
      // After the physical pick budget is exhausted, skip this class so the
      // mission can attempt another item instead of selecting it again.
      c_.retries.exclude_class(t.cls);
    }
  } else {
    RCLCPP_INFO(c_.node.get_logger(), "%s (%.2f, %.2f) 실패 %d/%d 회 (%s) — 다시 시도 가능", t.cls.c_str(), t.p.x, t.p.y,
      n, c_.p.select.max_retries + 1, c_.failure.stage.c_str());
  }
  return n;
}

}  // namespace recycle_mission

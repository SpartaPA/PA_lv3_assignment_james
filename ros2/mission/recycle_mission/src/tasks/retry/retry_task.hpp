// RetryTask (Task RETRY): control_master Recover 로 다시 할 수 있는 상태를 만든다.
//   SAFE_ARM      (VLA 창 뒤면 팔이 멈춘 다음) 팔 HOME (든 채면 CARRY_IF_HOLDING)
//   SELECT_RETRY  목표가 카메라 시야 밖 (standoff 보다 가까움) 이면 물러난다 — retry_target 이 PLACE (수거함 앞에서 한 번 더
//                 놓기) 면 물러나지 않는다
// Recover 결과의 holding 으로 든 상태를 맞춘 뒤 retry_target 을 확정 (after_recover: PLACE 인데 빈손 → SEARCH 등).
// 성공 → (한도 ? COMPLETE : retry_target (SEARCH | PICK | PLACE)). 실패 (팔 HOME 실패·odom 끊김·물러나기 실패) → ERROR.
#pragma once

#include "tasks/task_base.hpp"

namespace recycle_mission
{

class RetryTask : public TaskBase
{
public:
  using TaskBase::TaskBase;
  Task id() const override { return Task::RETRY; }
  void cancel() override { c_.recover->cancel(); }

protected:
  void enter() override;
  std::optional<TaskResult> tick() override;
};

}  // namespace recycle_mission

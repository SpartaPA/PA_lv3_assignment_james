// FailTask (Task FAIL) / CLASSIFY_FAILURE: 어느 Task 든 실패하면 온다 (팀 설계 문서 4.7).
//   1. 재시도 기록 (RetryBook: 같은 목표 실패 횟수, max_retries 를 넘거나 제외되면 남긴 목표로 셈)
//   2. RetryPolicy: 실패한 Task·Action·FailureCode·든 상태로 retry_target (SEARCH | PICK | PLACE | ERROR) 을 정한다
//      (mission_logic retry_policy, 표는 거기 주석·docs/mission_spec_v1.md). retry_policy.enabled=false 면 항상 SEARCH
//   3. 하위 Master goal 취소, 빈손 실패면 든 상태 해제
// 기다릴 것이 없어 들어간 호출 안에서 끝난다 (→ RETRY, retry_target 이 ERROR 면 → ERROR).
#pragma once

#include "tasks/task_base.hpp"

namespace recycle_mission
{

class FailTask : public TaskBase
{
public:
  using TaskBase::TaskBase;
  Task id() const override { return Task::FAIL; }

protected:
  void enter() override;
  std::optional<TaskResult> tick() override { return std::nullopt; }

private:
  int classify();  // RetryBook 기록. 이 목표의 누적 실패 수 (대상 없음 = 0)
};

}  // namespace recycle_mission

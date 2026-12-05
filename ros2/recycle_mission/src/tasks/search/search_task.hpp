// SearchTask (Task SEARCH):
//   DETECT_ITEMS (방향마다 perception SearchObject OBSERVE, 사이에 control Drive(HEADING) 제자리 회전)
//   → ESTIMATE_POSE (관측 묶음 수) → SELECT_TARGET (SearchObject SELECT: 규칙 또는 VLM 선택·보류).
// 관측 병합·대상 선택은 perception_master (SearchServer), 회전은 control_master (DriveServer). Perception 은 Control 을
// 직접 부르지 않는다 — 이 Task 가 OBSERVE ↔ HEADING 을 search 위치 수만큼 번갈아 부른다.
// 결과: 대상 고름 → OK (사이클 열림), 목표 없음 → OK(target_found=false), VLM 보류 → ABORT(HELD), 그 밖 → FAIL.
// 수거함 위치 준비는 Task 가 아니라 IDLE→RUN 시작 처리 안 (MissionMaster::start_mission).
#pragma once

#include "tasks/task_base.hpp"

namespace recycle_mission
{

class SearchTask : public TaskBase
{
public:
  using TaskBase::TaskBase;
  Task id() const override { return Task::SEARCH; }
  void cancel() override;

protected:
  void enter() override;
  std::optional<TaskResult> tick() override;

private:
  void send_observe(bool reset);
  void begin_select();
  std::optional<TaskResult> on_select_result(const SearchObjectA::Result & r);
  TaskResult select_and_finish(const SearchObjectA::Result & r);

  int index_ = 0;
  int positions_ = 1;
  bool turning_ = false;  // DETECT_ITEMS: false = 멈춰서 관측 (SearchObject OBSERVE), true = Drive(HEADING)
  unsigned clusters_ = 0;  // 마지막 OBSERVE 결과의 관측 묶음 수
};

}  // namespace recycle_mission

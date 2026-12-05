// PickTask (Task PICK). Action 을 위에서 아래로:
//   CONFIRM_TARGET        perception_master ObserveCheck(TARGET): 재관측 (위치 흔들림) + VLM 종류 확인 (use_vlm).
//                         결과의 refined 로 목표 위치를 갱신. VLM 거부면 이번 회차에서 제외 (대상 지정 수거면 정지)
//   ALIGN_BASE …          control_master Pick: ALIGN_BASE → [인터록] → MOVE_ARM_TO_PREGRASP (VLA 창 또는 계산 접근)
//   CHECK_GRASP_SUCCESS   → APPROACH_OBJECT → CLOSE_GRIPPER → LIFT_OBJECT → CHECK_GRASP_SUCCESS (feedback.step 그대로 표시)
// Pick goal 에 클래스 파지 설정 (grasp_cell·grasp_height_m·approach_pitch·grasp_inward_m·final_pre_m) 과 회차의 VLA 사용을 싣는다.
// VLA 기록 줄 (vla_approach·vla_settle) 은 result.record_lines 를 회차 기록에, 연습 회차 계산 접근 대신은 개입으로 남긴다.
// (취소된 Pick 의 기록 줄은 MissionMaster 가 지난 goal 결과로 받아 남긴다.)
// Retry 가 같은 물체로 다시 (retry_policy PICK) 와도 CONFIRM_TARGET (재관측) 부터.
// 어느 Action 이든 실패 → Fail (fail_stage "Pick/<ACTION>", FailureCode: VLA_FAILED · ARM_FAILED · GRASP_EMPTY …).
#pragma once

#include "tasks/task_base.hpp"

namespace recycle_mission
{

class PickTask : public TaskBase
{
public:
  using TaskBase::TaskBase;
  Task id() const override { return Task::PICK; }
  void cancel() override;

protected:
  void enter() override;
  std::optional<TaskResult> tick() override;

private:
  std::optional<TaskResult> tick_confirm_target();
  void begin_pick(const std::string & note);
};

// Pick 결과의 VLA 기록 줄·개입을 회차에 남긴다 (정상 결과와 취소된 goal 결과 둘 다)
void record_pick_result(MissionContext & c, const PickA::Result & r);

}  // namespace recycle_mission

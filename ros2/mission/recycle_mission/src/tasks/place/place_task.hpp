// PlaceTask (Task PLACE). Action 을 위에서 아래로:
//   MOVE_ARM_TO_PLACE_POSE · OPEN_GRIPPER · RETRACT_ARM  control_master Place (팔 PLACE 하나, feedback.step 그대로 표시)
//   CHECK_RELEASE_SUCCESS  Place 결과 ("놓음") → 빈손 상태.
//                          팔 결과는 거두기까지 끝난 뒤 오므로 설계 문서 순서(OPEN_GRIPPER 다음)와 달리 RETRACT_ARM 다음
//   CONFIRM_IN_BIN  수거 확인 (verify_method): 보는 자세로 가기는 control_master Drive(VIEW)
//                   (spot_empty = 원위치를 바라보는 거리 [verify_min, verify_max], bin_region = bin_verify_pose (map) → AMCL 재보정),
//                   관측 판정은 perception_master ObserveCheck(SPOT_EMPTY | IN_BIN). 표시는 CONFIRM_IN_BIN 그대로
// 성공 → 사이클 성공 → (한도 ? COMPLETE : Search). 실패 → Fail (fail_stage "Place/<ACTION>").
// 팔 실패인데 아직 들고 있으면 retry_policy 가 PLACE 를 한 번 더 고른다 (그 자리에서, Retry 는 물러나지 않음).
#pragma once

#include "tasks/task_base.hpp"

namespace recycle_mission
{

class PlaceTask : public TaskBase
{
public:
  using TaskBase::TaskBase;
  Task id() const override { return Task::PLACE; }
  void cancel() override;

protected:
  void enter() override;
  std::optional<TaskResult> tick() override;

private:
  // CONFIRM_IN_BIN 안 단계 (MOVE = control Drive(VIEW), OBSERVE = perception ObserveCheck)
  enum class VerifyPhase { MOVE, OBSERVE };
  void begin_confirm_in_bin(const std::string & note);
  std::optional<TaskResult> tick_confirm_in_bin();
  void send_confirm_in_bin();

  VerifyPhase phase_ = VerifyPhase::MOVE;
};

}  // namespace recycle_mission

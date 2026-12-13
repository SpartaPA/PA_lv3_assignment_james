#include "tasks/pick/pick_task.hpp"

#include "recycle_mission_core/logic/vla_approach_logic.hpp"

namespace recycle_mission
{

namespace
{
constexpr double kDeg = M_PI / 180.0;
}

void record_pick_result(MissionContext & c, const PickA::Result & r)
{
  for (const auto & l : r.record_lines) {
    c.ops.log_line(l);
  }
  if (!r.intervention_kind.empty()) {  // 연습 회차: VLA 대신 계산 접근 = 개입 (자율 성공에서 뺀다)
    c.ops.add_intervention(r.intervention_kind, r.intervention_reason, kVlaFailStage);
    RCLCPP_INFO(c.node.get_logger(), "Pick: 계산 접근으로 대신 (개입 %s): %s", r.intervention_kind.c_str(),
      r.intervention_reason.c_str());
  }
}

void PickTask::enter()
{
  if (!c_.p.pick_confirm_target) {
    begin_pick("재관측 건너뜀 (pick_confirm_target false, 근처 다시 보기 위치로 집음)");
    return;
  }
  c_.ops.set_action(Action::CONFIRM_TARGET);
  ObserveCheckA::Goal g;
  c_.fill(g);
  g.mode = ObserveCheckA::Goal::TARGET;
  g.target = c_.object_target();
  g.requested = c_.only;
  c_.check->send(g, c_.p.master_lease_s, c_.p.perception_goal_timeout_s,
    [this](const ObserveCheckA::Feedback & fb) {c_.ops.on_perception_feedback(fb.step, fb.detail);});
}

void PickTask::cancel()
{
  c_.check->cancel();
  c_.pick->cancel();
}

std::optional<TaskResult> PickTask::tick()
{
  if (c_.ops.action() == Action::CONFIRM_TARGET) {
    return tick_confirm_target();
  }
  const auto r = c_.pick->poll();
  if (!r) {
    return std::nullopt;
  }
  record_pick_result(c_, *r);
  if (r->success) {
    c_.ops.set_action(Action::CHECK_GRASP_SUCCESS);
    c_.picked = true;  // 든 채 이동: Drive carrying (control: 넓은 footprint·느린 속도), Retry 는 HOME 대신 CARRY
    return TaskResult::ok(r->reason);
  }
  TaskResult f = TaskResult::fail(r->reason, r->code, r->failed_step);
  if (!r->steps.empty()) {  // 서버가 실제로 돌린 goal 의 결과 (거부·시간 초과로 만든 결과가 아님)
    f.holding = r->holding;
  }
  return f;
}

// ---------------- CONFIRM_TARGET (perception_master ObserveCheck TARGET) ----------------
// 재관측 평균으로 목표 위치를 갱신하고, VLM 이 거부하면 이번 회차에서 제외한다.
std::optional<TaskResult> PickTask::tick_confirm_target()
{
  const auto r = c_.check->poll();
  if (!r) {
    return std::nullopt;
  }
  if (r->refined_valid) {
    const auto & p = r->refined.pose.pose.position;
    c_.target.p = Vec2{p.x, p.y};
    c_.target.z = p.z;
  }
  if (r->success) {
    if (!r->vlm_answer.empty()) {
      RCLCPP_INFO(c_.node.get_logger(), "VLM 판단 통과: 요청 %s, 답 %s", c_.target.cls.c_str(), r->vlm_answer.c_str());
    }
    begin_pick(r->reason);
    return std::nullopt;
  }
  if (r->code != fc::VLM_REJECTED) {
    if (r->code == fc::VLM_ERROR && !r->vlm_answer.empty()) {
      RCLCPP_INFO(c_.node.get_logger(), "VLM 판단 거부: 요청 %s, 답 %s", c_.target.cls.c_str(), r->vlm_answer.c_str());
    }
    return TaskResult::fail(r->reason, r->code);  // 위치 흔들림·프레임 부족·VLM 판단 불가 (재시도 가능)
  }
  RCLCPP_INFO(c_.node.get_logger(), "VLM 판단 거부: 요청 %s, 답 %s", c_.target.cls.c_str(), r->vlm_answer.c_str());
  c_.retries.exclude(c_.target.cls, c_.target.p);
  if (!c_.only.empty()) {
    // 대상 지정 수거: 요청한 물건이라는 확인이 안 되면 집지 않고 멈춰 다시 묻는다.
    // 재관측 뒤 VLM 확인 불일치 = 자율 확인 실패 → 회차 결과 fail (원인은 reason·fail_stage=Pick/CONFIRM_TARGET).
    // hold 는 VLM 이 대상 선택 단계에서 보류한 경우용 (Search/SELECT_TARGET)
    const std::string ask = "확인 실패: 요청 " + c_.target.cls + ", VLM 답 " + r->vlm_answer +
      " — 집지 않고 정지. 다시 지시해 주세요";
    RCLCPP_WARN(c_.node.get_logger(), "%s", ask.c_str());
    return TaskResult::abort(RunEnd::FAILED, ask, ask);
  }
  TaskResult f = TaskResult::fail(r->reason, fc::VLM_REJECTED);
  f.vlm_rejected = true;
  return f;
}

// ---------------- ALIGN_BASE … CHECK_GRASP_SUCCESS (control_master Pick) ----------------
void PickTask::begin_pick(const std::string & note)
{
  c_.ops.set_action(Action::ALIGN_BASE, note);
  const ClassParams & cp = *c_.p.find(c_.target.cls);
  PickA::Goal g;
  c_.fill(g);
  g.target = c_.object_target();
  g.grasp_cell.x = cp.grasp_cell.x;
  g.grasp_cell.y = cp.grasp_cell.y;
  g.grasp_height_m = cp.grasp_height_m;
  g.approach_pitch_rad = cp.approach_pitch_deg * kDeg;
  g.grasp_inward_m = cp.grasp_inward_m;
  g.align_pre_m = c_.p.final_pre_m;
  g.use_vla = c_.vla_on;
  g.run_kind = c_.run.meta().run_kind;
  g.instruction = c_.run.instruction().text;
  c_.pick->send(g, c_.p.master_lease_s, c_.p.control_goal_timeout_s,
    [this](const PickA::Feedback & fb) {c_.ops.on_control_feedback(fb.step, fb.detail, true);});
}

}  // namespace recycle_mission

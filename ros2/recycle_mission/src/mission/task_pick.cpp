// Task Pick (MissionMaster 멤버, 선언은 mission_master.hpp). Action 을 위에서 아래로:
//   CONFIRM_TARGET        perception_master ObserveCheck(TARGET): 재관측 (위치 흔들림) + VLM 종류 확인 (use_vlm).
//                         결과의 refined 로 목표 위치를 갱신. VLM 거부면 이번 회차에서 제외 (대상 지정 수거면 정지)
//   ALIGN_BASE …          control_master Pick: ALIGN_BASE → [인터록] → MOVE_ARM_TO_PREGRASP (VLA 창 또는 계산 접근)
//   CHECK_GRASP_SUCCESS   → APPROACH_OBJECT → CLOSE_GRIPPER → LIFT_OBJECT → CHECK_GRASP_SUCCESS (feedback.step 그대로 표시)
// Pick goal 에 클래스 파지 설정 (grasp_cell·grasp_height_m·approach_pitch·grasp_inward_m·final_pre_m) 과 회차의 VLA 사용을 싣는다.
// VLA 기록 줄 (vla_approach·vla_settle) 은 result.record_lines 를 회차 기록에, 연습 회차 계산 접근 대신은 개입으로 남긴다.
// 어느 Action 이든 실패 → Fail → Retry (fail_stage "Pick/<ACTION>").
#include "mission_master.hpp"

#include <cmath>
#include <ctime>

#include "recycle_mission/vla_approach_logic.hpp"

namespace recycle_mission
{

void MissionMaster::enter_pick()
{
  set_action(Action::CONFIRM_TARGET);
  ObserveCheck::Goal g;
  fill_master_goal(g);
  g.mode = ObserveCheck::Goal::TARGET;
  g.target = object_target();
  g.requested = only_;
  check_client_->send(g, p_.master_lease_s, p_.perception_goal_timeout_s,
    [this](const ObserveCheck::Feedback & fb) {on_perception_feedback(fb.step, fb.detail);});
}

void MissionMaster::tick_pick()
{
  if (action_ == Action::CONFIRM_TARGET) {
    tick_confirm_target();
    return;
  }
  const auto r = pick_client_->poll();
  if (!r) {
    return;
  }
  log_record_lines(r->record_lines);
  if (!r->intervention_kind.empty()) {  // 연습 회차: VLA 대신 계산 접근 = 개입 (자율 성공에서 뺀다)
    const Intervention iv{now().seconds(), wall_iso(std::time(nullptr)), r->intervention_kind, r->intervention_reason,
      kVlaFailStage};
    run_.add_intervention(iv);
    log_line(run_.intervention_json(iv));
    RCLCPP_INFO(get_logger(), "%s: 계산 접근으로 대신 (개입 %s): %s", where().c_str(), r->intervention_kind.c_str(),
      r->intervention_reason.c_str());
  }
  if (r->success) {
    set_action(Action::CHECK_GRASP_SUCCESS);
    set_picked(true);  // 든 채 이동: Drive carrying (control: 넓은 footprint·느린 속도), Retry 는 HOME 대신 CARRY
    finish(true, r->reason);
    return;
  }
  fail_at(r->failed_step, r->reason);
}

// ---------------- CONFIRM_TARGET (perception_master ObserveCheck TARGET) ----------------
// 재관측 평균으로 목표 위치를 갱신하고, VLM 이 거부하면 이번 회차에서 제외한다.
void MissionMaster::tick_confirm_target()
{
  using Code = recycle_interfaces::msg::FailureCode;
  const auto r = check_client_->poll();
  if (!r) {
    return;
  }
  if (r->refined_valid) {
    const auto & p = r->refined.pose.pose.position;
    target_.p = Vec2{p.x, p.y};
    target_.z = p.z;
  }
  if (r->success) {
    if (!r->vlm_answer.empty()) {
      RCLCPP_INFO(get_logger(), "VLM 판단 통과: 요청 %s, 답 %s", target_.cls.c_str(), r->vlm_answer.c_str());
    }
    begin_pick(r->reason);
    return;
  }
  if (r->code != Code::VLM_REJECTED) {
    if (r->code == Code::VLM_ERROR && !r->vlm_answer.empty()) {
      RCLCPP_INFO(get_logger(), "VLM 판단 거부: 요청 %s, 답 %s", target_.cls.c_str(), r->vlm_answer.c_str());
    }
    finish(false, r->reason);  // 위치 흔들림·프레임 부족·VLM 판단 불가 (재시도 가능)
    return;
  }
  RCLCPP_INFO(get_logger(), "VLM 판단 거부: 요청 %s, 답 %s", target_.cls.c_str(), r->vlm_answer.c_str());
  retries_.exclude(target_.cls, target_.p);
  if (!only_.empty()) {
    // 대상 지정 수거: 요청한 물건이라는 확인이 안 되면 집지 않고 멈춰 다시 묻는다
    const std::string ask = "확인 실패: 요청 " + target_.cls + ", VLM 답 " + r->vlm_answer +
      " — 집지 않고 정지. 다시 지시해 주세요";
    RCLCPP_WARN(get_logger(), "%s", ask.c_str());
    // 재관측 뒤 VLM 확인 불일치 = 자율 확인 실패 → 회차 결과 fail (원인은 reason·fail_stage=Pick/CONFIRM_TARGET).
    // hold 는 VLM 이 대상 선택 단계에서 보류한 경우용 (Search/SELECT_TARGET)
    abort_mission(ask, RunEnd::FAILED);
    message_ = ask;
    publish_status();
    return;
  }
  vlm_rejected_ = true;
  finish(false, r->reason);
}

// ---------------- ALIGN_BASE … CHECK_GRASP_SUCCESS (control_master Pick) ----------------
void MissionMaster::begin_pick(const std::string & note)
{
  set_action(Action::ALIGN_BASE, note);
  const ClassParams & cp = *p_.find(target_.cls);
  PickA::Goal g;
  fill_master_goal(g);
  g.target = object_target();
  g.grasp_cell.x = cp.grasp_cell.x;
  g.grasp_cell.y = cp.grasp_cell.y;
  g.grasp_height_m = cp.grasp_height_m;
  g.approach_pitch_rad = cp.approach_pitch_deg * kDeg;
  g.grasp_inward_m = cp.grasp_inward_m;
  g.align_pre_m = p_.final_pre_m;
  g.use_vla = vla_on_;
  g.run_kind = run_.meta().run_kind;
  g.instruction = run_.instruction().text;
  pick_client_->send(g, p_.master_lease_s, p_.control_goal_timeout_s,
    [this](const PickA::Feedback & fb) {on_control_feedback(fb.step, fb.detail, true);});
}

}  // namespace recycle_mission

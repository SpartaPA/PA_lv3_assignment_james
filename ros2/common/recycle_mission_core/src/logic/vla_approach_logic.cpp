#include "recycle_mission_core/logic/vla_approach_logic.hpp"

namespace recycle_mission
{

const char * to_string(ApproachAction a)
{
  switch (a) {
    case ApproachAction::PICK_FROM_PREGRASP: return "pick_from_pregrasp";
    case ApproachAction::RETRY: return "retry";
    case ApproachAction::FALLBACK: return "fallback";
    case ApproachAction::FAIL: return "fail";
  }
  return "fail";
}

ApproachDecision decide_vla_approach(
  const std::string & outcome, const std::string & outcome_reason, const std::string & run_kind, int attempt,
  const ApproachPolicy & policy)
{
  const std::string what = "VLA 접근 " + outcome + (outcome_reason.empty() ? "" : " (" + outcome_reason + ")");
  if (outcome == "reached") {
    return {ApproachAction::PICK_FROM_PREGRASP, what};
  }
  // spec §7: 시간 초과 → 재시도 1회. 평가·연습 모두 VLA 로 다시 (계산 경로가 아님)
  if (outcome == "timeout" && attempt < policy.max_attempts) {
    return {ApproachAction::RETRY, what + " — 다시 (" + std::to_string(attempt + 1) + "/" +
      std::to_string(policy.max_attempts) + ")"};
  }
  // 대신하지 않는 경우: 평가 회차 (spec §8), E-stop 등으로 멈춤 (stopped), 목표 자체를 못 구함 (계산 경로도 같은 목표)
  if (run_kind == "eval") {
    return {ApproachAction::FAIL, what + " — 평가 회차는 계산 접근으로 대신하지 않음"};
  }
  if (outcome == "stopped") {
    return {ApproachAction::FAIL, what + " — 멈춤(E-stop·창 닫힘) 뒤에는 대신하지 않음"};
  }
  if (outcome == "target_error") {
    return {ApproachAction::FAIL, what};
  }
  if (policy.fallback_in_practice) {
    return {ApproachAction::FALLBACK, what + " — 연습 회차: 계산 접근으로 대신 (개입 vla_fallback, 자율 아님)"};
  }
  return {ApproachAction::FAIL, what + " (vla_fallback_in_practice=false)"};
}

VlaRunPlan plan_vla_run(bool use_param, const std::string & run_kind, bool service_ready,
  const std::string & planner_why)
{
  VlaRunPlan r;
  const bool eval = run_kind == "eval";
  r.use = use_param || eval;
  if (!r.use) {
    return r;
  }
  if (!planner_why.empty()) {
    r.refuse = "VLA 접근 준비 안 됨: " + planner_why;
    return r;
  }
  if (!service_ready) {
    if (eval) {
      r.refuse = "평가 회차는 VLA 접근 필수인데 /vla/enable 서비스 없음 — VLA 실행기·어댑터를 먼저 띄울 것 "
                 "(recycle_vla README)";
    } else {
      r.warning = "/vla/enable 서비스 없음 — 이 연습 회차의 PICK 은 VLA 접근에서 실패한다 "
                  "(vla_fallback_in_practice=true 면 계산 접근 + 개입 기록)";
    }
  }
  if (eval && !use_param) {
    r.warning = "평가 회차라 use_vla_approach=false 를 무시하고 VLA 접근을 켬";
  }
  return r;
}

Settle judge_settle(double elapsed, bool status_after_close, bool arm_busy, double still_s, const SettleParams & p)
{
  if (status_after_close && !arm_busy && still_s >= p.hold_s) {
    return Settle::OK;
  }
  return elapsed > p.timeout_s ? Settle::TIMEOUT : Settle::WAIT;
}

std::optional<Eigen::Vector3d> vla_pregrasp_target(
  const recycle_manipulation::ArmPlanner & planner, const Eigen::Vector3d & object_base, double approach_pitch,
  double grasp_depth, std::string * why)
{
  return planner.pregrasp_point(planner.grasp_point(object_base, approach_pitch, grasp_depth), approach_pitch, why);
}

}  // namespace recycle_mission

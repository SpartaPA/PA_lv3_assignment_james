// Task Pick (MissionManager 멤버, 선언은 mission_manager.hpp). Action 을 위에서 아래로:
//   CONFIRM_TARGET        perception_master ObserveCheck(TARGET): 재관측 (위치 흔들림) + VLM 종류 확인 (use_vlm).
//                         결과의 refined 로 목표 위치를 갱신. VLM 거부면 이번 회차에서 제외 (대상 지정 수거면 정지)
//   ALIGN_BASE            물체가 grasp_cell 에 오도록 차체 정렬 (pre-pose → 진행 방향 직진), cell 오차 검사.
//                         다음 PR 에서 Control 쪽으로 옮김
//   MOVE_ARM_TO_PREGRASP  팔 pre-grasp 까지: VLA 접근 창 (spec §7 6단계·§8-1, 클라이언트는 vla_approach.cpp).
//                         이 회차에서 VLA 를 안 쓰면 팔 PICK 하나가 pre-grasp 까지 간다 (feedback open·fold·turn·above·pregrasp)
//   APPROACH_OBJECT       팔 PICK: 물체로 내려감 (feedback descend·grasp)
//   CLOSE_GRIPPER         팔 PICK: 그리퍼 닫기 (feedback close)
//   LIFT_OBJECT           팔 PICK: 들어 올려 운반 자세로 (feedback lift·carry)
//   CHECK_GRASP_SUCCESS   팔 PICK 결과 (arm_task_server 빈손 판정). 성공 → Drive(BIN)
// 팔 PICK 은 한 번의 /arm_task 요청이다. 표시는 feedback 에 맞춰 바꾼다 (mission_logic pick_action_for_arm_stage).
// 어느 Action 이든 실패 → Fail → Retry (fail_stage "Pick/<ACTION>").
#include "mission_manager.hpp"

#include <cmath>
#include <ctime>

#include "recycle_mission/grasp_check.hpp"

namespace recycle_mission
{

void MissionManager::enter_pick()
{
  request_stop();
  set_action(Action::CONFIRM_TARGET);
  ObserveCheck::Goal g;
  fill_master_goal(g);
  g.mode = ObserveCheck::Goal::TARGET;
  g.target = object_target();
  g.requested = only_;
  check_client_->send(g, p_.master_lease_s, p_.perception_goal_timeout_s,
    [this](const ObserveCheck::Feedback & fb) {on_perception_feedback(fb.step, fb.detail);});
}

void MissionManager::tick_pick()
{
  switch (action_) {
    case Action::CONFIRM_TARGET: tick_confirm_target(); break;
    case Action::ALIGN_BASE: tick_align_base(); break;
    case Action::MOVE_ARM_TO_PREGRASP:
      if (tick_vla_approach()) {  // VLA 창·멈춤 확인·재시도 자세 중
        break;
      }
      [[fallthrough]];  // VLA 를 안 쓰거나 계산 접근으로 대신: 팔 PICK 결과 대기
    case Action::APPROACH_OBJECT:
    case Action::CLOSE_GRIPPER:
    case Action::LIFT_OBJECT:
    case Action::CHECK_GRASP_SUCCESS: {
        bool ok = false;
        std::string msg;
        if (poll_arm("팔 작업", ok, msg)) {
          set_action(pick_action_for_arm_result(action_, ok, msg));  // 성공·빈손 판정 → CHECK_GRASP_SUCCESS
          if (ok) {
            set_picked(true);  // 든 채 이동: 넓은 footprint·느린 속도 (Retry 는 HOME 대신 CARRY)
          }
          finish(ok, msg);
        }
        break;
      }
    default: break;
  }
}

// ---------------- CONFIRM_TARGET (perception_master ObserveCheck TARGET) ----------------
// 재관측 평균으로 목표 위치를 갱신하고, VLM 이 거부하면 이번 회차에서 제외한다.
void MissionManager::tick_confirm_target()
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
    begin_align_base(r->reason);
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

// ---------------- ALIGN_BASE (차체 정렬) ----------------
void MissionManager::begin_align_base(const std::string & note)
{
  set_action(Action::ALIGN_BASE, note);
  if (!odom_fresh()) {
    pending_fail_ = odom_lost();
    return;
  }
  const ClassParams & cp = *p_.find(target_.cls);
  const Pose2d g = grasp_pose(*pose_, target_.p, cp.grasp_cell);
  final_cell_ = cp.grasp_cell;
  // 물체 옆을 지나가므로 마지막 구간은 진행 방향으로 직진만 (전방 섹터 좁게)
  start_motion({
      Segment{pre_pose(g, p_.final_pre_m), false, p_.front_half_angle_deg * kDeg},
      Segment{g, false, p_.final_front_half_angle_deg * kDeg}});
}

void MissionManager::tick_align_base()
{
  std::string why;
  switch (tick_motion(why)) {
    case MoveResult::DONE: {
        const Vec2 local = to_local(*pose_, target_.p);
        const double err = distance(local, final_cell_);
        char buf[128];
        std::snprintf(buf, sizeof(buf), "물체 base (%.3f, %.3f), cell 오차 %.3f m", local.x, local.y, err);
        if (err > p_.final_tolerance_m) {
          finish(false, buf);
          return;
        }
        begin_grasp(buf);
        break;
      }
    case MoveResult::FAILED: finish(false, why); break;
    default: break;
  }
}

// ---------------- MOVE_ARM_TO_PREGRASP → … → CHECK_GRASP_SUCCESS (팔 PICK) ----------------
// 팔 PICK 목표: 물체 중심에서 팔 방향 안쪽으로 grasp_inward_m (joint1 축 위치는 현재 odom 자세로 계산)
void MissionManager::begin_grasp(const std::string & note)
{
  holding_seen_true_ = false;  // 이번 Pick 이 성공해야 운반 중 빈손 감시를 시작
  const ClassParams & cp = *p_.find(target_.cls);
  ArmTask::Goal g;
  g.task = ArmTask::Goal::PICK;
  g.target.header.frame_id = p_.odom_frame;
  // stamp 0 = arm_task_server 가 최신 TF 로 변환 (물체는 odom 에 고정이라 시각 무관)
  const Vec2 j1{pose_->x + std::cos(pose_->yaw) * j1x_, pose_->y + std::sin(pose_->yaw) * j1x_};
  const Vec2 gp = grasp_point(cp, j1, target_.p);
  g.target.point.x = gp.x;
  g.target.point.y = gp.y;
  g.target.point.z = cp.grasp_height_m;  // odom z = 바닥 가정
  g.approach_pitch_rad = cp.approach_pitch_deg * kDeg;
  start_pick(g, note);
}

// 팔 PICK 앞에 VLA 접근 창. 이 회차에서 VLA 를 안 쓰면(연습 + use_vla_approach=false) 기존 계산 경로 그대로
// (팔 PICK 하나가 pre-grasp 까지 가므로 MOVE_ARM_TO_PREGRASP 로 시작해 feedback 으로 진행)
void MissionManager::start_pick(const ArmTask::Goal & g, const std::string & note)
{
  pick_goal_ = g;
  vla_attempt_ = 0;
  set_action(Action::MOVE_ARM_TO_PREGRASP, note);
  if (!vla_->use_for_run()) {
    vla_phase_ = VlaPhase::OFF;
    send_arm(g);
    return;
  }
  open_vla_window();
}

void MissionManager::open_vla_window()
{
  ++vla_attempt_;
  message_ = "VLA 접근 " + std::to_string(vla_attempt_) + "/" + std::to_string(vla_->params().policy.max_attempts);
  vla_phase_ = VlaPhase::WINDOW;
  vla_->start(pick_goal_, run_.run_id() + "-c" + std::to_string(cycle_) + "-a" + std::to_string(vla_attempt_),
    run_.instruction().text);
}

// VLA 접근 중이면 true. 창 결과 → (팔이 멈춘 뒤) 팔 PICK (pre-grasp 에서 APPROACH_OBJECT 부터, 연습 대신이면
// MOVE_ARM_TO_PREGRASP 부터) · 관측 자세로 되돌려 재시도 · 실패
bool MissionManager::tick_vla_approach()
{
  switch (vla_phase_) {
    case VlaPhase::OFF:
      return false;
    case VlaPhase::WINDOW: {
        const auto r = vla_->poll();
        if (!r) {
          return true;
        }
        vla_next_ = decide_vla_approach(r->outcome, r->reason, run_.meta().run_kind, vla_attempt_,
            vla_->params().policy);
        log_line(vla_->result_json(*r, run_.run_id(), cycle_, vla_attempt_, to_string(vla_next_.action),
          now().seconds()));
        RCLCPP_INFO(get_logger(), "%s → %s", vla_next_.reason.c_str(), to_string(vla_next_.action));
        if (vla_next_.action == ApproachAction::FAIL) {
          vla_phase_ = VlaPhase::OFF;
          finish(false, vla_next_.reason);  // fail_stage Pick/MOVE_ARM_TO_PREGRASP. Retry 가 팔이 멈춘 뒤 HOME
          return true;
        }
        vla_phase_ = VlaPhase::SETTLE;
        return true;
      }
    case VlaPhase::SETTLE: {
        if (!vla_settled()) {
          return true;
        }
        if (vla_next_.action == ApproachAction::RETRY) {  // spec §12: 관측 자세로 돌아가 다시
          ArmTask::Goal h;
          h.task = vla_->params().retry_arm_task == "carry" ? ArmTask::Goal::CARRY : ArmTask::Goal::HOME;
          vla_phase_ = VlaPhase::RESET;
          message_ = "VLA 재시도 전 관측 자세로";
          send_arm(h);
          return true;
        }
        ArmTask::Goal g = pick_goal_;
        vla_phase_ = VlaPhase::OFF;
        if (vla_next_.action == ApproachAction::FALLBACK) {  // 연습 회차만: 개입으로 남겨 자율 성공에서 뺀다
          const Intervention iv{now().seconds(), wall_iso(std::time(nullptr)), kVlaFallbackKind, vla_next_.reason,
            kVlaFailStage};
          run_.add_intervention(iv);
          log_line(run_.intervention_json(iv));
          // 계산 접근: 팔 PICK 이 pre-grasp 까지 간다 → MOVE_ARM_TO_PREGRASP 그대로 (feedback 으로 진행)
          message_ = "계산 접근으로 대신: " + vla_next_.reason;
          RCLCPP_INFO(get_logger(), "%s: %s", where().c_str(), message_.c_str());
          publish_status();
        } else {
          g.start_from_pregrasp = true;  // 이미 pre-grasp → 물체로 내려가기부터
          set_action(Action::APPROACH_OBJECT, vla_next_.reason);
        }
        send_arm(g);
        return true;
      }
    case VlaPhase::RESET: {
        if (!arm_result_) {
          if ((now() - arm_sent_).seconds() > p_.arm_task_timeout_s) {
            cancel_arm();
            finish(false, "VLA 재시도 전 관측 자세 시간 초과");
          }
          return true;
        }
        const auto [ok, msg] = *arm_result_;
        arm_result_.reset();
        if (!ok) {
          vla_phase_ = VlaPhase::OFF;
          finish(false, "VLA 재시도 전 관측 자세: " + msg);
          return true;
        }
        open_vla_window();
        return true;
      }
  }
  return false;
}

// 창이 닫힌 뒤 팔이 멈췄나 (Gate arm_busy=false, 관절 속도 ≈ 0). 시간 초과면 PICK·HOME 을 보내지 않고 실패
bool MissionManager::vla_settled()
{
  std::string j;
  const Settle s = vla_->settle(run_.run_id(), &j);
  if (!j.empty()) {
    log_line(j);
  }
  if (s == Settle::TIMEOUT) {
    vla_phase_ = VlaPhase::OFF;
    retry_settling_ = false;
    const std::string why = "VLA 창 뒤 팔이 멈추지 않음 (settle_timeout_s) — 다음 팔 명령을 보내지 않음";
    // Pick 안이면 사이클 실패 (Pick/MOVE_ARM_TO_PREGRASP) → Retry 가 다시 기다림. Retry 안이면 복구 실패 → ERROR
    finish(false, why);
    return false;
  }
  return s == Settle::OK;
}

}  // namespace recycle_mission

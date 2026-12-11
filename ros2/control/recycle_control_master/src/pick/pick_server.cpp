#include "pick/pick_server.hpp"

#include <cmath>
#include <cstdio>

#include "recycle_mission_core/logic/grasp_check.hpp"
#include "shared/arm_client.hpp"

namespace recycle_mission
{

namespace
{
constexpr double kDeg = M_PI / 180.0;
}

PickServer::PickServer(ControlMaster & m, const std::string & action_name)
: GoalServer(m, action_name, Interlock::Kind::PICK)
{
  measure_s_ = m_.declare_parameter("pick_measure_s", measure_s_);  // 0 = 재측정 끔
  obj_sub_ = m_.create_subscription<recycle_interfaces::msg::DetectedObjectArray>("/recycle/objects", 10,
    [this](const recycle_interfaces::msg::DetectedObjectArray & a) {
      if (phase_ != Phase::MEASURE || (!a.header.frame_id.empty() && a.header.frame_id != m_.params().odom_frame)) {
        return;
      }
      for (const auto & o : a.objects) {
        if (o.class_name == measure_class_ && std::hypot(o.position.x - target_.x, o.position.y - target_.y) < 0.15) {
          samples_.push_back({m_.now(), o.position.x, o.position.y, o.axis_yaw_rad, o.length_m});
        }
      }
      while (samples_.size() > 12) {
        samples_.pop_front();
      }
    });
}

std::pair<uint16_t, std::string> PickServer::check_goal(const Goal & g)
{
  if (g.target.class_name.empty()) {
    return {Code::INVALID_GOAL, "target.class_name 이 비어 있음"};
  }
  if (!(g.grasp_height_m > 0.0)) {
    return {Code::INVALID_GOAL, "grasp_height_m 이 0 이하"};
  }
  // 든 채 다른 물체를 집지 않는다 (그리퍼가 닫힌 채 내려가 두 물체를 누르거나 든 것을 떨어뜨림)
  if (const auto h = m_.holding(); h && *h) {
    return {Code::INVALID_GOAL, "그리퍼에 물건이 있음 (/manipulation/holding=true) — 든 채 다른 물체를 집지 않음"};
  }
  return {Code::NONE, ""};
}

void PickServer::start()
{
  const auto & p = m_.params();
  phase_ = Phase::ALIGN;
  attempt_ = 0;
  used_vla_ = false;
  vla_outcome_.clear();
  align_note_.clear();
  feedback("ALIGN_BASE");
  if (!m_.odom_fresh(1.5)) {
    fail_later(Code::ODOM_LOST, m_.odom_lost());
    return;
  }
  const auto & t = goal_->target.pose;
  Pose2d obj{t.pose.position.x, t.pose.position.y, 0.0};
  if (!t.header.frame_id.empty() && t.header.frame_id != p.odom_frame) {
    const auto o = m_.to_odom(t.header.frame_id, obj);
    if (!o) {
      fail_later(Code::TF_FAIL, t.header.frame_id + "→" + p.odom_frame + " TF 없음");
      return;
    }
    obj = *o;
  }
  target_ = position(obj);
  cell_ = Vec2{goal_->grasp_cell.x, goal_->grasp_cell.y};
  if (measure_s_ > 0.0) {  // 도착 직후 멈춰서 새 탐지를 모은다 (위치 평균 + 장축). 시간이 다 되거나 5 건이면 접근 시작
    phase_ = Phase::MEASURE;
    samples_.clear();
    measure_class_ = goal_->target.class_name;
    measure_since_ = m_.now();
    feedback("ALIGN_BASE", "도착 직후 재측정");
    return;
  }
  begin_align(std::nullopt);
}

void PickServer::tick_measure()
{
  if (samples_.size() < 5 && (m_.now() - measure_since_).seconds() < measure_s_) {
    return;
  }
  std::optional<double> heading;
  char note[160] = "재측정: 새 탐지 없음 (기존 위치로)";
  if (samples_.size() >= 2) {
    double sx = 0.0, sy = 0.0, c2 = 0.0, s2 = 0.0, len = 0.0;
    for (const auto & s : samples_) {
      sx += s.x;
      sy += s.y;
      c2 += std::cos(2.0 * s.axis);
      s2 += std::sin(2.0 * s.axis);
      len += s.len;
    }
    const double n = static_cast<double>(samples_.size());
    const Vec2 mean{sx / n, sy / n};
    const double shift = std::hypot(mean.x - target_.x, mean.y - target_.y);
    target_ = mean;
    len /= n;
    const Pose2d here = *m_.pose();
    const double bearing_to = std::atan2(mean.y - here.y, mean.x - here.x);
    const double axis = 0.5 * std::atan2(s2, c2);
    // 누운 물체 (길이 10 cm 이상, 방향 일관): 장축 양끝 중 지금 방향에 가까운 쪽으로 정렬, 단 60° 넘게 돌아야 하면 그대로
    const double consistency = std::hypot(c2, s2) / n;
    if (len >= 0.10 && consistency >= 0.8) {
      const double a1 = wrap_angle(axis), a2 = wrap_angle(axis + M_PI);
      const double h = std::abs(wrap_angle(a1 - bearing_to)) <= std::abs(wrap_angle(a2 - bearing_to)) ? a1 : a2;
      if (std::abs(wrap_angle(h - bearing_to)) <= 60.0 * kDeg) {
        heading = h;
      }
    }
    std::snprintf(note, sizeof(note), "재측정 %zu 건: 위치 %.1f cm 이동, 길이 %.0f cm, 장축 정렬 %s", samples_.size(), shift * 100.0,
      len * 100.0, heading ? "함" : "안 함");
  }
  RCLCPP_INFO(m_.get_logger(), "%s", note);
  feedback("ALIGN_BASE", note);
  begin_align(heading);
}

void PickServer::begin_align(std::optional<double> heading)
{
  const auto & p = m_.params();
  phase_ = Phase::ALIGN;
  // Re-center from the side reached by Drive, keeping any obstacle-driven approach offset.
  const Pose2d here = *m_.pose();
  Pose2d g = grasp_pose(here, target_, cell_);
  if (heading) {  // 장축 방향으로 들어가는 자세 (손가락이 짧은 폭을 쥔다)
    const double c = std::cos(*heading), s = std::sin(*heading);
    g = Pose2d{target_.x - (c * cell_.x - s * cell_.y), target_.y - (s * cell_.x + c * cell_.y), *heading};
  }
  const Pose2d pre = pre_pose(g, goal_->align_pre_m);
  const double heading_err = std::abs(wrap_angle(g.yaw - here.yaw));
  const double gx = g.x - here.x, gy = g.y - here.y;
  const double lateral_err = std::abs(-std::sin(g.yaw) * gx + std::cos(g.yaw) * gy);
  const double forward_to_pre = std::cos(here.yaw) * (pre.x - here.x) + std::sin(here.yaw) * (pre.y - here.y);
  // 물체 옆을 지나가므로 마지막 구간은 진행 방향으로 직진만 (전방 섹터 좁게)
  // 집을 물체 자체는 전방 장애물이 아니다 (grasp_cell 이 정면이면 서 있는 물체가 stop_distance 안에 들어온다)
  const BaseMotion::Segment final_seg{
      g, false, p.final_front_half_angle_deg * kDeg, target_, p.pick_target_ignore_m};
  if (goal_->align_pre_m <= 0.0 || (heading_err <= 20.0 * kDeg && lateral_err <= 0.04)) {
    // 이미 물체 정면 정렬선 위에 있으면 뒤쪽 pre_pose 로 180° 왕복 회전하지 않고 바로 접근
    m_.motion().start({final_seg}, false);
  } else {
    const bool reverse_to_pre = forward_to_pre < -0.02;
    m_.motion().start({
        BaseMotion::Segment{pre, reverse_to_pre, p.front_half_angle_deg * kDeg,
          target_, p.pick_target_ignore_m},
        final_seg}, false);
  }
}

void PickServer::step()
{
  switch (phase_) {
    case Phase::MEASURE: tick_measure(); break;
    case Phase::ALIGN: tick_align(); break;
    case Phase::WAIT_STILL:
      if (m_.arm_motion_allowed()) {
        begin_grasp();
      } else if ((m_.now() - wait_since_).seconds() > m_.params().interlock_wait_s) {
        char buf[128];
        std::snprintf(buf, sizeof(buf), "인터록: 차체가 %.1f s 안에 멈추지 않음 (정지 %.2f s < %.2f s)",
          m_.params().interlock_wait_s, m_.still_for(), m_.params().interlock_still_s);
        finish(false, Code::INTERLOCK, buf);
      }
      break;
    case Phase::VLA_WINDOW: tick_vla_window(); break;
    case Phase::VLA_SETTLE: tick_vla_settle(); break;
    case Phase::VLA_RESET: tick_vla_reset(); break;
    case Phase::ARM: tick_arm(); break;
  }
}

// ---------------- ALIGN_BASE ----------------
void PickServer::tick_align()
{
  std::string why;
  uint16_t code = Code::NONE;
  switch (m_.motion().tick(why, code)) {
    case BaseMotion::Result::DONE: {
        const Vec2 local = to_local(*m_.pose(), target_);
        const double err = distance(local, cell_);
        char buf[128];
        std::snprintf(buf, sizeof(buf), "물체 base (%.3f, %.3f), cell 오차 %.3f m", local.x, local.y, err);
        if (err > m_.params().final_tolerance_m) {
          finish(false, Code::NAV_FAILED, buf);  // 차체 정렬 오차 (FailureCode 에 따로 없음)
          return;
        }
        // 팔 단계: 바퀴 0 · odom 정지가 interlock_still_s 이어진 뒤 (R3)
        align_note_ = buf;
        feedback("MOVE_ARM_TO_PREGRASP", buf);
        phase_ = Phase::WAIT_STILL;
        wait_since_ = m_.now();
        break;
      }
    case BaseMotion::Result::FAILED: finish(false, code, why); break;
    default: break;
  }
}

// ---------------- MOVE_ARM_TO_PREGRASP → … → CHECK_GRASP_SUCCESS (팔 PICK) ----------------
// 팔 PICK 목표: 물체 중심에서 팔 방향 안쪽으로 grasp_inward_m (joint1 축 위치는 현재 odom 자세로 계산)
void PickServer::begin_grasp()
{
  const auto & p = m_.params();
  const Pose2d & pose = *m_.pose();
  ClassParams cp;
  cp.name = goal_->target.class_name;
  cp.grasp_cell = cell_;
  cp.grasp_inward_m = goal_->grasp_inward_m;
  ArmTask::Goal g;
  g.task = ArmTask::Goal::PICK;
  g.target.header.frame_id = p.odom_frame;
  // stamp 0 = arm_task_server 가 최신 TF 로 변환 (물체는 odom 에 고정이라 시각 무관)
  const double j1x = m_.joint1_x();
  const Vec2 j1{pose.x + std::cos(pose.yaw) * j1x, pose.y + std::sin(pose.yaw) * j1x};
  const Vec2 gp = grasp_point(cp, j1, target_);
  g.target.point.x = gp.x;
  g.target.point.y = gp.y;
  g.target.point.z = goal_->grasp_height_m;  // odom z = 바닥 가정
  g.approach_pitch_rad = goal_->approach_pitch_rad;
  pick_goal_ = g;
  attempt_ = 0;
  // VLA 접근 창. 이 회차에서 VLA 를 안 쓰면 (연습 + use_vla_approach=false) 기존 계산 경로 그대로
  // (팔 PICK 하나가 pre-grasp 까지 가므로 MOVE_ARM_TO_PREGRASP 로 시작해 feedback 으로 진행)
  if (!goal_->use_vla) {
    send_arm(g);
    return;
  }
  used_vla_ = true;
  open_vla_window();
}

void PickServer::send_arm(const ArmTask::Goal & g)
{
  phase_ = Phase::ARM;
  m_.arm().send(g, [this](const std::string & stage) {on_arm_stage(stage);});
}

// 팔 feedback → Pick Action 표시 (앞으로만, 팔 PICK 중일 때만)
void PickServer::on_arm_stage(const std::string & stage)
{
  if (!active() || phase_ != Phase::ARM) {
    return;  // VLA 재시도 전 관측 자세(HOME) 의 feedback 은 무시
  }
  const Action cur = action_from_string(step_).value_or(Action::MOVE_ARM_TO_PREGRASP);
  feedback(to_string(pick_action_for_arm_stage(cur, stage)), "팔: " + stage);
}

void PickServer::open_vla_window()
{
  ++attempt_;
  phase_ = Phase::VLA_WINDOW;
  feedback("MOVE_ARM_TO_PREGRASP", "VLA 접근 " + std::to_string(attempt_) + "/" +
    std::to_string(m_.vla().params().policy.max_attempts));
  // R3: 창은 차체가 멈춘 뒤에만 연다 (begin_grasp 전에 확인, RESET 뒤 다시 확인)
  if (!m_.arm_motion_allowed()) {
    finish(false, Code::INTERLOCK, "인터록: 차체가 멈추지 않아 VLA 창을 열지 않음");
    return;
  }
  m_.vla().start(pick_goal_, goal_->run_id + "-c" + std::to_string(goal_->cycle) + "-a" + std::to_string(attempt_),
    goal_->instruction);
}

// 창 결과 → (팔이 멈춘 뒤) 팔 PICK (pre-grasp 에서 APPROACH_OBJECT 부터, 연습 대신이면 MOVE_ARM_TO_PREGRASP 부터)
// · 관측 자세로 되돌려 재시도 · 실패
void PickServer::tick_vla_window()
{
  const auto r = m_.vla().poll();
  if (!r) {
    return;
  }
  vla_outcome_ = r->outcome;
  ApproachPolicy policy = m_.vla().params().policy;
  next_ = decide_vla_approach(r->outcome, r->reason, goal_->run_kind, attempt_, policy);
  add_record(m_.vla().result_json(*r, goal_->run_id, goal_->cycle, attempt_,
    to_string(next_.action), m_.now().seconds()));
  RCLCPP_INFO(m_.get_logger(), "%s → %s", next_.reason.c_str(), to_string(next_.action));
  if (next_.action == ApproachAction::FAIL) {
    finish(false, Code::VLA_FAILED, next_.reason);  // fail_stage Pick/MOVE_ARM_TO_PREGRASP. Recover 가 팔이 멈춘 뒤 HOME
    return;
  }
  phase_ = Phase::VLA_SETTLE;
}

// 창이 닫힌 뒤 팔이 멈췄나 (Gate arm_busy=false, 관절 속도 ≈ 0). 시간 초과면 PICK·HOME 을 보내지 않고 실패
void PickServer::tick_vla_settle()
{
  std::string j;
  const Settle s = m_.vla().settle(goal_->run_id, &j);
  if (!j.empty()) {
    add_record(j);
  }
  if (s == Settle::TIMEOUT) {
    finish(false, Code::VLA_FAILED, "VLA 창 뒤 팔이 멈추지 않음 (settle_timeout_s) — 다음 팔 명령을 보내지 않음");
    return;
  }
  if (s != Settle::OK) {
    return;
  }
  if (next_.action == ApproachAction::RETRY) {  // spec §12: 관측 자세로 돌아가 다시
    ArmTask::Goal h;
    h.task = m_.vla().params().retry_arm_task == "carry" ? ArmTask::Goal::CARRY : ArmTask::Goal::HOME;
    phase_ = Phase::VLA_RESET;
    feedback("MOVE_ARM_TO_PREGRASP", "VLA 재시도 전 관측 자세로");
    m_.arm().send(h);
    return;
  }
  ArmTask::Goal g = pick_goal_;
  if (next_.action == ApproachAction::FALLBACK) {  // 연습 회차만: 개입으로 남겨 자율 성공에서 뺀다 (mission 이 기록)
    result_->intervention_kind = kVlaFallbackKind;
    result_->intervention_reason = next_.reason;
    // 계산 접근: 팔 PICK 이 pre-grasp 까지 간다 → MOVE_ARM_TO_PREGRASP 그대로 (feedback 으로 진행)
    feedback("MOVE_ARM_TO_PREGRASP", "계산 접근으로 대신: " + next_.reason);
  } else {
    g.start_from_pregrasp = true;  // 이미 pre-grasp → 물체로 내려가기부터
    feedback("APPROACH_OBJECT", next_.reason);
  }
  send_arm(g);
}

void PickServer::tick_vla_reset()
{
  bool ok = false;
  std::string msg;
  if (!m_.arm().poll("VLA 재시도 전 관측 자세", ok, msg)) {
    return;
  }
  if (!ok) {
    finish(false, Code::ARM_FAILED, msg.find("시간 초과") != std::string::npos ? msg : "VLA 재시도 전 관측 자세: " + msg);
    return;
  }
  open_vla_window();
}

void PickServer::tick_arm()
{
  bool ok = false;
  std::string msg;
  if (!m_.arm().poll("팔 작업", ok, msg)) {
    return;
  }
  const Action cur = action_from_string(step_).value_or(Action::MOVE_ARM_TO_PREGRASP);
  feedback(to_string(pick_action_for_arm_result(cur, ok, msg)), msg);  // 성공·빈손 판정 → CHECK_GRASP_SUCCESS
  if (ok) {
    finish(true, Code::NONE, msg);
    return;
  }
  finish(false, msg.find("빈손") != std::string::npos ? Code::GRASP_EMPTY :
    msg.find("인터록") != std::string::npos ? Code::INTERLOCK : Code::ARM_FAILED, msg);
}

void PickServer::on_finish(bool)
{
  result_->gripper_position = m_.arm().gripper_position();
  const auto h = m_.holding();
  result_->holding = h && *h;
  result_->used_vla = used_vla_;
  result_->vla_outcome = vla_outcome_;
}

}  // namespace recycle_mission

#include "recycle_vla/decision.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>

namespace recycle_vla
{

namespace
{

std::string fmt(double v, int precision = 3)
{
  std::ostringstream ss;
  ss.precision(precision);
  ss << std::fixed << v;
  return ss.str();
}

bool contains(const std::vector<std::string> & v, const std::string & s)
{
  return std::find(v.begin(), v.end(), s) != v.end();
}

recycle_safety_gate::Trajectory one_point(
  const std::vector<std::string> & joints, const std::vector<double> & q, double t)
{
  recycle_safety_gate::Trajectory traj;
  traj.joint_names = joints;
  recycle_safety_gate::TrajectoryPoint p;
  p.positions = q;
  p.time_from_start = t;
  traj.points.push_back(p);
  return traj;
}

// 역할 밖 관절은 현재값 유지 (모델 값은 쓰지 않음). 현재값이 없으면 이유를 돌려준다
std::optional<std::string> build_target(
  const std::vector<std::string> & channel_joints, const std::map<std::string, double> & model_target,
  const std::vector<std::string> & role_joints, const recycle_kinematics::JointValues & current,
  ChannelCommand & out)
{
  out.joints = channel_joints;
  out.target.clear();
  out.step.clear();
  for (const auto & name : channel_joints) {
    const auto cur = current.find(name);
    if (cur == current.end() || !std::isfinite(cur->second)) {
      return "현재 관절 상태 없음: " + name;
    }
    out.target.push_back(contains(role_joints, name) ? model_target.at(name) : cur->second);
  }
  return std::nullopt;
}

// [목표 검사] 관절 한계 (Gate 와 같은 checker.limits = URDF - margin)
std::optional<std::string> check_limits(
  const recycle_safety_gate::TrajectoryChecker & checker, const ChannelCommand & c)
{
  for (size_t i = 0; i < c.joints.size(); ++i) {
    const auto [lo, hi] = checker.limits(c.joints[i]);
    if (c.target[i] < lo || c.target[i] > hi) {
      return c.joints[i] + " = " + fmt(c.target[i]) + " 가 안전 한계 [" + fmt(lo) + ", " + fmt(hi) + "] 밖";
    }
  }
  return std::nullopt;
}

// 절대 목표 → 한 걸음 (형식 변환: 목표는 이미 범위 안이고, 걸음은 그쪽으로 가는 일부) + [걸음 검사]
// move=false 면 목표가 현재값과 hold_tol 안 (보낼 필요 없음)
std::optional<std::string> plan_step(
  const std::string & channel, const recycle_safety_gate::TrajectoryChecker & checker,
  const recycle_kinematics::JointValues & current, double max_step, double hold_tol, double step_time,
  ChannelCommand & c, bool & move, std::vector<std::string> & notes)
{
  move = false;
  for (size_t i = 0; i < c.joints.size(); ++i) {
    if (std::abs(c.target[i] - current.at(c.joints[i])) > hold_tol) {
      move = true;
    }
  }
  if (!move) {
    c.step = c.target;
    return std::nullopt;
  }
  std::ostringstream note;
  note << channel << " 절대 목표→한 걸음 (최대 " << fmt(max_step) << "/" << fmt(step_time, 2) << " s):";
  c.step.clear();
  for (size_t i = 0; i < c.joints.size(); ++i) {
    const double cur = current.at(c.joints[i]);
    const double d = std::clamp(c.target[i] - cur, -max_step, max_step);
    c.step.push_back(cur + d);
    note << " " << c.joints[i] << " " << fmt(c.target[i]) << "→" << fmt(cur + d);
  }
  notes.push_back(note.str());
  // 보낼 걸음을 Gate 와 같은 검사기로 (보간 경로의 keepout·바닥, 구간 속도, 첫 점 시간 하한은 Gate 채널 값 그대로)
  const auto d = checker.check(one_point(c.joints, c.step, step_time), current);
  if (!d.ok) {
    return d.reason;
  }
  return std::nullopt;
}

}  // namespace

Eigen::Vector3d ee_position(const recycle_kinematics::ArmKinematics & kin, const recycle_kinematics::JointValues & q)
{
  return kin.model().fk(kin.base(), kin.tip(), q).translation();
}

std::optional<double> ee_error(
  const recycle_kinematics::ArmKinematics & kin, const recycle_kinematics::JointValues & q,
  const Eigen::Vector3d & target)
{
  for (const auto & j : kArmJoints) {
    const auto it = q.find(j);
    if (it == q.end() || !std::isfinite(it->second)) {
      return std::nullopt;
    }
  }
  return (ee_position(kin, q) - target).norm();
}

Decision decide(
  const DecisionInput & in, const recycle_safety_gate::TrajectoryChecker * arm,
  const recycle_safety_gate::TrajectoryChecker * gripper, const recycle_kinematics::ArmKinematics * kin,
  const DecisionConfig & cfg)
{
  Decision d;
  // 전체 거부: 모든 성분을 거부로 표시하고 아무것도 보내지 않는다
  auto reject_all = [&d](const std::string & check, std::string why) {
      d.verdict = "reject";
      d.check = check;
      d.reason = std::move(why);
      d.send = false;
      d.arm.reset();
      d.gripper.reset();
      if (check == "format" || check == "role") {
        // 원출력 전체가 쓸 수 없음 → 모든 성분 거부
        for (Component * c : {&d.base, &d.arm_part, &d.gripper_part}) {
          *c = Component{"rejected", d.reason, check};
        }
      } else if (d.gripper_part.verdict == "not_commanded") {
        // 팔 거부 → 그리퍼도 보내지 않음 (바퀴 성분 판정은 그대로 둔다)
        d.gripper_part.reason = "팔 후보 거부로 보내지 않음";
      }
      return d;
    };
  if (!in.window_open) {
    d.verdict = "window_closed";
    d.reason = "실행 창이 닫혀 있음 (기록만)";
    return d;
  }

  // ---- 형식
  const auto & raw = in.raw;
  if (raw.names.empty()) {
    return reject_all("format", "이름(names) 이 비어 있음 — 값의 뜻을 확인할 수 없음");
  }
  if (raw.names != kActionNames) {
    return reject_all("format", "이름/순서가 actions.py NAMES 와 다름");
  }
  if (raw.values.size() != kActionNames.size()) {
    return reject_all("format", "값 개수 " + std::to_string(raw.values.size()) + " != 7");
  }
  for (size_t i = 0; i < raw.values.size(); ++i) {
    if (!std::isfinite(raw.values[i])) {
      return reject_all("format", kActionNames[i] + " 가 NaN/Inf");
    }
  }
  const double age = in.now - raw.stamp;
  if (!std::isfinite(age) || age >= cfg.max_stamp_age || age < -cfg.future_tolerance) {
    return reject_all("format", "관측 나이 " + fmt(age) + " s (허용 [" + fmt(-cfg.future_tolerance) + ", " +
             fmt(cfg.max_stamp_age) + "))");
  }
  if (in.last_stamp && raw.stamp <= *in.last_stamp) {
    return reject_all("format", "관측 stamp 가 직전 판정(" + fmt(*in.last_stamp) + ")과 같거나 이전 — 중복·역순 (Δ " +
             fmt(raw.stamp - *in.last_stamp) + " s)");
  }
  if (in.joint_state_age > cfg.joint_state_timeout) {
    return reject_all("format", "joint_states 가 오래됨 (" + fmt(in.joint_state_age) + " s)");
  }

  // ---- 바퀴: 항상 보내지 않는다. 0 이 아닌 명령은 거부로 기록 (spec §8: 접근 단계 바퀴 모두 거부)
  if (std::abs(raw.values[0]) > cfg.base_zero_tolerance || std::abs(raw.values[1]) > cfg.base_zero_tolerance) {
    d.base = {"rejected", "base_not_allowed_in_" + in.role, "role"};
  } else {
    d.base = {"ignored", "바퀴 0", ""};
  }

  std::map<std::string, double> target;
  for (size_t i = 2; i < kActionNames.size(); ++i) {
    target[kActionNames[i]] = raw.values[i];
  }
  const bool want_arm = std::any_of(kArmJoints.begin(), kArmJoints.end(),
      [&](const std::string & j) {return contains(in.role_joints, j);});
  const bool want_gripper = contains(in.role_joints, kGripperJoint);
  if (!want_arm && !want_gripper) {
    return reject_all("role", "역할에 허용된 관절이 없음");
  }

  // ---- 팔
  bool any_move = false;
  if (want_arm) {
    if (!arm || !kin) {
      return reject_all("format", "robot_description 미수신 (팔 검사기 없음)");
    }
    for (const auto & j : arm->joints()) {
      d.limits[j] = arm->limits(j);
    }
    ChannelCommand c;
    if (auto why = build_target(arm->joints(), target, in.role_joints, in.current, c)) {
      return reject_all("format", *why);
    }
    // [목표 검사] 관절 한계 → 바닥 (FK) → overshoot. 관절 공간 경로는 여기서 보지 않는다
    if (auto why = check_limits(*arm, c)) {
      d.arm_part = {"rejected", "목표: " + *why, "target"};
      return reject_all("target", d.arm_part.reason);
    }
    recycle_kinematics::JointValues q = in.current;
    for (size_t i = 0; i < c.joints.size(); ++i) {
      q[c.joints[i]] = c.target[i];
    }
    for (const auto & [link, p] : kin->link_points(q)) {
      const double clearance = link == kin->tip() ? cfg.tip_floor_clearance : cfg.floor_clearance;
      if (p.z() < clearance) {
        d.arm_part = {"rejected", "목표: " + link + " 이(가) 바닥 아래 (z=" + fmt(p.z()) + ")", "target"};
        return reject_all("target", d.arm_part.reason);
      }
    }
    d.target_ee = ee_position(*kin, q);
    if (in.pregrasp && d.target_ee->z() < in.pregrasp->z() - in.pos_tolerance) {
      // 체크포인트는 pick_and_place 로 학습돼 접근 뒤 계속 내려간다 → pre-grasp 아래로 지나치는 후보는 거부
      d.arm_part = {"rejected", "overshoot: 목표 손끝 z=" + fmt(d.target_ee->z()) + " < pre-grasp z " +
        fmt(in.pregrasp->z()) + " - " + fmt(in.pos_tolerance), "target"};
      return reject_all("target", d.arm_part.reason);
    }
    bool move = false;
    if (auto why = plan_step("arm", *arm, in.current, cfg.arm_max_step, cfg.hold_tolerance_arm, cfg.step_time,
        c, move, d.notes))
    {
      d.arm_part = {"rejected", "걸음: " + *why, "step"};
      return reject_all("step", d.arm_part.reason);
    }
    if (move) {
      d.arm = c;
      d.arm_part = {"accepted", "", ""};
      any_move = true;
    } else {
      d.arm_part = {"hold", "목표가 현재 자세와 같음", ""};
    }
  }

  // ---- 그리퍼
  const double grip = target.at(kGripperJoint);
  if (!want_gripper) {
    if (grip < cfg.gripper_close_threshold) {
      // spec §8: 접근 중 열림 유지 — 닫기 후보는 거부 (보내지 않음)
      d.gripper_part = {"rejected", "gripper_close_not_allowed_in_" + in.role + " (후보 " + fmt(grip, 4) + " m)",
        "role"};
    } else {
      d.gripper_part = {"not_commanded", "역할 " + in.role + " 은 그리퍼를 명령하지 않음 (열림 유지)", ""};
    }
  } else if (!gripper) {
    d.gripper_part = {"rejected", "robot_description 미수신 (그리퍼 검사기 없음)", "format"};
  } else {
    for (const auto & j : gripper->joints()) {
      d.limits[j] = gripper->limits(j);
    }
    ChannelCommand c;
    bool move = false;
    if (auto why = build_target(gripper->joints(), target, in.role_joints, in.current, c)) {
      d.gripper_part = {"rejected", *why, "format"};
    } else if (auto lim = check_limits(*gripper, c)) {
      d.gripper_part = {"rejected", "목표: " + *lim, "target"};
    } else if (auto step = plan_step("gripper", *gripper, in.current, cfg.gripper_max_step,
      cfg.hold_tolerance_gripper, cfg.step_time, c, move, d.notes))
    {
      d.gripper_part = {"rejected", "걸음: " + *step, "step"};
    } else if (move) {
      d.gripper = c;
      d.gripper_part = {"accepted", "", ""};
      any_move = true;
    } else {
      d.gripper_part = {"hold", "목표가 현재와 같음", ""};
    }
  }

  d.send = any_move;
  d.verdict = any_move ? "accept" : "hold";
  if (!any_move) {
    d.reason = "보낼 성분 없음 (목표가 현재 자세와 같거나 성분 거부)";
  }
  return d;
}

}  // namespace recycle_vla

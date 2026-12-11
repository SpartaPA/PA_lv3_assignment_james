#include "tasks/place/place_task.hpp"

#include "tasks/place/bin_drop.hpp"

namespace recycle_mission
{

void PlaceTask::enter()
{
  c_.ops.set_action(Action::MOVE_ARM_TO_PLACE_POSE);
  PlaceA::Goal g;
  c_.fill(g);
  g.class_name = c_.target.cls;
  const ClassParams & cp = *c_.p.find(c_.target.cls);
  g.place_pose = cp.place_pose;
  if (c_.p.bin_path_method == "around") {
    // 선 자리에서 수거함 가운데까지 다시 잰다: 거의 정면이면 기존 place_pose, 아니면 수거함 가운데 위 점 (팔 IK, joint1 이 돈다)
    const auto center = bin_center_of(cp, c_.p);
    const auto robot = c_.robot_pose(c_.p.bin_frame);
    if (!center || !robot) {
      end_later(TaskResult::fail(!center ? cp.name + " 수거함 위치 없음" :
        c_.p.bin_frame + "→" + c_.p.base_frame + " TF 없음 (넣기 점)", !center ? fc::INVALID_GOAL : fc::TF_FAIL));
      return;
    }
    const BinDrop d = bin_drop(*robot, *center, c_.j1x, c_.p);
    if (!d.reachable) {  // 아직 들고 있음 → retry_policy 가 DRIVE_BIN (수거함 둘레 자리를 다시)
      end_later(TaskResult::fail(d.note, fc::NAV_FAILED));
      return;
    }
    RCLCPP_INFO(c_.node.get_logger(), "넣기: %s", d.note.c_str());
    c_.ops.set_message("넣기: " + d.note);
    {  // 12-09: 정면이어도 점으로 보낸다 → control 이 라이다로 수거함 입구에 맞춘다 (fit_bin_from_scan)
      g.place_pose.clear();
      g.target.header.frame_id = c_.p.base_frame;
      g.target.header.stamp = c_.node.now();
      g.target.point.x = d.x;
      g.target.point.y = d.y;
      g.target.point.z = d.z;
      g.approach_pitch_rad = d.pitch;
    }
  }
  c_.place->send(g, c_.p.master_lease_s, c_.p.control_goal_timeout_s,
    [this](const PlaceA::Feedback & fb) {c_.ops.on_control_feedback(fb.step, fb.detail, true);});
}

void PlaceTask::cancel()
{
  c_.place->cancel();
  c_.drive->cancel();
  c_.check->cancel();
}

std::optional<TaskResult> PlaceTask::tick()
{
  if (c_.ops.action() == Action::CONFIRM_IN_BIN) {
    return tick_confirm_in_bin();
  }
  const auto r = c_.place->poll();
  if (!r) {
    return std::nullopt;
  }
  if (!r->success) {
    // 놓기 전 빈손 ("운반 중 떨어뜨림", DROPPED) 도 여기 → Retry 가 빈손으로 정리
    TaskResult f = TaskResult::fail(r->reason, r->code, r->failed_step);
    if (!r->steps.empty()) {  // 서버가 실제로 돌린 goal 의 결과 (거부·시간 초과로 만든 결과가 아님)
      f.holding = r->holding;
    }
    return f;
  }
  c_.ops.set_action(Action::CHECK_RELEASE_SUCCESS, r->reason);  // 팔 PLACE 성공 (놓음) → 빈손
  c_.picked = false;
  begin_confirm_in_bin(r->reason);
  return std::nullopt;
}

// ---------------- CONFIRM_IN_BIN ----------------
void PlaceTask::begin_confirm_in_bin(const std::string & note)
{
  c_.ops.set_action(Action::CONFIRM_IN_BIN, note);
  phase_ = VerifyPhase::MOVE;
  DriveA::Goal g;
  c_.fill(g);
  g.drive_target = DriveA::Goal::VIEW;
  g.carrying = c_.picked;
  if (c_.p.verify_method == "bin_region") {  // 수거함 안을 볼 수 있는 자세로 가서 수거함 영역 탐지로 확인
    const ClassParams & cp = *c_.p.find(c_.target.cls);
    if (cp.bin_verify_pose.size() != 3) {
      end_later(TaskResult::fail(cp.name + ".bin_verify_pose 없음 또는 " + c_.p.map_frame + "→" + c_.p.odom_frame +
        " TF 없음", fc::INVALID_GOAL));
      return;
    }
    g.target = c_.stamped(c_.p.map_frame,
        Pose2d{cp.bin_verify_pose[0], cp.bin_verify_pose[1], cp.bin_verify_pose[2]});
    g.view_max_m = 0.0;  // 자세 모드 (도착 뒤 AMCL 재보정)
  } else {
    g.target = c_.stamped(c_.p.odom_frame, Pose2d{c_.target.p.x, c_.target.p.y, 0.0});
    g.view_min_m = c_.p.verify_min_distance_m;
    g.view_max_m = c_.p.verify_max_distance_m;
  }
  c_.drive->send(g, c_.p.master_lease_s, c_.p.control_goal_timeout_s,
    [this](const DriveA::Feedback & fb) {c_.ops.on_control_feedback(fb.step, fb.detail, false);});
}

std::optional<TaskResult> PlaceTask::tick_confirm_in_bin()
{
  if (phase_ == VerifyPhase::MOVE) {
    const auto d = c_.drive->poll();
    if (!d) {
      return std::nullopt;
    }
    if (!d->success) {
      return TaskResult::fail(d->reason, d->code);
    }
    send_confirm_in_bin();
    return std::nullopt;
  }
  const auto r = c_.check->poll();
  if (!r) {
    return std::nullopt;
  }
  if (r->success) {
    return TaskResult::ok(r->reason);
  }
  TaskResult f = TaskResult::fail(r->reason, r->code);
  f.unobserved = r->code == fc::UNOBSERVED;  // 관측을 못 해 완료를 판단할 수 없음 (미확인)
  f.holding = false;
  return f;
}

// 보는 자세에서 관측 판정 (perception_master ObserveCheck): spot_empty = 원위치, bin_region = 수거함 영역
void PlaceTask::send_confirm_in_bin()
{
  phase_ = VerifyPhase::OBSERVE;
  ObserveCheckA::Goal g;
  c_.fill(g);
  if (c_.p.verify_method == "bin_region") {
    g.mode = ObserveCheckA::Goal::IN_BIN;
    g.bin_region = c_.p.find(c_.target.cls)->bin_region;
  } else {
    g.mode = ObserveCheckA::Goal::SPOT_EMPTY;
  }
  g.target = c_.object_target();
  c_.check->send(g, c_.p.master_lease_s, c_.p.perception_goal_timeout_s);
}

}  // namespace recycle_mission

#include "tasks/drive/drive_task.hpp"

namespace recycle_mission
{

void DriveTask::enter()
{
  c_.ops.set_action(Action::SET_DRIVE_GOAL);
  DriveA::Goal g;
  c_.fill(g);
  g.carrying = c_.picked;  // R9: control 이 /manipulation/holding 과 대조 (다르면 REJECT)
  if (target_ == DriveTarget::OBJECT) {
    g.drive_target = DriveA::Goal::OBJECT;
    g.target = c_.stamped(c_.p.odom_frame, Pose2d{c_.target.p.x, c_.target.p.y, 0.0});
    g.standoff_m = c_.p.standoff_m;
  } else if (target_ == DriveTarget::BIN) {
    const ClassParams & cp = *c_.p.find(c_.target.cls);
    if (cp.bin_pose.size() != 3) {
      end_later(TaskResult::fail(cp.name + " 수거함 위치 없음 (bin_source live: 태그 미관측 · yaml: bin_pose 비어 있음)", fc::INVALID_GOAL));
      return;
    }
    const Pose2d bin{cp.bin_pose[0], cp.bin_pose[1], cp.bin_pose[2]};
    g.drive_target = DriveA::Goal::BIN;
    if (c_.p.bin_path_method == "nav2_approach") {
      // Nav2 로 수거함 앞까지 (이웃 수거함 옆이면 footprint 가 걸리므로 옆으로 떨어진 bin_approach_pose), 마지막은 odom 직선
      const auto & a = cp.bin_approach_pose;
      g.target = c_.stamped(c_.p.bin_frame, a.size() == 3 ? Pose2d{a[0], a[1], a[2]} : pre_pose(bin, c_.p.final_pre_m));
      g.final_pose = c_.stamped(c_.p.bin_frame, bin);
    } else {
      g.target = c_.stamped(c_.p.bin_frame, bin);
    }
  } else {
    end_later(TaskResult::fail("경로 목표 없음", fc::INVALID_GOAL));
    return;
  }
  c_.drive->send(g, c_.p.master_lease_s, c_.p.control_goal_timeout_s,
    [this](const DriveA::Feedback & fb) {c_.ops.on_control_feedback(fb.step, fb.detail, true);});
}

std::optional<TaskResult> DriveTask::tick()
{
  const auto r = c_.drive->poll();
  if (!r) {
    return std::nullopt;
  }
  if (r->success) {
    c_.ops.set_action(Action::ARRIVE_CHECK);
    return TaskResult::ok(r->reason);  // 단계 기록 reason = 경로 설명 (+ Nav2 도착 메모)
  }
  return TaskResult::fail(r->reason, r->code, r->failed_step);
}

}  // namespace recycle_mission

#include "tasks/drive/drive_task.hpp"

#include <cmath>
#include <cstdio>
#include <string>

#include "tasks/place/bin_drop.hpp"

namespace recycle_mission
{

void DriveTask::enter()
{
  c_.ops.set_action(Action::SET_DRIVE_GOAL);
  around_ = false;
  DriveA::Goal g;
  c_.fill(g);
  g.carrying = c_.picked;  // R9: control 이 /manipulation/holding 과 대조 (다르면 REJECT)
  if (target_ == DriveTarget::OBJECT) {
    g.drive_target = DriveA::Goal::OBJECT;
    g.target = c_.stamped(c_.p.odom_frame, Pose2d{c_.target.p.x, c_.target.p.y, 0.0});
    g.standoff_m = c_.p.standoff_m;
  } else if (target_ == DriveTarget::BIN) {
    const ClassParams & cp = *c_.p.find(c_.target.cls);
    if (c_.p.bin_path_method == "around") {
      begin_around(cp);
      return;
    }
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
  send(g);
}

void DriveTask::send(const DriveA::Goal & g)
{
  c_.drive->send(g, c_.p.master_lease_s, c_.p.control_goal_timeout_s,
    [this](const DriveA::Feedback & fb) {c_.ops.on_control_feedback(fb.step, fb.detail, true);});
}

std::optional<TaskResult> DriveTask::tick()
{
  if (around_) {
    return tick_around();
  }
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

// ---------------- bin_path_method: around ----------------
// 수거함 앞에 장애물이 있을 수 있으므로 정면 한 자리만 고집하지 않는다: bin_center 의 정면 방향 + angles_deg 쪽으로
// distances_m 떨어진 자리를 (각도 순서 × 거리 순서로) 시도
void DriveTask::begin_around(const ClassParams & cp)
{
  if (cp.bin_center.size() != 3) {
    end_later(TaskResult::fail(cp.name + ".bin_center 가 비어 있음 — bin_path_method: around 는 수거함 자리 [x, y, yaw] 가 필요",
      fc::INVALID_GOAL));
    return;
  }
  around_ = true;
  spots_.clear();
  for (const double angle : c_.p.bin_around.angles_deg) {
    for (const double distance : c_.p.bin_around.distances_m) {
      const double approach = cp.bin_center[2] + angle * M_PI / 180.0;
      spots_.push_back(Pose2d{cp.bin_center[0] - distance * std::cos(approach),
          cp.bin_center[1] - distance * std::sin(approach), approach});
    }
  }
  spot_ = 0;
  send_spot();
}

void DriveTask::send_spot()
{
  const Pose2d & s = spots_[spot_];
  char note[128];
  std::snprintf(note, sizeof(note), "수거함 둘레 자리 %zu/%zu (%.2f, %.2f, %.0f°)", spot_ + 1, spots_.size(), s.x, s.y,
    s.yaw * 180.0 / M_PI);
  c_.ops.set_action(Action::SET_DRIVE_GOAL, note);
  RCLCPP_INFO(c_.node.get_logger(), "%s", note);
  settling_ = false;
  DriveA::Goal g;
  c_.fill(g);
  g.carrying = c_.picked;
  g.drive_target = DriveA::Goal::BIN;
  g.target = c_.stamped(c_.p.bin_frame, s);
  send(g);
}

std::optional<TaskResult> DriveTask::tick_around()
{
  if (settling_) {
    if ((c_.node.now() - arrived_at_).seconds() < c_.p.bin_around.settle_s) {
      return std::nullopt;
    }
    const auto robot = c_.robot_pose(c_.p.bin_frame);
    if (!robot) {
      return TaskResult::fail(c_.p.bin_frame + "→" + c_.p.base_frame + " TF 없음 (팔 도달 검사)", fc::TF_FAIL);
    }
    const BinDrop d = bin_drop(*robot, c_.p.find(c_.target.cls)->bin_center, c_.j1x, c_.p.bin_around);
    if (!d.reachable) {
      return next_spot(d.note, fc::NAV_FAILED);
    }
    return TaskResult::ok(arrive_note_ + " · " + d.note);
  }
  const auto r = c_.drive->poll();
  if (!r) {
    return std::nullopt;
  }
  if (r->success) {
    c_.ops.set_action(Action::ARRIVE_CHECK, "팔 도달 검사");
    settling_ = true;
    arrived_at_ = c_.node.now();
    arrive_note_ = r->reason;
    return std::nullopt;
  }
  // 갈 수 없는 자리 (경로 없음·막힘·멈춤) 만 다음 자리로. 안전 정지·lease·떨어뜨림 등은 그대로 실패
  if (r->code == fc::NAV_FAILED || r->code == fc::BLOCKED || r->code == fc::STALLED) {
    return next_spot(r->reason, r->code);
  }
  return TaskResult::fail(r->reason, r->code, r->failed_step);
}

std::optional<TaskResult> DriveTask::next_spot(const std::string & why, uint16_t code)
{
  RCLCPP_WARN(c_.node.get_logger(), "수거함 둘레 자리 %zu/%zu: %s", spot_ + 1, spots_.size(), why.c_str());
  if (++spot_ >= spots_.size()) {
    return TaskResult::fail("수거함 둘레 " + std::to_string(spots_.size()) + " 자리 모두 실패 (마지막: " + why + ")", code);
  }
  send_spot();
  return std::nullopt;
}

}  // namespace recycle_mission

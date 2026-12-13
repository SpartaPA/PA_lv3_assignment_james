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
    g.object_class = c_.target.cls;
    g.object_axis_yaw_rad = c_.target.axis_yaw_rad;
    g.object_axis_length_m = c_.target.axis_length_m;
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
// 수거함 앞이 막혀 있을 수 있으므로 정면 한 자리만 고집하지 않는다. 수거함 가운데(bin_pose, live 면 관측값) 둘레 방향 중
// 이웃 수거함에 안 걸리는 것을 (지금 위치에서 거리 + 정면에서 벗어난 각도) 순으로 고르고, 자리마다 nav2_approach 와 같이
// Nav2 로 bin_standoff_m → AMCL 재보정 → odom 직선 bin_front_m. 막히거나 팔이 못 닿으면 다음 자리
void DriveTask::begin_around(const ClassParams & cp)
{
  const auto center = bin_center_of(cp, c_.p);
  if (!center) {
    end_later(TaskResult::fail(cp.name + " 수거함 위치 없음 (bin_source live: 태그 미관측 · yaml: bin_pose 비어 있음)",
      fc::INVALID_GOAL));
    return;
  }
  std::vector<BinCenter> others;
  for (const auto & o : c_.p.classes) {
    if (o.name == cp.name) {
      continue;
    }
    if (const auto oc = bin_center_of(o, c_.p)) {
      others.push_back(*oc);
    }
  }
  std::string skipped;
  spots_ = plan_bin_spots(*center, c_.robot_pose(c_.p.bin_frame), others, c_.p, skipped);
  if (spots_.empty()) {
    end_later(TaskResult::fail(cp.name + " 수거함: 이웃 수거함 때문에 접근할 방향이 없음 (" + skipped + ")",
      fc::NAV_FAILED));
    return;
  }
  std::string order;
  for (const auto & s : spots_) {
    char buf[40];
    std::snprintf(buf, sizeof(buf), "%s%+.0f°(%.2f)", order.empty() ? "" : " ", s.angle_deg, s.cost);
    order += buf;
  }
  RCLCPP_INFO(c_.node.get_logger(), "수거함 %s 가운데 (%.2f, %.2f) ← %s. 접근 순서 %s%s", cp.name.c_str(), center->x,
    center->y, center->origin.c_str(), order.c_str(), skipped.empty() ? "" : (" · 이웃 수거함으로 뺌 " + skipped).c_str());
  around_ = true;
  spot_ = 0;
  send_spot();
}

void DriveTask::send_spot()
{
  const BinSpot & s = spots_[spot_];
  char note[160];
  std::snprintf(note, sizeof(note), "수거함 둘레 자리 %zu/%zu: 정면 %+.0f° — Nav2 (%.2f, %.2f) → 직선 (%.2f, %.2f, %.0f°)",
    spot_ + 1, spots_.size(), s.angle_deg, s.approach.x, s.approach.y, s.front.x, s.front.y, s.front.yaw * 180.0 / M_PI);
  c_.ops.set_action(Action::SET_DRIVE_GOAL, note);
  RCLCPP_INFO(c_.node.get_logger(), "%s", note);
  settling_ = false;
  DriveA::Goal g;
  c_.fill(g);
  g.carrying = c_.picked;
  g.drive_target = DriveA::Goal::BIN;
  g.target = c_.stamped(c_.p.bin_frame, s.approach);     // Nav2 (control 은 final_pose 가 있으면 Nav2 서버가 꼭 필요)
  g.final_pose = c_.stamped(c_.p.bin_frame, s.front);    // AMCL 재보정 뒤 odom 직선 (bin_standoff_m - bin_front_m)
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
    const auto center = bin_center_of(*c_.p.find(c_.target.cls), c_.p);  // live 관측이 그사이 바뀌었으면 새 값
    if (!center) {
      return TaskResult::fail(c_.target.cls + " 수거함 위치 없어짐", fc::INVALID_GOAL);
    }
    const BinDrop d = bin_drop(*robot, *center, c_.j1x, c_.p);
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
  // 갈 수 없는 자리 (경로 없음·막힘·멈춤·시간 초과) 만 다음 자리로. 안전 정지·lease·떨어뜨림 등은 그대로 실패
  if (r->code == fc::NAV_FAILED || r->code == fc::BLOCKED || r->code == fc::STALLED || r->code == fc::TIMEOUT) {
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

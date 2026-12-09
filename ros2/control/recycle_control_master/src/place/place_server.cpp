#include "place/place_server.hpp"

#include <cstdio>

#include "recycle_interfaces/action/arm_task.hpp"
#include "shared/arm_client.hpp"
#include "shared/bin_scan.hpp"
#include "shared/footprint.hpp"

namespace recycle_mission
{

namespace
{
// arm_task_server PLACE 의 feedback 단계 이름: 놓을 자세로 가는 경유점들 → "release" (그리퍼 열기) → 운반 자세로 거두기
constexpr const char * kArmReleaseStage = "release";
}  // namespace

PlaceServer::PlaceServer(ControlMaster & m, const std::string & action_name)
: GoalServer(m, action_name, Interlock::Kind::PLACE) {}

std::pair<uint16_t, std::string> PlaceServer::check_goal(const Goal & g)
{
  if (g.place_pose.empty() && g.target.header.frame_id.empty()) {
    return {Code::INVALID_GOAL, "place_pose 와 target 이 모두 비어 있음"};
  }
  return {Code::NONE, ""};
}

void PlaceServer::start()
{
  arm_sent_ = false;
  wait_since_ = m_.now();
  feedback("MOVE_ARM_TO_PLACE_POSE");
}

void PlaceServer::step()
{
  const auto & p = m_.params();
  if (!arm_sent_) {  // R3: 팔은 차체가 멈춘 뒤에만
    if (m_.arm_motion_allowed()) {
      recycle_interfaces::action::ArmTask::Goal g;
      g.task = recycle_interfaces::action::ArmTask::Goal::PLACE;
      g.place_pose = goal_->place_pose;
      if (g.place_pose.empty()) {  // 점에 놓기 (arm_task_server: place_pose 가 비고 target frame 이 있으면 그 점)
        g.target = goal_->target;
        g.approach_pitch_rad = goal_->approach_pitch_rad;
        // 12-09: 라이다로 수거함 앞면·양 끝면을 잡아 입구 가운데로 (base_footprint 점일 때만)
        const auto & s = m_.scan();
        if (s && g.target.header.frame_id == p.base_frame && m_.scan_fresh()) {
          std::vector<std::pair<double, double>> pts;
          for (std::size_t k = 0; k < s->ranges.size(); ++k) {
            const double r = s->ranges[k];
            if (!std::isfinite(r) || r < 0.12 || r > 1.2) {continue;}
            const double a = s->angle_min + k * s->angle_increment + p.scan_yaw_offset_rad;
            pts.push_back({r * std::cos(a) + recycle_control::kLidarX, r * std::sin(a)});
          }
          const auto fit = fit_bin_from_scan(pts, g.target.point.x, g.target.point.y);
          RCLCPP_INFO(m_.get_logger(), "넣기 점 (%.3f, %.3f): %s", g.target.point.x, g.target.point.y, fit.note.c_str());
          if (fit.found) {
            g.target.point.x = fit.x;
            g.target.point.y = fit.y;
          }
          feedback("MOVE_ARM_TO_PLACE_POSE", fit.note);
        }
      }
      arm_sent_ = true;
      m_.arm().send(g, [this](const std::string & stage) {on_arm_stage(stage);});
    } else if ((m_.now() - wait_since_).seconds() > p.interlock_wait_s) {
      char buf[128];
      std::snprintf(buf, sizeof(buf), "인터록: 차체가 %.1f s 안에 멈추지 않음 (정지 %.2f s < %.2f s)",
        p.interlock_wait_s, m_.still_for(), p.interlock_still_s);
      finish(false, Code::INTERLOCK, buf);
    }
    return;
  }
  bool ok = false;
  std::string msg;
  if (!m_.arm().poll("팔 작업", ok, msg)) {
    return;
  }
  if (!ok) {
    // 놓기 전 빈손 ("운반 중 떨어뜨림") 도 여기 → mission Retry 가 빈손으로 정리
    finish(false, msg.find("빈손") != std::string::npos ? Code::DROPPED :
      msg.find("인터록") != std::string::npos ? Code::INTERLOCK : Code::RELEASE_FAILED, msg);
    return;
  }
  feedback("CHECK_RELEASE_SUCCESS", msg);  // 팔 PLACE 성공 (놓음) → 빈손
  finish(true, Code::NONE, msg);
}

// 결과보다 늦게 온 feedback 이 단계를 되돌리지 않게 팔 작업 중일 때만
void PlaceServer::on_arm_stage(const std::string & stage)
{
  if (!active() || (step_ != "MOVE_ARM_TO_PLACE_POSE" && step_ != "OPEN_GRIPPER")) {
    return;
  }
  if (stage == kArmReleaseStage) {
    feedback("OPEN_GRIPPER", "팔: " + stage);
  } else if (step_ == "OPEN_GRIPPER") {
    feedback("RETRACT_ARM", "팔: " + stage);
  } else {
    feedback(step_, "팔: " + stage);
  }
}

void PlaceServer::on_finish(bool)
{
  result_->gripper_position = m_.arm().gripper_position();
  const auto h = m_.holding();
  result_->holding = h && *h;
}

}  // namespace recycle_mission

#include "safety/interlock.hpp"

#include <cmath>

#include "recycle_interfaces/msg/failure_code.hpp"

namespace recycle_mission
{

using Code = recycle_interfaces::msg::FailureCode;

const char * Interlock::name(Kind k)
{
  switch (k) {
    case Kind::NONE: return "";
    case Kind::DRIVE: return "Drive";
    case Kind::PICK: return "Pick";
    case Kind::PLACE: return "Place";
    case Kind::RECOVER: return "Recover";
  }
  return "";
}

std::pair<uint16_t, std::string> Interlock::admit(Kind k) const
{
  if (active_ == Kind::NONE) {
    return {Code::NONE, ""};
  }
  const bool cross = uses_arm(k) != uses_arm(active_);  // 팔 ↔ 바퀴
  return {cross ? Code::INTERLOCK : Code::BUSY,
    std::string(cross ? "인터록: " : "") + name(active_) + " goal 이 아직 끝나지 않음 (활성 goal 하나만)"};
}

void Interlock::on_odom(double v, double w, double t)
{
  const bool moving = std::abs(v) > still_linear_ || std::abs(w) > still_angular_;
  const bool was = moving_odom_ || moving_cmd_ || !odom_seen_;
  odom_seen_ = true;
  moving_odom_ = moving;
  odom_v_ = v;
  odom_w_ = w;
  if (was && !moving_odom_ && !moving_cmd_) {
    still_since_ = t;
  }
}

void Interlock::on_cmd(double v, double w, double t)
{
  const bool moving = v != 0.0 || w != 0.0;
  const bool was = moving_odom_ || moving_cmd_ || !odom_seen_;
  moving_cmd_ = moving;
  if (was && odom_seen_ && !moving_odom_ && !moving_cmd_) {
    still_since_ = t;
  }
}

double Interlock::still_for(double t) const
{
  if (!odom_seen_ || moving_odom_ || moving_cmd_) {
    return 0.0;
  }
  return t - still_since_;
}

}  // namespace recycle_mission

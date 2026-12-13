#include "recycle_manipulation/grasp_state.hpp"

#include <algorithm>

#include "recycle_kinematics/arm_kinematics.hpp"

namespace recycle_manipulation
{

bool gripper_still_open(double grip, double open_position, double close_position)
{
  return grip >= open_position - 0.1 * (open_position - close_position);
}

double mirror_gripper(double value, double lower, double upper, bool reversed)
{
  return reversed ? lower + upper - value : value;
}

double finger_face_offset(double depth)
{
  return depth >= 0.055 ? -0.051 : depth >= 0.045 ? -0.0434 : -0.0376;
}

EmptyHandResult check_empty_hand(
  double grip, double width, double depth, std::optional<double> joint_gap, const EmptyHandParams & p)
{
  EmptyHandResult r;
  if (width <= 0.0 || !joint_gap) {
    r.empty = grip <= p.gripper_lower + p.empty_threshold;
    return r;
  }
  r.by_width = true;
  r.inner_gap = *joint_gap + finger_face_offset(depth);
  r.empty = r.inner_gap < width - p.width_tolerance;
  return r;
}

EmptyHandResult check_empty_hand(
  double grip, double width, double depth, const recycle_kinematics::RobotModel * model,
  const EmptyHandParams & p)
{
  std::optional<double> gap;
  if (width > 0.0 && model) {
    gap = recycle_kinematics::finger_gap(*model, grip);
  }
  return check_empty_hand(grip, width, depth, gap, p);
}

HoldingTracker::HoldingTracker(int debounce)
: debounce_(std::max(1, debounce))
{
}

void HoldingTracker::grasped(double width, double depth)
{
  holding_ = true;
  width_ = width;
  depth_ = depth;
  empty_count_ = 0;
}

void HoldingTracker::released()
{
  holding_ = false;
  empty_count_ = 0;
}

bool HoldingTracker::update(bool empty_now)
{
  if (!holding_) {
    return false;
  }
  empty_count_ = empty_now ? empty_count_ + 1 : 0;
  if (empty_count_ >= debounce_) {
    released();
    return true;
  }
  return false;
}

}  // namespace recycle_manipulation

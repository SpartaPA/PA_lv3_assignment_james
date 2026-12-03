// 기동 복귀: 토크 OFF 때 팔이 떨어지는 휴식 자세(joint2 ≈ -2.07, joint3 ≈ 1.52 rad, 12-02 실측)는 URDF 범위 밖이라
// ros2_control (Lyrical 6.9) 의 joint_limits 가 실제 위치가 범위 밖이면 예외를 던져 arm_controller 가 꺼진다.
// 그 상태에서는 arm_controller 로 되돌리는 명령도 거부되므로, 하드웨어 on_activate 에서 범위 밖 관절만
// "한계 + 여유" 까지 안쪽으로 옮긴다 (팔이 판에서 살짝 뜨는 정도). 하드웨어와 떼어 시험할 수 있게 계산만 여기 둔다.
#ifndef TURTLEBOT3_MANIPULATION_HARDWARE__STARTUP_RECOVER_HPP_
#define TURTLEBOT3_MANIPULATION_HARDWARE__STARTUP_RECOVER_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <string>
#include <vector>

namespace robotis
{
namespace turtlebot3_manipulation_hardware
{
struct JointBounds
{
  bool valid = false;  // URDF 에 위치 한계가 없으면 false (그 관절은 건드리지 않음)
  double lower = 0.0;
  double upper = 0.0;
};

struct RecoverParams
{
  double margin = 0.10;         // [rad] 한계에서 안쪽으로 둘 여유
  double max_excursion = 0.5;   // [rad] 한계를 이만큼 넘게 벗어나면 영점·센서 이상일 수 있어 움직이지 않음
};

struct RecoverStep
{
  std::size_t joint = 0;  // 0..3 = joint1..joint4
  double from = 0.0;
  double target = 0.0;
};

struct RecoverPlan
{
  std::vector<RecoverStep> steps;  // 비어 있으면 움직일 필요 없음
  std::string error;               // 비어 있지 않으면 움직이지 말 것
};

// 판에서 먼저 떨어지도록 위팔(joint2) → 팔꿈치(joint3) → 손목(joint4) → 허리(joint1) 순서
constexpr std::array<std::size_t, 4> kRecoverOrder{1, 2, 3, 0};

inline bool within(double q, const JointBounds & b)
{
  return !b.valid || (q >= b.lower && q <= b.upper);
}

inline RecoverPlan plan_startup_recover(
  const std::array<double, 4> & q, const std::array<JointBounds, 4> & bounds,
  const RecoverParams & p)
{
  RecoverPlan plan;
  if (!(p.margin >= 0.0) || !(p.max_excursion > 0.0)) {
    plan.error = "기동 복귀 파라미터 오류 (margin >= 0, max_excursion > 0)";
    return plan;
  }
  for (const std::size_t j : kRecoverOrder) {
    const JointBounds & b = bounds[j];
    if (!b.valid || within(q[j], b)) {
      continue;
    }
    const std::string name = "joint" + std::to_string(j + 1);
    if (!std::isfinite(q[j])) {
      plan.error = name + " 위치가 유한하지 않음";
      plan.steps.clear();
      return plan;
    }
    if (b.upper - b.lower <= 2.0 * p.margin) {
      plan.error = name + " 범위가 여유(margin) 의 두 배보다 좁음";
      plan.steps.clear();
      return plan;
    }
    const double excess = q[j] < b.lower ? b.lower - q[j] : q[j] - b.upper;
    if (excess > p.max_excursion) {
      plan.error = name + " 가 한계를 " + std::to_string(excess) + " rad 벗어남 (> max_excursion " +
        std::to_string(p.max_excursion) + "): 영점·센서 확인 전에는 움직이지 않음";
      plan.steps.clear();
      return plan;
    }
    plan.steps.push_back({j, q[j], std::clamp(q[j], b.lower + p.margin, b.upper - p.margin)});
  }
  return plan;
}
}  // namespace turtlebot3_manipulation_hardware
}  // namespace robotis
#endif  // TURTLEBOT3_MANIPULATION_HARDWARE__STARTUP_RECOVER_HPP_

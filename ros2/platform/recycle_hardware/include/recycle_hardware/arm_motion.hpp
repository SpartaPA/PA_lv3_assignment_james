// 팔을 천천히 옮기는 계산. 하드웨어와 떼어 시험할 수 있게 계산만 여기 둔다.
// 값은 예전 Pi 드라이버(waffle_mpx turtlebot3_manipulation_system.cpp, 12-02 실물 사용)에서 옮겨 왔다.
#ifndef RECYCLE_HARDWARE__ARM_MOTION_HPP_
#define RECYCLE_HARDWARE__ARM_MOTION_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>

namespace robotis
{
namespace recycle_hardware
{
using ArmPose = std::array<double, 4>;  // joint1..joint4 [rad]

// 관절이 ±180°(모터 한 바퀴 범위)를 넘어가 있을 때 그 값을 목표로 쓰면 모터가 반대쪽으로
// 한 바퀴 가까이 돈다 (12-02 joint1 3.24 rad 에서 실제 발생) → 이때는 기동하지 않는다
constexpr double kWrapLimit = 3.1416;
// 끌 때 돌아갈 자세의 각도 상한. ±180° 를 넘는 목표는 모터가 반대쪽으로 돌아서 간다
constexpr double kReturnLimit = 3.10;
// 천천히 옮길 때 관절 속도 [rad/s] 와 이동 시간 범위 [s]: launch 종료 대기(5 s) 안에 끝나게 한다
constexpr double kSmoothSpeed = 0.3;
constexpr double kSmoothMinSec = 1.5;
constexpr double kSmoothMaxSec = 3.0;
constexpr double kSmoothStepSec = 0.02;  // 중간 목표를 보내는 간격
// 이보다 작게 움직이면 옮기지 않는다 [rad]
constexpr double kSmoothSkip = 1e-3;

// 두 자세에서 가장 크게 다른 관절의 차이 [rad]
inline double max_joint_error(const ArmPose & a, const ArmPose & b)
{
  double error = 0.0;
  for (std::size_t i = 0; i < a.size(); ++i) {
    error = std::max(error, std::fabs(a[i] - b[i]));
  }
  return error;
}

// ±kWrapLimit 를 넘은 첫 관절 번호 (0..3). 없으면 -1
inline int find_wrapped_joint(const ArmPose & q)
{
  for (std::size_t i = 0; i < q.size(); ++i) {
    if (std::fabs(q[i]) >= kWrapLimit) {
      return static_cast<int>(i);
    }
  }
  return -1;
}

// 끌 때 돌아갈 목표: 시작 자세를 ±kReturnLimit 안으로 자른 값
inline ArmPose return_target(const ArmPose & start)
{
  ArmPose target = start;
  for (double & angle : target) {
    angle = std::clamp(angle, -kReturnLimit, kReturnLimit);
  }
  return target;
}

// 기동 때 팔을 판에서 살짝 띄우는 기준 (ros2_control 하드웨어 파라미터 startup_lift_*).
// 예전 Pi 드라이버는 좁은 한계(joint2 >= -0.57π, joint3 <= 0.44π) 안쪽 3°(0.0524 rad)까지 들었다
// → joint2 -1.74, joint3 1.33. 지금 URDF 한계는 휴식 자세까지 넓어서 한계와 따로 둔다.
struct LiftBounds
{
  double joint2_min = -1.74;  // [rad] joint2 가 이보다 작으면(뒤로 누움) 여기까지 세운다
  double joint3_max = 1.33;   // [rad] joint3 가 이보다 크면(접힘) 여기까지 편다
};

// 기동 때 옮겨 갈 자세. joint2·joint3 만 기준까지 옮기고, 이미 기준 안쪽이면 그대로 둔다
inline ArmPose lift_target(const ArmPose & q, const LiftBounds & bounds)
{
  ArmPose target = q;
  target[1] = std::max(q[1], bounds.joint2_min);
  target[2] = std::min(q[2], bounds.joint3_max);
  return target;
}

// 이동을 몇 걸음(kSmoothStepSec 간격)으로 나눌지. 가장 많이 움직이는 관절이 kSmoothSpeed 로 가는
// 시간을 [kSmoothMinSec, kSmoothMaxSec] 로 자른다. 움직일 필요가 없으면 0
inline int smooth_step_count(const ArmPose & from, const ArmPose & to)
{
  const double max_diff = max_joint_error(from, to);
  if (max_diff < kSmoothSkip) {
    return 0;
  }
  const double duration = std::clamp(max_diff / kSmoothSpeed, kSmoothMinSec, kSmoothMaxSec);
  return static_cast<int>(std::lround(duration / kSmoothStepSec));
}

// step 번째(1..steps) 중간 자세. 코사인 보간이라 출발과 도착에서 천천히 움직이고, step == steps 이면 to
inline ArmPose smooth_pose(const ArmPose & from, const ArmPose & to, int step, int steps)
{
  const double ratio = 0.5 - 0.5 * std::cos(M_PI * step / steps);
  ArmPose pose{};
  for (std::size_t i = 0; i < pose.size(); ++i) {
    pose[i] = from[i] + (to[i] - from[i]) * ratio;
  }
  return pose;
}
}  // namespace recycle_hardware
}  // namespace robotis
#endif  // RECYCLE_HARDWARE__ARM_MOTION_HPP_

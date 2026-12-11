#pragma once

#include <cmath>

namespace recycle_control
{

// ALIGN 첫 구간 (pre) 을 어떻게 갈지. 12-10 시뮬: Drive 가 물체 앞 0.30 m 에 세운 뒤 grasp_cell 0.19 m 면
// pre (= 목표에서 align_pre_m 뒤) 가 지금 위치보다 뒤에 잡혀, 앞으로만 가는 구간이 180° 돌아 거기로 갔다 다시 돌아왔다.
enum class PreLeg { SKIP, FORWARD, REVERSE };

// here·pre = (x, y), yaw = 마지막 목표 방향. pre 가 skip_m 안이면 건너뜀, 목표 방향으로 지금보다 뒤면 후진
inline PreLeg pre_leg(double here_x, double here_y, double pre_x, double pre_y, double yaw, double skip_m = 0.03)
{
  const double dx = pre_x - here_x, dy = pre_y - here_y;
  if (std::hypot(dx, dy) < skip_m) {return PreLeg::SKIP;}
  return dx * std::cos(yaw) + dy * std::sin(yaw) < 0.0 ? PreLeg::REVERSE : PreLeg::FORWARD;
}

}  // namespace recycle_control

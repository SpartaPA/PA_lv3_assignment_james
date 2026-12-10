#pragma once

#include <cmath>

namespace recycle_control
{

// 제자리 회전 방향. turn_dir = 처음 고른 방향 (벽 때문에 긴 쪽일 수 있음), near = 이번 회전에서 목표 근처에 한 번 닿았는지,
// cmd_w = 회전 제어기가 낸 각속도 (부호 = 짧은 쪽).
// 목표 근처에 닿은 뒤에는 제어기 부호를 따른다: 지나쳤을 때 고정 방향으로 계속 돌면 거의 한 바퀴를 더 돈다 (12-10 시뮬 +395°).
// 되돌아가는 각은 방금 쓸고 지나온 호라 벽 검사 없이도 안전하다
inline double turn_direction(double turn_dir, bool near, double cmd_w)
{
  return near ? std::copysign(1.0, cmd_w) : turn_dir;
}

constexpr double kTurnNearRad = 0.3;  // 이 안에 들어오면 near (한 tick 회전량 1 rad/s × 0.1 s 보다 넉넉히)

}  // namespace recycle_control

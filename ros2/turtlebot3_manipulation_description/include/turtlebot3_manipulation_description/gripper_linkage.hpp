// 그리퍼 크랭크·로드 각 (손가락 위치로 계산). 팀 ninja_turtle arm_state_publisher 링크 계산의 C++ 이식.
// 슬라이더-크랭크, f70246 그리퍼 형상 (CAD 손목 좌표, m / rad). 원본: config/gripper_linkage.yaml
#pragma once

#include <Eigen/Dense>

#include <algorithm>
#include <array>
#include <cmath>
#include <optional>

namespace turtlebot3_manipulation_description
{

constexpr double kQMin = -0.003;
constexpr double kQMax = 0.020;

// 손가락 위치 q [m] -> (크랭크, 왼쪽 로드, 오른쪽 로드) [rad]. 링크가 닫히지 않으면 nullopt.
inline std::optional<std::array<double, 3>> solve_linkage(double q)
{
  using Eigen::Vector3d;
  static const Vector3d AXIS = Vector3d(0.617502340199456, -0.292974613021111, -0.729970366503549).normalized();
  static const Vector3d CENTER(0.0192560308655604, -0.00913604229325333, -0.0403204421046566);
  static const Vector3d SLIDE(0.428628063123727, 0.903481036260797, -2.48981564071871e-05);
  static const Vector3d BASIS_E(0.428628063123727, 0.903481036260797, -2.48981564071871e-05);
  static const Vector3d BASIS_T(0.659521677696038, -0.312870409662285, 0.683478795140535);
  static const Vector3d FINGER_PIN_Q0[2] = {{0.0363703506666601, 0.0141787026983163, -0.0461597144674409},
                                            {0.0120217498033399, -0.0371383839983163, -0.0461606931325592}};
  static const Vector3d CRANK_PIN_CAD[2] = {{0.0358971613001141, -0.0062730583177814, -0.0383516562051884},
                                            {0.0124949382856456, -0.0166866213156626, -0.0539687530230128}};
  static const Vector3d FINGER_PIN_CAD[2] = {{0.0447943336385686, 0.031935146505626, -0.0461602050775458},
                                             {0.00359776560704854, -0.0548948249148685, -0.0461602049297265}};
  constexpr double CRANK_RADIUS = 0.0150000005767194;
  constexpr double ROD_LENGTH = 0.0400000003367451;
  constexpr double CAD_PIN_ALPHA = 0.865888198610095;
  constexpr double THETA0 = 1.43535990442675;
  constexpr double PHI0[2] = {-1.42879323330715, -1.42879335008252};

  if (!std::isfinite(q)) return std::nullopt;
  q = std::clamp(q, kQMin, kQMax);
  const Vector3d f = FINGER_PIN_Q0[0] - CENTER + SLIDE * q;
  const double x = f.dot(BASIS_E), y = f.dot(BASIS_T);
  const double d = std::hypot(x, y);
  if (d < 1e-12) return std::nullopt;
  const double c = (d * d + CRANK_RADIUS * CRANK_RADIUS - ROD_LENGTH * ROD_LENGTH) / (2.0 * CRANK_RADIUS * d);
  if (std::abs(c) > 1.0 + 1e-10) return std::nullopt;
  const double theta = std::atan2(y, x) + std::acos(std::clamp(c, -1.0, 1.0)) - CAD_PIN_ALPHA;
  const Eigen::AngleAxisd R(theta, AXIS);

  std::array<double, 3> out{theta - THETA0, 0.0, 0.0};
  for (int s = 0; s < 2; ++s) {
    const double sign = s == 0 ? 1.0 : -1.0;
    const Vector3d pin = CENTER + R * (CRANK_PIN_CAD[s] - CENTER);
    Vector3d u = FINGER_PIN_Q0[s] + sign * SLIDE * q - pin;
    Vector3d u0 = FINGER_PIN_CAD[s] - CRANK_PIN_CAD[s];
    u -= AXIS * u.dot(AXIS);
    u0 -= AXIS * u0.dot(AXIS);
    out[s + 1] = std::atan2(AXIS.dot(u0.cross(u)), u0.dot(u)) - theta - PHI0[s];
  }
  return out;
}

}  // namespace turtlebot3_manipulation_description

// VLA 원출력 한 개를 판정하는 순수 함수. ROS 메시지에 의존하지 않아 단위 테스트가 쉽다.
// 기준: docs/mission_spec_v1.md §8 (VLA 담당 동작과 허용 범위)
//
// upstream learning/ros_policy.py (--execute 없이) 가 /learning/predicted_action 으로 내보내는 7 값:
//   [linear_m_s, yaw_rad_s, joint1, joint2, joint3, joint4, gripper_left_joint]  (actions.py NAMES)
//   바퀴 2 값은 속도, 관절 5 값은 절대 목표 위치 (rad, 그리퍼는 m).
//
// 판정 (범위 밖 값을 잘라서 보내지 않는다 — 거부하고 기록):
//   1) 창이 닫혀 있으면 window_closed (기록만)
//   2) 형식: 이름 7 개가 NAMES 와 같은 순서 (비어 있으면 거부), 모두 유한, 관측 나이 [-future_tolerance, max_stamp_age),
//      이 창에서 직전에 판정한 관측보다 stamp 가 뒤 (같거나 이전 = 중복·역순 → 거부)
//   3) 성분별 판정
//      - 바퀴: 0 이 아니면 rejected (base_not_allowed_in_<role>), 0 이면 ignored. 어느 쪽이든 보내지 않음
//      - 그리퍼: 역할에 없으면 보내지 않음. 접근(approach) 중 닫기 후보는 rejected (열림 유지)
//               역할에 있으면 팔과 같은 방식 (목표 검사 → 한 걸음 → 걸음 검사)
//      - 팔: [목표 검사] 절대 목표의 관절 한계(URDF - margin)·바닥 높이(FK)·pre-grasp 아래로 지나침(overshoot)
//            [걸음 검사] 실제로 보낼 한 걸음을 Gate 와 같은 TrajectoryChecker 로 (보간 경로의 keepout·바닥·속도)
//            관절 공간 경로 검사는 보낼 걸음에만 한다 (모델 목표까지의 긴 경로는 보내지 않으므로)
//   4) 팔이 거부되면 전체 reject (그리퍼도 보내지 않음). 보낼 성분이 있으면 accept, 없으면 hold
#pragma once

#include <map>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Geometry>

#include "recycle_kinematics/arm_kinematics.hpp"
#include "recycle_kinematics/robot_model.hpp"
#include "recycle_safety_gate/checks.hpp"

namespace recycle_vla
{

// actions.py NAMES 와 같은 순서
inline const std::vector<std::string> kActionNames{
  "linear_m_s", "yaw_rad_s", "joint1", "joint2", "joint3", "joint4", "gripper_left_joint"};
inline const std::vector<std::string> kArmJoints{"joint1", "joint2", "joint3", "joint4"};
inline const std::string kGripperJoint = "gripper_left_joint";

struct RawAction
{
  double stamp = 0.0;                // 영상 stamp [s] (ros_policy 가 header = 영상 header)
  std::vector<std::string> names;    // NAMES 와 같아야 함 (비어 있으면 거부)
  std::vector<double> values;
};

struct DecisionConfig
{
  double max_stamp_age = 0.5;        // s, 관측 나이 상한 (spec §8)
  double future_tolerance = 0.1;     // s, stamp 가 now 보다 이만큼 앞서는 것까지 허용 (시계 오차)
  double joint_state_timeout = 0.5;  // s, Gate 와 같은 값
  double step_time = 0.5;            // s, 한 걸음의 time_from_start (Gate arm.min_first_point_time 이상)
  double arm_max_step = 0.07;        // rad, 관절당 한 걸음 최대 이동
  double gripper_max_step = 0.006;   // m
  double hold_tolerance_arm = 0.01;  // rad, 모든 관절이 목표와 이만큼 가까우면 보내지 않음 (hold)
  double hold_tolerance_gripper = 0.001;  // m
  double floor_clearance = 0.01;     // m, Gate arm.floor_clearance (link2~link5 원점)
  double tip_floor_clearance = 0.0;  // m, Gate arm.tip_floor_clearance (end_effector_link)
  double base_zero_tolerance = 1e-3; // 바퀴 성분이 이보다 크면 "명령" 으로 보고 거부
  double gripper_close_threshold = 0.005;  // m, 그리퍼 후보가 이보다 작으면 닫기 후보
};

// 한 채널(팔 또는 그리퍼) 명령
struct ChannelCommand
{
  std::vector<std::string> joints;
  std::vector<double> target;        // 모델 절대 목표 (역할 밖 관절은 현재값)
  std::vector<double> step;          // 실제로 보낼 한 걸음
};

// 성분별 판정 (spec §8 표의 항목 단위)
struct Component
{
  std::string verdict = "not_commanded";  // accepted | hold | rejected | ignored | not_commanded
  std::string reason;
  std::string check;                       // 거부한 검사: format | role | target | step
};

struct Decision
{
  // window_closed | reject | accept | hold
  std::string verdict;
  std::string reason;
  std::string check;                 // 거부한 검사 (reject 일 때): format | target | step | role
  Component base, arm_part, gripper_part;
  std::vector<std::string> notes;    // 형식 변환 기록 (절대 목표 → 한 걸음)
  std::optional<ChannelCommand> arm;
  std::optional<ChannelCommand> gripper;
  bool send = false;
  std::map<std::string, std::pair<double, double>> limits;  // 사용한 안전 한계 [lo, hi]
  std::optional<Eigen::Vector3d> target_ee;  // 모델 목표 자세의 end_effector_link 위치 (FK, base 기준)
};

struct DecisionInput
{
  RawAction raw;
  double now = 0.0;                          // s, 같은 시계 (sim 이면 sim 시간)
  bool window_open = false;
  std::string role = "approach";
  std::vector<std::string> role_joints;      // 이 역할이 움직여도 되는 관절
  recycle_kinematics::JointValues current;   // joint_states
  double joint_state_age = 1e9;              // s
  std::optional<Eigen::Vector3d> pregrasp;   // pre-grasp 목표 (kin.base() = base_footprint 기준)
  double pos_tolerance = 0.015;              // m
  std::optional<double> last_stamp;          // s, 이 창에서 직전에 판정한 관측 stamp (없으면 검사 안 함)
};

// arm / gripper: Gate 와 같은 파라미터로 만든 검사기. kin: FK (바닥·overshoot). nullptr 이면 거부
Decision decide(
  const DecisionInput & in, const recycle_safety_gate::TrajectoryChecker * arm,
  const recycle_safety_gate::TrajectoryChecker * gripper, const recycle_kinematics::ArmKinematics * kin,
  const DecisionConfig & cfg);

// 현재 관절 값에서 end_effector_link 위치 (kin.base() 기준)
Eigen::Vector3d ee_position(const recycle_kinematics::ArmKinematics & kin, const recycle_kinematics::JointValues & q);
// pre-grasp 목표까지 위치 오차 [m]. 팔 관절이 없거나 NaN 이면 nullopt
std::optional<double> ee_error(
  const recycle_kinematics::ArmKinematics & kin, const recycle_kinematics::JointValues & q,
  const Eigen::Vector3d & target);

}  // namespace recycle_vla

// pick/place 를 관절 경유점 목록으로 바꾼다. ROS 에 의존하지 않는다.
//
// 원칙 (upstream tools/arm_pose.py 의 2단 이동과 같은 생각):
//  - joint1 회전은 팔을 접은 운반 자세에서만 한다 (팔을 편 채 돌며 카메라·차체를 치지 않게)
//  - 파지점 위 pregrasp → 파지 → 들기 순서
//  - 각 구간 시간은 가장 많이 움직이는 관절 기준 max_speed 로 정한다 (Gate 상한보다 낮게)
#pragma once

#include <optional>
#include <string>
#include <vector>

#include "recycle_kinematics/arm_kinematics.hpp"

namespace recycle_manipulation
{

using recycle_kinematics::JointValues;

struct Waypoint
{
  std::string label;
  JointValues joints;  // joint1..joint4
  double duration;     // 이전 점에서 오는 시간 [s]
};

struct PlannerConfig
{
  std::vector<double> carry{0.0, -1.0, 0.7, 0.3};  // SRDF home 과 같은 접힌 자세 (joint1 은 덮어씀)
  double pregrasp_offset = 0.06;  // m, 접근 방향 반대로
  double lift_height = 0.08;      // m
  double max_speed = 0.4;         // rad/s
  double carry_speed = 0.2;       // rad/s, 물체를 든 뒤 (빠르면 Isaac 에서 물체가 튕겨 나갔다)
  double min_segment_time = 1.0;  // s
  double limit_margin = 0.06;     // rad, Gate(0.05) 보다 약간 안쪽
  // 바닥 여유: Safety Gate (safety_gate.yaml arm.*) 와 같은 값. 판정 함수도 같다 (ArmKinematics::collision)
  double floor_clearance = 0.01;          // m, link2~link5 원점
  double tip_floor_clearance = 0.02;      // m, end_effector_link
  double finger_floor_clearance = 0.005;  // m, 손가락 윤곽 점
  double finger_keepout_margin = 0.01;    // m, 손가락 윤곽과 keepout 상자 원래 크기 사이
  double wrist_floor_clearance = 0.01;    // m, 손목 D435·브라켓 윤곽 점
  double wrist_keepout_margin = 0.01;     // m, 손목 윤곽과 keepout 상자 원래 크기 사이
  double segment_step = 0.01;             // m, 링크 선분·손가락 윤곽 샘플 간격
  std::vector<std::string> keepout_links{"base_link"};
  double keepout_margin = 0.025;
};

// VLA 접근 뒤 pre-grasp 에서 시작하는 집기의 허용 범위 (manipulation.yaml pregrasp_start_*·pregrasp_align_*)
struct PregraspStart
{
  double tolerance = 0.02;        // m, 현재 손끝 ↔ 계산한 pregrasp
  double max_axis_err = 0.35;     // rad, 현재 도구 축 ↔ 계산한 접근 방향
  double max_joint_step = 0.25;   // rad, 정렬 이동(현재 → pregrasp IK) 관절마다 |Δq| 상한. 넘으면 IK 가지가 바뀐 것
};

// control_master (VLA 접근) 가 /arm_task_server 에서 읽어 오는 파라미터 이름 (PlannerConfig 필드 + base_frame).
// arm_task_server 가 declare_parameter 하는 이름과 같아야 한다
inline const std::vector<std::string> & planner_param_names()
{
  static const std::vector<std::string> names{"carry_pose", "pregrasp_offset", "lift_height", "max_speed",
    "carry_speed", "min_segment_time", "limit_margin", "floor_clearance", "tip_floor_clearance",
    "finger_floor_clearance", "finger_keepout_margin", "wrist_floor_clearance", "wrist_keepout_margin", "segment_step", "keepout_links", "keepout_margin",
    "base_frame"};
  return names;
}

struct Plan
{
  std::vector<Waypoint> approach;  // 파지/놓기 지점까지
  std::vector<Waypoint> retreat;   // 그리퍼 동작 뒤 운반 자세까지
  std::string error;               // 비어 있지 않으면 실패
  bool ok() const { return error.empty(); }
};

class ArmPlanner
{
public:
  ArmPlanner(const recycle_kinematics::RobotModel & model, PlannerConfig config);

  // target: base_footprint 기준 파지점. current: 현재 관절 값
  Plan plan_pick(const JointValues & current, const Eigen::Vector3d & target, double approach_pitch) const;
  // VLA 접근(spec §8) 뒤의 집기: 팔이 이미 pre-grasp 근처에 있다. 접기·돌기·above·pregrasp 이동을 하지 않고
  // 현재 자세에서 pregrasp 정렬(작은 보정) → descend → grasp. 다음이면 움직이지 않고 실패:
  //  손끝이 pregrasp_point 에서 tolerance 보다 멂 / 도구 축이 max_axis_err 보다 다름 / 현재 자세가 충돌 근사에 걸림 /
  //  정렬 이동이 어느 관절이든 max_joint_step 보다 큼 (IK 가지 바뀜) / 정렬 이동 중간 자세가 충돌 근사에 걸림
  Plan plan_pick_from_pregrasp(const JointValues & current, const Eigen::Vector3d & target, double approach_pitch,
    const PregraspStart & start) const;

  // 물품 중심(base 기준) → 손끝 파지점: grasp_depth 만큼 접근 방향(joint1 축에서 바깥, pitch 만큼 아래)으로 민다.
  // arm_task_server PICK 과 mission VLA 접근 목표가 같은 함수를 쓴다.
  Eigen::Vector3d grasp_point(const Eigen::Vector3d & object, double approach_pitch, double grasp_depth) const;
  // 파지점 → pre-grasp 손끝 위치 (plan_pick 의 "pregrasp" 경유점과 같은 점: 파지 자세 도구 축 반대로 pregrasp_offset).
  // 파지점에 IK 해가 없으면 nullopt (why 에 사유)
  std::optional<Eigen::Vector3d> pregrasp_point(
    const Eigen::Vector3d & target, double approach_pitch, std::string * why) const;
  // 놓기: target 위치에서 그리퍼를 연다 (들어 올리는 구간 없음)
  Plan plan_place(const JointValues & current, const Eigen::Vector3d & target, double approach_pitch) const;
  // 운반 자세(joint1 = yaw)로. yaw 생략 시 현재 joint1 유지 후 0 으로
  std::vector<Waypoint> plan_carry(const JointValues & current, std::optional<double> yaw) const;

  // IK 해 중 현재와 가장 가깝고 충돌 근사를 통과하는 것
  std::optional<JointValues> best_ik(
    const Eigen::Vector3d & target, double approach_pitch, const JointValues & near, std::string * why) const;

  const recycle_kinematics::ArmKinematics & kinematics() const { return arm_; }
  const PlannerConfig & config() const { return config_; }

private:
  // 파지 자세와 그 도구 축(URDF FK, base 기준 단위 벡터). plan_pick·pregrasp_point 가 같이 쓴다
  struct GraspPose
  {
    JointValues q;
    Eigen::Vector3d tool;
  };
  std::optional<GraspPose> grasp_pose(const Eigen::Vector3d & target, double approach_pitch, std::string * why) const;
  Plan build_pick(const JointValues & current, const Eigen::Vector3d & target, double approach_pitch,
    const PregraspStart * start) const;
  // a → b 관절 직선 보간을 segment_step 에 맞춘 간격으로 샘플해 충돌 근사 검사. 걸리면 사유
  std::string segment_collision(const JointValues & a, const JointValues & b) const;
  JointValues carry_pose(double yaw) const;
  double segment_time(const JointValues & from, const JointValues & to, double speed = 0.0) const;
  bool collides(const JointValues & q, std::string * why) const;

  recycle_kinematics::ArmKinematics arm_;
  recycle_kinematics::KeepOut keepout_;
  PlannerConfig config_;
};

}  // namespace recycle_manipulation

// OpenManipulator-X 4축 팔의 해석적 IK (위치 + 접근 각도).
// 구조(joint1 = z 회전, joint2~4 = 같은 y 평면 회전)를 URDF 에서 검사하고, 다르면 생성자가 throw 한다.
// 모든 해는 RobotModel::fk 로 다시 계산해 허용 오차 안의 것만 돌려준다.
// tools/analysis/arm_ik.py 와 같은 알고리즘이다.
#pragma once

#include <array>
#include <string>
#include <vector>

#include "recycle_kinematics/robot_model.hpp"

namespace recycle_kinematics
{

inline const std::array<std::string, 4> kArmJoints{"joint1", "joint2", "joint3", "joint4"};

// 팔 충돌 근사 설정. Safety Gate · arm_planner · 미션 grasp 검사가 같은 함수(ArmKinematics::collision)를 쓴다.
// 여유·샘플 간격은 각 노드가 yaml 에서 읽는다 (safety_gate.yaml arm.*, manipulation.yaml, mission.yaml — 서로 같게).
struct ArmCollisionConfig
{
  double floor_clearance = 0.01;         // [m] link2~link5 원점의 최소 높이
  double tip_floor_clearance = 0.02;     // [m] tip(end_effector_link) 원점의 최소 높이
  double finger_floor_clearance = 0.005; // [m] 손가락 윤곽 점의 최소 높이 (손끝이 바닥을 누르지 않게)
  // 손가락 윤곽 점은 실제 표면이므로 링크 중심선용 keepout margin 대신 이 여유로 상자와 비교한다 [m]
  double finger_keepout_margin = 0.01;
  double segment_step = 0.01;            // [m] 링크 선분·손가락 윤곽 샘플 간격 (keepout 상자를 선분이 관통하는 경우)
  // 손가락 형상 (gripper_left_link 기준, 가장 벌린 상태). 메시라 URDF 로 읽을 수 없어 팀 URDF(12-02) Onshape 손가락
  // finger_a.obj 꼭짓점에서 읽은 값 (CAD, 실물 미측정). 두 단: 뿌리 블록 x -0.014~0.016, z ±0.0291, 바깥 y 0.010 /
  // 손가락 x 0.016~0.0747, z ±0.0178, 바깥 y 0.0028. 좌우는 URDF gripper_left_joint 상한 위치에 더한다.
  // (이전 9fbf0c1 gripper_left_palm.stl: 뿌리 -0.0231~0.03 z ±0.029 y 0.0276 / 손가락 ~0.065 z ±0.013 y 0.0122)
  double finger_root_back = -0.014;
  double finger_root_front = 0.016;
  double finger_root_half_height = 0.0291;
  double finger_root_outer_y = 0.010;
  double finger_tip = 0.0747;
  double finger_tip_half_height = 0.0178;
  double finger_tip_outer_y = 0.0028;
  // 손목 D435 + 브라켓 (팀 URDF 12-02, link5 위 약 6 cm). 상자 표면을 segment_step 격자로 샘플한 점을 손가락 윤곽처럼
  // 바닥 여유와 keepout(상자 원래 크기 + wrist_keepout_margin) 으로 검사한다. 손목 카메라가 없는 URDF 면 점이 없다.
  //  - D435 몸체: URDF camera_link 의 box 충돌형상 (d435.urdf.xacro, 25.05 x 90 x 25 mm) 을 로드한 모델에서 그대로 씀
  //  - 브라켓: URDF 충돌형상이 메시(project3_wrist.stl)라 읽을 수 없어, 그 STL 꼭짓점 min/max (scale 0.001,
  //    wrist_bracket 기준) 를 적음. 경사진 판의 축정렬 경계 상자라 실제보다 크다 (보수적). 시험이 STL 과 대조한다.
  //    나사(project3_hardware.stl)는 URDF 에서 visual 만이라 넣지 않음.
  double wrist_floor_clearance = 0.01;   // [m] 손목 카메라·브라켓 윤곽 점의 최소 높이
  double wrist_keepout_margin = 0.01;    // [m] 손목 윤곽(표면)과 keepout 상자 원래 크기 사이
  Eigen::Vector3d wrist_bracket_lo{0.016, -0.041, 0.0378};       // [m] wrist_bracket 기준 경계 상자 아래 모서리
  Eigen::Vector3d wrist_bracket_hi{0.0465, 0.041, 0.08695929};   // [m] 위 모서리
};

struct IkSolution
{
  std::array<double, 4> q{};
  double position_error = 0.0;
  double approach_error = 0.0;  // rad
  JointValues values() const;
};

class ArmKinematics
{
public:
  explicit ArmKinematics(
    const RobotModel & model, std::string base = "base_footprint", std::string tip = "end_effector_link");

  // target: base 기준 [m]. approach_pitch: 도구 x축이 수평 아래로 기운 각도 (0 = 수평, pi/2 = 수직 아래).
  // limit_margin 만큼 관절 한계를 안쪽으로 줄여 검사한다.
  std::vector<IkSolution> solve(
    const Eigen::Vector3d & target, double approach_pitch, double limit_margin = 0.0,
    bool outward_only = true, double pos_tol = 1e-4, double ang_tol = 1e-3) const;

  IkSolution verify(const std::array<double, 4> & q, const Eigen::Vector3d & target, double approach_pitch) const;

  // 충돌 근사 검사용 점: link2..link5 원점과 tip (base 기준)
  std::vector<std::pair<std::string, Eigen::Vector3d>> link_points(const JointValues & q) const;
  // 손가락 윤곽 (base 기준, 가장 벌린 상태): 좌우 × 위아래 4 개의 꺾은선, 각각 뿌리 뒤 → 뿌리 앞 → 손가락 시작 → 손끝.
  // URDF 에 gripper_left_joint 가 없으면 빈 목록.
  std::vector<std::vector<Eigen::Vector3d>> finger_outline(const JointValues & q, const ArmCollisionConfig & c) const;
  // 손목 카메라·브라켓 윤곽 (base 기준): 상자마다 (이름, 표면 격자 점). 격자 간격 segment_step, 모서리 포함.
  // link5 에 고정 관절로만 이어진 링크의 URDF box 충돌형상 (camera_link) + wrist_bracket 경계 상자.
  // URDF 에 손목 카메라가 없으면 (wrist_d435:=false) 빈 목록.
  std::vector<std::pair<std::string, std::vector<Eigen::Vector3d>>> wrist_outline(
    const JointValues & q, const ArmCollisionConfig & c) const;

  // 충돌 근사. 비어 있으면 통과, 아니면 이유.
  //  바닥: link2~link5 원점 ≥ floor_clearance, tip ≥ tip_floor_clearance, 손가락 윤곽 점 ≥ finger_floor_clearance,
  //   손목 윤곽 점 ≥ wrist_floor_clearance
  //  keepout(nullptr 이면 생략): link3→link4→link5→tip 선분 (keepout 상자 margin 그대로) 과
  //   손가락 윤곽 꺾은선 (상자 원래 크기 + finger_keepout_margin) 을 segment_step 간격으로 샘플,
  //   손목 윤곽 점 (상자 원래 크기 + wrist_keepout_margin).
  //   (link2 원점은 차체 상자 안에 있어 link2→link3 선분은 보지 않는다. 바닥은 평면이라 직선 선분의 최저점이
  //    끝점이므로 끝점 검사로 충분하다 — 관절 보간 중 바닥을 지나는 경우는 호출자가 자세를 샘플해 잡는다.)
  std::string collision(const JointValues & q, const KeepOut * keepout, const ArmCollisionConfig & c) const;

  const RobotModel & model() const { return model_; }
  const std::string & base() const { return base_; }
  const std::string & tip() const { return tip_; }
  const Eigen::Vector3d & joint1_origin() const { return j1_origin_; }
  // 평면 벡터 (x, z): joint2 위치, a = j2→j3, b = j3→j4, c = j4→tip
  Eigen::Vector2d j2, a, b, c;

private:
  RobotModel model_;  // 값으로 보관 (수명 문제 방지)
  std::string base_;
  std::string tip_;
  Eigen::Vector3d j1_origin_;  // joint1 회전축 위치 (base 기준)
  bool has_fingers_ = false;
  Eigen::Vector3d finger_origin_;  // 가장 벌린 gripper_left_link 원점 (link5 기준)
  // 손목 상자: link5 기준 상자 중심 자세와 크기. 브라켓은 크기가 설정값이라 자세(wrist_bracket 프레임)만 보관
  struct WristBox { std::string name; Eigen::Isometry3d center; Eigen::Vector3d size; };
  std::vector<WristBox> wrist_boxes_;
  bool has_bracket_ = false;
  Eigen::Isometry3d bracket_frame_ = Eigen::Isometry3d::Identity();  // wrist_bracket 프레임 (link5 기준)
};

// gripper_left_joint = q 일 때 좌우 손가락 링크 원점 간격 [m] (mimic 반영)
double finger_gap(const RobotModel & model, double q);

}  // namespace recycle_kinematics

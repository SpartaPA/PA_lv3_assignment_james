// 그리퍼가 물체를 쥐고 있는지 판정한다. ROS 에 의존하지 않는다 (입력은 모두 인자로).
//
// arm_task_server 는 이 함수로
//  - PICK 닫은 뒤·들어 올린 뒤, PLACE 놓기 전 빈손 검사
//  - 운반 중 /manipulation/holding 주기 판정 (HoldingTracker)
// 을 한다.
#pragma once

#include <optional>

#include "recycle_kinematics/robot_model.hpp"

namespace recycle_manipulation
{

// 닫으라고 했는데 아직 거의 열린 위치인가 (열기·닫기 거리의 10 % 안)
bool gripper_still_open(double grip, double open_position, double close_position);

// 그리퍼 값을 URDF 규약(상한 = 열림, 하한 = 닫힘)과 실물 값 사이에서 바꾼다.
// reversed 면 상·하한의 가운데를 기준으로 뒤집는다 (로봇마다 그리퍼 방향이 다르다. pa05 는 값이 커질수록 닫힘, 2026-12-05).
// 뒤집기는 두 번 하면 원래 값이라 읽을 때(실물 → URDF)와 보낼 때(URDF → 실물) 같은 함수를 쓴다.
double mirror_gripper(double value, double lower, double upper, bool reversed);

// 손가락 부위별 안쪽 면 (관절 프레임 간격 대비, 양쪽 합) [m]. 팀 URDF(12-02) Onshape 손가락 메시에서 계산 (CAD, 실물 미측정):
//   손끝~깊이 4.5 cm 패드 −37.6 mm (한쪽 18.8 mm 안쪽), 4.5~5.5 cm −43.4 mm, 5.5 cm 이상(뿌리) −51 mm.
//   → 손끝 안쪽 간격 ≈ 2·q + 19.2 mm (q −0.003 → 13 mm, 0.020 → 59 mm)
//   (이전 9fbf0c1 gripper_left_palm.stl: 손끝 +8, 중간 −6, 뿌리 −24 mm)
double finger_face_offset(double depth);

struct EmptyHandParams
{
  double gripper_lower = -0.003;   // 빈손으로 끝까지 닫힌 위치 (arm_task_server: 실측 gripper.empty_closed_position, 없으면 URDF 하한)
  double empty_threshold = 0.004;  // 폭을 모를 때: 하한 + 이 값 이하면 빈손
  double width_tolerance = 0.008;  // 폭을 알 때: 안쪽 간격 < 폭 − 이 값 이면 빈손
};

struct EmptyHandResult
{
  bool empty = false;
  bool by_width = false;  // true = 손가락 안쪽 간격과 물체 폭으로 판정 (inner_gap 유효)
  double inner_gap = 0.0;  // 손가락 안쪽 간격 [m]
};

// 그리퍼가 비었나. 물체 폭을 알면 손가락 안쪽 간격이 폭보다 많이 작을 때, 모르면 끝까지 닫혔을 때
//   grip: gripper_left_joint 값 (모르면 호출 쪽에서 gripper_lower 를 넣는다 = 빈손 쪽)
//   joint_gap: finger_gap(model, grip) 결과. 모델이 없으면 nullopt → 폭을 몰라도 같은 끝까지-닫힘 판정
EmptyHandResult check_empty_hand(
  double grip, double width, double depth, std::optional<double> joint_gap, const EmptyHandParams & p);

// 모델로 finger_gap 을 계산해 위 함수를 부른다 (model 이 nullptr 이면 폭 판정 생략)
EmptyHandResult check_empty_hand(
  double grip, double width, double depth, const recycle_kinematics::RobotModel * model,
  const EmptyHandParams & p);

// 운반 중 "쥐고 있음" 상태. 연속 debounce 번 빈손이면 false 로 바꾼다
class HoldingTracker
{
public:
  explicit HoldingTracker(int debounce = 3);

  // PICK 성공: 쥔 물체의 폭·깊이를 기억하고 true
  void grasped(double width, double depth);
  // 놓음·그리퍼 열기·PICK 실패 등: false
  void released();
  // 주기 판정 한 번. holding 중 빈손이 debounce 번 연속이면 false 로 바꾸고 true 를 돌려준다
  bool update(bool empty_now);

  bool holding() const { return holding_; }
  double width() const { return width_; }
  double depth() const { return depth_; }
  int empty_count() const { return empty_count_; }

private:
  int debounce_;
  bool holding_ = false;
  double width_ = 0.0, depth_ = 0.0;
  int empty_count_ = 0;
};

}  // namespace recycle_manipulation

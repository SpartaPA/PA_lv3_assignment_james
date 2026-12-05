// VLA 접근 (docs/mission_spec_v1.md §7 6단계·§8) 의 판단 로직. ROS 에 의존하지 않는다 (gtest 대상).
//  - pre-grasp 목표: arm_task_server PICK 과 같은 함수 (recycle_manipulation ArmPlanner) 로 계산
//  - /vla/result outcome → 사이클 처리 (평가 회차는 계산 경로로 대신하지 않는다)
#pragma once

#include <optional>
#include <string>

#include <Eigen/Core>

#include "recycle_manipulation/arm_planner.hpp"

namespace recycle_mission
{

constexpr const char * kVlaFailStage = "Pick/MOVE_ARM_TO_PREGRASP";  // 회차 결과 fail_stage (= stage_name(PICK, MOVE_ARM_TO_PREGRASP))
constexpr const char * kVlaFallbackKind = "vla_fallback";  // 연습 회차 계산 경로 대신 = 개입 (자율 아님)

// outcome: 어댑터 /vla/result 의 reached | timeout | stopped | rejected, 그리고 미션 쪽에서 만든 것
//   enable_refused (/vla/enable 거부·서비스 없음·응답 없음), no_result (창을 열었는데 결과가 안 옴),
//   target_error (pre-grasp 목표 계산 실패: TF·IK)
enum class ApproachAction
{
  PICK_FROM_PREGRASP,  // reached → PICK (start_from_pregrasp: 접기·pregrasp 이동 없이 내려감)
  RETRY,               // 같은 PICK 단계에서 창을 다시 연다 (spec §7: 시간 초과 → 재시도 1회)
  FALLBACK,            // 연습 회차 + vla_fallback_in_practice: 계산 접근으로 PICK, 개입 vla_fallback 기록
  FAIL                 // 사이클 실패 (fail_stage Pick/MOVE_ARM_TO_PREGRASP)
};
const char * to_string(ApproachAction a);

struct ApproachPolicy
{
  bool fallback_in_practice = false;
  int max_attempts = 2;  // 창 여는 최대 횟수 (timeout 일 때만 다시 연다). 2 = 재시도 1회
};

struct ApproachDecision
{
  ApproachAction action = ApproachAction::FAIL;
  std::string reason;
};

// attempt: 방금 끝난 창이 몇 번째인지 (1 부터)
ApproachDecision decide_vla_approach(
  const std::string & outcome, const std::string & outcome_reason, const std::string & run_kind, int attempt,
  const ApproachPolicy & policy);

// 회차 시작 때 VLA 접근 사용 여부. 평가 회차는 use_vla_approach 와 상관없이 켠다 (발제: 실물 VLA 필수).
struct VlaRunPlan
{
  bool use = false;      // 이 회차에서 PICK 앞 VLA 접근을 하나
  std::string refuse;    // 비어 있지 않으면 회차 시작 거부 사유
  std::string warning;   // 시작은 하지만 알릴 것 (연습 회차에 /vla/enable 없음 등)
};
// planner_why: pre-grasp 계산기가 준비 안 됐으면 사유 ("" = 준비됨)
VlaRunPlan plan_vla_run(bool use_param, const std::string & run_kind, bool service_ready,
  const std::string & planner_why);

// VLA 창이 닫힌 뒤 팔이 멈췄는지 (어댑터는 진행 중 걸음을 비동기로 취소한다 → 다음 팔 명령 전에 기다린다)
enum class Settle { WAIT, OK, TIMEOUT };
struct SettleParams
{
  double timeout_s = 10.0;            // 이 안에 멈추지 않으면 실패
  double max_joint_velocity = 0.05;   // rad/s, 팔 관절 |속도| 상한
  double hold_s = 0.3;                // 위 조건이 이만큼 이어져야 멈춤
};
// status_after_close: 창이 닫힌 뒤에 받은 /safety/status 가 있음, arm_busy: 그 상태의 값,
// still_s: 팔 관절 속도가 상한 아래로 머문 시간 (joint_states 가 오래됐으면 0)
Settle judge_settle(double elapsed, bool status_after_close, bool arm_busy, double still_s, const SettleParams & p);

// PICK 목표(물품 중심, base 기준) → VLA 에 줄 pre-grasp 손끝 목표 (base 기준).
// arm_task_server: target = grasp_point(물품, pitch, depth) → plan_pick 의 "pregrasp" 경유점. 같은 두 함수를 부른다.
std::optional<Eigen::Vector3d> vla_pregrasp_target(
  const recycle_manipulation::ArmPlanner & planner, const Eigen::Vector3d & object_base, double approach_pitch,
  double grasp_depth, std::string * why);

}  // namespace recycle_mission

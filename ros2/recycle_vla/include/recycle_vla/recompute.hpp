// VLA 어댑터 기록(vla.jsonl)의 원출력을 어댑터와 **같은** decide() 에 다시 넣어 기록된 판정과 대조한다.
// (project3overview ⑪: 저장된 원출력으로 행동 변환·거부를 다시 계산하고 원 회차와 대조 — 모델 재추론 아님)
//
// 입력 (step 줄): raw_names, raw_text (NaN 도 문자열로), image_stamp_sec/nanosec, latency_s, role, run_id
//   + 창 정보 (같은 run_id 의 window_open 줄): role_joints, pregrasp_target, pos_tolerance_m, 기록된 설정값
//   + 받은 시각: now_sec/now_nanosec (없는 옛 기록은 image_stamp + latency_s)
//   + 현재 관절 상태: step 줄의 joint_state ({이름: 위치}, decide() 에 넣은 그대로) 와 joint_state_age_s.
//     없는 옛 기록은 "부분 재계산": 형식 검사(이름·개수·NaN·관측 나이)까지만 재계산하고 나머지는 재계산 불가로 표시.
//   창(window_open)에 기록된 검사값은 파라미터 파일보다 우선 (실행 당시 값).
// 대조: verdict, check, 성분(base·arm·gripper) verdict·check, sent, sent_target (허용 차 1e-6).
#pragma once

#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "recycle_vla/decision.hpp"

namespace recycle_vla
{

// 어댑터 노드가 읽는 파라미터와 같은 것 (vla_adapter_node.cpp 생성자와 같은 키·같은 기본값)
struct AdapterParams
{
  std::vector<std::string> keepout_links{"base_link"};  // 손목 D435 (팀 URDF 12-02): camera_link 는 팔에 달려 keepout 아님
  double keepout_margin = 0.02;
  std::vector<std::string> arm_joints = kArmJoints;
  recycle_safety_gate::TrajectoryLimits arm_limits = default_arm_limits();
  std::vector<std::string> gripper_joints{kGripperJoint};
  recycle_safety_gate::TrajectoryLimits gripper_limits = default_gripper_limits();
  DecisionConfig cfg = default_cfg();
  std::vector<std::string> sources;  // 읽은 파일

  static recycle_safety_gate::TrajectoryLimits default_arm_limits();
  static recycle_safety_gate::TrajectoryLimits default_gripper_limits();
  static DecisionConfig default_cfg();
};

// vla_adapter.yaml (vla_adapter.ros__parameters) + safety_gate.yaml (safety_gate.ros__parameters 의
// joint_state_timeout·keepout.*·arm.*·gripper.*, launch 와 같은 규칙). 빈 경로는 건너뜀. 실패하면 예외.
AdapterParams load_adapter_params(const std::string & adapter_yaml, const std::string & gate_yaml);

// 창 하나 (window_open 줄)
struct WindowInfo
{
  std::string run_id, role;
  std::vector<std::string> role_joints;
  std::optional<Eigen::Vector3d> pregrasp;
  double pos_tolerance = 0.015;
  nlohmann::json record;
};

struct StepResult
{
  long long seq = -1;
  std::string run_id;
  std::string status;                // match | mismatch | partial | skipped
  std::string note;                  // partial·skipped 사유
  std::vector<std::string> diffs;    // 불일치 항목 "필드: 기록 X ≠ 재계산 Y"
  std::string logged_verdict, recomputed_verdict;
};

struct RecomputeSummary
{
  std::vector<StepResult> steps;
  std::map<std::string, int> counts;  // status 별
  std::vector<std::string> warnings;  // 설정 차이·창 없음 등
  bool any_mismatch() const { return counts.count("mismatch") && counts.at("mismatch") > 0; }
};

// 같은 검사기를 URDF 와 파라미터로 만든다 (노드 load_model 과 같은 구성)
class Recomputer
{
public:
  Recomputer(const std::string & urdf_xml, AdapterParams params);
  // 기록 파일 한 개 전체
  RecomputeSummary run(const std::vector<nlohmann::json> & records) const;
  // step 줄 하나 (창 정보가 없으면 nullptr = 창 닫힘)
  StepResult check_step(const nlohmann::json & step, const WindowInfo * win, std::vector<std::string> & warnings) const;

  struct Checkers;  // 모델·FK·keepout·팔/그리퍼 검사기·판정 설정 (recompute.cpp)

private:
  std::shared_ptr<const Checkers> checkers_for(const WindowInfo * win, std::vector<std::string> & warnings) const;
  std::string urdf_;
  AdapterParams p_;
  std::shared_ptr<const Checkers> base_;
  mutable std::map<std::string, std::shared_ptr<const Checkers>> per_window_;
};

// raw_text 한 칸 → double ("nan", "inf", "-inf" 포함)
double parse_raw_text(const std::string & s);

// JSON 줄 파일 읽기 (깨진 줄은 warnings 에 남기고 건너뜀)
std::vector<nlohmann::json> read_jsonl(const std::string & path, std::vector<std::string> & warnings);

}  // namespace recycle_vla

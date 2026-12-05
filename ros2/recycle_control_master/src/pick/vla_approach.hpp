// control_master 의 VLA 접근 클라이언트 (docs/mission_spec_v1.md §7 6단계·§8-1). VLA 창은 control_master 만 연다 (R8).
// PICK 직전에 /vla/enable 로 접근 창을 열고 /vla/result 를 기다린다. 팔은 직접 움직이지 않는다
// (VLA 원출력 → recycle_vla 어댑터 검사 → Safety Gate).
//
// pre-grasp 목표는 arm_task_server 와 같은 계산 (recycle_manipulation ArmPlanner::grasp_point·pregrasp_point).
// 계산에 쓰는 값(pregrasp_offset·관절 여유·충돌 근사·base_frame)은 실행 중인 arm_task_server 노드의 파라미터를
// 회차마다 다시 읽어 온다 → manipulation.yaml 한 곳에서만 정한다. 읽은 값은 vla_approach 기록 줄에 남긴다.
//
// 창이 닫힌 뒤(어떤 결과든)에는 settle() 로 팔이 멈췄는지 (Gate arm_busy=false, 관절 속도 ≈ 0) 확인한 뒤에만
// 다음 팔 명령(PICK·HOME)을 보낸다 — 어댑터는 진행 중 걸음을 비동기로 취소한다.
#pragma once

#include <deque>
#include <memory>
#include <optional>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <tf2_ros/buffer.hpp>

#include "recycle_interfaces/action/arm_task.hpp"
#include "recycle_interfaces/msg/safety_status.hpp"
#include "recycle_interfaces/msg/vla_result.hpp"
#include "recycle_interfaces/srv/vla_enable.hpp"
#include "recycle_kinematics/robot_model.hpp"
#include "recycle_manipulation/arm_planner.hpp"
#include "recycle_mission_core/logic/vla_approach_logic.hpp"

namespace recycle_mission
{

struct VlaApproachParams
{
  bool use = false;                      // use_vla_approach (평가 회차는 이 값과 상관없이 켠다)
  std::string enable_service = "/vla/enable";
  std::string result_topic = "/vla/result";
  std::string status_topic = "/safety/status";
  std::string joint_states_topic = "/joint_states";
  std::string role = "approach";
  std::string instruction = "pick_and_place";  // VLA 실행기 지시문. 비면 회차 지시 원문을 보낸다
  double timeout_s = 20.0;               // 창 시간 (spec ≤ 20 s)
  double pos_tolerance_m = 0.015;        // 완료 오차 (spec ≤ 15 mm)
  double result_grace_s = 10.0;          // 창 시간 + 이만큼 지나도 /vla/result 가 없으면 창을 닫고 no_result
  double enable_response_timeout_s = 5.0;
  double tf_max_age_s = 0.5;             // PICK 목표 → base 변환 TF 가 이보다 오래되면 target_error
  double param_fetch_timeout_s = 5.0;    // arm_task_server 파라미터 응답 대기
  std::string arm_server_node = "/arm_task_server";
  std::string retry_arm_task = "home";   // timeout 재시도 전에 팔을 되돌릴 ArmTask (관측 자세, spec §12)
  SettleParams settle;
  ApproachPolicy policy;
};

// 파라미터 선언 (use_vla_approach, vla_fallback_in_practice, vla_approach.*)
VlaApproachParams declare_vla_approach(rclcpp::Node & node);

struct VlaApproachResult
{
  std::string window_id;
  std::string outcome;   // reached | timeout | stopped | rejected | enable_refused | no_result | target_error
  std::string reason;
  double final_ee_error_m = -1.0;   // 어댑터가 창을 닫을 때 잰 손끝 ↔ pre-grasp (모르면 -1)
  double duration_s = 0.0;
  bool has_target = false;
  Eigen::Vector3d target = Eigen::Vector3d::Zero();  // pre-grasp 목표 (base_frame)
  std::string frame;
  std::string run_instruction;      // 회차 지시 원문
  std::string policy_instruction;   // /vla/enable 로 보낸 지시문
  unsigned sent = 0, rejected = 0, gate_rejected = 0;
};

class VlaApproach
{
public:
  using ArmTask = recycle_interfaces::action::ArmTask;

  VlaApproach(rclcpp::Node & node, tf2_ros::Buffer & tf, VlaApproachParams params);

  const VlaApproachParams & params() const { return p_; }
  void set_robot_description(const std::string & xml);

  // 회차 시작: 이번 회차에서 VLA 접근을 쓸지 정하고(평가 = 강제), arm_task_server 파라미터를 다시 읽는다
  VlaRunPlan prepare_run(const std::string & run_kind);
  bool use_for_run() const { return run_use_; }
  // 새 회차: arm_task_server 파라미터를 다시 읽는다 (control_master 가 /mission/status 의 새 run_id 를 보면 부름)
  void refresh_arm_params();
  // 회차 시작 검사용 (control_master → /control/status → mission_master 가 plan_vla_run 으로 판단)
  bool enable_ready() const { return enable_->service_is_ready(); }
  std::string planner_not_ready() const { return planner_ ? std::string() : not_ready_; }

  // 접근 창 열기 시작 (비동기). pick = 그 뒤 보낼 PICK 목표 (target 은 아무 frame, 최신 TF 로 base 로 바꿈)
  void start(const ArmTask::Goal & pick, const std::string & window_id, const std::string & run_instruction);
  bool active() const { return state_ != St::IDLE; }
  // 결과가 나왔으면 한 번 돌려주고 IDLE 로
  std::optional<VlaApproachResult> poll();
  // 진행 중인 창을 닫는다 (enable=false). 미션 정지·Fail 등
  void cancel(const std::string & why);

  // 창이 닫힌 뒤 팔이 멈추기를 기다리는 중인가
  bool settle_pending() const { return settle_needed_; }
  // 기다림 판정. OK 면 기다림을 끝낸다. TIMEOUT 이면 기다림은 남겨 둔다 (그 뒤 Retry 도 HOME 을 보내지 않고 멈춤).
  // OK·TIMEOUT 이면 json 에 기록 줄 ({"type":"vla_settle",...})
  Settle settle(const std::string & run_id, std::string * json);

  // 기록 줄 ({"type":"vla_approach",...})
  std::string result_json(const VlaApproachResult & r, const std::string & run_id, unsigned cycle, int attempt,
    const std::string & action, double t) const;

private:
  enum class St { IDLE, WAIT_ENABLE, OPEN, DONE };
  void fetch_arm_params();
  void build_planner();
  void finish(const std::string & outcome, const std::string & reason);
  void send_close(const std::string & why);
  void need_settle();
  void on_joint_states(const sensor_msgs::msg::JointState & m);
  std::optional<double> ee_error_now() const;
  std::string arm_params_json() const;

  rclcpp::Node & node_;
  tf2_ros::Buffer & tf_;
  VlaApproachParams p_;
  rclcpp::Client<recycle_interfaces::srv::VlaEnable>::SharedPtr enable_;
  rclcpp::Subscription<recycle_interfaces::msg::VlaResult>::SharedPtr result_sub_;
  rclcpp::Subscription<recycle_interfaces::msg::SafetyStatus>::SharedPtr status_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
  std::shared_ptr<rclcpp::AsyncParametersClient> arm_params_;
  rclcpp::TimerBase::SharedPtr setup_timer_;
  rclcpp::Clock steady_{RCL_STEADY_TIME};

  // arm_task_server 파라미터 읽기 (응답이 안 오면 param_fetch_timeout_s 뒤 다시)
  bool fetching_ = false;
  unsigned fetch_seq_ = 0;
  rclcpp::Time fetch_sent_{0, 0, RCL_STEADY_TIME};
  bool refetch_ = false;

  // 목표 계산 (arm_task_server 와 같은 값)
  std::string xml_;
  std::optional<recycle_manipulation::PlannerConfig> cfg_;
  std::string base_frame_;
  std::string params_wall_;  // 파라미터를 받은 시각 (기록용)
  std::unique_ptr<recycle_kinematics::RobotModel> model_;
  std::unique_ptr<recycle_manipulation::ArmPlanner> planner_;
  std::string not_ready_ = "robot_description·arm_task_server 파라미터 대기";
  bool run_use_ = false;

  St state_ = St::IDLE;
  unsigned seq_ = 0;   // 늦게 온 응답 무시용
  rclcpp::Time started_{0, 0, RCL_STEADY_TIME};
  VlaApproachResult cur_;
  std::deque<std::string> closed_ids_;  // 이미 끝낸 창 (늦게 온 결과는 무시)

  // 창이 닫힌 뒤 멈춤 확인
  bool settle_needed_ = false;
  rclcpp::Time settle_since_{0, 0, RCL_STEADY_TIME};
  bool status_after_close_ = false;
  bool arm_busy_ = true;
  std::optional<rclcpp::Time> still_since_;
  rclcpp::Time joints_rx_{0, 0, RCL_STEADY_TIME};
  recycle_kinematics::JointValues joints_, prev_joints_;
  rclcpp::Time prev_joints_t_{0, 0, RCL_STEADY_TIME};
  std::optional<Eigen::Vector3d> settle_target_;
  std::string settle_window_;
};

}  // namespace recycle_mission

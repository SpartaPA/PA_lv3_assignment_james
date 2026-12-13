// control_master: 베이스 이동과 팔 조작을 맡는 Master 노드 (팀 설계 문서 5.3절, 3 Master 분리 2단계).
//   Drive   (DriveServer)   OBJECT · BIN · HEADING · VIEW — odom 직선 / Nav2 / nav2_approach + AMCL 재보정
//   Pick    (PickServer)    ALIGN_BASE → VLA 접근 창 또는 계산 접근 → 팔 PICK → 빈손 판정
//   Place   (PlaceServer)   팔 PLACE
//   Recover (RecoverServer) SAFE_ARM (VLA 창 뒤 멈춤 확인 → 팔 HOME/CARRY) → SELECT_RETRY (물러나기)
// 안전 (안전 검토 R1~R11):
//   R1 미션 쪽 바퀴 명령은 이 노드 (BaseMotion, /cmd_vel) 와 이 노드가 보낸 Nav2 goal 의 출력 (collision_monitor →
//      /cmd_vel) 뿐. mission·perception 에는 /cmd_vel 발행자가 없다. stop_repeat 0 반복도 여기서만.
//   R2 전방 장애물·odom/scan 끊김·운반 중 낙하는 바퀴 명령 루프 (BaseMotion::tick, DriveServer) 안에서 판단.
//   R3 활성 goal 하나만 (Interlock): 팔 단계는 바퀴 0 · odom 정지가 interlock_still_s 이어진 뒤에만, 바퀴는 팔 작업 중 0.
//      팔 단계 중 odom 속도가 정지 임계를 넘으면 (외부 teleop·RViz Nav2 goal 등) 바로 멈추고 abort (INTERLOCK).
//   R4 /safety/estop 을 직접 구독 → Nav2·팔·VLA 취소, 바퀴 0, 활성 goal abort (SAFETY_STOP). 해제 뒤 재개 없음.
//      해제는 Safety Gate /safety/reset (/safety/status estop_latched=false) 만 — /safety/estop false 로는 풀지 않는다.
//   R5 /safety/heartbeat 는 mission 생존 신호 (/mission/status) 가 mission_lease_s 안에 올 때만 낸다.
//      끊기면 모든 goal abort (LEASE_EXPIRED) + 바퀴 0 + heartbeat 중단. 복구돼도 이전 goal 은 재개하지 않는다.
//   R6 goal 마다 lease_s: /mission/status 가 lease_s 넘게 없으면 abort (LEASE_EXPIRED).
//   R7 cancel 콜백은 하위 취소를 기다리지 않고 바로 바퀴 0. 이전 goal 이 끝나기 전 새 goal 은 REJECT.
//   R8 VLA 창은 이 노드만 연다 (VlaApproach). 창 열림·창 뒤 팔 멈춤 확인 전에는 Drive REJECT.
//   R9 Drive goal 의 carrying 과 /manipulation/holding 이 다르면 REJECT. carrying 이면 운반 속도·가속·footprint.
//   R11 /arm_task · Nav2 goal 은 seq 로 늦게 수락된 것을 바로 취소 (ArmClient · NavClient).
// 3단계: REJECT 사유는 /control/status last_reject_* (action·seq·run_id) 로 바로 낸다 (mission 이 실패 사유·code 로).
//   VLA 기록 줄은 result.record_lines (취소·abort 결과에도) + 만들자마자 /control/run_log.
//   footprint·Nav2 가속의 회차 진행 판단 = mission lease + 열린 회차 (run_active·run_id) + 그 회차의 goal 을 받음.
// 한 노드의 기본 callback group (상호 배제) 안에서만 돈다.
#pragma once

#include <deque>
#include <memory>
#include <optional>
#include <string>
#include <utility>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/u_int8.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>

#include "recycle_interfaces/msg/control_status.hpp"
#include "recycle_interfaces/msg/failure_code.hpp"
#include "recycle_interfaces/msg/mission_status.hpp"
#include "recycle_interfaces/msg/safety_status.hpp"
#include "recycle_interfaces/msg/step_trace.hpp"
#include "recycle_mission_core/logic/mission_logic.hpp"
#include "recycle_mission_core/params/mission_params.hpp"
#include "pick/vla_approach.hpp"
#include "safety/interlock.hpp"

namespace recycle_mission
{

class BaseMotion;
class NavClient;
class ArmClient;
class CarryGuard;
class DriveServer;
class PickServer;
class PlaceServer;
class RecoverServer;

class ControlMaster : public rclcpp::Node
{
public:
  using Code = recycle_interfaces::msg::FailureCode;

  explicit ControlMaster(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~ControlMaster() override;

  // ---- 서버·도우미가 쓰는 공용 ----
  const ControlParams & params() const { return p_; }
  BaseMotion & motion() { return *motion_; }
  NavClient & nav() { return *nav_; }
  ArmClient & arm() { return *arm_; }
  CarryGuard & carry() { return *carry_; }
  VlaApproach & vla() { return *vla_; }
  Interlock & interlock() { return interlock_; }
  tf2_ros::Buffer & tf() { return *tf_buffer_; }

  // 차체 (odom 토픽)
  const std::optional<Pose2d> & pose() const { return pose_; }
  // 지나온 odom 자세 (3 cm 마다, 최근 40 개 ≈ 1.2 m). 빠져나올 때 이 길로 되돌아간다
  const std::deque<Pose2d> & trail() const { return trail_; }
  bool odom_fresh(double max_age_s = -1.0) const;
  std::string odom_lost() const;
  bool scan_fresh() const;
  const sensor_msgs::msg::LaserScan::ConstSharedPtr & scan() const { return scan_; }
  // /manipulation/holding (받은 적 없으면 nullopt)
  std::optional<bool> holding() const { return holding_; }
  double joint1_x() const { return j1x_; }
  // 팔 명령을 내도 되나 (R3): 바퀴 명령 0 · odom 정지가 interlock_still_s 이어짐 · odom 신선
  bool arm_motion_allowed() const;
  double still_for() const;
  // 바퀴 0 아닌 명령을 내도 되나 (R3·R8): 팔 작업·VLA 창·창 뒤 멈춤 확인 중이 아님. 아니면 사유
  std::optional<std::string> wheels_blocked() const;
  // 팔 단계 (팔 goal 의 /arm_task·VLA 창) 중 odom 속도가 인터록 정지 임계를 넘음 (R3, 외부 teleop·RViz goal 대비). 아니면 nullopt
  std::optional<std::string> arm_phase_base_motion() const;

  // 좌표
  geometry_msgs::msg::PoseStamped stamped(const std::string & frame, const Pose2d & p) const;
  std::optional<Pose2d> to_odom(const std::string & frame, const Pose2d & p) const;

  // 정지: 바퀴 0 (바로 + stop_repeat), 이동 지움, Nav2·팔·VLA 취소 (기다리지 않음). cancel·E-stop·lease 만료 (R4·R5·R7)
  void halt(const std::string & why);
  // goal 받기 (R3·R4·R5): {0, ""} = 받음
  std::pair<uint16_t, std::string> admit(Interlock::Kind k) const;
  // REJECT 기록: /control/status last_reject_* 로 바로 낸다 (mission 이 seq·run_id 로 찾아 실패 사유로)
  void note_reject(uint16_t code, const std::string & reason, const std::string & action = "", uint32_t seq = 0,
    const std::string & run_id = "");
  // goal 을 받음 (R3 슬롯을 잡은 뒤): 회차 진행 판단 (footprint·Nav2 가속) 에 그 goal 의 run_id 를 쓴다
  void note_goal_run(const std::string & run_id);
  // control 이 만든 회차 기록 줄을 바로 /control/run_log 로 (goal 이 취소·abort 되거나 mission 이 죽어도 bag 에 남게)
  void publish_record(const std::string & line);
  // goal lease (R6): accepted 이후 마지막 /mission/status 가 lease_s 보다 오래됐나. 만료면 사유
  std::optional<std::string> lease_expired(const rclcpp::Time & accepted_steady, double lease_s) const;
  rclcpp::Time steady_now() const { return steady_.now(); }
  recycle_interfaces::msg::StepTrace trace(const std::string & name, const rclcpp::Time & start,
    const std::string & outcome, const std::string & note) const;
  void publish_status();
  // 액션 결과 부저 (2026-12-07): /recycle/buzzer 로 OpenCR 소리 (성공 1 올라감 · 실패 3 ERROR · 취소 0 내려감).
  // 실물 하드웨어 플러그인이 받아 울린다 (시뮬에는 받는 쪽 없음). 파라미터 action_buzzer=false 면 끔
  void beep_result(bool ok, bool canceled);

private:
  void on_odom(const nav_msgs::msg::Odometry & m);
  void on_estop(bool on);
  void on_mission_status(const recycle_interfaces::msg::MissionStatus & m);
  void on_robot_description(const std::string & xml);
  bool mission_alive() const;
  void tick();
  void abort_active(uint16_t code, const std::string & why);

  ControlParams p_;
  rclcpp::Clock steady_{RCL_STEADY_TIME};
  Interlock interlock_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  std::unique_ptr<BaseMotion> motion_;
  std::unique_ptr<NavClient> nav_;
  std::unique_ptr<ArmClient> arm_;
  std::unique_ptr<CarryGuard> carry_;
  std::unique_ptr<VlaApproach> vla_;
  std::unique_ptr<DriveServer> drive_;
  std::unique_ptr<PickServer> pick_;
  std::unique_ptr<PlaceServer> place_;
  std::unique_ptr<RecoverServer> recover_;

  std::optional<Pose2d> pose_;
  std::deque<Pose2d> trail_;
  rclcpp::Time odom_rx_{0, 0, RCL_STEADY_TIME};
  sensor_msgs::msg::LaserScan::ConstSharedPtr scan_;
  rclcpp::Time scan_rx_{0, 0, RCL_STEADY_TIME};
  std::optional<bool> holding_;
  double j1x_ = -0.08;  // base_footprint 기준 joint1 축 x (robot_description 에서 갱신)

  // E-stop (R4): /safety/estop true 로 걸고, Gate /safety/status estop_latched=false (= /safety/reset) 로만 푼다 (재개는 없음)
  bool estop_ = false;
  rclcpp::Time estop_at_{0, 0, RCL_STEADY_TIME};
  // mission 생존 (R5·R6)
  rclcpp::Time status_rx_{0, 0, RCL_STEADY_TIME};
  bool status_seen_ = false;
  bool alive_ = false;  // 지난 tick 의 판단 (끊김 순간 알림)
  std::string run_id_;
  uint16_t last_reject_code_ = 0;
  std::string last_reject_reason_;
  std::string last_reject_action_;
  uint32_t last_reject_seq_ = 0;
  std::string last_reject_run_id_;
  uint32_t reject_count_ = 0;
  // 회차 진행 판단 (footprint·Nav2 가속, /mission/status 문자열 비교 대신): mission 생존 (lease) 이고, 마지막으로 받은
  // control goal 의 run_id 가 /mission/status 의 열린 회차 (run_active·run_id) 와 같을 때
  std::string goal_run_id_;       // 마지막으로 받은 goal 의 run_id
  bool status_run_active_ = false;
  std::string status_run_id_;
  void update_mission_active();

  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr hb_pub_;
  rclcpp::Publisher<recycle_interfaces::msg::ControlStatus>::SharedPtr status_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr run_log_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr buzzer_pub_;
  bool action_buzzer_{true};
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr holding_sub_, estop_sub_;
  rclcpp::Subscription<recycle_interfaces::msg::SafetyStatus>::SharedPtr gate_sub_;
  rclcpp::Subscription<recycle_interfaces::msg::MissionStatus>::SharedPtr mission_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr desc_sub_;
  rclcpp::TimerBase::SharedPtr control_timer_, hb_timer_, status_timer_;
};

}  // namespace recycle_mission

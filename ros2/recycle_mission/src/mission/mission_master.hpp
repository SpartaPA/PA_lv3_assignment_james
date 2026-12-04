// mission_master: 분리수거 회차 하나를 돌리는 3계층 상태기계 (3 Master 중 mission 쪽, 팀 설계 문서 5.1절).
//   상위 Mission (IDLE · RUN · COMPLETE · ERROR) → 중위 Task (Search · Drive · Pick · Place · Fail · Retry)
//   → 하위 Action. 전이 규칙은 mission_logic next_task (순수 함수, gtest). 이름은 팀 설계 문서 4절·13절.
// 세부 계산은 하지 않고 하위 Master 의 action 으로 맡긴다 (master_client.hpp, R11 seq · R6 lease):
//   perception_master  SearchObject (관측 병합·대상 선택) · ObserveCheck (재관측·VLM 확인·수거 확인)
//   control_master     Drive (OBJECT·BIN·HEADING·VIEW) · Pick · Place · Recover — 바퀴·팔·Nav2·VLA 는 모두 control
// 이 노드는 /cmd_vel·/arm_task·Nav2·/vla/enable·/safety/heartbeat 를 쓰지 않는다 (R1·R5·R8).
// /mission/status 를 1 Hz 로 낸다 = 하위 Master goal 의 lease (생존 신호, R5·R6).
// 타이머 + 비동기 콜백 (단일 스레드 executor). 블로킹 호출 없음.
//
// 클래스 하나를 파일로만 나눴다 (노드는 하나):
//   mission_master.cpp     노드 생성·서비스·회차 시작 검사 (control·perception 준비, 수거함 위치)·회차 기록·Task 전이·tick
//   task_search.cpp        Search (SearchObject OBSERVE ↔ Drive(HEADING), SearchObject SELECT, 보류)
//   task_drive.cpp         Drive (Drive OBJECT · BIN 목표 — bin_locations·bin_path_method 는 mission)
//   task_pick.cpp          Pick (ObserveCheck TARGET → Pick)
//   task_place.cpp         Place (Place → Drive(VIEW) → ObserveCheck SPOT_EMPTY|IN_BIN)
//   task_fail_retry.cpp    Fail (실패 분류) · Retry (Recover)
#pragma once

#include <chrono>
#include <cmath>
#include <deque>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "recycle_interfaces/action/drive.hpp"
#include "recycle_interfaces/action/observe_check.hpp"
#include "recycle_interfaces/action/pick.hpp"
#include "recycle_interfaces/action/place.hpp"
#include "recycle_interfaces/action/recover.hpp"
#include "recycle_interfaces/action/search_object.hpp"
#include "recycle_interfaces/msg/control_status.hpp"
#include "recycle_interfaces/msg/mission_status.hpp"
#include "recycle_interfaces/msg/safety_status.hpp"
#include "recycle_interfaces/srv/collect.hpp"
#include "recycle_interfaces/srv/intervention.hpp"
#include "recycle_mission/cycle_log.hpp"
#include "recycle_mission/mission_logic.hpp"
#include "recycle_mission/mission_params.hpp"
#include "recycle_mission/run_record.hpp"
#include "recycle_mission/target_select.hpp"
#include "master_client.hpp"

namespace recycle_mission
{

class MissionMaster : public rclcpp::Node
{
public:
  using Trigger = std_srvs::srv::Trigger;
  using SearchObject = recycle_interfaces::action::SearchObject;
  using ObserveCheck = recycle_interfaces::action::ObserveCheck;
  using DriveA = recycle_interfaces::action::Drive;
  using PickA = recycle_interfaces::action::Pick;
  using PlaceA = recycle_interfaces::action::Place;
  using RecoverA = recycle_interfaces::action::Recover;

  explicit MissionMaster(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~MissionMaster() override;

  // 노드 종료 (Ctrl-C·SIGTERM·소멸자): 열린 회차를 aborted (node_shutdown) 로 닫아 run_end 를 남긴다.
  // SIGKILL·전원 차단은 여기 오지 못한다 → sim/summarize.py 가 run_end 없는 run_start 를 aborted(사유 모름)로 센다.
  void end_run_on_shutdown();

private:
  static constexpr double kDeg = M_PI / 180.0;
  static constexpr double kTickHz = 20.0;  // Task 진행 판단 주기 (나누기 전 control_rate_hz 기본값과 같음)

  // 작업 하나: 이 종류를 수거 (/mission/collect). 비면 전부 수거
  struct Job
  {
    std::vector<std::string> classes;
    std::vector<std::string> stations;  // 미사용 (받침대 모드 삭제). 회차 기록에만 남긴다
    // 회차 기록용 (지시 원문·해석기 원출력·받은 서비스·받은 시각)
    std::string text;
    std::string interpretation;
    std::string source;
    double received = 0.0;
  };

  struct Target
  {
    std::string cls;
    Vec2 p;
    double z = 0.0;
  };

  // Place/CONFIRM_IN_BIN 안 단계 (MOVE = control Drive(VIEW), OBSERVE = perception ObserveCheck)
  enum class VerifyPhase { MOVE, OBSERVE };

  // ================ mission_master.cpp ================
  void on_robot_description(const std::string & xml);
  // 서비스·회차 기록
  bool request_task(const Job & t, std::string & msg);
  static std::string join(const std::vector<std::string> & v, const std::string & empty);
  static std::string describe(const Job & t);
  bool start_mission(const Job & job, std::string & msg);
  std::string control_not_ready() const;
  SelectParams select_params() const;
  void take_param_snapshot();
  void begin_run(const Job & job, const RunMeta & meta);
  // 하위 Master
  void fetch_perception_config();
  void cancel_perception();
  void cancel_control();
  template<class GoalT>
  void fill_master_goal(GoalT & g) const
  {
    g.run_id = run_.run_id();
    g.cycle = cycle_;
  }
  recycle_interfaces::msg::ObjectTarget object_target() const;
  geometry_msgs::msg::PoseStamped stamped(const std::string & frame, const Pose2d & p) const;
  void on_perception_feedback(const std::string & step, const std::string & detail);
  // control feedback: show_action 이면 step 을 Action 표시로 (Drive·Pick·Place·Recover), 아니면 메시지만
  void on_control_feedback(const std::string & step, const std::string & detail, bool show_action);
  // control 결과 실패: failed_step 을 Action 으로 (fail_stage "Task/ACTION"), 그 뒤 finish(false)
  void fail_at(const std::string & failed_step, const std::string & reason);
  void log_record_lines(const std::vector<std::string> & lines);
  std::string run_root() const;
  void log_line(const std::string & line, JsonlWriter * to = nullptr);
  void on_intervention(const recycle_interfaces::srv::Intervention::Request & q,
    recycle_interfaces::srv::Intervention::Response & r);
  void clear_pending();
  void abort_mission(const std::string & why, RunEnd how = RunEnd::ABORTED);
  void publish_status();
  // 전이
  std::string where() const;
  void set_action(Action a, const std::string & why = "");
  void enter_task(Task next, DriveTarget target, const std::string & why);
  void close_stage(const std::string & result, const std::string & reason);
  void finish(bool ok, const std::string & reason, bool target_found = true);
  void complete_mission(MissionResult r, const std::string & why);
  void error_mission(const std::string & why);
  void begin_cycle(const recycle_interfaces::msg::ObjectTarget & t);
  void finish_cycle(bool success, const std::string & reason);
  void write_mission_end(const std::string & why, RunEnd how, const std::string & stage);
  void set_picked(bool picked) { picked_ = picked; }
  // 주기
  void tick();
  void tick_queue();

  // ================ task_search.cpp ================
  void enter_search();
  void tick_search();
  void send_observe(bool reset);
  void begin_select();
  void on_select_result(const SearchObject::Result & r);
  void hold_mission(const std::string & reason, const std::string & detail);
  void select_and_finish(const SearchObject::Result & r);

  // ================ task_drive.cpp ================
  void enter_drive();
  void tick_drive();

  // ================ task_pick.cpp ================
  void enter_pick();
  void tick_pick();
  void tick_confirm_target();
  void begin_pick(const std::string & note);

  // ================ task_place.cpp ================
  void enter_place();
  void tick_place();
  void begin_confirm_in_bin(const std::string & note);
  void tick_confirm_in_bin();
  void send_confirm_in_bin();

  // ================ task_fail_retry.cpp ================
  void enter_fail();
  void classify_failure();
  void enter_retry();
  void tick_retry();

  // ---------------- 멤버 ----------------
  MissionParams p_;
  rclcpp::Clock steady_;
  // 3계층 상태
  Mission mission_ = Mission::IDLE;
  MissionResult result_ = MissionResult::NONE;  // COMPLETE 의 이유
  bool config_error_ = false;                    // ERROR 가 설정 오류 (grasp_cell 검사 실패) — 다시 시작 불가
  Task task_ = Task::SEARCH;
  Action action_ = Action::NONE;
  DriveTarget drive_target_ = DriveTarget::NONE;
  rclcpp::Time action_since_{0, 0, RCL_ROS_TIME};  // 동작 시간은 ROS 시계 (시뮬레이션 시간 기준)
  std::string message_;
  std::string pending_fail_;  // enter_*·begin_* 에서 바로 실패할 때, 다음 tick 에서 finish(false)
  bool grasp_checked_ = false;

  VerifyPhase verify_phase_ = VerifyPhase::MOVE;
  int search_index_ = 0;
  int search_positions_ = 1;
  bool search_turning_ = false;  // Search/DETECT_ITEMS: false = 멈춰서 관측 (SearchObject OBSERVE), true = Drive(HEADING)
  unsigned search_clusters_ = 0;  // 마지막 OBSERVE 결과의 관측 묶음 수

  Target target_;
  bool target_valid_ = false;
  RetryBook retries_;

  unsigned cycle_ = 0, succeeded_ = 0, failed_ = 0;
  bool cycle_open_ = false;
  CycleRecord record_;
  StageRecord stage_;
  bool stage_open_ = false;
  std::string fail_reason_;
  std::string fail_stage_;      // 마지막으로 실패한 단계 "Task/ACTION" (회차 결과의 fail_stage)
  bool fail_vlm_rejected_ = false;  // 마지막 실패가 VLM 의 "대상 아님" 거부 (Fail/CLASSIFY_FAILURE 가 씀)
  unsigned remaining_ = 0;      // 이번 회차에서 재시도 한도·갈 수 없음으로 남긴 목표 수 (회차 결과 판정)
  unsigned unconfirmed_ = 0;    // CONFIRM_IN_BIN 에서 관측을 못 해 (프레임 부족·시간 초과) 실패한 사이클 수
  bool verify_unobserved_ = false;  // 다음 finish(false) 가 CONFIRM_IN_BIN 관측 불가
  JsonlWriter orphan_log_;      // 회차 밖 개입 (log_dir/no_run/interventions.jsonl)
  bool vlm_rejected_ = false;   // 다음 finish(false) 가 VLM 의 "대상 아님" 거부 (올바른 제외, 포기로 세지 않음)
  bool select_on_ = false;     // 이 회차에서 VLM 대상 선택을 쓰나 (eval 은 항상)
  bool vla_on_ = false;        // 이 회차에서 Pick 에 VLA 접근을 쓰나 (회차 시작 때 control 상태로 판단, eval 은 항상)
  // perception_master 의 vlm_select.* 설정 (회차 시작 검사·설정 지문). 노드 파라미터 서비스로 한 번 읽는다
  struct PerceptionConfig
  {
    bool select_enabled = false;
    bool arena_enabled = false;
    bool detector_guard = true;
    std::string polygon_sha256;
  };
  std::optional<PerceptionConfig> perception_cfg_;
  std::shared_ptr<rclcpp::AsyncParametersClient> perception_param_client_;
  bool perception_cfg_pending_ = false;
  rclcpp::TimerBase::SharedPtr perception_cfg_timer_;
  std::unique_ptr<MasterClient<SearchObject>> search_client_;
  std::unique_ptr<MasterClient<ObserveCheck>> check_client_;
  // control_master (네 클라이언트가 진행 중 goal 수를 나눠 갖는다: control 은 앞 goal 이 끝나기 전 새 goal 을 REJECT, R7)
  std::unique_ptr<MasterClient<DriveA>> drive_client_;
  std::unique_ptr<MasterClient<PickA>> pick_client_;
  std::unique_ptr<MasterClient<PlaceA>> place_client_;
  std::unique_ptr<MasterClient<RecoverA>> recover_client_;
  std::optional<recycle_interfaces::msg::ControlStatus> control_status_;
  rclcpp::Time control_status_rx_{0, 0, RCL_STEADY_TIME};
  ParamSnapshot param_snapshot_;  // 시작 때 읽은 파라미터 파일 sha256·git commit (effective 는 회차마다)
  RunRecorder run_;
  JsonlWriter log_;
  bool ros_down_ = false;  // 종료 처리 중 ROS 컨텍스트가 이미 내려감 → 파일 기록만 (end_run_on_shutdown)

  rclcpp::Subscription<recycle_interfaces::msg::SafetyStatus>::SharedPtr gate_status_sub_;
  bool gate_heartbeat_required_ = false;
  rclcpp::Time gate_status_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Subscription<recycle_interfaces::msg::ControlStatus>::SharedPtr control_status_sub_;
  rclcpp::Publisher<recycle_interfaces::msg::MissionStatus>::SharedPtr status_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr desc_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_;
  rclcpp::Service<Trigger>::SharedPtr start_srv_, stop_srv_;
  rclcpp::Service<recycle_interfaces::srv::Collect>::SharedPtr collect_srv_;
  rclcpp::Service<recycle_interfaces::srv::Intervention>::SharedPtr intervention_srv_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr instruction_pub_, run_log_pub_;
  std::vector<std::string> only_;  // 대상 지정 수거 종류 (비면 전부)
  double j1x_ = -0.08;  // base_footprint 기준 joint1 축 x (robot_description 에서 갱신, grasp_cell 검사)
  // 작업 대기열 (/mission/collect, /mission/start)
  Job job_;
  std::deque<Job> queue_;
  bool pending_next_ = false;
  static constexpr int kQueueRetryMax = 10;  // 대기 작업 시작 재시도 (1 s 간격)
  int queue_retries_ = 0;
  rclcpp::Time queue_retry_at_{0, 0, RCL_STEADY_TIME};
  bool picked_ = false;             // 물체를 들고 있음 (Drive carrying, Retry 는 HOME 대신 CARRY_IF_HOLDING)
  rclcpp::TimerBase::SharedPtr control_timer_, status_timer_;
};

}  // namespace recycle_mission

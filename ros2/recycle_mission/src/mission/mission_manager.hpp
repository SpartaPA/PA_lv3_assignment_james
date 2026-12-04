// mission_manager: 분리수거 회차 하나를 돌리는 3계층 상태기계 (3 Master 중 mission 쪽, 1단계).
//   상위 Mission (IDLE · RUN · COMPLETE · ERROR) → 중위 Task (Search · Drive · Pick · Place · Fail · Retry)
//   → 하위 Action. 전이 규칙은 mission_logic next_task (순수 함수, gtest). 이름은 팀 설계 문서 4절·13절.
// 관측·대상 선택·확인은 perception_master 의 action 으로 맡긴다 (SearchObject · ObserveCheck, master_client.hpp).
// 1단계: 주행·팔·VLA (/cmd_vel · /arm_task · Nav2 · /vla/enable) 는 아직 이 노드 안 — 2단계에서 control_master 로.
// 모터에 직접 명령하지 않는다. 바퀴는 /cmd_vel (Safety Gate 가 검사), 팔은 /arm_task 액션만 쓴다.
// 타이머 + 비동기 콜백 (단일 스레드 executor). 블로킹 호출 없음.
//
// 클래스 하나를 파일로만 나눴다 (노드는 하나):
//   mission_manager.cpp    노드 생성·입력·서비스·회차 시작 검사 (수거함 위치 준비)·회차 기록·Task 전이·tick·팔 공용
//   task_search.cpp        Search (방향 바꾸기 회전 + SearchObject OBSERVE/SELECT, 보류)
//   task_drive.cpp         Drive (목표·경로 방식·odom 이동·Nav2·footprint·운반 중 가속 제한·낙하 감시)
//   task_pick.cpp          Pick (ObserveCheck TARGET → 차체 정렬·VLA 접근·집기)
//   task_place.cpp         Place (놓기 → 보는 자세 → ObserveCheck SPOT_EMPTY|IN_BIN)
//   task_fail_retry.cpp    Fail (실패 분류) · Retry (팔 안전 자세·물러나기)
#pragma once

#include <chrono>
#include <cmath>
#include <deque>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/polygon.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <nav2_msgs/msg/speed_limit.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/empty.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>

#include "recycle_interfaces/action/arm_task.hpp"
#include "recycle_interfaces/action/observe_check.hpp"
#include "recycle_interfaces/action/search_object.hpp"
#include "recycle_interfaces/msg/mission_status.hpp"
#include "recycle_interfaces/msg/safety_status.hpp"
#include "recycle_interfaces/srv/collect.hpp"
#include "recycle_interfaces/srv/intervention.hpp"
#include "recycle_mission/cycle_log.hpp"
#include "recycle_mission/mission_logic.hpp"
#include "recycle_mission/mission_params.hpp"
#include "recycle_mission/run_record.hpp"
#include "recycle_mission/target_select.hpp"
#include "recycle_mission/vla_approach.hpp"
#include "master_client.hpp"

namespace recycle_mission
{

class MissionManager : public rclcpp::Node
{
public:
  using ArmTask = recycle_interfaces::action::ArmTask;
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using Trigger = std_srvs::srv::Trigger;
  using SearchObject = recycle_interfaces::action::SearchObject;
  using ObserveCheck = recycle_interfaces::action::ObserveCheck;

  explicit MissionManager(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~MissionManager() override;

  // 노드 종료 (Ctrl-C·SIGTERM·소멸자): 열린 회차를 aborted (node_shutdown) 로 닫아 run_end 를 남긴다.
  // SIGKILL·전원 차단은 여기 오지 못한다 → sim/summarize.py 가 run_end 없는 run_start 를 aborted(사유 모름)로 센다.
  void end_run_on_shutdown();

private:
  static constexpr double kDeg = M_PI / 180.0;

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

  // ---------------- odom 이동 (task_drive.cpp) ----------------
  struct Segment
  {
    Pose2d goal;
    bool rotate_only = false;
    double front_half_angle = 0.5;
  };
  struct Motion
  {
    std::vector<Segment> segs;
    std::size_t i = 0;
    GoToPhase phase = GoToPhase::ROTATE_TO_PATH;
    rclcpp::Time seg_since;
    std::optional<rclcpp::Time> blocked_since;
    std::optional<std::pair<Vec2, rclcpp::Time>> stall_ref;  // 멈춤 감지 기준 (위치, 시각)
    bool active() const { return i < segs.size(); }
    void clear() { segs.clear(); i = 0; blocked_since.reset(); stall_ref.reset(); }
  };
  enum class MoveResult { RUNNING, DONE, FAILED };

  // Drive/PLAN_PATH 가 정하고 Drive/FOLLOW_PATH 가 따라가는 경로
  enum class Route
  {
    ODOM,           // odom 직선 구간 (segs)
    NAV2,           // Nav2 로 nav_goal 까지
    NAV2_APPROACH   // Nav2 로 nav_goal (수거함 앞) → AMCL 재보정 → odom 직선으로 final (bin_frame)
  };
  struct PathPlan
  {
    Route route = Route::ODOM;
    std::vector<Segment> segs;
    geometry_msgs::msg::PoseStamped nav_goal;
    Pose2d final;  // NAV2_APPROACH 마지막 목표 (bin_frame)
  };
  enum class TrackPhase { MOVE, RELOCALIZE, FINAL };
  // Place/CONFIRM_IN_BIN 안 단계 (OBSERVE = perception_master ObserveCheck 결과 대기)
  enum class VerifyPhase { MOVE, RELOCALIZE, OBSERVE };
  // Pick/MOVE_ARM_TO_PREGRASP (VLA): 창 → 멈춤 확인 → (재시도: 관측 자세)
  enum class VlaPhase { OFF, WINDOW, SETTLE, RESET };

  // ================ mission_manager.cpp ================
  // 입력
  void on_odom(const nav_msgs::msg::Odometry & m);
  bool odom_fresh() const;
  std::string odom_lost() const;
  void on_robot_description(const std::string & xml);
  // 서비스·회차 기록
  bool request_task(const Job & t, std::string & msg);
  static std::string join(const std::vector<std::string> & v, const std::string & empty);
  static std::string describe(const Job & t);
  bool start_mission(const Job & job, std::string & msg);
  SelectParams select_params() const;
  void take_param_snapshot();
  void begin_run(const Job & job, const RunMeta & meta);
  // perception_master
  void fetch_perception_config();
  void cancel_perception();
  template<class GoalT>
  void fill_master_goal(GoalT & g) const
  {
    g.run_id = run_.run_id();
    g.cycle = cycle_;
  }
  recycle_interfaces::msg::ObjectTarget object_target() const;
  void on_perception_feedback(const std::string & step, const std::string & detail);
  std::string run_root() const;
  void log_line(const std::string & line, JsonlWriter * to = nullptr);
  void on_intervention(const recycle_interfaces::srv::Intervention::Request & q,
    recycle_interfaces::srv::Intervention::Response & r);
  void clear_pending();
  void abort_mission(const std::string & why, RunEnd how = RunEnd::ABORTED);
  // 출력
  void send_cmd(double v, double w);
  void request_stop() { stop_left_ = p_.stop_repeat; }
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
  bool footprint_active() const;
  // 주기
  void tick();
  void tick_queue();
  double in_action() const { return (now() - action_since_).seconds(); }
  // 팔 (Pick·Place·Retry 공용)
  void send_arm(const ArmTask::Goal & goal);
  void cancel_arm();
  bool poll_arm(const char * what, bool & ok, std::string & msg);

  // ================ task_search.cpp ================
  void enter_search();
  void tick_search();
  void send_observe(bool reset);
  void begin_select();
  void on_select_result(const SearchObject::Result & r);
  void hold_mission(const std::string & reason, const std::string & detail);
  void select_and_finish(const SearchObject::Result & r);

  // ================ task_drive.cpp ================
  void start_motion(std::vector<Segment> segs);
  void begin_segment();
  bool scan_fresh() const;
  MoveResult tick_motion(std::string & why);
  void enter_drive();
  void begin_follow_path(const std::string & note);
  void tick_drive();
  void arrive(const std::string & note);
  void send_nav(const geometry_msgs::msg::PoseStamped & pose);
  void cancel_nav();
  double nav_elapsed() const { return (now() - nav_sent_).seconds(); }
  void publish_footprint();
  void publish_speed_limit();
  void apply_nav_accel();
  double limit_turn_accel(double w) const;
  double limit_drive_accel(double v) const;
  GoToParams motion_params() const;
  void set_picked(bool picked);
  void start_relocalize();
  bool tick_relocalize();
  bool check_drop();
  std::optional<Vec2> drop_point();
  geometry_msgs::msg::PoseStamped stamped(const std::string & frame, const Pose2d & p) const;
  std::optional<Pose2d> to_odom(const std::string & frame, const Pose2d & p) const;

  // ================ task_pick.cpp ================
  void enter_pick();
  void tick_pick();
  void tick_confirm_target();
  void begin_align_base(const std::string & note);
  void tick_align_base();
  void begin_grasp(const std::string & note);
  void start_pick(const ArmTask::Goal & g, const std::string & note);
  void open_vla_window();
  bool tick_vla_approach();
  bool vla_settled();

  // ================ task_place.cpp ================
  void enter_place();
  void tick_place();
  void on_arm_stage(const std::string & stage);  // Pick·Place 의 팔 feedback → Action 표시
  void begin_confirm_in_bin(const std::string & note);
  void tick_confirm_in_bin();
  void send_confirm_in_bin();

  // ================ task_fail_retry.cpp ================
  void enter_fail();
  void classify_failure();
  void enter_retry();
  void tick_retry();
  bool retry_after_vla(const ArmTask::Goal & g);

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

  std::optional<Pose2d> pose_;
  rclcpp::Time odom_rx_{0, 0, RCL_STEADY_TIME};
  sensor_msgs::msg::LaserScan::ConstSharedPtr scan_;
  rclcpp::Time scan_rx_{0, 0, RCL_STEADY_TIME};

  VerifyPhase verify_phase_ = VerifyPhase::MOVE;
  int search_index_ = 0;
  int search_positions_ = 1;
  bool search_turning_ = false;  // Search/DETECT_ITEMS: false = 멈춰서 관측 (SearchObject OBSERVE), true = 다음 방향으로 회전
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
  std::unique_ptr<VlaApproach> vla_;  // Pick/MOVE_ARM_TO_PREGRASP VLA 접근 (vla_approach.cpp)
  ArmTask::Goal pick_goal_;           // VLA 접근 뒤 보낼 PICK
  int vla_attempt_ = 0;
  VlaPhase vla_phase_ = VlaPhase::OFF;
  ApproachDecision vla_next_;
  ArmTask::Goal retry_goal_;          // Retry: VLA 창 뒤 멈춤 확인 후 보낼 HOME/CARRY
  bool retry_settling_ = false;       // Retry/SAFE_ARM: VLA 창 뒤 팔 멈춤 기다림
  unsigned remaining_ = 0;      // 이번 회차에서 재시도 한도·갈 수 없음으로 남긴 목표 수 (회차 결과 판정)
  unsigned unconfirmed_ = 0;    // CONFIRM_IN_BIN 에서 관측을 못 해 (프레임 부족·시간 초과) 실패한 사이클 수
  bool verify_unobserved_ = false;  // 다음 finish(false) 가 CONFIRM_IN_BIN 관측 불가
  JsonlWriter orphan_log_;      // 회차 밖 개입 (log_dir/no_run/interventions.jsonl)
  bool vlm_rejected_ = false;   // 다음 finish(false) 가 VLM 의 "대상 아님" 거부 (올바른 제외, 포기로 세지 않음)
  bool select_on_ = false;     // 이 회차에서 VLM 대상 선택을 쓰나 (eval 은 항상)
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
  ParamSnapshot param_snapshot_;  // 시작 때 읽은 파라미터 파일 sha256·git commit (effective 는 회차마다)
  RunRecorder run_;
  JsonlWriter log_;
  bool ros_down_ = false;  // 종료 처리 중 ROS 컨텍스트가 이미 내려감 → 파일 기록만 (end_run_on_shutdown)

  Motion motion_;
  PathPlan plan_;
  std::string plan_note_;  // Drive/PLAN_PATH 가 고른 경로 설명 (Drive 단계 기록 reason 앞에 붙인다)
  TrackPhase track_phase_ = TrackPhase::MOVE;
  int stop_left_ = 0;
  double last_w_ = 0.0;  // 마지막으로 보낸 회전 명령 (운반 중 각가속 제한)
  double last_v_ = 0.0;  // 마지막으로 보낸 직진 명령 (운반 중 직진 가속 제한)
  std::shared_ptr<rclcpp::AsyncParametersClient> nav_param_client_;
  struct NavAccel
  {
    std::string name;
    double carry;                 // 운반 중 값
    double fallback;              // 빈손 값을 controller_server 에서 못 읽을 때
    std::optional<double> base;   // 빈손일 때 되돌릴 값 (시작 때 controller_server 에서 읽음)
    std::optional<double> set;    // 마지막으로 성공한 값
  };
  std::vector<NavAccel> nav_accels_;
  bool nav_accel_pending_ = false;
  rclcpp::Time nav_accel_since_{0, 0, RCL_STEADY_TIME};

  unsigned arm_seq_ = 0;
  rclcpp::Time arm_sent_{0, 0, RCL_ROS_TIME};  // 동작 시간은 ROS 시계 (시뮬레이션 시간 기준)
  std::optional<std::pair<bool, std::string>> arm_result_;
  rclcpp_action::ClientGoalHandle<ArmTask>::SharedPtr arm_gh_;
  unsigned nav_seq_ = 0;
  bool nav_active_ = false;
  std::optional<std::pair<bool, std::string>> nav_result_;
  rclcpp_action::ClientGoalHandle<NavigateToPose>::SharedPtr nav_gh_;
  rclcpp::Time nav_sent_{0, 0, RCL_ROS_TIME};

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr hb_pub_;
  rclcpp::Subscription<recycle_interfaces::msg::SafetyStatus>::SharedPtr gate_status_sub_;
  bool gate_heartbeat_required_ = false;
  rclcpp::Time gate_status_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Publisher<recycle_interfaces::msg::MissionStatus>::SharedPtr status_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr desc_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_;
  rclcpp::Service<Trigger>::SharedPtr start_srv_, stop_srv_;
  rclcpp::Service<recycle_interfaces::srv::Collect>::SharedPtr collect_srv_;
  rclcpp::Service<recycle_interfaces::srv::Intervention>::SharedPtr intervention_srv_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr instruction_pub_, run_log_pub_;
  std::vector<std::string> only_;  // 대상 지정 수거 종류 (비면 전부)
  rclcpp::Client<std_srvs::srv::Empty>::SharedPtr reloc_client_;
  rclcpp::Time reloc_since_{0, 0, RCL_ROS_TIME};
  rclcpp::Time reloc_last_{0, 0, RCL_ROS_TIME};
  std::vector<rclcpp::Publisher<geometry_msgs::msg::Polygon>::SharedPtr> footprint_pubs_;
  rclcpp::Publisher<nav2_msgs::msg::SpeedLimit>::SharedPtr speed_limit_pub_;
  rclcpp::TimerBase::SharedPtr footprint_timer_;
  rclcpp_action::Client<ArmTask>::SharedPtr arm_client_;
  rclcpp_action::Client<NavigateToPose>::SharedPtr nav_client_;
  double j1x_ = -0.08;  // base_footprint 기준 joint1 축 x (robot_description 에서 갱신)
  // 작업 대기열 (/mission/collect, /mission/start)
  Job job_;
  std::deque<Job> queue_;
  bool pending_next_ = false;
  static constexpr int kQueueRetryMax = 10;  // 대기 작업 시작 재시도 (1 s 간격)
  int queue_retries_ = 0;
  rclcpp::Time queue_retry_at_{0, 0, RCL_STEADY_TIME};
  bool picked_ = false;             // 물체를 들고 있음 (Retry 때 HOME 대신 CARRY)
  // 운반 중 떨어뜨림 (Drive/FOLLOW_PATH 중 상시 감시)
  std::optional<bool> holding_;
  bool holding_seen_true_ = false;  // 이번 Pick 뒤 holding=true 를 받음
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr holding_sub_;
  Vec2 final_cell_;
  rclcpp::TimerBase::SharedPtr control_timer_, status_timer_, hb_timer_;
};

}  // namespace recycle_mission

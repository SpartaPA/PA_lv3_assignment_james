// mission_master: 분리수거 회차 하나를 돌리는 3계층 상태기계 (3 Master 중 mission 쪽, 팀 설계 문서 5.1절).
//   상위 Mission (IDLE · RUN · COMPLETE · ERROR) → 중위 Task (Search · Drive · Pick · Place · Fail · Retry)
//   → 하위 Action. 전이 규칙은 mission_logic next_task, 실패 뒤 다시 할 Task 는 retry_policy (순수 함수, gtest).
// 세부 계산은 하지 않고 하위 Master 의 action 으로 맡긴다 (master_client.hpp, R11 seq · R6 lease):
//   perception_master  SearchObject (관측 병합·대상 선택) · ObserveCheck (재관측·VLM 확인·수거 확인)
//   control_master     Drive (OBJECT·BIN·HEADING·VIEW) · Pick · Place · Recover — 바퀴·팔·Nav2·VLA 는 모두 control
// 이 노드는 /cmd_vel·/arm_task·Nav2·/vla/enable·/safety/heartbeat 를 쓰지 않는다 (R1·R5·R8).
// /mission/status 를 1 Hz 로 낸다 = 하위 Master goal 의 lease (생존 신호, R5·R6).
// 반대로 하위 Master 생존은 상태 토픽 (/control/status · /perception/status, 4 Hz) 신선도 (master_status_timeout_s) 로 본다:
//   끊기면 진행 중 Task 를 MASTER_LOST 로 끝냄 → ERROR (perception 만 죽었으면 팔 안전 자세 뒤). 회차 시작 검사도 같은 기준.
// 타이머 + 비동기 콜백 (단일 스레드 executor). 블로킹 호출 없음.
//
// 클래스 구조 (3단계: Task 마다 클래스):
//   MissionMaster (이 파일)   Mission 상태·서비스·회차 시작 검사·회차 기록·Task 전이 (finish → next_task)·tick
//   MissionContext            Task 들이 같이 쓰는 회차 상태 (대상·RetryBook·회차 집계·마지막 실패·클라이언트). 소유자 = 이 노드
//   StageRecorder             사이클·단계 기록 (cycle 줄)
//   TaskBase ─ SearchTask · DriveTask · PickTask · PlaceTask · FailTask (RetryPolicy) · RetryTask
#pragma once

#include <array>
#include <chrono>
#include <cmath>
#include <deque>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/u_int8.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_ros/transform_listener.hpp>

#include "recycle_interfaces/msg/control_status.hpp"
#include "recycle_interfaces/msg/detected_object_array.hpp"
#include "recycle_interfaces/msg/mission_status.hpp"
#include "recycle_interfaces/msg/perception_status.hpp"
#include "recycle_interfaces/msg/safety_status.hpp"
#include "recycle_interfaces/srv/collect.hpp"
#include "recycle_interfaces/srv/intervention.hpp"
#include "recycle_mission_core/record/cycle_log.hpp"
#include "recycle_mission_core/logic/beep_pacer.hpp"
#include "recycle_mission_core/logic/bin_source.hpp"
#include "recycle_mission_core/logic/mission_logic.hpp"
#include "recycle_mission_core/params/mission_params.hpp"
#include "recycle_mission_core/record/run_record.hpp"
#include "recycle_mission_core/select/target_select.hpp"
#include "node/mission_context.hpp"
#include "tasks/task_base.hpp"

namespace recycle_mission
{

class MissionMaster : public rclcpp::Node, public MissionOps
{
public:
  using Trigger = std_srvs::srv::Trigger;

  explicit MissionMaster(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~MissionMaster() override;

  // 노드 종료 (Ctrl-C·SIGTERM·소멸자): 열린 회차를 aborted (node_shutdown) 로 닫아 run_end 를 남긴다.
  // SIGKILL·전원 차단은 여기 오지 못한다 → sim/summarize.py 가 run_end 없는 run_start 를 aborted(사유 모름)로 센다.
  void end_run_on_shutdown();

  // ---- MissionOps (Task → MissionMaster) ----
  Action action() const override { return action_; }
  void set_action(Action a, const std::string & why = "") override;
  void set_message(const std::string & m) override;
  void log_line(const std::string & line) override { write_log(line, nullptr); }
  void add_intervention(const std::string & kind, const std::string & reason, const std::string & state) override;
  void begin_cycle(const recycle_interfaces::msg::ObjectTarget & t) override;
  void on_control_feedback(const std::string & step, const std::string & detail, bool show_action) override;
  void on_perception_feedback(const std::string & step, const std::string & detail) override;
  std::optional<std::string> control_lost() const override;
  std::optional<std::string> perception_lost() const override;

private:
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

  // control_master 의 REJECT 기록 (/control/status last_reject_*) — 거부된 goal 의 사유를 seq·run_id 로 찾는다
  struct Reject
  {
    std::string action;  // Drive | Pick | Place | Recover
    unsigned seq;
    std::string run_id;
    uint16_t code;
    std::string reason;
  };

  void on_robot_description(const std::string & xml);
  // 서비스·회차 시작
  bool request_task(const Job & t, std::string & msg);
  static std::string join(const std::vector<std::string> & v, const std::string & empty);
  static std::string describe(const Job & t);
  bool start_mission(const Job & job, std::string & msg);
  std::string control_not_ready() const;
  // 상태 토픽 신선도 (master_status_timeout_s). rx 가 0 이면 받은 적 없음. 끊겼으면 사유
  std::optional<std::string> status_lost(const char * master, const char * topic, const rclcpp::Time & rx) const;
  // 옛 파라미터 파일 (나누기 전 mission_manager: 구역) 을 받았는지 경고
  void warn_old_params_file();
  void take_param_snapshot();
  void begin_run(const Job & job, const RunMeta & meta);
  // 하위 Master
  void make_clients();
  void fetch_perception_config();
  void on_control_status(const recycle_interfaces::msg::ControlStatus & m);
  std::optional<std::pair<uint16_t, std::string>> find_reject(const std::string & action, unsigned seq,
    const std::string & run_id) const;
  // 취소·대체한 goal 의 결과에 실린 기록 줄 (VLA 접근 기록 등) 을 그 goal 의 회차 기록에 남긴다
  void record_stale_lines(const std::string & what, const std::string & run_id,
    const std::vector<std::string> & lines);
  // 기록
  std::string run_root() const;
  void write_log(const std::string & line, JsonlWriter * to);
  void on_intervention(const recycle_interfaces::srv::Intervention::Request & q,
    recycle_interfaces::srv::Intervention::Response & r);
  void abort_mission(const std::string & why, RunEnd how = RunEnd::ABORTED);
  void publish_status();
  // 전이
  TaskBase & task(Task t) { return *tasks_[static_cast<std::size_t>(t)]; }
  void cancel_tasks();
  std::string where() const;
  void enter_task(Task next, DriveTarget target, const std::string & why);
  void finish(const TaskResult & r);
  void complete_mission(MissionResult r, const std::string & why);
  void error_mission(const std::string & why);
  void restart_cycle();  // Retry 뒤 같은 물체로 PICK·PLACE 다시 → 새 사이클 (attempt +1)
  void finish_cycle(bool success, const std::string & reason);
  void write_mission_end(const std::string & why, RunEnd how, const std::string & stage);
  // 주기
  void tick();
  void tick_queue();

  // ---------------- 멤버 ----------------
  MissionParams p_;
  rclcpp::Clock steady_;
  RunRecorder run_;
  JsonlWriter log_;
  // Task 들이 같이 쓰는 회차 상태 (단일 소유자). p_·run_ 뒤에 둔다 (참조로 받음)
  MissionContext ctx_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;  // ctx_.tf 채우기 (bin_path_method: around)
  std::array<std::unique_ptr<TaskBase>, 6> tasks_;  // Task 순서 (SEARCH·DRIVE·PICK·PLACE·FAIL·RETRY)

  // 3계층 상태
  Mission mission_ = Mission::IDLE;
  MissionResult result_ = MissionResult::NONE;  // COMPLETE 의 이유
  bool config_error_ = false;                    // ERROR 가 설정 오류 (grasp_cell 검사 실패) — 다시 시작 불가
  Task task_ = Task::SEARCH;
  Action action_ = Action::NONE;
  DriveTarget drive_target_ = DriveTarget::NONE;
  rclcpp::Time action_since_{0, 0, RCL_ROS_TIME};  // 동작 시간은 ROS 시계 (시뮬레이션 시간 기준)
  std::string message_;
  bool grasp_checked_ = false;
  JsonlWriter orphan_log_;      // 회차 밖 개입 (log_dir/no_run/interventions.jsonl)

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
  std::optional<recycle_interfaces::msg::ControlStatus> control_status_;
  rclcpp::Time control_status_rx_{0, 0, RCL_STEADY_TIME};
  rclcpp::Time perception_status_rx_{0, 0, RCL_STEADY_TIME};
  // 이 노드의 tick 이 밀렸으면 (단일 스레드 executor 가 다른 콜백에 막힘) 쌓인 상태 메시지를 받을 때까지 생존 판단을 미룬다
  rclcpp::Time last_tick_{0, 0, RCL_STEADY_TIME};
  rclcpp::Time liveness_grace_until_{0, 0, RCL_STEADY_TIME};
  std::deque<Reject> rejects_;  // 최근 REJECT (최대 kRejectKeep)
  uint32_t reject_count_ = 0;
  static constexpr std::size_t kRejectKeep = 16;
  ParamSnapshot param_snapshot_;  // 시작 때 읽은 파라미터 파일 sha256·git commit (effective 는 회차마다)
  bool ros_down_ = false;  // 종료 처리 중 ROS 컨텍스트가 이미 내려감 → 파일 기록만 (end_run_on_shutdown)

  rclcpp::Subscription<recycle_interfaces::msg::SafetyStatus>::SharedPtr gate_status_sub_;
  bool gate_heartbeat_required_ = false;
  bool gate_estop_latched_ = false;  // Safety Gate /safety/status estop_latched (E-stop 해제 기준 = Gate /safety/reset)
  rclcpp::Time gate_status_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Subscription<recycle_interfaces::msg::ControlStatus>::SharedPtr control_status_sub_;
  rclcpp::Subscription<recycle_interfaces::msg::PerceptionStatus>::SharedPtr perception_status_sub_;
  rclcpp::Publisher<recycle_interfaces::msg::MissionStatus>::SharedPtr status_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr desc_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_;
  rclcpp::Service<Trigger>::SharedPtr start_srv_, stop_srv_;
  rclcpp::Service<recycle_interfaces::srv::Collect>::SharedPtr collect_srv_;
  rclcpp::Service<recycle_interfaces::srv::Intervention>::SharedPtr intervention_srv_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr instruction_pub_, run_log_pub_;
  // 작업 대기열 (/mission/collect, /mission/start)
  Job job_;
  std::deque<Job> queue_;
  bool pending_next_ = false;
  static constexpr int kQueueRetryMax = 10;  // 대기 작업 시작 재시도 (1 s 간격)
  int queue_retries_ = 0;
  rclcpp::Time queue_retry_at_{0, 0, RCL_STEADY_TIME};
  rclcpp::TimerBase::SharedPtr control_timer_, status_timer_;
  // 수거함 등록 부저 (회차 시작 때 새로 생기거나 옮겨진 bin_pose 마다 1 = 올라감 ×2)
  void announce_bins();
  bool bin_beep_ = true;
  std::map<std::string, std::vector<double>> announced_bins_;
  // 수거함 위치 출처 bin_source: live (AprilTag 관측 /recycle/bins). yaml 값은 대체용으로 따로 둔다
  void on_bins(const recycle_interfaces::msg::DetectedObjectArray & m);
  void prepare_bins();                                  // 회차 시작: 관측·yaml 중 고르기
  void infer_missing_bin() override;                    // 12-11: 3 종류 중 2 개만 관측됐으면 나머지 하나는 같은 줄 간격으로 추정
  std::vector<std::string> bin_slot_order_;             // 수거함이 한 줄로 놓인 순서 (추정용)
  void set_bin(ClassParams & c, const BinPoses & b);   // p_ 클래스 bin_pose·bin_approach_pose 바꾸고 기록
  rclcpp::Subscription<recycle_interfaces::msg::DetectedObjectArray>::SharedPtr bins_sub_;
  std::map<std::string, LiveBin> live_bins_;
  std::map<std::string, std::pair<std::vector<double>, std::vector<double>>> yaml_bins_;  // 이름 → (pose, approach)
  std::map<std::string, std::string> bin_origin_;       // 이름 → 지금 bin_pose 의 출처 설명
  BeepPacer beeps_;
  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr buzzer_pub_;
};

}  // namespace recycle_mission

// MissionContext (mission_master): Task 클래스들이 같이 쓰는 회차 상태. 단일 소유자 = MissionMaster (멤버 하나).
//   대상 (target) · 재시도 기록 (RetryBook) · 든 상태 (picked) · 회차 집계 · 마지막 실패 (Fail·Retry 가 씀) ·
//   하위 Master action 클라이언트 · 사이클·단계 기록 (StageRecorder).
// Task 는 이 구조체를 참조로 받아 읽고 쓰고, Mission 상태 (IDLE·RUN·…) · 회차 열기/닫기 · 상태 발행은 MissionOps
// (MissionMaster 가 구현) 로만 부른다. 다른 노드와 나눠 갖지 않는다 (설계 문서 9절: 데이터 단일 소유자).
#pragma once

#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.hpp>

#include "recycle_interfaces/action/drive.hpp"
#include "recycle_interfaces/action/observe_check.hpp"
#include "recycle_interfaces/action/pick.hpp"
#include "recycle_interfaces/action/place.hpp"
#include "recycle_interfaces/action/recover.hpp"
#include "recycle_interfaces/action/search_object.hpp"
#include "recycle_interfaces/msg/object_target.hpp"
#include "recycle_mission_core/logic/mission_logic.hpp"
#include "recycle_mission_core/params/mission_params.hpp"
#include "recycle_mission_core/record/run_record.hpp"
#include "node/master_client.hpp"
#include "node/stage_recorder.hpp"

namespace recycle_mission
{

using SearchObjectA = recycle_interfaces::action::SearchObject;
using ObserveCheckA = recycle_interfaces::action::ObserveCheck;
using DriveA = recycle_interfaces::action::Drive;
using PickA = recycle_interfaces::action::Pick;
using PlaceA = recycle_interfaces::action::Place;
using RecoverA = recycle_interfaces::action::Recover;

struct Target
{
  std::string cls;
  Vec2 p;  // odom
  double z = 0.0;
  double axis_yaw_rad = 0.0;  // odom 에서의 수평 장축
  double axis_length_m = 0.0;  // 양수일 때만 축이 유효함
};

// Task 하나의 끝 (TaskBase::step → MissionMaster::finish)
struct TaskResult
{
  enum class Kind { OK, FAIL, ABORT };
  Kind kind = Kind::OK;
  std::string reason;
  bool target_found = true;      // OK (Search): 대상을 골랐나 (false = 목표 없음 → COMPLETE)
  // FAIL
  uint16_t code = fc::NONE;      // FailureCode (retry_policy 입력, 사이클 기록 fail_code)
  std::string failed_step;       // 실패한 Action 이름 (하위 Master result.failed_step). "" = 지금 Action
  std::optional<bool> holding;   // 실패 결과가 알려 준 든 상태 (서버가 실제로 돌린 Pick·Place 결과)
  bool vlm_rejected = false;     // VLM 이 대상 아님으로 거름 (올바른 제외, 포기로 세지 않음)
  bool unobserved = false;       // CONFIRM_IN_BIN 관측 불가 (미확인으로 셈)
  // ABORT (회차를 Task 전이 없이 끝냄: VLM 보류 = HELD, 대상 지정 수거의 VLM 확인 불일치 = FAILED)
  RunEnd how = RunEnd::ABORTED;
  std::string message;           // 끝난 뒤 상태 메시지 (비면 "중단: reason")

  static TaskResult ok(const std::string & why, bool found = true)
  {
    TaskResult r;
    r.reason = why;
    r.target_found = found;
    return r;
  }
  static TaskResult fail(const std::string & why, uint16_t code, const std::string & failed_step = "")
  {
    TaskResult r;
    r.kind = Kind::FAIL;
    r.reason = why;
    r.code = code;
    r.failed_step = failed_step;
    return r;
  }
  static TaskResult abort(RunEnd how, const std::string & why, const std::string & message)
  {
    TaskResult r;
    r.kind = Kind::ABORT;
    r.how = how;
    r.reason = why;
    r.message = message;
    return r;
  }
};

// Task → MissionMaster (상태 표시·기록·사이클). Mission 전이는 TaskResult 로만
class MissionOps
{
public:
  virtual ~MissionOps() = default;
  // 수거함을 찾아본 뒤에도 한 종류만 없을 때 나머지 둘의 간격으로 추정 (구현은 MissionMaster)
  virtual void infer_missing_bin() {}
  virtual Action action() const = 0;
  // 같은 Task 안에서 다음 Action 으로 (바뀔 때만 기록·상태 발행)
  virtual void set_action(Action a, const std::string & why = "") = 0;
  // 상태 메시지 (바뀌면 /mission/status 발행)
  virtual void set_message(const std::string & m) = 0;
  // 회차 기록 한 줄 (mission.jsonl + /mission/run_log)
  virtual void log_line(const std::string & line) = 0;
  // 사람 개입을 지금 회차에 (VLA 대신 계산 접근 = vla_fallback)
  virtual void add_intervention(const std::string & kind, const std::string & reason, const std::string & state) = 0;
  // Search 가 대상을 고름 → 새 사이클 (cycle +1, 대상·시도 횟수)
  virtual void begin_cycle(const recycle_interfaces::msg::ObjectTarget & t) = 0;
  // 하위 Master feedback → MissionStatus.action (show_action) · 상태 메시지
  virtual void on_control_feedback(const std::string & step, const std::string & detail, bool show_action) = 0;
  virtual void on_perception_feedback(const std::string & step, const std::string & detail) = 0;
  // 하위 Master 생존 (상태 토픽 /control/status · /perception/status 가 master_status_timeout_s 안에 옴). 끊겼으면 사유
  virtual std::optional<std::string> control_lost() const = 0;
  virtual std::optional<std::string> perception_lost() const = 0;
};

struct MissionContext
{
  MissionContext(rclcpp::Node & n, MissionOps & o, const MissionParams & params, RunRecorder & r)
  : node(n), ops(o), p(params), run(r), retries(params.retry_match_radius_m) {}

  rclcpp::Node & node;
  MissionOps & ops;
  const MissionParams & p;
  RunRecorder & run;
  StageRecorder rec;

  // 하위 Master (R11 seq · R6 lease · R7 앞 goal 결과 뒤 보내기는 MasterClient)
  std::unique_ptr<MasterClient<SearchObjectA>> search;
  std::unique_ptr<MasterClient<ObserveCheckA>> check;
  std::unique_ptr<MasterClient<DriveA>> drive;
  std::unique_ptr<MasterClient<PickA>> pick;
  std::unique_ptr<MasterClient<PlaceA>> place;
  std::unique_ptr<MasterClient<RecoverA>> recover;

  // 이번 회차 조건
  std::vector<std::string> only;  // 대상 지정 수거 종류 (비면 전부)
  bool select_on = false;         // VLM 대상 선택 (eval 은 항상)
  bool vla_on = false;            // Pick 에 VLA 접근 (회차 시작 때 control 상태로 판단, eval 은 항상)

  // 회차 집계
  unsigned cycle = 0, succeeded = 0, failed = 0;
  int fails_in_row = 0;  // 수거 성공 없이 이어진 실패 수 (max_fails_in_row 면 멈추고 보고)
  unsigned remaining = 0;    // 재시도 한도·갈 수 없음으로 남긴 목표 수 (회차 결과 판정)
  unsigned unconfirmed = 0;  // CONFIRM_IN_BIN 에서 관측을 못 해 실패한 사이클 수

  // 대상·재시도
  Target target;
  bool target_valid = false;
  RetryBook retries;
  bool picked = false;  // 물체를 들고 있음 (Drive carrying, Retry 는 HOME 대신 CARRY_IF_HOLDING)
  // 전체 스캔 기억 (관측 묶음은 perception_master 가 갖고, mission 은 쓸 수 있는지·뺄 것만 안다)
  bool seeded = false;           // 이번 회차에 도구 전체 스캔 물품 (클래스 scan_items) 으로 기억을 채웠다 (한 번만)
  bool memory_valid = false;     // 이번 회차에 전체 스캔을 마쳤다 (search_reuse 면 다음 사이클은 스캔 없이 고름)
  Vec2 target_memory;            // 지금 대상을 고른 기억 위치 (odom, 근처 다시 보기 전)
  std::vector<Target> collected; // 수거를 마친 대상 (기억 위치·고친 위치 둘 다) — 다시 고르지 않음

  // 마지막 실패 (일반 Task 실패 때 MissionMaster::finish 가 채움 → Fail 이 원인 판단, Retry 가 사유 표시)
  struct Failure
  {
    Task task = Task::SEARCH;
    Action action = Action::NONE;
    uint16_t code = fc::NONE;
    std::string stage;   // "Task/ACTION" (회차 결과 fail_stage)
    std::string reason;  // "Task/ACTION: 사유"
    std::optional<bool> holding;
    bool vlm_rejected = false;
  } failure;
  RetryTarget retry_target = RetryTarget::SEARCH;  // Fail 이 정함 (retry_policy), Retry 가 Recover 뒤 확정
  bool recover_before_error = false;  // retry_target ERROR 인데 ERROR 전에 Recover (팔 안전 자세만) 를 한 번 (Fail 이 정함)
  int place_retries = 0;  // 이 물체로 한 PLACE 다시 하기 수 (새 대상이면 0)

  // 차체 위치 (bin_path_method: around 의 팔 도달 검사·넣기 점). MissionMaster 가 만든다
  std::shared_ptr<tf2_ros::Buffer> tf;
  double j1x = -0.08;  // base_footprint 기준 joint1 축 x (robot_description 에서 갱신)

  // ---- 도우미 ----
  template<class GoalT>
  void fill(GoalT & g) const
  {
    g.run_id = run.run_id();
    g.cycle = cycle;
  }
  recycle_interfaces::msg::ObjectTarget object_target() const;
  geometry_msgs::msg::PoseStamped stamped(const std::string & frame, const Pose2d & pose) const;
  SelectParams select_params() const;  // 이번 미션의 선택 조건 (대상 지정 수거면 그 종류만)
  // frame 기준 지금 차체 (base_frame) 자세. TF 가 없으면 nullopt
  std::optional<Pose2d> robot_pose(const std::string & frame) const;
  void cancel_perception();
  void cancel_control();
};

}  // namespace recycle_mission

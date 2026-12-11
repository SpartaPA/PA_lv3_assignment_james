// mission_master: 노드 생성·서비스·회차 시작 검사·회차 기록·Task 전이·tick·하위 Master 클라이언트
// (클래스 선언은 mission_master.hpp, Task 는 search_task·drive_task·pick_task·place_task·fail_task·retry_task).
// 회차 흐름: IDLE →(지시·시작 검사·수거함 위치 준비) RUN: Search → Drive(OBJECT) → Pick → Drive(BIN) → Place
//   → (한도 ? COMPLETE : Search). 실패 → Fail (retry_policy) → Retry → (Search | Pick | Place | ERROR) (mission_logic next_task).
#include "node/mission_master.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <stdexcept>

#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/utils.hpp>
#include <tf2_ros/transform_listener.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include "recycle_kinematics/arm_kinematics.hpp"
#include "recycle_mission_core/logic/grasp_check.hpp"
#include "recycle_mission_core/logic/vla_approach_logic.hpp"
#include "tasks/drive/drive_task.hpp"
#include "tasks/fail/fail_task.hpp"
#include "tasks/pick/pick_task.hpp"
#include "tasks/place/place_task.hpp"
#include "tasks/retry/retry_task.hpp"
#include "tasks/search/search_task.hpp"

namespace recycle_mission
{

// ---------------- MissionContext 도우미 ----------------
recycle_interfaces::msg::ObjectTarget MissionContext::object_target() const
{
  recycle_interfaces::msg::ObjectTarget t;
  t.class_name = target.cls;
  t.pose.header.frame_id = p.odom_frame;
  t.pose.header.stamp = node.now();
  t.pose.pose.position.x = target.p.x;
  t.pose.pose.position.y = target.p.y;
  t.pose.pose.position.z = target.z;
  t.pose.pose.orientation.w = 1.0;
  t.axis_yaw_rad = target.axis_yaw_rad;
  t.axis_length_m = target.axis_length_m;
  return t;
}

geometry_msgs::msg::PoseStamped MissionContext::stamped(const std::string & frame, const Pose2d & pose) const
{
  geometry_msgs::msg::PoseStamped g;
  g.header.frame_id = frame;
  g.header.stamp = node.now();
  g.pose.position.x = pose.x;
  g.pose.position.y = pose.y;
  tf2::Quaternion q;
  q.setRPY(0, 0, pose.yaw);
  g.pose.orientation = tf2::toMsg(q);
  return g;
}

std::optional<Pose2d> MissionContext::robot_pose(const std::string & frame) const
{
  if (!tf) {
    return std::nullopt;
  }
  try {
    const auto t = tf->lookupTransform(frame, p.base_frame, tf2::TimePointZero);
    return Pose2d{t.transform.translation.x, t.transform.translation.y, tf2::getYaw(t.transform.rotation)};
  } catch (const tf2::TransformException &) {
    return std::nullopt;
  }
}

SelectParams MissionContext::select_params() const
{
  SelectParams s = p.select;
  if (!only.empty()) {
    s.classes = only;
  }
  return s;
}

void MissionContext::cancel_perception()
{
  search->cancel();
  check->cancel();
}

void MissionContext::cancel_control()
{
  drive->cancel();
  pick->cancel();
  place->cancel();
  recover->cancel();
}

MissionMaster::MissionMaster(const rclcpp::NodeOptions & options)
: Node("mission_master", options), steady_(RCL_STEADY_TIME), ctx_(*this, *this, p_, run_)
{
  warn_old_params_file();  // 옛 구역이면 아래 파라미터 오류보다 먼저 원인을 알린다 (--params-file 로 받은 경우)
  try {
    p_ = declare_and_load(*this);
  } catch (const std::exception & e) {
    RCLCPP_FATAL(get_logger(), "파라미터 오류: %s", e.what());
    throw;
  }
  ctx_.retries = RetryBook(p_.retry_match_radius_m);
  ctx_.tf = std::make_shared<tf2_ros::Buffer>(get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*ctx_.tf);
  take_param_snapshot();
  for (const auto & c : p_.classes) {
    if (c.bin_pose.empty()) {
      RCLCPP_WARN(get_logger(), "%s.bin_pose 가 비어 있음 — 이 클래스는 수거함 위치를 측정해 넣기 전까지 매번 실패한다",
        c.name.c_str());
    }
  }

  if (p_.bin_source == "live") {
    for (const auto & c : p_.classes) {
      yaml_bins_[c.name] = {c.bin_pose, c.bin_approach_pose};
      bin_origin_[c.name] = c.bin_pose.empty() ? "없음" : "yaml (관측 전)";
    }
    // 관측 노드는 종류마다 한 메시지를 1 s 마다 다시 낸다 (transient_local 로 늦게 뜬 미션도 바로 받음)
    bins_sub_ = create_subscription<recycle_interfaces::msg::DetectedObjectArray>(
      "/recycle/bins", rclcpp::QoS(10).reliable().transient_local(),
      [this](recycle_interfaces::msg::DetectedObjectArray::ConstSharedPtr m) {on_bins(*m);});
    RCLCPP_INFO(get_logger(), "수거함 위치: AprilTag 관측 (/recycle/bins, %.0f s 안 관측만, yaml 대체 %s)",
      p_.bin_live_max_age_s, p_.bin_yaml_fallback ? "함" : "안 함");
  }

  make_clients();
  perception_param_client_ = std::make_shared<rclcpp::AsyncParametersClient>(this, p_.perception_node);
  // Task 클래스 (Task 순서대로). Drive 는 목표 (OBJECT·BIN) 를 Mission 의 drive_target 으로 읽는다
  tasks_[static_cast<std::size_t>(Task::SEARCH)] = std::make_unique<SearchTask>(ctx_);
  tasks_[static_cast<std::size_t>(Task::DRIVE)] = std::make_unique<DriveTask>(ctx_, drive_target_);
  tasks_[static_cast<std::size_t>(Task::PICK)] = std::make_unique<PickTask>(ctx_);
  tasks_[static_cast<std::size_t>(Task::PLACE)] = std::make_unique<PlaceTask>(ctx_);
  tasks_[static_cast<std::size_t>(Task::FAIL)] = std::make_unique<FailTask>(ctx_);
  tasks_[static_cast<std::size_t>(Task::RETRY)] = std::make_unique<RetryTask>(ctx_);
  for (std::size_t i = 0; i < tasks_.size(); ++i) {
    if (static_cast<std::size_t>(tasks_[i]->id()) != i) {
      throw std::logic_error("Task 클래스 순서가 Task enum 과 다름");
    }
  }

  status_pub_ = create_publisher<recycle_interfaces::msg::MissionStatus>("/mission/status", 10);
  // 회차 기록: 시작한 지시 (늦게 뜬 기록기도 받게 transient_local), 기록 파일과 같은 JSON 줄 (bag 재현용)
  instruction_pub_ = create_publisher<std_msgs::msg::String>("/mission/instruction",
      rclcpp::QoS(1).reliable().transient_local());
  run_log_pub_ = create_publisher<std_msgs::msg::String>("/mission/run_log", rclcpp::QoS(50).reliable());
  bin_beep_ = declare_parameter("bin_beep", bin_beep_);
  bin_slot_order_ = declare_parameter("bin_slot_order", std::vector<std::string>{"can", "pet", "carton"});
  buzzer_pub_ = create_publisher<std_msgs::msg::UInt8>("/recycle/buzzer", rclcpp::QoS(10).reliable());

  // Safety Gate 의 heartbeat 요구 여부 (실물 평가 회차 시작 검사) · E-stop latch (해제는 Gate /safety/reset 만)
  gate_status_sub_ = create_subscription<recycle_interfaces::msg::SafetyStatus>(
    "/safety/status", 10, [this](recycle_interfaces::msg::SafetyStatus::ConstSharedPtr m) {
      gate_heartbeat_required_ = m->heartbeat_required;
      gate_estop_latched_ = m->estop_latched;
      gate_status_time_ = now();
    });
  // control_master 상태 (회차 시작 검사: odom·scan·/arm_task·E-stop·heartbeat (R10)·VLA 준비)
  control_status_sub_ = create_subscription<recycle_interfaces::msg::ControlStatus>(
    kControlStatusTopic, 10, [this](recycle_interfaces::msg::ControlStatus::ConstSharedPtr m) {on_control_status(*m);});
  // perception_master 생존 (회차 시작 검사·진행 중 goal 동안 신선도)
  perception_status_sub_ = create_subscription<recycle_interfaces::msg::PerceptionStatus>(
    kPerceptionStatusTopic, 10,
    [this](recycle_interfaces::msg::PerceptionStatus::ConstSharedPtr) {perception_status_rx_ = steady_.now();});
  desc_sub_ = create_subscription<std_msgs::msg::String>(
    "/robot_description", rclcpp::QoS(1).transient_local().reliable(),
    [this](std_msgs::msg::String::ConstSharedPtr m) {on_robot_description(m->data);});
  // E-stop 은 control_master 가 직접 받아 바퀴·팔을 멈춘다 (R4). 여기서는 회차를 aborted 로 닫는다 (기록).
  // /safety/estop false 로는 아무것도 풀지 않는다 — 해제는 Safety Gate /safety/reset (/safety/status estop_latched=false) 만
  estop_sub_ = create_subscription<std_msgs::msg::Bool>(
    "/safety/estop", 10, [this](std_msgs::msg::Bool::ConstSharedPtr m) {
      if (m->data && (mission_ == Mission::RUN || mission_ == Mission::COMPLETE)) {
        abort_mission("E-stop 수신");  // /safety/estop 은 사람이 보낸다 (say.py·버튼) → aborted
      }
    });

  start_srv_ = create_service<Trigger>(
    "/mission/start", [this](Trigger::Request::ConstSharedPtr, Trigger::Response::SharedPtr r) {
      Job t;
      t.source = "/mission/start";
      t.received = now().seconds();
      r->success = request_task(t, r->message);
    });
  collect_srv_ = create_service<recycle_interfaces::srv::Collect>(
    "/mission/collect", [this](recycle_interfaces::srv::Collect::Request::ConstSharedPtr q,
    recycle_interfaces::srv::Collect::Response::SharedPtr r) {
      const unsigned runs = run_.count();
      r->success = request_task(Job{q->classes, q->stations, q->instruction, q->interpretation, "/mission/collect",
          now().seconds()}, r->message);
      r->run_id = run_.count() != runs ? run_.run_id() : "";
    });
  intervention_srv_ = create_service<recycle_interfaces::srv::Intervention>(
    "/mission/intervention", [this](recycle_interfaces::srv::Intervention::Request::ConstSharedPtr q,
    recycle_interfaces::srv::Intervention::Response::SharedPtr r) {on_intervention(*q, *r);});
  stop_srv_ = create_service<Trigger>(
    "/mission/stop", [this](Trigger::Request::ConstSharedPtr, Trigger::Response::SharedPtr r) {
      abort_mission("/mission/stop");
      r->success = true;
      r->message = "정지";
    });

  using std::chrono::duration;
  control_timer_ = create_wall_timer(duration<double>(1.0 / kTickHz), [this] {tick();});
  // 1 Hz: 사람이 보는 상태 + 하위 Master 의 생존 신호 (lease R5·R6, master_lease_s·mission_lease_s > 1 s)
  status_timer_ = create_wall_timer(std::chrono::seconds(1), [this] {publish_status();});
  perception_cfg_timer_ = create_wall_timer(std::chrono::seconds(1), [this] {fetch_perception_config();});
  if (!p_.check_grasp_ik) {
    grasp_checked_ = true;
    RCLCPP_WARN(get_logger(), "check_grasp_ik=false: grasp_cell IK 검사를 건너뜀");
  }
  message_ = grasp_checked_ ? "대기" : "/robot_description 대기 (grasp_cell IK 검사)";
  RCLCPP_INFO(get_logger(), "mission_master 준비. 수거함 경로 %s, 수거 확인 %s, 재시도 정책 %s, 하위 Master: perception "
    "%s · %s, control %s · %s · %s · %s", p_.bin_path_method.c_str(), p_.verify_method.c_str(),
    p_.retry_policy_enabled ? "원인별 (SEARCH·PICK·PLACE·DRIVE_BIN·ERROR)" : "끔 (항상 SEARCH)", kSearchObjectAction,
    kObserveCheckAction, kDriveAction, kPickAction, kPlaceAction, kRecoverAction);
}

// 하위 Master action 클라이언트 (MissionContext 가 가짐)
void MissionMaster::make_clients()
{
  // perception_master: Search 관측·대상 선택 (SearchObject), Pick 재관측·VLM 확인·수거 확인 (ObserveCheck)
  ctx_.search = std::make_unique<MasterClient<SearchObjectA>>(*this, kSearchObjectAction);
  ctx_.check = std::make_unique<MasterClient<ObserveCheckA>>(*this, kObserveCheckAction);
  // control_master: 바퀴·팔·Nav2·VLA 는 모두 control 이 한다 (R1·R8). 네 클라이언트가 진행 중 goal 수를 나눠 갖는다 (R7)
  auto control_group = std::make_shared<int>(0);
  ctx_.drive = std::make_unique<MasterClient<DriveA>>(*this, kDriveAction, control_group);
  ctx_.pick = std::make_unique<MasterClient<PickA>>(*this, kPickAction, control_group);
  ctx_.place = std::make_unique<MasterClient<PlaceA>>(*this, kPlaceAction, control_group);
  ctx_.recover = std::make_unique<MasterClient<RecoverA>>(*this, kRecoverAction, control_group);
  // REJECT 사유: control 이 /control/status last_reject_* 로 바로 낸다 → seq·run_id 로 찾아 실패 사유·code 로
  auto lookup = [this](const char * action) {
      return [this, action](unsigned seq, const std::string & run_id) {return find_reject(action, seq, run_id);};
    };
  ctx_.drive->set_reject_lookup(lookup("Drive"));
  ctx_.pick->set_reject_lookup(lookup("Pick"));
  ctx_.place->set_reject_lookup(lookup("Place"));
  ctx_.recover->set_reject_lookup(lookup("Recover"));
  // 취소 (정지·E-stop·Task 실패·시간 초과) 한 goal 의 결과에도 VLA 기록 줄이 실린다 → 버리지 않고 그 회차 기록에
  ctx_.pick->set_stale_result_handler([this](const PickA::Result & r, const std::string & run_id) {
      record_stale_lines("Pick", run_id, r.record_lines);
      if (!r.intervention_kind.empty() && run_.active() && run_id == run_.run_id()) {
        add_intervention(r.intervention_kind, r.intervention_reason, kVlaFailStage);
      }
    });
  ctx_.recover->set_stale_result_handler([this](const RecoverA::Result & r, const std::string & run_id) {
      record_stale_lines("Recover", run_id, r.record_lines);
    });
  // 하위 Master 생존 (상태 토픽 신선도): 진행 중 goal 의 서버가 죽으면 결과 시간 초과 (수백 s) 를 기다리지 않고 MASTER_LOST
  auto perception_alive = [this]() {return perception_lost();};
  auto control_alive = [this]() {return control_lost();};
  ctx_.search->set_alive_check(perception_alive);
  ctx_.check->set_alive_check(perception_alive);
  ctx_.drive->set_alive_check(control_alive);
  ctx_.pick->set_alive_check(control_alive);
  ctx_.place->set_alive_check(control_alive);
  ctx_.recover->set_alive_check(control_alive);
}

std::optional<std::string> MissionMaster::status_lost(const char * master, const char * topic,
  const rclcpp::Time & rx) const
{
  const rclcpp::Time t = steady_.now();
  if (t < liveness_grace_until_) {
    return std::nullopt;  // 이 노드가 밀렸다 — 쌓인 상태 메시지를 받을 때까지 판단을 미룸
  }
  if (rx.nanoseconds() == 0) {
    return std::string(master) + " 상태 (" + topic + ") 를 받은 적 없음";
  }
  const double age = (t - rx).seconds();
  if (age <= p_.master_status_timeout_s) {
    return std::nullopt;
  }
  char buf[200];
  std::snprintf(buf, sizeof(buf), "%s 상태 (%s) 가 %.1f s 없음 (master_status_timeout_s %.1f) — %s 가 죽은 것으로 봄",
    master, topic, age, p_.master_status_timeout_s, master);
  return std::string(buf);
}

std::optional<std::string> MissionMaster::control_lost() const
{
  return status_lost("control_master", kControlStatusTopic, control_status_rx_);
}

std::optional<std::string> MissionMaster::perception_lost() const
{
  return status_lost("perception_master", kPerceptionStatusTopic, perception_status_rx_);
}

// 나누기 전 파라미터 파일 (mission_manager: 구역) 은 새 노드 이름과 안 맞아 값이 조용히 기본값으로 된다 → 경고
// (mission.launch.py 는 시작 전에 막는다. 여기서는 ros2 run 등으로 직접 띄운 경우)
void MissionMaster::warn_old_params_file()
{
  // 컴포넌트 (launch masters:=container) 는 --params-file 이 없다 — 그때는 mission.launch.py 가 시작 전에 막는다
  for (const auto & f : param_files(*this)) {
    std::ifstream in(f);
    std::string line;
    while (std::getline(in, line)) {
      if (line.rfind("mission_manager:", 0) == 0) {
        RCLCPP_ERROR(get_logger(), "파라미터 파일 %s 에 옛 노드 구역 'mission_manager:' 가 있음 — 이 구역 값은 쓰이지 않는다. "
          "새 구역 mission_master: · perception_master: · control_master: 로 옮길 것 (config/mission.yaml 참고)", f.c_str());
        break;
      }
    }
  }
}

void MissionMaster::on_control_status(const recycle_interfaces::msg::ControlStatus & m)
{
  if (m.reject_count != reject_count_ && !m.last_reject_action.empty()) {
    reject_count_ = m.reject_count;
    rejects_.push_back(Reject{m.last_reject_action, m.last_reject_seq, m.last_reject_run_id, m.last_reject_code,
        m.last_reject_reason});
    while (rejects_.size() > kRejectKeep) {
      rejects_.pop_front();
    }
  }
  control_status_ = m;
  control_status_rx_ = steady_.now();
}

std::optional<std::pair<uint16_t, std::string>> MissionMaster::find_reject(const std::string & action, unsigned seq,
  const std::string & run_id) const
{
  for (auto it = rejects_.rbegin(); it != rejects_.rend(); ++it) {
    if (it->action == action && it->seq == seq && it->run_id == run_id) {
      return std::make_pair(it->code, "[" + failure_code_name(it->code) + "] " + it->reason);
    }
  }
  return std::nullopt;
}

void MissionMaster::record_stale_lines(const std::string & what, const std::string & run_id,
  const std::vector<std::string> & lines)
{
  if (lines.empty()) {
    return;
  }
  if (run_id == run_.run_id() && log_.is_open()) {
    for (const auto & l : lines) {
      write_log(l, nullptr);
    }
  } else {  // 다른 회차 (이미 다음 회차가 시작됨): 그 회차 폴더의 기록 파일에 덧붙인다
    JsonlWriter w;
    if (!w.open(run_root() + "/" + run_dir_name(run_id) + "/mission.jsonl")) {
      RCLCPP_ERROR(get_logger(), "취소된 %s 의 기록 줄을 남길 파일을 열 수 없음: %s", what.c_str(), w.error().c_str());
    }
    for (const auto & l : lines) {
      write_log(l, &w);
    }
  }
  RCLCPP_INFO(get_logger(), "취소·대체된 %s goal 결과의 기록 줄 %zu 개를 회차 %s 기록에 남김", what.c_str(), lines.size(),
    run_id.c_str());
}

MissionMaster::~MissionMaster() { end_run_on_shutdown(); }

// ---------------- 입력 ----------------
void MissionMaster::on_robot_description(const std::string & xml)
{
  if (!p_.check_grasp_ik) {  // IK 검사는 안 해도 joint1 축 위치(파지점 계산)는 갱신
    try {
      ctx_.j1x = recycle_kinematics::RobotModel::from_urdf_string(xml).fk(p_.base_frame, "link2").translation().x();
    } catch (const std::exception & e) {
      RCLCPP_WARN(get_logger(), "robot_description 에서 joint1 위치를 못 구함 (기본 %.3f): %s", ctx_.j1x, e.what());
    }
    return;
  }
  if (mission_ == Mission::RUN) {
    RCLCPP_WARN(get_logger(), "실행 중 받은 /robot_description 은 무시 (RUN 이 아닐 때만 다시 검사)");
    return;
  }
  std::vector<std::string> errors;
  try {
    const auto model = recycle_kinematics::RobotModel::from_urdf_string(xml);
    const recycle_kinematics::ArmKinematics arm(model, p_.base_frame);
    const recycle_kinematics::KeepOut keep(model, {"base_link"}, p_.keepout_margin_m, p_.base_frame);
    ctx_.j1x = model.fk(p_.base_frame, "link2").translation().x();  // joint1 회전축 위치
    GraspCheckParams gp;
    gp.floor_clearance = p_.floor_clearance_m;
    gp.tip_floor_clearance = p_.tip_floor_clearance_m;
    gp.finger_floor_clearance = p_.finger_floor_clearance_m;
    gp.finger_keepout_margin = p_.finger_keepout_margin_m;
    gp.wrist_floor_clearance = p_.wrist_floor_clearance_m;
    gp.wrist_keepout_margin = p_.wrist_keepout_margin_m;
    gp.segment_step = p_.segment_step_m;
    gp.limit_margin = p_.ik_limit_margin_rad;
    gp.tolerance = p_.grasp_check_tolerance_m;
    for (const auto & c : p_.classes) {
      const std::string r = check_class_grasp(arm, keep, c, ctx_.j1x, gp);
      if (!r.empty()) {
        errors.push_back(c.name + ": " + r);
      }
    }
  } catch (const std::exception & e) {
    errors.push_back(std::string("URDF 처리 실패: ") + e.what());
  }
  if (errors.empty()) {
    grasp_checked_ = true;
    if (config_error_) {  // 설정 오류가 풀림 → 지시 대기
      config_error_ = false;
      mission_ = Mission::IDLE;
    }
    message_ = "grasp_cell IK 검사 통과";
    RCLCPP_INFO(get_logger(), "grasp_cell IK·KeepOut 검사 통과 (%zu 클래스, ±%.3f m)", p_.classes.size(),
      p_.grasp_check_tolerance_m);
  } else {
    grasp_checked_ = false;
    config_error_ = true;
    mission_ = Mission::ERROR;
    result_ = MissionResult::NONE;
    std::string all;
    for (const auto & e : errors) {
      all += (all.empty() ? "" : "; ") + e;
    }
    message_ = "grasp_cell 파라미터 오류: " + all;
    RCLCPP_FATAL(get_logger(), "%s — config/mission.yaml 의 grasp_cell/grasp_height_m/approach_pitch_deg 를 고칠 것. "
      "/mission/start 를 거부한다.", message_.c_str());
  }
  publish_status();
}

// ---------------- 서비스 ----------------
// 작업 요청 (/mission/start = 빈 Job, /mission/collect). 실행 중이면 대기열에 넣고 지금 작업 뒤에 한다.
bool MissionMaster::request_task(const Job & t, std::string & msg)
{
  for (const auto & c : t.classes) {
    if (p_.find(c) == nullptr) {
      msg = "모르는 종류: " + c + " (mission.yaml classes)";
      RCLCPP_WARN(get_logger(), "작업 거부: %s", msg.c_str());
      return false;
    }
  }
  if (!t.stations.empty()) {  // Collect.srv 호환용 필드 (받침대 모드 삭제)
    RCLCPP_WARN(get_logger(), "stations [%s] 는 쓰지 않음 (받침대 모드 삭제) — 무시하고 바닥에서 찾는다",
      join(t.stations, "").c_str());
  }
  // COMPLETE 직후 대기 작업이 아직 시작되기 전(다음 tick)이면 새 요청도 대기열 뒤로 (순서 유지)
  const bool queued_ahead = mission_ == Mission::COMPLETE && (pending_next_ || !queue_.empty());
  if (mission_ == Mission::RUN || queued_ahead) {
    queue_.push_back(t);
    msg = "대기 " + std::to_string(queue_.size()) + "번째 (" + describe(t) + ") — 지금 작업(" + describe(job_) +
      ") 이 끝나면 시작";
    RCLCPP_INFO(get_logger(), "%s", msg.c_str());
    return true;
  }
  return start_mission(t, msg);
}

std::string MissionMaster::join(const std::vector<std::string> & v, const std::string & empty)
{
  std::string out;
  for (const auto & x : v) {
    out += (out.empty() ? "" : ",") + x;
  }
  return out.empty() ? empty : out;
}

std::string MissionMaster::describe(const Job & t)
{
  return join(t.classes, "전부");
}

// 작업 시작. 성공 여부를 돌려주고 msg 에 사유
bool MissionMaster::start_mission(const Job & job, std::string & msg)
{
  const std::string why = [&]() -> std::string {
      if (config_error_) {return message_;}
      if (!grasp_checked_) {return "/robot_description 을 아직 받지 못해 grasp_cell 검사 전";}
      if (!can_start(mission_, config_error_)) {return "이미 실행 중: " + where();}
      if (const std::string c = control_not_ready(); !c.empty()) {return c;}
      if (!control_status_->odom_ok) {return "/odom 없음 (control_master)";}
      if (!control_status_->arm_ready) {return "/arm_task 액션 서버 없음 (control_master)";}
      if (control_status_->estop_latched) {return "E-stop 이 걸려 있음 — Safety Gate /safety/reset 뒤 다시 지시";}
      if (gate_estop_latched_ && gate_status_time_.nanoseconds() > 0 && (now() - gate_status_time_).seconds() < 2.0) {
        return "Safety Gate E-stop latch 가 걸려 있음 — /safety/reset 뒤 다시 지시";
      }
      if (control_status_->holding_known && control_status_->holding) {
        return "그리퍼에 물건이 있음 (/manipulation/holding=true) — 내려놓고 다시 지시";
      }
      if (!ctx_.search->ready() || !ctx_.check->ready()) {
        return "perception_master 액션 서버 없음 (" + ctx_.search->name() + ", " + ctx_.check->name() + ")";
      }
      if (const auto lost = perception_lost()) {return *lost;}
      if (!perception_cfg_) {return "perception_master 설정 (vlm_select.*) 을 아직 읽지 못함 (" + p_.perception_node + ")";}
      if (!control_status_->scan_ok) {return "/scan 없음 (control_master require_scan=true)";}
      {  // 설정 위반(평가 회차의 반사 필터·detector_guard 끄기)을 실행 준비(VLA 서비스) 보다 먼저 알린다
        const RunMeta m = read_run_meta(*this);
        if (check_run_meta(m).empty()) {
          const std::string e = eval_select_violation(m.run_kind, perception_cfg_->arena_enabled,
              perception_cfg_->detector_guard);
          if (!e.empty()) {return "회차 조건 파라미터 오류: " + e;}
        }
      }
      // VLA 접근 (창은 control_master 가 연다): 평가 회차는 강제. control 의 use_vla_approach·/vla/enable·pre-grasp 계산기 상태
      const auto & cs = *control_status_;
      const VlaRunPlan v = plan_vla_run(cs.vla_use_param, read_run_meta(*this).run_kind, cs.vla_enable_ready,
          cs.vla_not_ready);
      if (!v.warning.empty()) {RCLCPP_WARN(get_logger(), "VLA 접근: %s", v.warning.c_str());}
      ctx_.vla_on = v.use && v.refuse.empty();
      return v.refuse;
    }();
  const RunMeta meta = read_run_meta(*this);
  std::string meta_err = why.empty() ? check_run_meta(meta) : "";
  if (why.empty() && meta_err.empty()) {  // 평가 회차는 반사 필터·detector_guard 를 끌 수 없다
    meta_err = eval_select_violation(meta.run_kind, perception_cfg_->arena_enabled, perception_cfg_->detector_guard);
  }
  const bool sim = get_parameter("use_sim_time").as_bool();
  const bool gate_seen = gate_status_time_.nanoseconds() > 0 && (now() - gate_status_time_).seconds() < 2.0;
  if (why.empty() && meta_err.empty()) {  // 실물 평가 회차는 Gate heartbeat 필수 — heartbeat 를 실제로 내는 control 기준 (R10)
    meta_err = eval_heartbeat_violation(meta.run_kind, sim, gate_seen, gate_heartbeat_required_,
        control_status_->heartbeat_active);
  }
  if (why.empty() && meta_err.empty() && !sim && meta.run_kind != "eval" && gate_seen && !gate_heartbeat_required_) {
    RCLCPP_WARN(get_logger(), "실물 연습 회차: Safety Gate require_heartbeat=false (미션이 죽어도 Gate 가 멈추지 않음)");
  }
  if (!why.empty() || !meta_err.empty()) {
    msg = why.empty() ? "회차 조건 파라미터 오류: " + meta_err : why;
    RCLCPP_WARN(get_logger(), "시작 거부: %s", msg.c_str());
    return false;
  }
  begin_run(job, meta);
  // 평가 회차는 VLM 대상 선택을 끌 수 없다 (vlm_select.enabled=false 여도 켬)
  ctx_.select_on = vlm_select_required(perception_cfg_->select_enabled, meta.run_kind);
  if (ctx_.select_on && !perception_cfg_->select_enabled) {
    RCLCPP_WARN(get_logger(), "run_kind=eval: vlm_select.enabled=false 지만 VLM 대상 선택을 켬");
  }
  ctx_.cycle = ctx_.succeeded = ctx_.failed = 0;
  ctx_.fails_in_row = 0;
  ctx_.retries.clear();
  ctx_.memory_valid = false;  // 새 회차는 전체 스캔 (또는 도구 스캔 물품) 부터
  ctx_.seeded = false;
  ctx_.collected.clear();
  ctx_.place_retries = 0;
  ctx_.retry_target = RetryTarget::SEARCH;
  job_ = job;
  ctx_.only = job.classes;
  // 든 상태 초기값 = 실제 /manipulation/holding (들고 있으면 위에서 시작을 거부하므로 여기서는 빈손)
  ctx_.picked = control_status_->holding_known && control_status_->holding;
  ctx_.recover_before_error = false;
  RCLCPP_INFO(get_logger(), "Pick VLA 접근: %s", ctx_.vla_on ? "씀 (control_master 가 창을 연다)" : "안 씀 (계산 접근)");
  const std::string what = describe(job);
  msg = "시작 (수거 대상: " + what + "). 회차 " + run_.run_id() + ". 기록: " +
    (log_.is_open() ? log_.path() : std::string("(기록 실패)"));
  RCLCPP_INFO(get_logger(), "%s", msg.c_str());
  // 수거함 위치 준비 (IDLE→RUN 시작 처리 안). bin_source yaml = 클래스별 yaml bin_pose 그대로,
  // live = 최근 AprilTag 관측 (없으면 bin_yaml_fallback 에 따라 yaml 또는 비움). 회차 중 관측이 오면 on_bins 가 바꾼다
  prepare_bins();
  announce_bins();
  mission_ = Mission::RUN;
  result_ = MissionResult::NONE;
  enter_task(Task::SEARCH, DriveTarget::NONE, "시작 (" + what + ")");
  return true;
}

// 설정 지문: 받은 파라미터 파일의 sha256 과, 그 파일(심볼릭 링크면 원본)이 든 git 저장소의 commit.
// --symlink-install 이면 share/…/mission.yaml 이 소스를 가리켜 git commit 을 얻는다. 못 구하면 "unknown".
void MissionMaster::take_param_snapshot()
{
  try {
    std::string git_dir;
    auto files = param_files(*this);
    if (files.empty()) {  // 컴포넌트 (container 모드): launch 가 준 경로
      files = p_.params_files;
    }
    for (const auto & f : files) {
      param_snapshot_.files.push_back(ParamFile{f, sha256_file(f)});
      std::error_code ec;
      const auto real = std::filesystem::canonical(f, ec);
      if (!ec && (git_dir.empty() || real.filename() == "mission.yaml")) {
        git_dir = real.parent_path().string();
      }
    }
    const auto g = git_commit_of(git_dir);
    param_snapshot_.git_commit = g.first;
    param_snapshot_.git_dirty = g.second;
    RCLCPP_INFO(get_logger(), "설정 지문: 파라미터 파일 %zu 개, git %s (%s)", param_snapshot_.files.size(),
      g.first.c_str(), g.second.c_str());
  } catch (const std::exception & e) {
    RCLCPP_WARN(get_logger(), "설정 지문을 만들지 못함 (기록만 unknown): %s", e.what());
  }
}

// 회차 시작: 회차 ID 를 정하고 기록 파일 (log_dir/mission_<회차 ID>.jsonl) 을 연 뒤 지시를 남기고 발행한다.
void MissionMaster::begin_run(const Job & job, const RunMeta & meta)
{
  Instruction ins{job.text, job.interpretation, job.source, job.classes, job.stations, job.received};
  ParamSnapshot snap = param_snapshot_;
  snap.effective_sha256 = effective_params_sha256(*this);
  snap.arena_polygon_sha256 = perception_cfg_->polygon_sha256;  // perception_master vlm_select.arena.polygon
  run_.begin(meta, ins, now().seconds(), std::time(nullptr), snap);
  ctx_.remaining = 0;
  ctx_.unconfirmed = 0;
  ctx_.failure = MissionContext::Failure{};
  log_ = JsonlWriter();
  // 회차 하나의 기록은 한 폴더에: <root>/<run_id>/mission.jsonl (VLM 입력 영상·say_log 도 같은 폴더)
  const std::string path = run_root() + "/" + run_dir_name(run_.run_id()) + "/mission.jsonl";
  if (!log_.open(path)) {
    RCLCPP_ERROR(get_logger(), "기록 파일을 열 수 없음: %s", log_.error().c_str());
  }
  write_log(run_.start_json(), nullptr);
  std_msgs::msg::String m;
  m.data = run_.instruction_json();
  instruction_pub_->publish(m);
  RCLCPP_INFO(get_logger(), "회차 %s 시작 (%s, %s, %s, %s, 입력 %s) 지시: \"%s\"", run_.run_id().c_str(),
    meta.run_kind.c_str(), meta.test_type.c_str(), meta.env.c_str(), meta.mission_version.c_str(),
    meta.input_source.c_str(), job.text.c_str());
}

// 기록 뿌리 폴더: log_dir, 비면 $LV3_RUN_DIR, 그것도 없으면 ~/lv3_runs (vlm_verifier·say.py 와 같은 규칙)
std::string MissionMaster::run_root() const
{
  if (!p_.log_dir.empty()) {
    return expand_user(p_.log_dir);
  }
  const char * env = std::getenv("LV3_RUN_DIR");
  return expand_user(env && *env ? env : "~/lv3_runs");
}

// 기록 파일에 한 줄 + 같은 줄을 /mission/run_log 로 (bag 에 남아 다른 팀원이 재계산할 수 있게)
void MissionMaster::write_log(const std::string & line, JsonlWriter * to)
{
  (to ? *to : log_).write_line(line);
  if (ros_down_) {
    return;
  }
  try {  // 종료 중(컨텍스트가 내려간 뒤)에는 발행이 실패할 수 있다. 파일 기록은 이미 했다
    std_msgs::msg::String m;
    m.data = line;
    run_log_pub_->publish(m);
  } catch (const std::exception &) {
  }
}

void MissionMaster::end_run_on_shutdown()
{
  try {
    if (!run_.active()) {
      return;
    }
    // 컴포넌트 (launch masters:=container) 는 컨테이너가 끝날 때 소멸자에서 온다 — 그때는 ROS 로그·발행이 이미 내려가
    // RCLCPP 로그가 예외를 던져 회차 끝 줄을 못 남겼다. 파일 기록만 하고 알림은 stderr 로
    ros_down_ = !rclcpp::ok(get_node_base_interface()->get_context());
    const std::string at = where();
    if (ctx_.rec.cycle_open()) {
      finish_cycle(false, "node_shutdown");
    }
    const std::string j = run_.close_on_shutdown(at, now().seconds(), std::time(nullptr), ctx_.cycle, ctx_.succeeded,
        ctx_.failed);
    write_log(j, nullptr);
    std::fprintf(stderr, "[mission_master] 노드 종료 — 회차 %s 를 aborted (node_shutdown) 로 닫음 (%s 에서)\n",
      run_.run_id().c_str(), at.c_str());
  } catch (...) {
    // 종료 중에는 아무것도 던지지 않는다
  }
}

// /mission/intervention: 사람 개입을 지금 회차에 남긴다 (로봇은 건드리지 않음). 회차가 없으면 기록만 하고 거부.
void MissionMaster::on_intervention(const recycle_interfaces::srv::Intervention::Request & q,
  recycle_interfaces::srv::Intervention::Response & r)
{
  r.run_id = run_.run_id();
  const std::string kerr = check_intervention_kind(q.kind);
  if (!kerr.empty() || q.reason.empty()) {
    r.success = false;
    r.message = kerr.empty() ? "reason 이 비어 있음 (개입 사유를 적어 주세요)" : kerr;
    return;
  }
  const std::time_t wall = std::time(nullptr);
  const Intervention iv{now().seconds(), wall_iso(wall), q.kind, q.reason, where()};
  if (!run_.add_intervention(iv)) {
    // 회차 밖 개입 (끝난 회차 뒤 수동 복구 등): 끝난 회차에 넣지 않고 run_id "none" 으로 따로 남긴다.
    // 다음 회차에도 넣지 않는다 (사람이 초기 상태로 되돌린 뒤 새 지시 = 새 회차, 2-4)
    if (!orphan_log_.is_open() && !orphan_log_.open(run_root() + "/no_run/interventions.jsonl")) {
      RCLCPP_ERROR(get_logger(), "회차 밖 개입 기록 파일을 열 수 없음: %s", orphan_log_.error().c_str());
    }
    write_log(orphan_intervention_json(iv, run_.run_id()), &orphan_log_);
    r.run_id = "none";
    r.success = false;
    r.message = "진행 중인 회차 없음" + (run_.run_id().empty() ? std::string() : " (마지막 " + run_.run_id() +
      " 은 이미 끝남, 기록만 남김)") + ". 수동 복구 뒤에는 새 지시로 새 회차를 시작하세요";
    RCLCPP_WARN(get_logger(), "개입 %s: %s — %s", q.kind.c_str(), q.reason.c_str(), r.message.c_str());
    return;
  }
  write_log(run_.intervention_json(iv), nullptr);
  r.success = true;
  r.message = "회차 " + run_.run_id() + " 에 개입 기록 (" + std::to_string(run_.interventions().size()) +
    "건) — 이 회차는 자율 성공에서 제외";
  RCLCPP_WARN(get_logger(), "사람 개입 [%s] %s: %s (%s) — 자율 성공에서 제외", run_.run_id().c_str(),
    q.kind.c_str(), q.reason.c_str(), iv.state.c_str());
  publish_status();
}

// Task 가 연 하위 Master goal 을 모두 취소 (정지·E-stop·보류·Task 끝. control 은 cancel 받는 즉시 바퀴 0, R7)
void MissionMaster::cancel_tasks()
{
  ctx_.cancel_perception();
  ctx_.cancel_control();
}

// 사람 개입 (Task 가 부름: VLA 대신 계산 접근). 열린 회차에만
void MissionMaster::add_intervention(const std::string & kind, const std::string & reason, const std::string & state)
{
  const Intervention iv{now().seconds(), wall_iso(std::time(nullptr)), kind, reason, state};
  if (run_.add_intervention(iv)) {
    write_log(run_.intervention_json(iv), nullptr);
  }
}

// 정지·E-stop·VLM 보류: 하위 Master goal 취소 (control 은 cancel 받는 즉시 바퀴 0, Nav2·팔·VLA 취소, R7).
// how = 회차 결과 판정용. HELD (VLM 보류) → COMPLETE(hold), 그 밖 (사람 정지·자율 확인 실패) → IDLE
void MissionMaster::abort_mission(const std::string & why, RunEnd how)
{
  cancel_tasks();
  if (!queue_.empty()) {
    RCLCPP_WARN(get_logger(), "대기 작업 %zu 개도 취소", queue_.size());
    queue_.clear();
  }
  pending_next_ = false;
  // 든 채 멈추면 Nav2 각가속은 control 이 빈손 값으로 (회차가 닫힘 = run_active false). picked 는 다음 시작 때 초기화
  if (mission_ != Mission::RUN) {
    if (mission_ == Mission::COMPLETE) {  // 끝난 회차 표시만 지시 대기로 (회차는 이미 닫힘)
      mission_ = Mission::IDLE;
      result_ = MissionResult::NONE;
      message_ = "중단: " + why;
      publish_status();
    }
    return;  // IDLE·ERROR 는 그대로 (설정 오류는 정지로 풀리지 않는다)
  }
  const std::string at = where();
  const Mission next = how == RunEnd::HELD ? Mission::COMPLETE : Mission::IDLE;
  RCLCPP_WARN(get_logger(), "미션 중단 (%s) — %s 에서 → %s%s", why.c_str(), at.c_str(), to_string(next),
    how == RunEnd::HELD ? " (hold)" : "");
  ctx_.rec.close_stage(how == RunEnd::HELD ? "hold" : how == RunEnd::FAILED ? "fail" : "cancel", why, now().seconds(),
    at);
  if (ctx_.rec.cycle_open()) {
    finish_cycle(false, why);
  }
  write_mission_end(why, how, at);
  mission_ = next;
  result_ = how == RunEnd::HELD ? MissionResult::HOLD : MissionResult::NONE;
  message_ = "중단: " + why;
  publish_status();
}

// ---------------- 출력 ----------------
void MissionMaster::publish_status()
{
  recycle_interfaces::msg::MissionStatus s;
  s.header.stamp = now();
  s.state = to_string(mission_);  // COMPLETE 의 이유는 run_outcome (VLM 보류 = hold: 이동·팔 없음, 새 지시 받음)
  const bool run = mission_ == Mission::RUN;
  s.task = run ? to_string(task_) : "";
  s.action = run ? to_string(action_) : "";
  s.drive_target = run ? to_string(drive_target_) : "";
  s.target_class = ctx_.target_valid ? ctx_.target.cls : "";
  if (run && ctx_.target_valid) {
    s.target_geometry = ctx_.object_target();
  }
  s.cycle = ctx_.cycle;
  s.succeeded = ctx_.succeeded;
  s.failed = ctx_.failed;
  s.message = message_;
  s.run_id = run_.run_id();
  s.run_active = run_.active();
  s.run_outcome = run_.outcome_str();
  s.interventions = static_cast<uint32_t>(run_.interventions().size());
  status_pub_->publish(s);
}

// ---------------- 전이 ----------------
// 지금 위치 "Task/ACTION" (회차 기록 fail_stage·개입 state). RUN 이 아니면 상위 상태 이름
std::string MissionMaster::where() const
{
  return mission_ == Mission::RUN ? stage_name(task_, action_) : std::string(to_string(mission_));
}

// 같은 Task 안에서 다음 Action 으로. 바뀔 때만 기록·상태 발행
void MissionMaster::set_action(Action a, const std::string & why)
{
  if (a == action_) {
    return;
  }
  RCLCPP_INFO(get_logger(), "%s: %s → %s%s%s", to_string(task_), action_ == Action::NONE ? "(시작)" : to_string(action_),
    to_string(a), why.empty() ? "" : " — ", why.c_str());
  action_ = a;
  action_since_ = now();
  if (!why.empty()) {
    message_ = why;
  }
  publish_status();
}

void MissionMaster::set_message(const std::string & m)
{
  if (!m.empty() && m != message_) {
    message_ = m;
    publish_status();
  }
}

// 다음 Task 로 (Mission 은 RUN). target 은 Drive 에서만 쓴다
void MissionMaster::enter_task(Task next, DriveTarget target, const std::string & why)
{
  const std::string prev = where();
  task_ = next;
  drive_target_ = next == Task::DRIVE ? target : DriveTarget::NONE;
  action_ = Action::NONE;
  action_since_ = now();
  message_ = why;
  RCLCPP_INFO(get_logger(), "%s → %s%s%s%s (%s)", prev.c_str(), to_string(next),
    drive_target_ == DriveTarget::NONE ? "" : "(", to_string(drive_target_),
    drive_target_ == DriveTarget::NONE ? "" : ")", why.c_str());
  ctx_.rec.begin_stage(to_string(next), now().seconds());
  TaskBase & t = task(next);
  t.begin();
  if (next == Task::FAIL) {  // 원인 판단은 기다릴 것이 없다 → 같은 호출 안에서 Retry (또는 ERROR) 로 (안쪽 enter_task 가 발행)
    if (auto r = t.step()) {
      finish(*r);
    }
    return;
  }
  publish_status();
}

// 지금 Task 끝 (TaskResult). 다음을 정하고 (next_task) 사이클 기록·회차 끝 처리. 재시도 판단은 Fail (FailTask)
void MissionMaster::finish(const TaskResult & r)
{
  if (mission_ != Mission::RUN) {
    return;
  }
  cancel_tasks();  // 이 Task 의 관측·control goal 이 남아 있으면 (먼저 끝남) 취소 (control 은 바로 바퀴 0)
  if (r.kind == TaskResult::Kind::ABORT) {  // VLM 보류 (HELD) · 대상 지정 수거의 VLM 확인 불일치 (FAILED)
    abort_mission(r.reason, r.how);
    if (!r.message.empty()) {
      message_ = r.message;
      publish_status();
    }
    return;
  }
  const bool ok = r.kind == TaskResult::Kind::OK;
  if (!ok && r.code == fc::SAFETY_STOP) {
    // control 이 E-stop 으로 goal 을 끝냄 (R4). /safety/estop 을 받은 것과 같게 회차를 aborted 로 닫고 IDLE
    // (/safety/estop 과 이 결과 중 어느 쪽이 먼저 와도 결과가 같게, Fail·Retry 로 팔·바퀴를 움직이지 않는다)
    abort_mission("E-stop (control_master SAFETY_STOP): " + r.reason);
    return;
  }
  const Task cur = task_;
  if (!ok && !r.failed_step.empty()) {
    if (const auto a = action_from_string(r.failed_step)) {
      action_ = *a;  // 하위 Master 가 실패한 단계를 Action 으로 (fail_stage "Task/ACTION", finish 가 상태를 낸다)
    }
  }
  const std::string at = where();
  const std::string code_name = ok ? "" : failure_code_name(r.code);
  ctx_.rec.close_stage(ok ? "ok" : "fail", r.reason, now().seconds(), at, code_name);
  if (!ok && cur == Task::PLACE && r.unobserved) {
    ++ctx_.unconfirmed;  // 관측을 못 해 완료를 판단할 수 없음 (미확인). 사이클 실패로도 센다
  }
  if (!ok) {
    RCLCPP_WARN(get_logger(), "%s 실패 [%s]: %s", at.c_str(), code_name.empty() ? "code 없음" : code_name.c_str(),
      r.reason.c_str());
    if (cur != Task::FAIL && cur != Task::RETRY) {
      auto & f = ctx_.failure;
      f.task = cur;
      f.action = action_;
      f.code = r.code;
      f.stage = at;
      f.reason = at + ": " + r.reason;
      f.holding = r.holding;
      f.vlm_rejected = r.vlm_rejected;
      ctx_.rec.note_failure(code_name);
    }
  }
  if (cur == Task::PLACE && ok) {
    finish_cycle(true, "");
  }
  if (cur == Task::RETRY) {
    if (ctx_.rec.cycle_open()) {
      finish_cycle(false, ctx_.failure.reason + (ok ? "" : " / Retry: " + r.reason));
    }
    if (!ok) {
      write_mission_end("Retry 실패: " + r.reason, RunEnd::RECOVER_FAILED, ctx_.failure.stage);
    }
  }
  TaskEnd e;
  e.task = cur;
  e.ok = ok;
  e.target_found = r.target_found;
  e.cycle_limit = p_.max_cycles > 0 && ctx_.cycle >= static_cast<unsigned>(p_.max_cycles);
  e.drive_target = drive_target_;
  e.collected = ctx_.succeeded > 0;
  e.retry_target = ctx_.retry_target;
  e.recover_before_error = ctx_.recover_before_error;
  e.holding = ctx_.picked;
  const TaskNext n = next_task(e);
  const std::string why = ok ? std::string(to_string(cur)) + " 완료" : r.reason;
  switch (n.mission) {
    case Mission::RUN:
      if (cur == Task::RETRY && n.task != Task::SEARCH) {
        restart_cycle();  // 같은 물체로 다시 (PICK · PLACE · DRIVE(BIN)): 새 사이클 기록 (attempt +1)
      }
      enter_task(n.task, n.drive_target, cur == Task::RETRY && n.task != Task::SEARCH ?
        why + " → 같은 물체로 " + to_string(n.task) + " 다시 (" + ctx_.failure.stage + ")" : why);
      break;
    case Mission::COMPLETE: complete_mission(n.result, why); break;
    case Mission::ERROR: {
        // 복구하지 않을 원인 (retry_policy ERROR, Retry 는 팔 안전 자세만 했거나 건너뜀): 사이클·회차를 닫고 사람 확인.
        // Retry (Recover) 실패는 위에서 recover_failed 로 회차를 닫았다 (write_mission_end 는 한 번만 닫는다)
        const bool policy_error = cur == Task::FAIL || ctx_.retry_target == RetryTarget::ERROR;
        if (ctx_.rec.cycle_open()) {
          finish_cycle(false, ctx_.failure.reason);
        }
        if (policy_error) {
          write_mission_end("복구 안 함 (" + failure_code_name(ctx_.failure.code) + ")" +
            (cur == Task::RETRY ? " — 팔 안전 자세 뒤" : "") + ": " + ctx_.failure.reason, RunEnd::FAILED,
            ctx_.failure.stage);
          error_mission(ctx_.failure.reason + (cur == Task::RETRY && !ok ? " / 팔 안전 자세 실패: " + r.reason : ""));
        } else {
          write_mission_end("Retry 뒤 계속할 수 없음 (" + std::string(ctx_.picked ? "들고 있음, " : "") +
            to_string(ctx_.retry_target) + "): " + why, RunEnd::FAILED, ctx_.failure.stage);
          error_mission(why);
        }
        break;
      }
    case Mission::IDLE: break;  // next_task 는 IDLE 을 돌려주지 않는다
  }
}

// 회차 끝 (목표 없음·사이클 한도). VLM 보류 (hold) 는 abort_mission(HELD) 로 온다
void MissionMaster::complete_mission(MissionResult r, const std::string & why)
{
  const std::string prev = where();
  mission_ = Mission::COMPLETE;
  result_ = r;
  message_ = why;
  RCLCPP_INFO(get_logger(), "%s → COMPLETE (%s) (%s)", prev.c_str(), to_string(r), why.c_str());
  if (r == MissionResult::CYCLE_LIMIT) {
    write_mission_end("사이클 한도 (max_cycles=" + std::to_string(p_.max_cycles) + ")", RunEnd::CYCLE_LIMIT,
      ctx_.failure.stage);
  } else {
    write_mission_end("목표 없음", RunEnd::DONE, ctx_.failure.stage);
  }
  pending_next_ = !queue_.empty();  // 다음 tick 에서 대기 작업 시작
  queue_retries_ = 0;
  queue_retry_at_ = steady_.now();
  publish_status();
}

// 복구 불가 (Retry 실패 = 팔을 안전 자세로 못 둠, retry_policy ERROR). 사람 확인 뒤 새 지시로 다시 시작할 수 있다
// (설정 오류와 다름)
void MissionMaster::error_mission(const std::string & why)
{
  const std::string prev = where();
  mission_ = Mission::ERROR;
  result_ = MissionResult::NONE;
  message_ = why;
  RCLCPP_ERROR(get_logger(), "%s → ERROR (%s) — 사람 확인 뒤 새 지시로 다시 시작", prev.c_str(), why.c_str());
  if (!queue_.empty()) {  // 실패로 멈추면 대기 작업이 나중에 저절로 시작하지 않게
    RCLCPP_WARN(get_logger(), "실패로 정지 — 대기 작업 %zu 개 취소", queue_.size());
    queue_.clear();
  }
  pending_next_ = false;
  publish_status();
}

void MissionMaster::begin_cycle(const recycle_interfaces::msg::ObjectTarget & t)
{
  ++ctx_.cycle;
  const auto & p = t.pose.pose.position;
  ctx_.target = Target{t.class_name, Vec2{p.x, p.y}, p.z, t.axis_yaw_rad, t.axis_length_m};
  RCLCPP_INFO(get_logger(), "대상 %s (%.2f, %.2f) 장축 %.0f cm %.0f° (0 이면 Drive 가 장축 접근을 못 씀)", t.class_name.c_str(), p.x, p.y, t.axis_length_m * 100.0, t.axis_yaw_rad * 57.2958);
  ctx_.target_valid = true;
  ctx_.place_retries = 0;
  ctx_.retry_target = RetryTarget::SEARCH;
  // Search 단계 기록은 이미 쌓여 있다 (SearchTask::enter 에서 새 사이클 기록)
  ctx_.rec.open_cycle(ctx_.cycle, t.class_name, p_.odom_frame, ctx_.retries.failures(t.class_name, ctx_.target.p) + 1);
}

// Retry 뒤 같은 물체로 PICK·PLACE 다시: 사이클 한 번 (한도·집계 의미는 예전과 같음), 시도 횟수 = 같은 목표 실패 + 1
void MissionMaster::restart_cycle()
{
  ++ctx_.cycle;
  ctx_.rec.reset_cycle_at(now().seconds());
  ctx_.rec.open_cycle(ctx_.cycle, ctx_.target.cls, p_.odom_frame,
    ctx_.retries.failures(ctx_.target.cls, ctx_.target.p) + 1);
}

void MissionMaster::finish_cycle(bool success, const std::string & reason)
{
  const auto & t = ctx_.target;
  write_log(ctx_.rec.close_cycle(success, reason, now().seconds(), run_.run_id(), t.p.x, t.p.y, t.z), nullptr);
  success ? ++ctx_.succeeded : ++ctx_.failed;
  if (success) {
    ctx_.fails_in_row = 0;
  }
  if (success) {  // 전체 스캔 기억에서 빼기 (기억 위치와 근처 다시 보기·재관측으로 고친 위치가 다를 수 있어 둘 다)
    ctx_.collected.push_back(t);
    ctx_.collected.push_back(Target{t.cls, ctx_.target_memory, t.z});
  }
  if (ros_down_) {
    return;
  }
  const auto & rec = ctx_.rec.record();
  RCLCPP_INFO(get_logger(), "사이클 %u %s (%s) %.1f s %s%s%s", ctx_.cycle, success ? "성공" : "실패", rec.cls.c_str(),
    rec.end - rec.start, reason.c_str(), rec.fail_code.empty() ? "" : " [", rec.fail_code.empty() ? "" :
    (rec.fail_code + (rec.retry.empty() ? "" : " → " + rec.retry) + "]").c_str());
}

// 미션(회차) 끝. stage = 실패·중단한 단계 (성공이면 무시). 회차가 이미 닫혔으면 (COMPLETE 뒤 정지 등) 다시 닫지 않는다.
void MissionMaster::write_mission_end(const std::string & why, RunEnd how, const std::string & stage)
{
  if (!run_.active()) {
    return;
  }
  std::ostringstream o;
  o << "{\"type\":\"mission_end\",\"run_id\":\"" << json_escape(run_.run_id()) << "\",\"t\":" << std::fixed
    << now().seconds() << ",\"cycles\":" << ctx_.cycle << ",\"succeeded\":" << ctx_.succeeded << ",\"failed\":"
    << ctx_.failed << ",\"reason\":\"" << json_escape(why) << "\"}";
  write_log(o.str(), nullptr);
  RunTally tally;
  tally.succeeded = ctx_.succeeded;
  tally.failed = ctx_.failed;
  tally.unconfirmed = ctx_.unconfirmed;
  tally.remaining = ctx_.remaining;
  tally.allowed_retries = static_cast<unsigned>(p_.success_allowed_retries);
  const Outcome out = decide_outcome(how, tally);
  run_.end(out, stage, why, now().seconds(), std::time(nullptr), ctx_.cycle, ctx_.succeeded, ctx_.failed);
  write_log(run_.end_json(), nullptr);
  if (out == Outcome::SUCCESS) {
    beeps_.push(1, 3);
  } else if (how != RunEnd::ABORTED) {
    beeps_.push(3, 2);
  }
  RCLCPP_INFO(get_logger(), "회차 %s 끝: %s%s (사이클 %u, 성공 %u, 실패 %u, 포기 %u, 개입 %zu) %s", run_.run_id().c_str(),
    to_string(out), run_.autonomous() ? "" : " (개입 있음 → 자율 성공 아님)", ctx_.cycle, ctx_.succeeded, ctx_.failed,
    ctx_.remaining, run_.interventions().size(), why.c_str());
}

void MissionMaster::set_bin(ClassParams & c, const BinPoses & b)
{
  c.bin_pose = b.pose;
  c.bin_approach_pose = b.approach;
  bin_origin_[c.name] = b.origin;
}

void MissionMaster::prepare_bins()
{
  std::size_t known = 0;
  for (auto & c : p_.classes) {
    if (p_.bin_source == "live") {
      const auto it = live_bins_.find(c.name);
      const auto y = yaml_bins_[c.name];
      set_bin(c, choose_bin(it == live_bins_.end() ? std::nullopt : std::optional<LiveBin>(it->second), y.first,
        y.second, now().seconds(), p_.bin_live_max_age_s, p_.bin_yaml_fallback, p_.bin_front_m, p_.bin_standoff_m));
    } else {
      bin_origin_[c.name] = c.bin_pose.empty() ? "없음 (yaml 비어 있음)" : "yaml";
    }
    known += c.bin_pose.size() == 3 ? 1 : 0;
    if (c.bin_pose.size() == 3) {
      RCLCPP_INFO(get_logger(), "수거함 %s: (%.3f, %.3f, %.0f°) %s ← %s", c.name.c_str(), c.bin_pose[0], c.bin_pose[1],
        c.bin_pose[2] * 180.0 / M_PI, p_.bin_frame.c_str(), bin_origin_[c.name].c_str());
    } else {
      RCLCPP_WARN(get_logger(), "수거함 %s: 위치 없음 — %s. 이 종류는 수거함으로 못 간다", c.name.c_str(),
        bin_origin_[c.name].c_str());
    }
  }
  RCLCPP_INFO(get_logger(), "수거함 위치 (%s): %zu/%zu 클래스 (%s)", p_.bin_source.c_str(), known, p_.classes.size(),
    p_.bin_frame.c_str());
}

// 12-11: 수거함 3 개 중 2 개만 관측됐을 때, 나머지 하나를 "한 줄에 일정 간격" 으로 놓였다고 보고 추정한다.
// 호출 시점은 수거함을 실제로 찾아본 뒤 (둘러보기·찾으러 가기) 에도 대상 종류의 bin_pose 가 없을 때뿐이다.
// 나중에 그 종류가 관측되면 on_bins 가 실제 값으로 덮어쓴다.
void MissionMaster::infer_missing_bin()
{
  if (p_.bin_source != "live" || bin_slot_order_.size() != 3 || p_.classes.size() != 3) {
    return;
  }
  const double now_s = now().seconds();
  std::vector<std::pair<int, LiveBin>> seen;
  int mi = -1;
  for (int i = 0; i < 3; ++i) {
    const auto it = live_bins_.find(bin_slot_order_[i]);
    if (it != live_bins_.end() && now_s - it->second.stamp_s <= p_.bin_live_max_age_s) {
      seen.emplace_back(i, it->second);
    } else {
      mi = i;
    }
  }
  if (seen.size() != 2 || mi < 0) {
    return;  // 0·1 개만 봤거나 3 개 다 봤으면 추정 안 함
  }
  const auto & [ia, A] = seen[0];
  const auto & [ib, B] = seen[1];
  const double dx = B.x - A.x;
  const double dy = B.y - A.y;
  const double per_slot = std::hypot(dx, dy) / std::abs(ib - ia);
  const double dface = std::fabs(bin_wrap(A.facing - B.facing));
  const std::string miss = bin_slot_order_[mi];
  if (per_slot < 0.35 || per_slot > 0.65 || dface > 0.35) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000,
      "수거함 %s 추정 안 함: 본 두 수거함 간격 %.2f m/칸 (0.35~0.65 아님) 또는 방향 차 %.0f° (20° 넘음)", miss.c_str(),
      per_slot, dface * 180.0 / M_PI);
    return;
  }
  const double t = static_cast<double>(mi - ia) / static_cast<double>(ib - ia);
  LiveBin g;
  g.x = A.x + t * dx;
  g.y = A.y + t * dy;
  g.facing = std::atan2(std::sin(A.facing) + std::sin(B.facing), std::cos(A.facing) + std::cos(B.facing));
  g.stamp_s = now_s;
  BinPoses np = live_poses(g, p_.bin_front_m, p_.bin_standoff_m, now_s);
  char buf[200];
  std::snprintf(buf, sizeof(buf), "추정 — %s·%s 수거함 간격 %.2f m/칸, 줄 순서 %s·%s·%s (직접 못 봄, 보이면 실제 값으로 바뀜)",
    bin_slot_order_[ia].c_str(), bin_slot_order_[ib].c_str(), per_slot, bin_slot_order_[0].c_str(),
    bin_slot_order_[1].c_str(), bin_slot_order_[2].c_str());
  np.origin = buf;
  for (auto & c : p_.classes) {
    if (c.name != miss) {
      continue;
    }
    const bool same = c.bin_pose.size() == 3 && bin_origin_[c.name].rfind("추정", 0) == 0 &&
      std::hypot(c.bin_pose[0] - np.pose[0], c.bin_pose[1] - np.pose[1]) <= 0.03;
    if (c.bin_pose.size() == 3 && bin_origin_[c.name].rfind("추정", 0) != 0) {
      return;  // 이미 실제 값(관측·yaml) 이 있으면 건드리지 않는다
    }
    set_bin(c, np);
    if (!same) {
      RCLCPP_WARN(get_logger(), "수거함 %s 추정: (%.3f, %.3f, %.0f°) %s ← %s", c.name.c_str(), np.pose[0], np.pose[1],
        np.pose[2] * 180.0 / M_PI, p_.bin_frame.c_str(), np.origin.c_str());
    }
  }
}

void MissionMaster::on_bins(const recycle_interfaces::msg::DetectedObjectArray & m)
{
  if (!m.header.frame_id.empty() && m.header.frame_id != p_.bin_frame) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000, "/recycle/bins 좌표계 %s ≠ bin_frame %s — 무시",
      m.header.frame_id.c_str(), p_.bin_frame.c_str());
    return;
  }
  for (const auto & o : m.objects) {
    LiveBin b;
    b.x = o.position.x;
    b.y = o.position.y;
    b.facing = o.axis_yaw_rad;
    b.stamp_s = rclcpp::Time(m.header.stamp, get_clock()->get_clock_type()).seconds();
    b.n = static_cast<int>(o.score);
    b.near_m = o.length_m;
    b.label = o.source_label;
    live_bins_[o.class_name] = b;
    // 회차 중이면 바로 반영 (수거함으로 가는 중인 목표는 그대로, 다음 Drive(BIN) 부터)
    if (mission_ != Mission::RUN) {
      continue;
    }
    for (auto & c : p_.classes) {
      if (c.name != o.class_name) {
        continue;
      }
      const BinPoses np = live_poses(b, p_.bin_front_m, p_.bin_standoff_m, now().seconds());
      const bool was_live = bin_origin_[c.name].rfind("관측", 0) == 0;
      const bool moved = c.bin_pose.size() != 3 ||
        std::hypot(c.bin_pose[0] - np.pose[0], c.bin_pose[1] - np.pose[1]) > 0.03 ||
        std::fabs(bin_wrap(c.bin_pose[2] - np.pose[2])) > 0.05;
      if (!was_live || moved) {
        RCLCPP_INFO(get_logger(), "수거함 %s 갱신: (%.3f, %.3f, %.0f°) ← %s", c.name.c_str(), np.pose[0], np.pose[1],
          np.pose[2] * 180.0 / M_PI, np.origin.c_str());
      }
      set_bin(c, np);
    }
  }
  if (mission_ == Mission::RUN) {
    announce_bins();
  }
}

// 새로 생기거나 5 cm 넘게 옮겨진 수거함 (bin_pose) 마다 로그와 부저 1 ×2
void MissionMaster::announce_bins()
{
  for (const auto & c : p_.classes) {
    if (c.bin_pose.size() != 3 || bin_origin_[c.name].rfind("추정", 0) == 0) {
      continue;
    }
    const auto old = announced_bins_.find(c.name);
    if (old != announced_bins_.end() &&
      std::hypot(old->second[0] - c.bin_pose[0], old->second[1] - c.bin_pose[1]) <= 0.05)
    {
      continue;
    }
    announced_bins_[c.name] = c.bin_pose;
    RCLCPP_INFO(get_logger(), "수거함 등록: %s bin_pose (%.3f, %.3f, %.0f°) %s%s", c.name.c_str(), c.bin_pose[0],
      c.bin_pose[1], c.bin_pose[2] * 180.0 / M_PI, p_.bin_frame.c_str(), bin_beep_ ? " [부저 올라감 ×1]" : "");
    if (bin_beep_ && !beeps_.push(1, 1)) {
      RCLCPP_WARN(get_logger(), "수거함 등록 부저 대기가 가득 — %s 소리 생략", c.name.c_str());
    }
  }
}

// ---------------- 주기 ----------------
void MissionMaster::tick()
{
  const rclcpp::Time t = steady_.now();
  if (const auto g = beeps_.poll(t.seconds())) {
    std_msgs::msg::UInt8 b;
    b.data = g->first;
    for (int i = 0; i < g->second; ++i) {
      buzzer_pub_->publish(b);
    }
  }
  if (last_tick_.nanoseconds() > 0 && (t - last_tick_).seconds() > 0.5) {
    // tick 이 밀림 (executor 가 다른 콜백에 막힘): 쌓인 상태 메시지를 받을 때까지 생존 판단을 잠깐 미룬다
    liveness_grace_until_ = t + rclcpp::Duration::from_seconds(0.5);
  }
  last_tick_ = t;
  // 하위 Master 사망 (상태 토픽 끊김): 진행 중 Task 를 MASTER_LOST 로 끝낸다 → Fail → ERROR
  // (perception 만 죽었으면 팔 안전 자세 뒤). Fail·Retry 는 control 만 쓰므로 Recover 클라이언트의 생존 확인에 맡긴다
  if (mission_ == Mission::RUN && task_ != Task::FAIL && task_ != Task::RETRY) {
    auto lost = control_lost();
    if (!lost) {
      lost = perception_lost();
    }
    if (lost) {
      finish(TaskResult::fail(*lost, fc::MASTER_LOST));
      return;
    }
  }
  if (pending_next_ && mission_ == Mission::COMPLETE && steady_.now() >= queue_retry_at_) {
    tick_queue();
  }
  if (mission_ == Mission::RUN) {
    if (auto r = task(task_).step()) {
      finish(*r);
    }
  }
}

// 대기 작업 시작. 시작 거부 사유(/odom·/scan·/arm_task·control_master 없음 등)는 대부분 잠깐이라 1 s 마다 다시 시도하고,
// queue_retry_max 번 넘게 안 되면 대기 작업을 모두 버리고 사유를 상태 메시지로 알린다 (조용히 버리지 않음).
void MissionMaster::tick_queue()
{
  if (queue_.empty()) {
    pending_next_ = false;
    return;
  }
  const Job t = queue_.front();
  queue_.pop_front();
  std::string msg;
  if (start_mission(t, msg)) {
    pending_next_ = false;
    queue_retries_ = 0;
    return;
  }
  queue_.push_front(t);
  if (++queue_retries_ <= kQueueRetryMax) {
    RCLCPP_WARN(get_logger(), "대기 작업 (%s) 시작 실패: %s — 1 s 뒤 다시 (%d/%d)", describe(t).c_str(), msg.c_str(),
      queue_retries_, kQueueRetryMax);
    queue_retry_at_ = steady_.now() + rclcpp::Duration::from_seconds(1.0);
    return;
  }
  message_ = "대기 작업 (" + describe(t) + ") 시작 실패: " + msg + " — 대기 작업 " + std::to_string(queue_.size()) +
    " 개 취소. 다시 지시해 주세요";
  RCLCPP_ERROR(get_logger(), "%s", message_.c_str());
  queue_.clear();
  pending_next_ = false;
  queue_retries_ = 0;
  publish_status();
}

// ---------------- perception_master ----------------
// vlm_select.* 설정을 perception_master 파라미터 서비스로 읽는다 (회차 시작 검사·run_start 설정 지문).
// 받을 때까지 1 s 마다 다시 묻는다. 이 값들은 perception_master 시작 때 한 번 읽히므로 한 번 받으면 끝
void MissionMaster::fetch_perception_config()
{
  // 응답이 유실되면 pending 이 영영 남아 시작이 거부되므로 3 s 지나면 다시 묻는다
  static std::chrono::steady_clock::time_point asked;
  const auto now_steady = std::chrono::steady_clock::now();
  if (perception_cfg_ || (perception_cfg_pending_ && now_steady - asked < std::chrono::seconds(3)) ||
    !perception_param_client_->service_is_ready())
  {
    return;
  }
  asked = now_steady;
  perception_cfg_pending_ = true;
  perception_param_client_->get_parameters(
    {"vlm_select.enabled", "vlm_select.arena.enabled", "vlm_select.detector_guard", "vlm_select.arena.polygon"},
    [this](std::shared_future<std::vector<rclcpp::Parameter>> f) {
      perception_cfg_pending_ = false;
      try {
        const auto v = f.get();
        if (v.size() != 4 || v[0].get_type() != rclcpp::ParameterType::PARAMETER_BOOL ||
        v[1].get_type() != rclcpp::ParameterType::PARAMETER_BOOL ||
        v[2].get_type() != rclcpp::ParameterType::PARAMETER_BOOL)
        {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000, "%s 의 vlm_select.* 파라미터가 아직 없음",
          p_.perception_node.c_str());
          return;
        }
        PerceptionConfig c;
        c.select_enabled = v[0].as_bool();
        c.arena_enabled = v[1].as_bool();
        c.detector_guard = v[2].as_bool();
        c.polygon_sha256 = arena_polygon_sha256(
          v[3].get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY ? v[3].as_double_array() :
          std::vector<double>{});
        perception_cfg_ = c;
        RCLCPP_INFO(get_logger(), "perception_master 설정: VLM 대상 선택 %s, 반사 필터 %s, detector_guard %s",
        c.select_enabled ? "켬" : "끔", c.arena_enabled ? "켬" : "끔", c.detector_guard ? "켬" : "끔");
      } catch (const std::exception & e) {
        RCLCPP_WARN(get_logger(), "%s 설정 읽기 실패: %s", p_.perception_node.c_str(), e.what());
      }
    });
}

// 하위 Master feedback → 상태 메시지 (MissionStatus.action 은 mission 의 Action 그대로)
void MissionMaster::on_perception_feedback(const std::string & step, const std::string & detail)
{
  set_message(detail.empty() ? step : detail);
}

// ---------------- control_master ----------------
// 회차 시작에 필요한 control_master 준비: 네 action 서버 + 최근 /control/status (2 s). 준비됐으면 ""
std::string MissionMaster::control_not_ready() const
{
  if (!ctx_.drive->ready() || !ctx_.pick->ready() || !ctx_.place->ready() || !ctx_.recover->ready()) {
    return "control_master 액션 서버 없음 (" + ctx_.drive->name() + ", " + ctx_.pick->name() + ", " +
           ctx_.place->name() + ", " + ctx_.recover->name() + ")";
  }
  if (!control_status_) {
    return std::string("control_master 상태 (") + kControlStatusTopic + ") 를 받지 못함";
  }
  if (const auto lost = control_lost()) {
    return *lost;
  }
  return "";
}

// control feedback → MissionStatus.action (하위 Master feedback.step 그대로) · 상태 메시지
void MissionMaster::on_control_feedback(const std::string & step, const std::string & detail, bool show_action)
{
  if (show_action) {
    if (const auto a = action_from_string(step); a && *a != action_) {
      set_action(*a, detail);
      return;
    }
  }
  set_message(detail);
}

}  // namespace recycle_mission

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(recycle_mission::MissionMaster)

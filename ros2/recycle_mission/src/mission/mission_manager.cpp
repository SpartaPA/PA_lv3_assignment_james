// mission_manager: 노드 생성·입력·서비스·회차 기록·Task 전이·tick·팔 공용·perception_master 클라이언트
// (클래스 선언은 mission_manager.hpp).
// 회차 흐름: IDLE →(지시·시작 검사·수거함 위치 준비) RUN: Search → Drive(OBJECT) → Pick → Drive(BIN) → Place
//   → (한도 ? COMPLETE : Search). 실패 → Fail → Retry → (Search | ERROR) (mission_logic next_task).
#include "mission_manager.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <sstream>

#include <tf2/utils.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include "recycle_kinematics/arm_kinematics.hpp"
#include "recycle_mission/grasp_check.hpp"

namespace recycle_mission
{

MissionManager::MissionManager(const rclcpp::NodeOptions & options)
: Node("mission_manager", options), steady_(RCL_STEADY_TIME), retries_(0.15)
{
  try {
    p_ = declare_and_load(*this);
  } catch (const std::exception & e) {
    RCLCPP_FATAL(get_logger(), "파라미터 오류: %s", e.what());
    throw;
  }
  retries_ = RetryBook(p_.retry_match_radius_m);
  take_param_snapshot();
  for (const auto & c : p_.classes) {
    if (c.bin_pose.empty()) {
      RCLCPP_WARN(get_logger(), "%s.bin_pose 가 비어 있음 — 이 클래스는 수거함 위치를 측정해 넣기 전까지 매번 실패한다",
        c.name.c_str());
    }
  }

  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
  tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
  // perception_master: Search 관측·대상 선택 (SearchObject), Pick 재관측·VLM 확인·수거 확인 (ObserveCheck)
  search_client_ = std::make_unique<MasterClient<SearchObject>>(*this, kSearchObjectAction);
  check_client_ = std::make_unique<MasterClient<ObserveCheck>>(*this, kObserveCheckAction);
  perception_param_client_ = std::make_shared<rclcpp::AsyncParametersClient>(this, p_.perception_node);
  vla_ = std::make_unique<VlaApproach>(*this, *tf_buffer_, declare_vla_approach(*this));  // Pick/MOVE_ARM_TO_PREGRASP

  cmd_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>("/cmd_vel", 10);
  hb_pub_ = create_publisher<std_msgs::msg::Empty>("/safety/heartbeat", 10);
  status_pub_ = create_publisher<recycle_interfaces::msg::MissionStatus>("/mission/status", 10);
  // 회차 기록: 시작한 지시 (늦게 뜬 기록기도 받게 transient_local), 기록 파일과 같은 JSON 줄 (bag 재현용)
  instruction_pub_ = create_publisher<std_msgs::msg::String>("/mission/instruction",
      rclcpp::QoS(1).reliable().transient_local());
  run_log_pub_ = create_publisher<std_msgs::msg::String>("/mission/run_log", rclcpp::QoS(50).reliable());

  odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
    "/odom", rclcpp::SensorDataQoS(), [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {on_odom(*m);});
  scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
    "/scan", rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::LaserScan::ConstSharedPtr m) {
      scan_ = m;
      scan_rx_ = steady_.now();
    });
  // Safety Gate 의 heartbeat 요구 여부 (실물 평가 회차 시작 검사)
  gate_status_sub_ = create_subscription<recycle_interfaces::msg::SafetyStatus>(
    "/safety/status", 10, [this](recycle_interfaces::msg::SafetyStatus::ConstSharedPtr m) {
      gate_heartbeat_required_ = m->heartbeat_required;
      gate_status_time_ = now();
    });
  desc_sub_ = create_subscription<std_msgs::msg::String>(
    "/robot_description", rclcpp::QoS(1).transient_local().reliable(),
    [this](std_msgs::msg::String::ConstSharedPtr m) {on_robot_description(m->data);});
  if (p_.drop_recover && !p_.holding_topic.empty()) {
    holding_sub_ = create_subscription<std_msgs::msg::Bool>(
      p_.holding_topic, rclcpp::QoS(1).reliable().transient_local(), [this](std_msgs::msg::Bool::ConstSharedPtr m) {
        holding_ = m->data;
        if (m->data) {
          holding_seen_true_ = true;
        }
      });
  }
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

  arm_client_ = rclcpp_action::create_client<ArmTask>(this, "/arm_task");
  nav_client_ = rclcpp_action::create_client<NavigateToPose>(this, p_.nav2_action);
  reloc_client_ = create_client<std_srvs::srv::Empty>(p_.relocalize_service);

  using std::chrono::duration;
  control_timer_ = create_wall_timer(duration<double>(1.0 / p_.control_rate_hz), [this] {tick();});
  // 1 Hz: 사람이 보는 상태 + 하위 Master goal 의 lease 생존 신호 (R6, master_lease_s > 1 s)
  status_timer_ = create_wall_timer(std::chrono::seconds(1), [this] {publish_status();});
  perception_cfg_timer_ = create_wall_timer(std::chrono::seconds(1), [this] {fetch_perception_config();});
  for (const auto & t : p_.footprint_topics) {
    footprint_pubs_.push_back(create_publisher<geometry_msgs::msg::Polygon>(t, rclcpp::QoS(1).reliable()));
  }
  if (!p_.speed_limit_topic.empty()) {
    speed_limit_pub_ = create_publisher<nav2_msgs::msg::SpeedLimit>(p_.speed_limit_topic, rclcpp::QoS(1).reliable());
  }
  // 든 동안 바꿀 Nav2 MPPI 가속 파라미터: {이름, 운반 값, 빈손 기본값(못 읽을 때)}
  if (p_.carry_angular_accel_rps2 > 0.0 && p_.nav_angular_accel_rps2 > 0.0 && !p_.nav_az_param.empty()) {
    nav_accels_.push_back({p_.nav_az_param, p_.carry_angular_accel_rps2, p_.nav_angular_accel_rps2, std::nullopt, std::nullopt});
  }
  if (p_.carry_linear_accel_mps2 > 0.0 && p_.nav_linear_accel_mps2 > 0.0) {
    if (!p_.nav_ax_param.empty()) {
      nav_accels_.push_back({p_.nav_ax_param, p_.carry_linear_accel_mps2, p_.nav_linear_accel_mps2, std::nullopt, std::nullopt});
    }
    if (!p_.nav_ax_min_param.empty()) {
      nav_accels_.push_back({p_.nav_ax_min_param, -p_.carry_linear_accel_mps2, -p_.nav_linear_accel_mps2,
        std::nullopt, std::nullopt});
    }
  }
  if (!nav_accels_.empty() && !p_.nav_controller_node.empty()) {
    nav_param_client_ = std::make_shared<rclcpp::AsyncParametersClient>(this, p_.nav_controller_node);
  }
  // costmap 구독은 volatile 이라 늦게 뜬 Nav2 도 받도록 주기적으로 다시 보낸다
  footprint_timer_ = create_wall_timer(std::chrono::seconds(2), [this] {publish_footprint();});
  if (p_.publish_heartbeat) {
    hb_timer_ = create_wall_timer(duration<double>(1.0 / p_.heartbeat_rate_hz),
        [this] {hb_pub_->publish(std_msgs::msg::Empty());});
  }
  if (!p_.check_grasp_ik) {
    grasp_checked_ = true;
    RCLCPP_WARN(get_logger(), "check_grasp_ik=false: grasp_cell IK 검사를 건너뜀");
  }
  message_ = grasp_checked_ ? "대기" : "/robot_description 대기 (grasp_cell IK 검사)";
  RCLCPP_INFO(get_logger(), "mission_manager 준비. 선속 ≤ %.2f m/s, 각속 ≤ %.2f rad/s, 제어 %.0f Hz, "
    "수거함 경로 %s, 수거 확인 %s", p_.go.max_linear, p_.go.max_angular, p_.control_rate_hz,
    p_.bin_path_method.c_str(), p_.verify_method.c_str());
}

MissionManager::~MissionManager() { end_run_on_shutdown(); }

// ---------------- 입력 ----------------
void MissionManager::on_odom(const nav_msgs::msg::Odometry & m)
{
  pose_ = Pose2d{m.pose.pose.position.x, m.pose.pose.position.y, tf2::getYaw(m.pose.pose.orientation)};
  odom_rx_ = steady_.now();
}

bool MissionManager::odom_fresh() const
{
  return pose_ && (steady_.now() - odom_rx_).seconds() < p_.odom_timeout_s;
}

std::string MissionManager::odom_lost() const
{
  if (!pose_) {
    return "odom 끊김 (받은 적 없음)";
  }
  char buf[64];
  std::snprintf(buf, sizeof(buf), "odom 끊김 (마지막 수신 %.2f s 전)", (steady_.now() - odom_rx_).seconds());
  return buf;
}

void MissionManager::on_robot_description(const std::string & xml)
{
  vla_->set_robot_description(xml);
  if (!p_.check_grasp_ik) {  // IK 검사는 안 해도 joint1 축 위치(파지점 계산)는 갱신
    try {
      j1x_ = recycle_kinematics::RobotModel::from_urdf_string(xml).fk(p_.base_frame, "link2").translation().x();
    } catch (const std::exception & e) {
      RCLCPP_WARN(get_logger(), "robot_description 에서 joint1 위치를 못 구함 (기본 %.3f): %s", j1x_, e.what());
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
    j1x_ = model.fk(p_.base_frame, "link2").translation().x();  // joint1 회전축 위치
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
      const std::string r = check_class_grasp(arm, keep, c, j1x_, gp);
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
bool MissionManager::request_task(const Job & t, std::string & msg)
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

std::string MissionManager::join(const std::vector<std::string> & v, const std::string & empty)
{
  std::string out;
  for (const auto & x : v) {
    out += (out.empty() ? "" : ",") + x;
  }
  return out.empty() ? empty : out;
}

std::string MissionManager::describe(const Job & t)
{
  return join(t.classes, "전부");
}

// 작업 시작. 성공 여부를 돌려주고 msg 에 사유
bool MissionManager::start_mission(const Job & job, std::string & msg)
{
  const std::string why = [&]() -> std::string {
      if (config_error_) {return message_;}
      if (!grasp_checked_) {return "/robot_description 을 아직 받지 못해 grasp_cell 검사 전";}
      if (!can_start(mission_, config_error_)) {return "이미 실행 중: " + where();}
      if (!odom_fresh()) {return "/odom 없음";}
      if (!arm_client_->action_server_is_ready()) {return "/arm_task 액션 서버 없음";}
      if (!search_client_->ready() || !check_client_->ready()) {
        return "perception_master 액션 서버 없음 (" + search_client_->name() + ", " + check_client_->name() + ")";
      }
      if (!perception_cfg_) {return "perception_master 설정 (vlm_select.*) 을 아직 읽지 못함 (" + p_.perception_node + ")";}
      if (p_.require_scan && !scan_fresh()) {return "/scan 없음 (require_scan=true)";}
      {  // 설정 위반(평가 회차의 반사 필터·detector_guard 끄기)을 실행 준비(VLA 서비스) 보다 먼저 알린다
        const RunMeta m = read_run_meta(*this);
        if (check_run_meta(m).empty()) {
          const std::string e = eval_select_violation(m.run_kind, perception_cfg_->arena_enabled,
              perception_cfg_->detector_guard);
          if (!e.empty()) {return "회차 조건 파라미터 오류: " + e;}
        }
      }
      const VlaRunPlan v = vla_->prepare_run(read_run_meta(*this).run_kind);  // 평가 회차는 VLA 강제
      if (!v.warning.empty()) {RCLCPP_WARN(get_logger(), "VLA 접근: %s", v.warning.c_str());}
      return v.refuse;
    }();
  const RunMeta meta = read_run_meta(*this);
  std::string meta_err = why.empty() ? check_run_meta(meta) : "";
  if (why.empty() && meta_err.empty()) {  // 평가 회차는 반사 필터·detector_guard 를 끌 수 없다
    meta_err = eval_select_violation(meta.run_kind, perception_cfg_->arena_enabled, perception_cfg_->detector_guard);
  }
  const bool sim = get_parameter("use_sim_time").as_bool();
  const bool gate_seen = gate_status_time_.nanoseconds() > 0 && (now() - gate_status_time_).seconds() < 2.0;
  if (why.empty() && meta_err.empty()) {  // 실물 평가 회차는 Gate heartbeat 필수
    meta_err = eval_heartbeat_violation(meta.run_kind, sim, gate_seen, gate_heartbeat_required_, p_.publish_heartbeat);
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
  select_on_ = vlm_select_required(perception_cfg_->select_enabled, meta.run_kind);
  if (select_on_ && !perception_cfg_->select_enabled) {
    RCLCPP_WARN(get_logger(), "run_kind=eval: vlm_select.enabled=false 지만 VLM 대상 선택을 켬");
  }
  clear_pending();
  cycle_ = succeeded_ = failed_ = 0;
  retries_.clear();
  job_ = job;
  only_ = job.classes;
  set_picked(false);
  const std::string what = describe(job);
  msg = "시작 (수거 대상: " + what + "). 회차 " + run_.run_id() + ". 기록: " +
    (log_.is_open() ? log_.path() : std::string("(기록 실패)"));
  RCLCPP_INFO(get_logger(), "%s", msg.c_str());
  // 수거함 위치 준비 (IDLE→RUN 시작 처리 안). 아직 탐지하지 않는다 (다음 단계: 관측 자세 → 수거함 탐지 → 저장).
  // 지금은 클래스별 yaml bin_pose (bin_frame) 를 쓴다
  std::size_t known = 0;
  for (const auto & c : p_.classes) {
    known += c.bin_pose.size() == 3 ? 1 : 0;
  }
  RCLCPP_INFO(get_logger(), "수거함 위치: yaml bin_pose %zu/%zu 클래스 (%s)", known, p_.classes.size(),
    p_.bin_frame.c_str());
  mission_ = Mission::RUN;
  result_ = MissionResult::NONE;
  enter_task(Task::SEARCH, DriveTarget::NONE, "시작 (" + what + ")");
  publish_footprint();  // 빈손 footprint 로 시작
  return true;
}

// 이번 미션의 선택 조건 (대상 지정 수거면 그 종류만)
SelectParams MissionManager::select_params() const
{
  SelectParams s = p_.select;
  if (!only_.empty()) {
    s.classes = only_;
  }
  return s;
}

// 설정 지문: 받은 파라미터 파일의 sha256 과, 그 파일(심볼릭 링크면 원본)이 든 git 저장소의 commit.
// --symlink-install 이면 share/…/mission.yaml 이 소스를 가리켜 git commit 을 얻는다. 못 구하면 "unknown".
void MissionManager::take_param_snapshot()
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
void MissionManager::begin_run(const Job & job, const RunMeta & meta)
{
  Instruction ins{job.text, job.interpretation, job.source, job.classes, job.stations, job.received};
  ParamSnapshot snap = param_snapshot_;
  snap.effective_sha256 = effective_params_sha256(*this);
  snap.arena_polygon_sha256 = perception_cfg_->polygon_sha256;  // perception_master vlm_select.arena.polygon
  run_.begin(meta, ins, now().seconds(), std::time(nullptr), snap);
  remaining_ = 0;
  unconfirmed_ = 0;
  verify_unobserved_ = false;
  fail_stage_.clear();
  log_ = JsonlWriter();
  // 회차 하나의 기록은 한 폴더에: <root>/<run_id>/mission.jsonl (VLM 입력 영상·say_log 도 같은 폴더)
  const std::string path = run_root() + "/" + run_dir_name(run_.run_id()) + "/mission.jsonl";
  if (!log_.open(path)) {
    RCLCPP_ERROR(get_logger(), "기록 파일을 열 수 없음: %s", log_.error().c_str());
  }
  log_line(run_.start_json());
  std_msgs::msg::String m;
  m.data = run_.instruction_json();
  instruction_pub_->publish(m);
  RCLCPP_INFO(get_logger(), "회차 %s 시작 (%s, %s, %s, %s, 입력 %s) 지시: \"%s\"", run_.run_id().c_str(),
    meta.run_kind.c_str(), meta.test_type.c_str(), meta.env.c_str(), meta.mission_version.c_str(),
    meta.input_source.c_str(), job.text.c_str());
}

// 기록 뿌리 폴더: log_dir, 비면 $LV3_RUN_DIR, 그것도 없으면 ~/lv3_runs (vlm_verifier·say.py 와 같은 규칙)
std::string MissionManager::run_root() const
{
  if (!p_.log_dir.empty()) {
    return expand_user(p_.log_dir);
  }
  const char * env = std::getenv("LV3_RUN_DIR");
  return expand_user(env && *env ? env : "~/lv3_runs");
}

// 기록 파일에 한 줄 + 같은 줄을 /mission/run_log 로 (bag 에 남아 다른 팀원이 재계산할 수 있게)
void MissionManager::log_line(const std::string & line, JsonlWriter * to)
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

void MissionManager::end_run_on_shutdown()
{
  try {
    if (!run_.active()) {
      return;
    }
    // 컴포넌트 (launch masters:=container) 는 컨테이너가 끝날 때 소멸자에서 온다 — 그때는 ROS 로그·발행이 이미 내려가
    // RCLCPP 로그가 예외를 던져 회차 끝 줄을 못 남겼다. 파일 기록만 하고 알림은 stderr 로
    ros_down_ = !rclcpp::ok(get_node_base_interface()->get_context());
    const std::string at = where();
    if (cycle_open_) {
      finish_cycle(false, "node_shutdown");
    }
    const std::string j = run_.close_on_shutdown(at, now().seconds(), std::time(nullptr), cycle_, succeeded_,
        failed_);
    log_line(j);
    std::fprintf(stderr, "[mission_manager] 노드 종료 — 회차 %s 를 aborted (node_shutdown) 로 닫음 (%s 에서)\n",
      run_.run_id().c_str(), at.c_str());
  } catch (...) {
    // 종료 중에는 아무것도 던지지 않는다
  }
}

// /mission/intervention: 사람 개입을 지금 회차에 남긴다 (로봇은 건드리지 않음). 회차가 없으면 기록만 하고 거부.
void MissionManager::on_intervention(const recycle_interfaces::srv::Intervention::Request & q,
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
    log_line(orphan_intervention_json(iv, run_.run_id()), &orphan_log_);
    r.run_id = "none";
    r.success = false;
    r.message = "진행 중인 회차 없음" + (run_.run_id().empty() ? std::string() : " (마지막 " + run_.run_id() +
      " 은 이미 끝남, 기록만 남김)") + ". 수동 복구 뒤에는 새 지시로 새 회차를 시작하세요";
    RCLCPP_WARN(get_logger(), "개입 %s: %s — %s", q.kind.c_str(), q.reason.c_str(), r.message.c_str());
    return;
  }
  log_line(run_.intervention_json(iv));
  r.success = true;
  r.message = "회차 " + run_.run_id() + " 에 개입 기록 (" + std::to_string(run_.interventions().size()) +
    "건) — 이 회차는 자율 성공에서 제외";
  RCLCPP_WARN(get_logger(), "사람 개입 [%s] %s: %s (%s) — 자율 성공에서 제외", run_.run_id().c_str(),
    q.kind.c_str(), q.reason.c_str(), iv.state.c_str());
  publish_status();
}

// 이전 미션 단계가 남긴 완료 표시 (정지 직후 다시 시작하면 새 미션의 첫 tick 이 이것을 소비한다)
void MissionManager::clear_pending()
{
  pending_fail_.clear();
  nav_result_.reset();
}

// 정지·E-stop·VLM 보류: 바퀴 0, 진행 중 액션 취소.
// how = 회차 결과 판정용. HELD (VLM 보류) → COMPLETE(hold), 그 밖 (사람 정지·자율 확인 실패) → IDLE
void MissionManager::abort_mission(const std::string & why, RunEnd how)
{
  cancel_perception();
  motion_.clear();
  request_stop();
  cancel_arm();
  cancel_nav();
  if (!queue_.empty()) {
    RCLCPP_WARN(get_logger(), "대기 작업 %zu 개도 취소", queue_.size());
    queue_.clear();
  }
  pending_next_ = false;
  clear_pending();
  if (picked_) {  // 든 채 멈춰도 Nav2 각가속은 빈손 값으로 (수동 주행용). picked_ 는 그대로 (다음 시작 때 초기화)
    picked_ = false;
    apply_nav_accel();
    picked_ = true;
  }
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
  close_stage(how == RunEnd::HELD ? "hold" : how == RunEnd::FAILED ? "fail" : "cancel", why);
  if (cycle_open_) {
    finish_cycle(false, why);
  }
  write_mission_end(why, how, at);
  mission_ = next;
  result_ = how == RunEnd::HELD ? MissionResult::HOLD : MissionResult::NONE;
  message_ = "중단: " + why;
  publish_status();
}

// ---------------- 출력 ----------------
void MissionManager::send_cmd(double v, double w)
{
  geometry_msgs::msg::TwistStamped m;
  m.header.stamp = now();
  m.header.frame_id = p_.base_frame;
  m.twist.linear.x = v;
  m.twist.angular.z = w;
  cmd_pub_->publish(m);
  last_w_ = w;
  last_v_ = v;
  if (v != 0.0 || w != 0.0) {
    stop_left_ = 0;
  }
}

void MissionManager::publish_status()
{
  recycle_interfaces::msg::MissionStatus s;
  s.header.stamp = now();
  s.state = to_string(mission_);  // COMPLETE 의 이유는 run_outcome (VLM 보류 = hold: 이동·팔 없음, 새 지시 받음)
  const bool run = mission_ == Mission::RUN;
  s.task = run ? to_string(task_) : "";
  s.action = run ? to_string(action_) : "";
  s.drive_target = run ? to_string(drive_target_) : "";
  s.target_class = target_valid_ ? target_.cls : "";
  s.cycle = cycle_;
  s.succeeded = succeeded_;
  s.failed = failed_;
  s.message = message_;
  s.run_id = run_.run_id();
  s.run_active = run_.active();
  s.run_outcome = run_.outcome_str();
  s.interventions = static_cast<uint32_t>(run_.interventions().size());
  status_pub_->publish(s);
}

// ---------------- 전이 ----------------
// 지금 위치 "Task/ACTION" (회차 기록 fail_stage·개입 state). RUN 이 아니면 상위 상태 이름
std::string MissionManager::where() const
{
  return mission_ == Mission::RUN ? stage_name(task_, action_) : std::string(to_string(mission_));
}

// 같은 Task 안에서 다음 Action 으로. 바뀔 때만 기록·상태 발행
void MissionManager::set_action(Action a, const std::string & why)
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

// 다음 Task 로 (Mission 은 RUN). target 은 Drive 에서만 쓴다
void MissionManager::enter_task(Task next, DriveTarget target, const std::string & why)
{
  const std::string prev = where();
  task_ = next;
  drive_target_ = next == Task::DRIVE ? target : DriveTarget::NONE;
  action_ = Action::NONE;
  action_since_ = now();
  pending_fail_.clear();
  message_ = why;
  RCLCPP_INFO(get_logger(), "%s → %s%s%s%s (%s)", prev.c_str(), to_string(next),
    drive_target_ == DriveTarget::NONE ? "" : "(", to_string(drive_target_),
    drive_target_ == DriveTarget::NONE ? "" : ")", why.c_str());
  stage_ = StageRecord{to_string(next), now().seconds(), 0.0, "", ""};
  stage_open_ = true;
  switch (next) {
    case Task::SEARCH: enter_search(); break;
    case Task::DRIVE: enter_drive(); break;
    case Task::PICK: enter_pick(); break;
    case Task::PLACE: enter_place(); break;
    case Task::FAIL:  // 원인 판단 뒤 같은 호출 안에서 Retry 로 (finish 를 다시 부른다 → 안쪽 enter_task 가 발행)
      enter_fail();
      return;
    case Task::RETRY: enter_retry(); break;
  }
  publish_status();
}

// 단계 기록 (사이클 기록 stages). 이름은 Task, 실패면 실패한 곳 "Task/ACTION"
void MissionManager::close_stage(const std::string & result, const std::string & reason)
{
  if (!stage_open_) {
    return;
  }
  stage_.end = now().seconds();
  stage_.result = result;
  stage_.reason = reason;
  if (result == "fail") {
    stage_.name = where();
  }
  record_.stages.push_back(stage_);
  stage_open_ = false;
}

// 지금 Task 끝. 다음을 정하고 (next_task) 사이클 기록·회차 끝 처리. 재시도 기록은 Fail/CLASSIFY_FAILURE
void MissionManager::finish(bool ok, const std::string & reason, bool target_found)
{
  if (mission_ != Mission::RUN) {
    return;
  }
  motion_.clear();
  request_stop();
  cancel_perception();  // 이 Task 의 관측 goal 이 남아 있으면 (odom 끊김 등으로 먼저 끝남) 취소
  const Task cur = task_;
  const std::string at = where();
  close_stage(ok ? "ok" : "fail", reason);
  const bool vlm_rejected = vlm_rejected_;
  vlm_rejected_ = false;
  const bool unobserved = verify_unobserved_;
  verify_unobserved_ = false;
  if (!ok && cur == Task::PLACE && unobserved) {
    ++unconfirmed_;  // 관측을 못 해 완료를 판단할 수 없음 (미확인). 사이클 실패로도 센다
  }
  if (!ok) {
    RCLCPP_WARN(get_logger(), "%s 실패: %s", at.c_str(), reason.c_str());
    if (cur != Task::FAIL && cur != Task::RETRY) {
      fail_stage_ = at;
      fail_reason_ = at + ": " + reason;
      fail_vlm_rejected_ = vlm_rejected;
    }
  }
  if (cur == Task::PLACE && ok) {
    finish_cycle(true, "");
  }
  if (cur == Task::RETRY) {
    if (cycle_open_) {
      finish_cycle(false, fail_reason_ + (ok ? "" : " / Retry: " + reason));
    }
    if (!ok) {
      write_mission_end("Retry 실패: " + reason, RunEnd::RECOVER_FAILED, fail_stage_);
    }
  }
  TaskEnd e;
  e.task = cur;
  e.ok = ok;
  e.target_found = target_found;
  e.cycle_limit = p_.max_cycles > 0 && cycle_ >= static_cast<unsigned>(p_.max_cycles);
  e.drive_target = drive_target_;
  e.collected = succeeded_ > 0;
  const TaskNext n = next_task(e);
  const std::string why = ok ? std::string(to_string(cur)) + " 완료" : reason;
  switch (n.mission) {
    case Mission::RUN: enter_task(n.task, n.drive_target, why); break;
    case Mission::COMPLETE: complete_mission(n.result, why); break;
    case Mission::ERROR: error_mission(why); break;
    case Mission::IDLE: break;  // next_task 는 IDLE 을 돌려주지 않는다
  }
}

// 회차 끝 (목표 없음·사이클 한도). VLM 보류 (hold) 는 abort_mission(HELD) 로 온다
void MissionManager::complete_mission(MissionResult r, const std::string & why)
{
  const std::string prev = where();
  request_stop();
  mission_ = Mission::COMPLETE;
  result_ = r;
  message_ = why;
  RCLCPP_INFO(get_logger(), "%s → COMPLETE (%s) (%s)", prev.c_str(), to_string(r), why.c_str());
  if (r == MissionResult::CYCLE_LIMIT) {
    write_mission_end("사이클 한도 (max_cycles=" + std::to_string(p_.max_cycles) + ")", RunEnd::CYCLE_LIMIT,
      fail_stage_);
  } else {
    write_mission_end("목표 없음", RunEnd::DONE, fail_stage_);
  }
  pending_next_ = !queue_.empty();  // 다음 tick 에서 대기 작업 시작
  queue_retries_ = 0;
  queue_retry_at_ = steady_.now();
  publish_status();
}

// 복구 불가 (Retry 실패 = 팔을 안전 자세로 못 둠). 사람 확인 뒤 새 지시로 다시 시작할 수 있다 (설정 오류와 다름)
void MissionManager::error_mission(const std::string & why)
{
  const std::string prev = where();
  request_stop();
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

void MissionManager::begin_cycle(const recycle_interfaces::msg::ObjectTarget & t)
{
  ++cycle_;
  const auto & p = t.pose.pose.position;
  target_ = Target{t.class_name, Vec2{p.x, p.y}, p.z};
  target_valid_ = true;
  cycle_open_ = true;
  // Search 단계 기록은 record_ 에 이미 쌓여 있다 (enter_search 에서 초기화)
  record_.cycle = cycle_;
  record_.cls = t.class_name;
  record_.frame = p_.odom_frame;
  record_.attempt = retries_.failures(t.class_name, target_.p) + 1;
}

void MissionManager::finish_cycle(bool success, const std::string & reason)
{
  record_.end = now().seconds();
  record_.success = success;
  record_.reason = reason;
  record_.x = target_.p.x;
  record_.y = target_.p.y;
  record_.z = target_.z;
  record_.run_id = run_.run_id();
  log_line(to_json(record_));
  success ? ++succeeded_ : ++failed_;
  cycle_open_ = false;
  if (ros_down_) {
    return;
  }
  RCLCPP_INFO(get_logger(), "사이클 %u %s (%s) %.1f s %s", cycle_, success ? "성공" : "실패", record_.cls.c_str(),
    record_.end - record_.start, reason.c_str());
}

// 미션(회차) 끝. stage = 실패·중단한 단계 (성공이면 무시). 회차가 이미 닫혔으면 (COMPLETE 뒤 정지 등) 다시 닫지 않는다.
void MissionManager::write_mission_end(const std::string & why, RunEnd how, const std::string & stage)
{
  if (!run_.active()) {
    return;
  }
  std::ostringstream o;
  o << "{\"type\":\"mission_end\",\"run_id\":\"" << json_escape(run_.run_id()) << "\",\"t\":" << std::fixed
    << now().seconds() << ",\"cycles\":" << cycle_ << ",\"succeeded\":" << succeeded_ << ",\"failed\":" << failed_
    << ",\"reason\":\"" << json_escape(why) << "\"}";
  log_line(o.str());
  RunTally tally;
  tally.succeeded = succeeded_;
  tally.failed = failed_;
  tally.unconfirmed = unconfirmed_;
  tally.remaining = remaining_;
  tally.allowed_retries = static_cast<unsigned>(p_.success_allowed_retries);
  const Outcome out = decide_outcome(how, tally);
  run_.end(out, stage, why, now().seconds(), std::time(nullptr), cycle_, succeeded_, failed_);
  log_line(run_.end_json());
  RCLCPP_INFO(get_logger(), "회차 %s 끝: %s%s (사이클 %u, 성공 %u, 실패 %u, 포기 %u, 개입 %zu) %s", run_.run_id().c_str(),
    to_string(out), run_.autonomous() ? "" : " (개입 있음 → 자율 성공 아님)", cycle_, succeeded_, failed_, remaining_,
    run_.interventions().size(), why.c_str());
}

// Nav2 footprint·속도 제한을 보내는 동안: 회차 진행 중과 그 결과(보류 제외)를 보이는 동안.
// 지시 대기·보류·오류 중에는 launch 기본값 (넓은 쪽) 을 건드리지 않는다
bool MissionManager::footprint_active() const
{
  return mission_ == Mission::RUN || (mission_ == Mission::COMPLETE && result_ != MissionResult::HOLD);
}

// ---------------- 주기 ----------------
void MissionManager::tick()
{
  if (pending_next_ && mission_ == Mission::COMPLETE && steady_.now() >= queue_retry_at_) {
    tick_queue();
  }
  if (!pending_fail_.empty()) {
    const std::string why = pending_fail_;
    pending_fail_.clear();
    finish(false, why);
  }
  if (mission_ == Mission::RUN) {
    switch (task_) {
      case Task::SEARCH: tick_search(); break;
      case Task::DRIVE: tick_drive(); break;
      case Task::PICK: tick_pick(); break;
      case Task::PLACE: tick_place(); break;
      case Task::RETRY: tick_retry(); break;
      case Task::FAIL:  // 들어갈 때 끝남 (원인 판단 → Retry)
        break;
    }
  }
  if (stop_left_ > 0) {
    send_cmd(0.0, 0.0);
    --stop_left_;
  }
}

// 대기 작업 시작. 시작 거부 사유(/odom·/scan·/arm_task 없음 등)는 대부분 잠깐이라 1 s 마다 다시 시도하고,
// queue_retry_max 번 넘게 안 되면 대기 작업을 모두 버리고 사유를 상태 메시지로 알린다 (조용히 버리지 않음).
void MissionManager::tick_queue()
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
void MissionManager::fetch_perception_config()
{
  if (perception_cfg_ || perception_cfg_pending_ || !perception_param_client_->service_is_ready()) {
    return;
  }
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

void MissionManager::cancel_perception()
{
  search_client_->cancel();
  check_client_->cancel();
}

recycle_interfaces::msg::ObjectTarget MissionManager::object_target() const
{
  recycle_interfaces::msg::ObjectTarget t;
  t.class_name = target_.cls;
  t.pose.header.frame_id = p_.odom_frame;
  t.pose.header.stamp = now();
  t.pose.pose.position.x = target_.p.x;
  t.pose.pose.position.y = target_.p.y;
  t.pose.pose.position.z = target_.z;
  t.pose.pose.orientation.w = 1.0;
  return t;
}

// 하위 Master feedback → 상태 메시지 (MissionStatus.action 은 mission 의 Action 그대로)
void MissionManager::on_perception_feedback(const std::string & step, const std::string & detail)
{
  const std::string m = detail.empty() ? step : detail;
  if (m != message_) {
    message_ = m;
    publish_status();
  }
}

// ---------------- 팔 (Pick·Place·Retry 공용) ----------------
void MissionManager::send_arm(const ArmTask::Goal & goal)
{
  arm_result_.reset();
  const unsigned seq = ++arm_seq_;
  arm_sent_ = now();
  if (!arm_client_->action_server_is_ready()) {
    arm_result_ = std::make_pair(false, std::string("/arm_task 서버 없음"));
    return;
  }
  rclcpp_action::Client<ArmTask>::SendGoalOptions o;
  o.goal_response_callback = [this, seq](rclcpp_action::ClientGoalHandle<ArmTask>::SharedPtr gh) {
      if (seq != arm_seq_) {
        if (gh) {
          arm_client_->async_cancel_goal(gh);  // 이미 취소된 요청이 늦게 수락됨
        }
        return;
      }
      if (!gh) {
        arm_result_ = std::make_pair(false, std::string("arm_task goal 거부"));
      }
      arm_gh_ = gh;
    };
  o.feedback_callback = [this, seq](rclcpp_action::ClientGoalHandle<ArmTask>::SharedPtr,
      const std::shared_ptr<const ArmTask::Feedback> fb) {
      if (seq == arm_seq_) {
        message_ = "팔: " + fb->stage;
        on_arm_stage(fb->stage);  // Pick·Place: 진행에 맞춰 Action 표시
      }
    };
  o.result_callback = [this, seq](const rclcpp_action::ClientGoalHandle<ArmTask>::WrappedResult & r) {
      if (seq != arm_seq_) {
        return;
      }
      arm_gh_.reset();
      if (r.code != rclcpp_action::ResultCode::SUCCEEDED || !r.result) {
        // arm_task_server 는 실패 사유를 abort 결과 message 에 담는다 (예: 빈손, IK 해 없음, Gate 거부)
        std::string why = r.result && !r.result->message.empty() ? r.result->message :
          std::string("결과 없음");
        arm_result_ = std::make_pair(false, std::string("arm_task ") +
          (r.code == rclcpp_action::ResultCode::CANCELED ? "취소" : "실패") + ": " + why);
        return;
      }
      char buf[64];
      std::snprintf(buf, sizeof(buf), " (gripper %.4f)", r.result->gripper_position);
      arm_result_ = std::make_pair(static_cast<bool>(r.result->success), r.result->message + buf);
    };
  arm_client_->async_send_goal(goal, o);
}

void MissionManager::cancel_arm()
{
  vla_->cancel("미션 정지·복구");
  vla_phase_ = VlaPhase::OFF;
  ++arm_seq_;
  arm_result_.reset();
  if (arm_gh_) {
    arm_client_->async_cancel_goal(arm_gh_);
    arm_gh_.reset();
  }
}

// 팔 결과 기다리기. 끝났으면 true 와 ok·msg. arm_task_timeout_s 를 넘으면 취소하고 실패 ("<what> 시간 초과")
bool MissionManager::poll_arm(const char * what, bool & ok, std::string & msg)
{
  if (arm_result_) {
    ok = arm_result_->first;
    msg = arm_result_->second;
    arm_result_.reset();
    return true;
  }
  if ((now() - arm_sent_).seconds() > p_.arm_task_timeout_s) {
    cancel_arm();
    ok = false;
    msg = std::string(what) + " 시간 초과";
    return true;
  }
  return false;
}

}  // namespace recycle_mission

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(recycle_mission::MissionManager)

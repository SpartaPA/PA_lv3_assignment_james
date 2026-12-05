// VLA 어댑터: upstream ros_policy.py (--execute 없이) 의 원출력을 검사해 Safety Gate 로만 보낸다.
// 기준: docs/mission_spec_v1.md §8 (VLA 담당 = 접근: 관측 자세 → pre-grasp)
//
// 입력:  /learning/predicted_action (sensor_msgs/JointState, header = 영상 stamp, 7 값 = actions.py NAMES)
// 창:    /vla/enable (recycle_interfaces/srv/VlaEnable) 로 열고 닫는다. 창 밖 원출력은 기록만 (window_closed)
// 판정:  recycle_vla::decide — 성분별(바퀴·팔·그리퍼). 팔은 [목표 검사] 한계·바닥·overshoot,
//        [걸음 검사] Gate 와 같은 TrajectoryChecker·같은 파라미터 (launch 가 safety_gate.yaml 에서 넘김)
// 출력:  Gate 액션 입력 /safety/arm/follow_joint_trajectory, /safety/gripper/follow_joint_trajectory
//        점 1개 · time_from_start = step_time(≥ Gate 첫 점 하한 0.5 s) · 최대 2 Hz · 직전 걸음이 끝난 뒤에만
//        → Gate 스트림 모드 없이 실물에서도 같은 경로로 동작. 액션이라 Gate 수락/거부·완료를 직접 안다.
//        trajectory.header.stamp = 영상 stamp (Gate 기록 source_stamp 로 맞춰 보기용)
// 완료:  end_effector_link 가 pre-grasp 목표 오차 ≤ pos_tolerance_m (FK) → "reached".
//        모델 목표가 현재 자세에 머무는 것(converged)은 완료가 아니다 — 기록만 하고 계속
// 기록:  /vla/decision (std_msgs/String, JSON 한 줄) + <log_dir>/<run_id>.jsonl, 창 결과 /vla/result
// 정지:  연속 거부 N 회, 시간 초과, /safety/estop, Gate stop 이벤트, 시계 어긋남, /vla/enable(enable=false)
#include <algorithm>
#include <cctype>
#include <chrono>
#include <ctime>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <sstream>
#include <cstdlib>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

#include "control_msgs/action/follow_joint_trajectory.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "recycle_interfaces/msg/mission_status.hpp"
#include "recycle_interfaces/msg/safety_event.hpp"
#include "recycle_interfaces/msg/safety_status.hpp"
#include "recycle_interfaces/msg/vla_result.hpp"
#include "recycle_interfaces/srv/vla_enable.hpp"
#include "recycle_vla/decision.hpp"
#include "recycle_vla/json.hpp"
#include "sensor_msgs/msg/compressed_image.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"

namespace recycle_vla
{

using FollowJT = control_msgs::action::FollowJointTrajectory;
using GoalHandle = rclcpp_action::ClientGoalHandle<FollowJT>;
using SteadyClock = std::chrono::steady_clock;
using recycle_interfaces::srv::VlaEnable;

namespace
{
double seconds(const builtin_interfaces::msg::Time & t) { return t.sec + t.nanosec * 1e-9; }
double since(SteadyClock::time_point t) { return std::chrono::duration<double>(SteadyClock::now() - t).count(); }

std::string fmt(double v, int precision = 3)
{
  std::ostringstream ss;
  ss.precision(precision);
  ss << std::fixed << v;
  return ss.str();
}

// Gate 이벤트는 source_stamp (Gate 가 받은 JointTrajectory header.stamp 그대로) 로 어댑터 걸음과 맞춘다.
// 이 필드가 없는 예전 SafetyEvent 로는 빌드되지 않아야 한다 (매칭 없이 조용히 돌지 않게)
static_assert(std::is_same_v<decltype(recycle_interfaces::msg::SafetyEvent::source_stamp),
  builtin_interfaces::msg::Time>, "SafetyEvent.source_stamp 필요 (Gate 이벤트 매칭)");

// 회차 폴더 이름 (recycle_mission run_dir_name 과 같은 규칙): 비면 no_run, '/'·'..' 로 밖에 쓰지 않게 거른다
std::string run_dir_name(const std::string & run_id)
{
  std::string out;
  for (const char c : run_id) {
    const bool ok = (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '-' ||
      c == '_' || c == '.';
    out += ok ? c : '_';
  }
  while (!out.empty() && out.front() == '.') {
    out.erase(out.begin());
  }
  return out.empty() ? "no_run" : out;
}

// compressed_image_transport 의 format ("rgb8; jpeg compressed bgr8" 등) → 저장 확장자. 깊이·모르는 형식은 ""
std::string compressed_extension(std::string format)
{
  std::transform(format.begin(), format.end(), format.begin(), [](unsigned char c) {return std::tolower(c);});
  if (format.find("compresseddepth") != std::string::npos) {
    return "";
  }
  if (format.find("png") != std::string::npos) {
    return ".png";
  }
  return format.find("jpeg") != std::string::npos || format.find("jpg") != std::string::npos ? ".jpg" : "";
}

// ~ 로 시작하면 $HOME 으로
std::string expand_user(const std::string & p)
{
  if (!p.empty() && p[0] == '~') {
    const char * home = std::getenv("HOME");
    return std::string(home ? home : "") + p.substr(1);
  }
  return p;
}

std::string timestamp_name()
{
  const std::time_t t = std::time(nullptr);
  std::tm tm{};
  localtime_r(&t, &tm);
  std::ostringstream ss;
  ss << std::put_time(&tm, "%Y%m%d_%H%M%S");
  return ss.str();
}

double median(std::vector<double> v)
{
  std::sort(v.begin(), v.end());
  const size_t n = v.size();
  return n % 2 ? v[n / 2] : 0.5 * (v[n / 2 - 1] + v[n / 2]);
}

JsonObject component_json(const Component & c)
{
  return JsonObject().str("verdict", c.verdict).str("reason", c.reason).str("check", c.check);
}
}  // namespace

// 한 채널(팔·그리퍼)의 Gate 액션 상태
struct GateChannel
{
  std::string name;
  rclcpp_action::Client<FollowJT>::SharedPtr client;
  bool in_flight = false;
  bool cancel_on_response = false;
  GoalHandle::SharedPtr handle;
  long long seq = -1;                 // 보낸 걸음의 seq (0 = 창 열 때 그리퍼 열기)
  SteadyClock::time_point sent_at{};
};

class VlaAdapter : public rclcpp::Node
{
public:
  VlaAdapter()
  : Node("vla_adapter")
  {
    // ---- Gate 와 같은 검사 파라미터 (launch 가 safety_gate.yaml 의 같은 키를 그대로 넘긴다)
    keepout_links_ = declare_parameter("keepout.links", std::vector<std::string>{"base_link"});
    keepout_margin_ = declare_parameter("keepout.margin", 0.02);
    arm_joints_ = declare_parameter("arm.joints", kArmJoints);
    arm_limits_.limit_margin = declare_parameter("arm.limit_margin", 0.05);
    arm_limits_.max_velocity = declare_parameter("arm.max_velocity", 0.6);
    arm_limits_.min_first_point_time = declare_parameter("arm.min_first_point_time", 0.5);
    arm_limits_.max_duration = declare_parameter("arm.max_duration", 60.0);
    arm_limits_.check_collision = declare_parameter("arm.check_collision", true);
    arm_limits_.floor_clearance = declare_parameter("arm.floor_clearance", 0.01);
    arm_limits_.tip_floor_clearance = declare_parameter("arm.tip_floor_clearance", 0.0);
    arm_limits_.sample_step = declare_parameter("arm.sample_step", 0.02);
    gripper_joints_ = declare_parameter("gripper.joints", std::vector<std::string>{kGripperJoint});
    gripper_limits_.limit_margin = declare_parameter("gripper.limit_margin", 0.0);
    gripper_limits_.max_velocity = declare_parameter("gripper.max_velocity", 0.03);
    gripper_limits_.min_first_point_time = declare_parameter("gripper.min_first_point_time", 0.3);
    gripper_limits_.max_duration = declare_parameter("gripper.max_duration", 10.0);
    gripper_limits_.check_collision = false;
    cfg_.joint_state_timeout = declare_parameter("joint_state_timeout", 0.5);
    cfg_.floor_clearance = arm_limits_.floor_clearance;
    cfg_.tip_floor_clearance = arm_limits_.tip_floor_clearance;

    // ---- 어댑터 자체 파라미터 (config/vla_adapter.yaml)
    cfg_.max_stamp_age = declare_parameter("max_stamp_age", 0.5);
    cfg_.future_tolerance = declare_parameter("future_tolerance", 0.1);
    cfg_.step_time = declare_parameter("step_time", 0.5);
    cfg_.arm_max_step = declare_parameter("arm_max_step", 0.07);
    cfg_.gripper_max_step = declare_parameter("gripper_max_step", 0.006);
    cfg_.hold_tolerance_arm = declare_parameter("hold_tolerance_arm", 0.01);
    cfg_.hold_tolerance_gripper = declare_parameter("hold_tolerance_gripper", 0.001);
    cfg_.base_zero_tolerance = declare_parameter("base_zero_tolerance", 0.001);
    cfg_.gripper_close_threshold = declare_parameter("gripper_close_threshold", 0.005);
    gripper_open_position_ = declare_parameter("gripper_open_position", 0.015);
    gripper_open_tolerance_ = declare_parameter("gripper_open_tolerance", 0.002);
    min_period_ = declare_parameter("min_period", 0.5);
    step_timeout_ = declare_parameter("step_timeout", 3.0);
    max_consecutive_rejects_ = declare_parameter("max_consecutive_rejects", 10);
    converged_hold_count_ = declare_parameter("converged_hold_count", 3);
    default_timeout_ = declare_parameter("default_timeout_s", 20.0);
    default_pos_tolerance_ = declare_parameter("default_pos_tolerance_m", 0.015);
    max_window_ = declare_parameter("max_window_s", 120.0);
    skew_frames_ = declare_parameter("clock_skew_frames", 3);
    max_clock_skew_ = declare_parameter("max_clock_skew", 0.1);
    policy_instruction_ = declare_parameter("policy_instruction", std::string("pick_and_place"));
    require_instruction_match_ = declare_parameter("require_instruction_match", true);
    model_id_ = declare_parameter("model_id", std::string("SmolVLM2-500M-Video-Instruct@4cde9d2"));
    checkpoint_ = declare_parameter("checkpoint", std::string("learning/checkpoints/waffle-hf-vla.pt"));
    // 기록 뿌리 폴더 (mission 과 같은 규칙): "" 이면 $LV3_RUN_DIR, 그것도 없으면 ~/lv3_runs.
    // 창 기록은 <뿌리>/<mission run_id>/vla.jsonl (회차가 진행 중이 아니면 <뿌리>/no_run/vla.jsonl)
    log_dir_ = declare_parameter("log_dir", std::string(""));
    if (log_dir_.empty()) {
      const char * env = std::getenv("LV3_RUN_DIR");
      log_dir_ = env && *env ? env : "~/lv3_runs";
    }
    log_dir_ = expand_user(log_dir_);
    log_window_closed_ = declare_parameter("log_window_closed", true);
    save_images_ = declare_parameter("save_images", true);
    guarded_topics_ = declare_parameter("guarded_topics", std::vector<std::string>{
      "/cmd_vel", "/arm_controller/joint_trajectory", "/gripper_controller/joint_trajectory"});
    safe_publishers_ = declare_parameter("safe_publishers", std::vector<std::string>{
      "control_master", "collision_monitor"});  // /cmd_vel 은 control_master 만 낸다 (R1·R8)
    real_robot_roles_ = declare_parameter("real_robot_roles", std::vector<std::string>{"approach"});
    for (const auto & role : declare_parameter("roles", std::vector<std::string>{"approach", "grasp"})) {
      // 기본값: approach = joint1~4, grasp = joint1~4 + 그리퍼 (yaml 이 덮어씀), 그 밖의 역할은 yaml 에 꼭 적어야 함
      std::vector<std::string> fallback;
      if (role == "approach" || role == "grasp") {
        fallback = kArmJoints;
      }
      if (role == "grasp") {
        fallback.push_back(kGripperJoint);
      }
      roles_[role] = declare_parameter("roles_joints." + role, fallback);
    }
    if (cfg_.step_time < arm_limits_.min_first_point_time || cfg_.step_time < gripper_limits_.min_first_point_time) {
      RCLCPP_WARN(get_logger(), "step_time %.2f s 가 Gate 첫 점 하한보다 작음 → 모든 걸음이 거부됨", cfg_.step_time);
    }
    if (min_period_ < 0.5) {
      RCLCPP_WARN(get_logger(), "min_period %.2f s < 0.5 s (2 Hz 초과) → 0.5 s 로 올림", min_period_);
      min_period_ = 0.5;
    }

    // 출력은 반드시 Safety Gate 입력이어야 한다 (컨트롤러 직접 연결 금지) → 아니면 시작하지 않음
    const std::string arm_action = declare_parameter("arm_action", std::string("/safety/arm/follow_joint_trajectory"));
    const std::string gripper_action = declare_parameter(
      "gripper_action", std::string("/safety/gripper/follow_joint_trajectory"));
    for (const auto & name : {arm_action, gripper_action}) {
      if (name.rfind("/safety/", 0) != 0) {
        throw std::runtime_error("출력 액션 '" + name + "' 이 /safety/ 로 시작하지 않음 — Safety Gate 를 거치지 않는 "
                "출력은 허용하지 않음");
      }
    }
    arm_.name = "arm";
    gripper_.name = "gripper";
    arm_.client = rclcpp_action::create_client<FollowJT>(this, arm_action);
    gripper_.client = rclcpp_action::create_client<FollowJT>(this, gripper_action);

    decision_pub_ = create_publisher<std_msgs::msg::String>("/vla/decision", 50);
    result_pub_ = create_publisher<recycle_interfaces::msg::VlaResult>("/vla/result", rclcpp::QoS(10).reliable());
    robot_description_ = create_subscription<std_msgs::msg::String>(
      "/robot_description", rclcpp::QoS(1).transient_local().reliable(),
      [this](std_msgs::msg::String::ConstSharedPtr msg) {load_model(msg->data);});
    joint_states_ = create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::JointState::ConstSharedPtr msg) {
        for (size_t i = 0; i < msg->name.size() && i < msg->position.size(); ++i) {
          joints_now_[msg->name[i]] = msg->position[i];
        }
        joint_state_time_ = SteadyClock::now();
      });
    action_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      declare_parameter("action_topic", std::string("/learning/predicted_action")), 10,
      [this](sensor_msgs::msg::JointState::ConstSharedPtr msg) {on_action(*msg);});
    const std::string image_topic = declare_parameter("image_topic", std::string("/camera/color/image_raw"));
    // 실물은 Pi → 노트북 Wi-Fi 라 raw(640x480x15 fps ≈ 14 MB/s)를 못 받는다 → <image_topic>/compressed 를 받아 JPEG 그대로 저장
    // (launch 의 compressed:=auto 가 실물이면 true). Isaac 은 /compressed 가 없어 raw (PPM 으로 저장)
    const bool compressed = declare_parameter("use_compressed", false);
    if (save_images_ && !image_topic.empty() && compressed) {
      cimage_sub_ = create_subscription<sensor_msgs::msg::CompressedImage>(
        image_topic + "/compressed", rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::CompressedImage::ConstSharedPtr msg) {
          cimages_.push_back(msg);
          while (cimages_.size() > 15) {
            cimages_.pop_front();
          }
        });
    } else if (save_images_ && !image_topic.empty()) {
      image_sub_ = create_subscription<sensor_msgs::msg::Image>(
        image_topic, rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::Image::ConstSharedPtr msg) {
          images_.push_back(msg);
          while (images_.size() > 15) {
            images_.pop_front();
          }
        });
    }
    estop_sub_ = create_subscription<std_msgs::msg::Bool>(
      "/safety/estop", 10, [this](std_msgs::msg::Bool::ConstSharedPtr msg) {
        if (msg->data) {
          estop_time_ = SteadyClock::now();  // /safety/status 가 latch 를 보여 주기 전에도 창을 열지 않게
          close_window("stopped", "/safety/estop");
        }
      });
    status_sub_ = create_subscription<recycle_interfaces::msg::SafetyStatus>(
      "/safety/status", 10, [this](recycle_interfaces::msg::SafetyStatus::ConstSharedPtr msg) {
        gate_estop_latched_ = msg->estop_latched;
        if (msg->estop_latched) {
          close_window("stopped", "Gate E-stop latch");
        }
      });
    mission_sub_ = create_subscription<recycle_interfaces::msg::MissionStatus>(
      "/mission/status", 10, [this](recycle_interfaces::msg::MissionStatus::ConstSharedPtr msg) {
        mission_run_id_ = msg->run_active ? msg->run_id : "";
      });
    events_sub_ = create_subscription<recycle_interfaces::msg::SafetyEvent>(
      "/safety/events", 50, [this](recycle_interfaces::msg::SafetyEvent::ConstSharedPtr msg) {on_gate_event(*msg);});
    enable_srv_ = create_service<VlaEnable>(
      "/vla/enable", [this](VlaEnable::Request::SharedPtr req, VlaEnable::Response::SharedPtr res) {
        on_enable(*req, *res);
      });
    timer_ = create_wall_timer(std::chrono::milliseconds(100), [this]() {tick();});
    RCLCPP_INFO(get_logger(), "VLA 어댑터 시작: 걸음 ≤ %.3f rad / %.4f m, %.2f s, 간격 ≥ %.2f s, 기록 %s",
      cfg_.arm_max_step, cfg_.gripper_max_step, cfg_.step_time, min_period_, log_dir_.c_str());
  }

private:
  // ------------------------------------------------------------ 모델·검사기
  void load_model(const std::string & xml)
  {
    try {
      model_ = std::make_unique<recycle_kinematics::RobotModel>(recycle_kinematics::RobotModel::from_urdf_string(xml));
      arm_kin_ = std::make_unique<recycle_kinematics::ArmKinematics>(*model_);
      keepout_ = std::make_unique<recycle_kinematics::KeepOut>(*model_, keepout_links_, keepout_margin_);
      arm_checker_ = std::make_unique<recycle_safety_gate::TrajectoryChecker>(
        *model_, arm_joints_, arm_limits_, keepout_.get(), arm_kin_.get());
      gripper_checker_ = std::make_unique<recycle_safety_gate::TrajectoryChecker>(
        *model_, gripper_joints_, gripper_limits_);
      RCLCPP_INFO(get_logger(), "robot_description 수신: Gate 와 같은 검사기 준비");
    } catch (const std::exception & e) {
      arm_checker_.reset();
      gripper_checker_.reset();
      arm_kin_.reset();
      RCLCPP_ERROR(get_logger(), "robot_description 처리 실패 → 모든 출력 거부: %s", e.what());
    }
  }

  bool joint_states_fresh() const
  {
    return joint_state_time_ != SteadyClock::time_point{} && since(joint_state_time_) <= cfg_.joint_state_timeout;
  }

  // 위험한 명령 토픽에 알려진 안전 노드 밖의 발행자가 있으면 그 목록 (특히 --execute 로 뜬 ros_policy)
  // 그래프 탐색 직후에는 발행자(endpoint)는 보이는데 노드 이름이 아직 도착하지 않아 rmw 가
  // _NODE_NAME_UNKNOWN_ 을 줄 수 있다 → 누구인지 모르면 안전 노드로 볼 수 없으므로 거부 (safe_publishers 설정과 무관).
  // 이름이 확정되면 다음 /vla/enable 호출에서 다시 검사된다
  std::string unsafe_publishers()
  {
    std::string found;
    for (const auto & topic : guarded_topics_) {
      for (const auto & info : get_publishers_info_by_topic(topic)) {
        const std::string & name = info.node_name();
        const std::string full = (info.node_namespace() == "/" ? "/" : info.node_namespace() + "/") + name;
        const bool unknown = name.empty() || name == "_NODE_NAME_UNKNOWN_";
        const bool vla_runner = name.find("learning") != std::string::npos ||
          name.find("policy") != std::string::npos;
        const bool known = !unknown &&
          std::find(safe_publishers_.begin(), safe_publishers_.end(), name) != safe_publishers_.end();
        if (vla_runner || !known) {
          found += (found.empty() ? "" : "; ") + topic + " ← " + full +
            (unknown ? " (발행 노드 이름 미확정: 그래프 탐색 중 — 잠시 후 다시)" :
            vla_runner ? " (VLA 실행기가 명령 토픽에 연결됨: --execute 없이, /vla/blocked remap 으로 띄울 것)" :
            " (safe_publishers 에 없는 노드)");
        }
      }
    }
    return found;
  }

  // ------------------------------------------------------------ 창
  void on_enable(const VlaEnable::Request & req, VlaEnable::Response & res)
  {
    auto refuse = [this, &res](const std::string & why) {
        res.success = false;
        res.message = why;
        RCLCPP_WARN(get_logger(), "VLA 창 열기 거부: %s", why.c_str());
      };
    if (!req.enable) {
      if (open_) {
        close_window("stopped", "/vla/enable(enable=false)");
        res.success = true;
        res.message = "창 닫음";
        res.run_id = last_run_id_;
      } else {
        res.success = true;
        res.message = "열린 창 없음";
      }
      return;
    }
    if (open_) {
      return refuse("이미 창이 열려 있음 (run_id " + run_id_ + ")");
    }
    if (arm_.in_flight || gripper_.in_flight) {
      return refuse(std::string("이전 창의 ") + (arm_.in_flight ? "팔" : "그리퍼") +
               " 걸음이 아직 끝나지 않음 (Gate/컨트롤러 결과 대기 중) — 끝난 뒤 다시");
    }
    if (!roles_.count(req.role) || roles_.at(req.role).empty()) {
      return refuse("모르는 역할: '" + req.role + "' (vla_adapter.yaml roles)");
    }
    const bool sim = get_parameter("use_sim_time").as_bool();
    if (!sim && std::find(real_robot_roles_.begin(), real_robot_roles_.end(), req.role) == real_robot_roles_.end()) {
      return refuse("실물(use_sim_time=false) 에서는 역할 '" + req.role + "' 을 허용하지 않음 (real_robot_roles)");
    }
    const std::string instruction = req.instruction.empty() ? policy_instruction_ : req.instruction;
    if (require_instruction_match_ && instruction != policy_instruction_) {
      return refuse("지시문 '" + instruction + "' 이 VLA 실행기의 지시문 '" + policy_instruction_ +
               "' 과 다름 (ros_policy 를 그 지시문으로 다시 띄워야 함)");
    }
    if (req.role == "approach" && !req.has_pregrasp_target) {
      return refuse("approach 는 pre-grasp 목표(has_pregrasp_target) 가 필요함 (완료 판정 기준)");
    }
    if (gate_estop_latched_ || (estop_time_ != SteadyClock::time_point{} && since(estop_time_) < 1.5)) {
      return refuse("Gate E-stop latch 중 (/safety/reset 후 다시)");
    }
    if (!arm_checker_ || !gripper_checker_ || !arm_kin_) {
      return refuse("robot_description 미수신");
    }
    if (!arm_.client->action_server_is_ready() || !gripper_.client->action_server_is_ready()) {
      return refuse("Safety Gate 액션 서버 없음");
    }
    if (const auto bad = unsafe_publishers(); !bad.empty()) {
      return refuse("명령 토픽에 허용되지 않은 발행자: " + bad);
    }
    if (!joint_states_fresh() || !joints_now_.count(kGripperJoint)) {
      return refuse("joint_states 없음/오래됨");
    }
    // 접근 전 그리퍼를 연다 (spec §8: 접근 중 열림 유지). 열려 있지 않으면 Gate 그리퍼 액션으로 한 번
    std::optional<ChannelCommand> open_cmd;
    double open_time = cfg_.step_time;
    const double grip_now = joints_now_.at(kGripperJoint);
    if (grip_now < gripper_open_position_ - gripper_open_tolerance_) {
      ChannelCommand c;
      c.joints = gripper_joints_;
      c.target = {gripper_open_position_};
      c.step = {gripper_open_position_};
      open_time = std::max(cfg_.step_time,
          std::abs(gripper_open_position_ - grip_now) / (0.8 * gripper_limits_.max_velocity));
      recycle_safety_gate::Trajectory t;
      t.joint_names = c.joints;
      t.points.push_back({c.step, {}, open_time});
      const auto chk = gripper_checker_->check(t, joints_now_);
      if (!chk.ok) {
        return refuse("그리퍼 열기 명령이 검사를 통과하지 못함: " + chk.reason);
      }
      open_cmd = c;
    }

    open_ = true;
    last_judged_stamp_.reset();  // 중복·역순 검사는 창마다 새로
    run_id_ = req.run_id.empty() ? "vla_" + timestamp_name() : req.run_id;
    last_run_id_ = run_id_;
    instruction_ = instruction;
    role_ = req.role;
    pregrasp_.reset();
    if (req.has_pregrasp_target) {
      pregrasp_ = Eigen::Vector3d(req.pregrasp_target.x, req.pregrasp_target.y, req.pregrasp_target.z);
    }
    pos_tolerance_ = req.pos_tolerance_m > 0.0 ? req.pos_tolerance_m : default_pos_tolerance_;
    duration_ = std::min(req.timeout_s > 0.0 ? req.timeout_s : default_timeout_, max_window_);
    opened_at_ = SteadyClock::now();
    last_send_ = SteadyClock::time_point{};
    counts_ = Counts{};
    sent_stamps_.clear();
    skew_samples_.clear();
    consecutive_rejects_ = 0;
    consecutive_holds_ = 0;
    first_step_saved_ = false;
    last_ee_error_ = -1.0;
    open_log();
    JsonObject o;
    o.str("type", "window_open").str("run_id", run_id_).str("mission_run_id", mission_run_id_)
    .str("log_path", log_path_).str("instruction", instruction_)
    .str("policy_instruction", policy_instruction_).str("role", role_).strs("role_joints", roles_.at(role_))
    .boolean("use_sim_time", sim).num("timeout_s", duration_).num("pos_tolerance_m", pos_tolerance_)
    .str("model_id", model_id_).str("checkpoint", checkpoint_)
    .num("step_time", cfg_.step_time).num("arm_max_step", cfg_.arm_max_step)
    .num("gripper_max_step", cfg_.gripper_max_step).num("min_period", min_period_)
    .num("max_stamp_age", cfg_.max_stamp_age).integer("max_consecutive_rejects", max_consecutive_rejects_)
    .num("limit_margin_arm", arm_limits_.limit_margin).num("floor_clearance", arm_limits_.floor_clearance)
    .num("keepout_margin", keepout_margin_)
    // 재계산(vla_recompute)이 파라미터 파일 없이도 실행 당시 검사값을 쓰도록 판정에 쓰는 나머지 값도 남긴다
    .num("tip_floor_clearance", arm_limits_.tip_floor_clearance).num("arm_max_velocity", arm_limits_.max_velocity)
    .num("arm_min_first_point_time", arm_limits_.min_first_point_time).num("arm_max_duration", arm_limits_.max_duration)
    .num("arm_sample_step", arm_limits_.sample_step).boolean("arm_check_collision", arm_limits_.check_collision)
    .num("limit_margin_gripper", gripper_limits_.limit_margin).num("gripper_max_velocity", gripper_limits_.max_velocity)
    .num("gripper_min_first_point_time", gripper_limits_.min_first_point_time)
    .num("gripper_max_duration", gripper_limits_.max_duration).strs("keepout_links", keepout_links_)
    .strs("arm_joints", arm_joints_).strs("gripper_joints", gripper_joints_)
    .num("joint_state_timeout", cfg_.joint_state_timeout).num("future_tolerance", cfg_.future_tolerance)
    .num("hold_tolerance_arm", cfg_.hold_tolerance_arm).num("hold_tolerance_gripper", cfg_.hold_tolerance_gripper)
    .num("base_zero_tolerance", cfg_.base_zero_tolerance).num("gripper_close_threshold", cfg_.gripper_close_threshold)
    .num("wall_time", now().seconds());
    if (pregrasp_) {
      o.nums("pregrasp_target", {pregrasp_->x(), pregrasp_->y(), pregrasp_->z()}).str("pregrasp_frame", arm_kin_->base());
      if (auto err = ee_error(*arm_kin_, joints_now_, *pregrasp_)) {
        o.num("start_ee_error_m", *err);
      }
    }
    // bag 만으로 창 정보(역할·관절·pre-grasp·검사값)를 알 수 있게 /vla/decision 에도 낸다
    publish_and_write(o);
    if (open_cmd) {
      write(JsonObject().str("type", "gripper_open").str("run_id", run_id_).num("from", grip_now)
        .num("to", gripper_open_position_).num("time_from_start", open_time));
      send(gripper_, *open_cmd, now(), 0, open_time);
    }
    res.success = true;
    res.run_id = run_id_;
    res.message = "창 열림: " + role_ + ", " + fmt(duration_, 1) + " s" + (open_cmd ? ", 그리퍼 여는 중" : "") +
      ". 기록 " + log_path_;
    RCLCPP_INFO(get_logger(), "VLA 창 열림 [%s] 역할 %s, 지시문 '%s', 최대 %.1f s", run_id_.c_str(), role_.c_str(),
      instruction_.c_str(), duration_);
  }

  void close_window(const std::string & outcome, const std::string & reason)
  {
    if (!open_) {
      return;
    }
    open_ = false;
    for (GateChannel * ch : {&arm_, &gripper_}) {
      if (ch->in_flight) {
        if (ch->handle) {
          ch->client->async_cancel_goal(ch->handle);  // Gate → JTC 취소: 현재 위치에서 정지
        } else {
          ch->cancel_on_response = true;
        }
      }
    }
    if (pregrasp_ && arm_kin_) {
      if (auto err = ee_error(*arm_kin_, joints_now_, *pregrasp_)) {
        last_ee_error_ = *err;
      }
    }
    recycle_interfaces::msg::VlaResult r;
    r.header.stamp = now();
    r.run_id = run_id_;
    r.role = role_;
    r.instruction = instruction_;
    r.outcome = outcome;
    r.reason = reason;
    r.steps = counts_.steps;
    r.accepted = counts_.accepted;
    r.sent = counts_.sent;
    r.rejected = counts_.rejected;
    r.gate_rejected = counts_.gate_rejected;
    r.busy = counts_.busy;
    r.converged = counts_.converged;
    r.final_ee_error_m = last_ee_error_;
    r.duration_s = since(opened_at_);
    result_pub_->publish(r);
    write(JsonObject().str("type", "result").str("run_id", run_id_).str("outcome", outcome).str("reason", reason)
      .integer("steps", r.steps).integer("accepted", r.accepted).integer("sent", r.sent)
      .integer("rejected", r.rejected).integer("gate_rejected", r.gate_rejected).integer("busy", r.busy)
      .integer("converged", r.converged).num("final_ee_error_m", r.final_ee_error_m)
      .num("duration_s", r.duration_s));
    RCLCPP_INFO(get_logger(), "VLA 창 닫힘 [%s] %s: %s (보냄 %u, 거부 %u, Gate 거부 %u, 손끝 오차 %.4f m)",
      run_id_.c_str(), outcome.c_str(), reason.c_str(), r.sent, r.rejected, r.gate_rejected, last_ee_error_);
    log_.close();
  }

  // 손끝(end_effector_link) 이 pre-grasp 목표 오차 안이면 완료 (FK, 현재 joint_states)
  void check_reached()
  {
    if (!open_ || !pregrasp_ || !arm_kin_ || !joint_states_fresh()) {
      return;
    }
    const auto err = ee_error(*arm_kin_, joints_now_, *pregrasp_);
    if (!err) {
      return;
    }
    last_ee_error_ = *err;
    if (*err <= pos_tolerance_) {
      close_window("reached", "손끝이 pre-grasp 목표 오차 " + fmt(*err * 1000.0, 1) + " mm ≤ " +
        fmt(pos_tolerance_ * 1000.0, 1) + " mm");
    }
  }

  void tick()
  {
    if (!open_) {
      return;
    }
    check_reached();
    if (!open_) {
      return;
    }
    if (since(opened_at_) > duration_) {
      close_window("timeout", "시간 " + fmt(duration_, 1) + " s 안에 pre-grasp 목표에 닿지 못함");
      return;
    }
    for (GateChannel * ch : {&arm_, &gripper_}) {
      if (ch->in_flight && since(ch->sent_at) > step_timeout_ + ch_time_extra_) {
        close_window("stopped", ch->name + " 걸음이 " + fmt(step_timeout_ + ch_time_extra_, 1) +
          " s 안에 끝나지 않음 (Gate/컨트롤러 응답 없음)");
        return;
      }
    }
  }

  // ------------------------------------------------------------ 원출력 한 개
  void on_action(const sensor_msgs::msg::JointState & msg)
  {
    const long long seq = ++seq_;
    if (open_) {
      check_reached();
    }
    DecisionInput in;
    in.raw.stamp = seconds(msg.header.stamp);
    in.raw.names = msg.name;
    in.raw.values = msg.position;
    const rclcpp::Time now_t = now();
    const long long now_ns = now_t.nanoseconds();
    in.now = now_t.seconds();
    in.window_open = open_;
    in.current = joints_now_;
    in.joint_state_age = joint_state_time_ == SteadyClock::time_point{} ? 1e9 : since(joint_state_time_);
    in.pregrasp = pregrasp_;
    in.pos_tolerance = pos_tolerance_;
    in.last_stamp = last_judged_stamp_;
    if (open_) {
      in.role = role_;
      in.role_joints = roles_.at(role_);
    }
    const double latency = in.now - in.raw.stamp;  // 받은 시각 − 영상 stamp (실물 지연 측정용)

    Decision d;
    bool busy = false;
    if (open_ && (arm_.in_flight || gripper_.in_flight || since(last_send_) < min_period_)) {
      // 직전 걸음이 끝나기 전 / 2 Hz 초과: 판정 없이 건너뜀 (Gate busy 거부를 만들지 않는다)
      busy = true;
      d.verdict = "busy";
      d.reason = arm_.in_flight || gripper_.in_flight ? "직전 걸음 실행 중" : "걸음 간격 < min_period";
    } else {
      d = decide(in, arm_checker_.get(), gripper_checker_.get(), arm_kin_.get(), cfg_);
      if (open_ && (!last_judged_stamp_ || in.raw.stamp > *last_judged_stamp_)) {
        last_judged_stamp_ = in.raw.stamp;
      }
    }

    bool converged_now = false;
    if (open_) {
      ++counts_.steps;
      if (busy) {
        ++counts_.busy;
      } else if (d.verdict == "reject") {
        ++counts_.rejected;
        ++consecutive_rejects_;
        consecutive_holds_ = 0;
      } else {
        ++counts_.accepted;
        consecutive_rejects_ = 0;
        consecutive_holds_ = d.arm_part.verdict == "hold" ? consecutive_holds_ + 1 : 0;
        if (converged_hold_count_ > 0 && consecutive_holds_ >= converged_hold_count_) {
          converged_now = true;  // 완료가 아님: 기록하고 계속 (완료는 pre-grasp 오차로만)
          ++counts_.converged;
          consecutive_holds_ = 0;
        }
      }
    }

    std::vector<double> sent_target;  // 5 값: joint1..4, gripper (안 보낸 채널은 null)
    if (d.send) {
      sent_target.assign(5, std::numeric_limits<double>::quiet_NaN());
      if (d.arm) {
        for (size_t i = 0; i < d.arm->joints.size(); ++i) {
          const auto it = std::find(kArmJoints.begin(), kArmJoints.end(), d.arm->joints[i]);
          if (it != kArmJoints.end()) {
            sent_target[it - kArmJoints.begin()] = d.arm->step[i];
          }
        }
        send(arm_, *d.arm, msg.header.stamp, seq, cfg_.step_time);
      }
      if (d.gripper && !d.gripper->step.empty()) {
        sent_target[4] = d.gripper->step.front();
        send(gripper_, *d.gripper, msg.header.stamp, seq, cfg_.step_time);
      }
      ++counts_.sent;
      last_send_ = SteadyClock::now();
    }

    std::string image_file;
    if (open_ && save_images_ && (!first_step_saved_ || d.verdict == "reject")) {
      image_file = save_image(msg.header.stamp, seq);
      first_step_saved_ = first_step_saved_ || !image_file.empty();
    }
    JsonObject limits;
    for (const auto & [j, lh] : d.limits) {
      limits.nums(j, {lh.first, lh.second});
    }
    std::vector<std::string> raw_text;  // NaN 도 남도록 문자열로
    for (double v : msg.position) {
      raw_text.push_back(std::isfinite(v) ? json_number_exact(v) : std::to_string(v));
    }
    JsonObject joint_state;  // decide() 에 넣은 현재 관절 상태 그대로 (재계산 입력)
    for (const auto & [name, pos] : in.current) {
      joint_state.exact(name, pos);
    }
    JsonObject rec;
    rec.str("type", "step").str("run_id", open_ ? run_id_ : "").integer("seq", seq)
    .num("image_stamp", in.raw.stamp).integer("image_stamp_sec", msg.header.stamp.sec)
    .integer("image_stamp_nanosec", msg.header.stamp.nanosec).num("now", in.now)
    .integer("now_sec", now_ns / 1000000000LL).integer("now_nanosec", now_ns % 1000000000LL)
    .num("latency_s", latency);
    if (in.last_stamp) {
      rec.exact("prev_image_stamp", *in.last_stamp);  // 중복·역순 검사 기준 (재계산용)
    }
    rec.obj("joint_state", joint_state).num("joint_state_age_s", in.joint_state_age).str("instruction", open_ ? instruction_ : policy_instruction_)
    .str("role", open_ ? role_ : "").str("model_id", model_id_).str("checkpoint", checkpoint_)
    .strs("raw_names", msg.name).nums("raw", msg.position).strs("raw_text", raw_text)
    .strs("units", {"m/s", "rad/s", "rad", "rad", "rad", "rad", "m"})
    .str("frame", "바퀴: base_footprint 속도 / 관절: 절대 관절 위치 / 손끝: base_footprint")
    .obj("limits", limits).str("verdict", d.verdict).str("reason", d.reason).str("check", d.check)
    .obj("components", JsonObject().obj("base", component_json(d.base)).obj("arm", component_json(d.arm_part))
    .obj("gripper", component_json(d.gripper_part)))
    .strs("conversion", d.notes).boolean("sent", d.send);
    if (d.send) {
      rec.nums("sent_target", sent_target);
    } else {
      rec.null("sent_target");
    }
    if (d.target_ee) {
      rec.nums("target_ee", {d.target_ee->x(), d.target_ee->y(), d.target_ee->z()});
    }
    if (open_ && pregrasp_ && arm_kin_) {
      if (auto err = ee_error(*arm_kin_, joints_now_, *pregrasp_)) {
        rec.num("ee_error_m", *err);
      }
    }
    rec.null("gate_verdict");  // Gate 응답은 뒤에 type=gate 줄로 (같은 seq·image_stamp)
    if (!image_file.empty()) {
      rec.str("image", image_file);
    }
    const std::string line = rec.dump();
    std_msgs::msg::String out;
    out.data = line;
    decision_pub_->publish(out);
    if (open_) {
      write_line(line);
    } else if (log_window_closed_) {
      write_idle(line);
    }

    if (!open_) {
      return;
    }
    if (converged_now) {
      write(JsonObject().str("type", "converged").str("run_id", run_id_).integer("seq", seq)
        .num("ee_error_m", last_ee_error_).str("note", "모델 목표가 현재 자세에 머묾 — 완료 아님, 계속"));
    }
    // 시계 어긋남: 창의 처음 N 개 원출력의 (받은 시각 − stamp) 중앙값이 크게 음수면 시계가 맞지 않는 것
    if (static_cast<int>(skew_samples_.size()) < skew_frames_) {
      skew_samples_.push_back(latency);
      if (static_cast<int>(skew_samples_.size()) == skew_frames_) {
        const double med = median(skew_samples_);
        write(JsonObject().str("type", "clock_check").str("run_id", run_id_).nums("latency_s", skew_samples_)
          .num("median_s", med).num("limit_s", -max_clock_skew_));
        if (med < -max_clock_skew_) {
          close_window("stopped", "clock skew: 받은 시각 − 영상 stamp 중앙값 " + fmt(med) + " s < " +
            fmt(-max_clock_skew_) + " s — check chrony (VLA PC 와 로봇 시계 동기화)");
          return;
        }
      }
    }
    if (consecutive_rejects_ >= max_consecutive_rejects_) {
      close_window("rejected", "연속 거부 " + std::to_string(consecutive_rejects_) + " 회: " + d.reason);
    }
  }

  // ------------------------------------------------------------ Gate 로 보내기
  void send(GateChannel & ch, const ChannelCommand & cmd, const builtin_interfaces::msg::Time & stamp, long long seq,
    double time_from_start)
  {
    FollowJT::Goal goal;
    goal.trajectory.header.stamp = stamp;  // Gate 기록 source_stamp 와 맞춰 보기용 (Gate 가 하위로 보낼 때는 0)
    goal.trajectory.joint_names = cmd.joints;
    trajectory_msgs::msg::JointTrajectoryPoint p;
    p.positions = cmd.step;  // 위치만 (속도·가속도 없음)
    p.time_from_start = rclcpp::Duration::from_seconds(time_from_start);
    goal.trajectory.points.push_back(p);
    ch.in_flight = true;
    ch.cancel_on_response = false;
    ch.handle.reset();
    ch.seq = seq;
    ch.sent_at = SteadyClock::now();
    ch_time_extra_ = std::max(0.0, time_from_start - cfg_.step_time);
    sent_stamps_[{stamp.sec, stamp.nanosec}] = seq;
    const std::string run = run_id_;
    auto opts = rclcpp_action::Client<FollowJT>::SendGoalOptions();
    opts.goal_response_callback = [this, &ch, seq, stamp, run](GoalHandle::SharedPtr handle) {
        if (seq != ch.seq) {
          return;
        }
        gate_record(run, ch.name, seq, stamp, handle ? "accept" : "reject",
          handle ? "" : last_gate_reason(ch.name));
        if (!handle) {
          ch.in_flight = false;
          if (open_ && run == run_id_) {
            ++counts_.gate_rejected;
            ++consecutive_rejects_;
            if (seq == 0) {
              close_window("stopped", "Gate 가 그리퍼 열기를 거부: " + last_gate_reason(ch.name));
            } else if (consecutive_rejects_ >= max_consecutive_rejects_) {
              close_window("rejected", "연속 거부 (Gate) " + std::to_string(consecutive_rejects_) + " 회");
            }
          }
          return;
        }
        ch.handle = handle;
        if (ch.cancel_on_response) {
          ch.client->async_cancel_goal(handle);
        }
      };
    opts.result_callback = [this, &ch, seq, stamp, run](const GoalHandle::WrappedResult & r) {
        if (seq != ch.seq) {
          return;
        }
        ch.in_flight = false;
        ch.handle.reset();
        const bool ok = r.code == rclcpp_action::ResultCode::SUCCEEDED;
        std::string detail = r.result ? r.result->error_string : "";
        gate_record(run, ch.name, seq, stamp, ok ? "done" : r.code == rclcpp_action::ResultCode::CANCELED ?
          "canceled" : "aborted", detail);
        if (!ok && open_ && run == run_id_) {
          close_window("stopped", ch.name + " 걸음이 끝나지 못함: " + detail);
        } else if (ok) {
          check_reached();
        }
      };
    ch.client->async_send_goal(goal, opts);
  }

  void gate_record(const std::string & run, const std::string & channel, long long seq,
    const builtin_interfaces::msg::Time & stamp, const std::string & verdict, const std::string & detail)
  {
    const std::string line = JsonObject().str("type", "gate").str("run_id", run).integer("seq", seq)
      .str("channel", channel).num("image_stamp", seconds(stamp)).integer("image_stamp_sec", stamp.sec)
      .integer("image_stamp_nanosec", stamp.nanosec).str("gate_verdict", verdict).str("detail", detail).dump();
    std_msgs::msg::String out;
    out.data = line;
    decision_pub_->publish(out);
    if (run == run_id_ && log_.is_open()) {
      write_line(line);
    }
  }

  void on_gate_event(const recycle_interfaces::msg::SafetyEvent & e)
  {
    if (e.verdict == "reject" || e.verdict == "stop") {
      last_gate_event_[e.channel] = e.reason;
    }
    if (!open_) {
      return;
    }
    // 창 안의 팔·그리퍼·E-stop 관련 Gate 판단은 모두 같은 기록에 남긴다.
    // 팔·그리퍼 판단은 source_stamp(= 우리가 보낸 header.stamp = 영상 stamp) 로 어느 걸음인지 맞춘다
    if (e.channel == "arm" || e.channel == "gripper" || e.channel == "estop" || e.channel == "heartbeat") {
      JsonObject o;
      o.str("type", "gate_event").str("run_id", run_id_).str("channel", e.channel)
      .str("verdict", e.verdict).str("reason", e.reason).str("request", e.request)
      .num("stamp", seconds(e.header.stamp));
      o.integer("gate_seq", static_cast<long long>(e.seq)).str("source", e.source)
      .num("source_stamp", seconds(e.source_stamp)).integer("source_stamp_sec", e.source_stamp.sec)
      .integer("source_stamp_nanosec", e.source_stamp.nanosec);
      const auto it = sent_stamps_.find({e.source_stamp.sec, e.source_stamp.nanosec});
      if (it != sent_stamps_.end()) {
        o.str("match", "source_stamp").integer("seq", it->second);
      } else {
        o.str("match", "어댑터가 보낸 걸음 아님");
      }
      const std::string line = o.dump();
      std_msgs::msg::String out;
      out.data = line;
      decision_pub_->publish(out);
      write_line(line);
    }
    if (e.verdict == "stop" && e.channel != "base") {
      close_window("stopped", "Gate stop (" + e.channel + "): " + e.reason);
    }
  }

  std::string last_gate_reason(const std::string & channel) const
  {
    const auto it = last_gate_event_.find(channel);
    return it == last_gate_event_.end() ? "" : it->second;
  }

  // ------------------------------------------------------------ 기록
  void open_log()
  {
    // 미션 회차가 진행 중이면 그 회차 폴더에 (mission.jsonl 옆), 아니면 no_run/. 창이 여러 개면 같은 파일에 이어 쓴다
    run_dir_ = log_dir_ + "/" + run_dir_name(mission_run_id_);
    std::error_code ec;
    std::filesystem::create_directories(run_dir_, ec);
    log_path_ = run_dir_ + "/vla.jsonl";
    log_.open(log_path_, std::ios::app);
    if (!log_) {
      RCLCPP_ERROR(get_logger(), "기록 파일을 열 수 없음: %s", log_path_.c_str());
    }
  }

  void write(const JsonObject & o) { write_line(o.dump()); }

  void publish_and_write(const JsonObject & o)
  {
    const std::string line = o.dump();
    std_msgs::msg::String out;
    out.data = line;
    decision_pub_->publish(out);
    write_line(line);
  }

  void write_line(const std::string & line)
  {
    if (log_.is_open()) {
      log_ << line << '\n';
      log_.flush();
    }
  }

  void write_idle(const std::string & line)
  {
    if (!idle_log_.is_open()) {
      std::error_code ec;
      std::filesystem::create_directories(log_dir_, ec);
      std::filesystem::create_directories(log_dir_ + "/no_run", ec);
      idle_log_.open(log_dir_ + "/no_run/vla_window_closed.jsonl", std::ios::app);
    }
    if (idle_log_) {
      idle_log_ << line << '\n';
      idle_log_.flush();
    }
  }

  // 같은 stamp 의 영상을 저장: raw 는 PPM (rgb8/bgr8 만), compressed 는 받은 JPEG/PNG 바이트 그대로. 못 찾으면 빈 문자열
  std::string save_image(const builtin_interfaces::msg::Time & stamp, long long seq)
  {
    for (auto it = cimages_.rbegin(); it != cimages_.rend(); ++it) {
      const auto & im = **it;
      if (im.header.stamp.sec != stamp.sec || im.header.stamp.nanosec != stamp.nanosec) {
        continue;
      }
      const std::string ext = compressed_extension(im.format);
      if (ext.empty() || im.data.empty()) {
        return "";
      }
      const std::string dir = run_dir_ + "/vla_images/" + run_dir_name(run_id_);
      std::error_code ec;
      std::filesystem::create_directories(dir, ec);
      const std::string path = dir + "/seq" + std::to_string(seq) + ext;
      std::ofstream f(path, std::ios::binary);
      f.write(reinterpret_cast<const char *>(im.data.data()), static_cast<std::streamsize>(im.data.size()));
      return f ? path : "";
    }
    for (auto it = images_.rbegin(); it != images_.rend(); ++it) {
      const auto & im = **it;
      if (im.header.stamp.sec != stamp.sec || im.header.stamp.nanosec != stamp.nanosec) {
        continue;
      }
      if ((im.encoding != "rgb8" && im.encoding != "bgr8") || im.step < im.width * 3 ||
        im.data.size() < static_cast<size_t>(im.step) * im.height)
      {
        return "";
      }
      const std::string dir = run_dir_ + "/vla_images/" + run_dir_name(run_id_);
      std::error_code ec;
      std::filesystem::create_directories(dir, ec);
      const std::string path = dir + "/seq" + std::to_string(seq) + ".ppm";
      std::ofstream f(path, std::ios::binary);
      f << "P6\n" << im.width << " " << im.height << "\n255\n";
      const bool bgr = im.encoding == "bgr8";
      std::vector<char> row(im.width * 3);
      for (uint32_t y = 0; y < im.height; ++y) {
        const uint8_t * src = im.data.data() + static_cast<size_t>(y) * im.step;
        for (uint32_t x = 0; x < im.width; ++x) {
          row[x * 3 + 0] = static_cast<char>(src[x * 3 + (bgr ? 2 : 0)]);
          row[x * 3 + 1] = static_cast<char>(src[x * 3 + 1]);
          row[x * 3 + 2] = static_cast<char>(src[x * 3 + (bgr ? 0 : 2)]);
        }
        f.write(row.data(), static_cast<std::streamsize>(row.size()));
      }
      return f ? path : "";
    }
    return "";
  }

  struct Counts
  {
    uint32_t steps = 0, accepted = 0, sent = 0, rejected = 0, gate_rejected = 0, busy = 0, converged = 0;
  };

  // 검사 파라미터
  std::vector<std::string> keepout_links_, arm_joints_, gripper_joints_;
  double keepout_margin_;
  recycle_safety_gate::TrajectoryLimits arm_limits_, gripper_limits_;
  DecisionConfig cfg_;
  double gripper_open_position_, gripper_open_tolerance_;
  double min_period_, step_timeout_, default_timeout_, default_pos_tolerance_, max_window_, max_clock_skew_;
  int max_consecutive_rejects_, converged_hold_count_, skew_frames_;
  std::string policy_instruction_, model_id_, checkpoint_, log_dir_;
  bool require_instruction_match_, log_window_closed_, save_images_;
  std::vector<std::string> guarded_topics_, safe_publishers_, real_robot_roles_;
  std::map<std::string, std::vector<std::string>> roles_;

  std::unique_ptr<recycle_kinematics::RobotModel> model_;
  std::unique_ptr<recycle_kinematics::ArmKinematics> arm_kin_;
  std::unique_ptr<recycle_kinematics::KeepOut> keepout_;
  std::unique_ptr<recycle_safety_gate::TrajectoryChecker> arm_checker_, gripper_checker_;

  // 상태
  recycle_kinematics::JointValues joints_now_;
  SteadyClock::time_point joint_state_time_{};
  bool gate_estop_latched_ = false;
  SteadyClock::time_point estop_time_{};
  std::map<std::string, std::string> last_gate_event_;
  std::map<std::pair<int32_t, uint32_t>, long long> sent_stamps_;  // 이 창에서 보낸 걸음의 header.stamp → seq
  std::deque<sensor_msgs::msg::Image::ConstSharedPtr> images_;
  std::deque<sensor_msgs::msg::CompressedImage::ConstSharedPtr> cimages_;
  bool open_ = false;
  std::string run_id_, last_run_id_, instruction_, role_, log_path_, run_dir_;
  std::string mission_run_id_;  // /mission/status 의 진행 중 회차 (없으면 "")
  std::optional<Eigen::Vector3d> pregrasp_;
  double pos_tolerance_ = 0.015;
  double duration_ = 0.0;
  double last_ee_error_ = -1.0;
  double ch_time_extra_ = 0.0;  // 그리퍼 열기처럼 step_time 보다 긴 명령의 추가 대기 시간
  SteadyClock::time_point opened_at_{}, last_send_{};
  Counts counts_;
  std::vector<double> skew_samples_;
  int consecutive_rejects_ = 0, consecutive_holds_ = 0;
  bool first_step_saved_ = false;
  long long seq_ = 0;
  std::optional<double> last_judged_stamp_;  // 이 창에서 직전에 판정한 관측 stamp
  GateChannel arm_, gripper_;
  std::ofstream log_, idle_log_;

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr decision_pub_;
  rclcpp::Publisher<recycle_interfaces::msg::VlaResult>::SharedPtr result_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr robot_description_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_states_, action_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr cimage_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_;
  rclcpp::Subscription<recycle_interfaces::msg::SafetyStatus>::SharedPtr status_sub_;
  rclcpp::Subscription<recycle_interfaces::msg::SafetyEvent>::SharedPtr events_sub_;
  rclcpp::Subscription<recycle_interfaces::msg::MissionStatus>::SharedPtr mission_sub_;
  rclcpp::Service<VlaEnable>::SharedPtr enable_srv_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace recycle_vla

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int code = 0;
  try {
    rclcpp::spin(std::make_shared<recycle_vla::VlaAdapter>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("vla_adapter"), "시작 거부: %s", e.what());
    code = 1;
  }
  rclcpp::shutdown();
  return code;
}

// mission_manager: 분리수거 한 사이클(탐색 → 접근 → 집기 → 수거함 → 놓기 → 확인)을 돌리는 상태기계.
// 모터에 직접 명령하지 않는다. 바퀴는 /cmd_vel (Safety Gate 가 검사), 팔은 /arm_task 액션만 쓴다.
// 타이머 + 비동기 콜백 (단일 스레드 executor). 블로킹 호출 없음.
#include <algorithm>
#include <chrono>
#include <deque>
#include <filesystem>
#include <cmath>
#include <ctime>
#include <limits>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/polygon.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav2_msgs/action/compute_path_to_pose.hpp>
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
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/utils.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>

#include "recycle_interfaces/action/arm_task.hpp"
#include "recycle_interfaces/srv/check_object.hpp"
#include "recycle_interfaces/srv/collect.hpp"
#include "recycle_interfaces/srv/intervention.hpp"
#include "recycle_interfaces/msg/detected_object_array.hpp"
#include "recycle_interfaces/msg/safety_status.hpp"
#include "recycle_interfaces/msg/mission_status.hpp"
#include "recycle_kinematics/arm_kinematics.hpp"
#include "recycle_mission/cycle_log.hpp"
#include "recycle_mission/grasp_check.hpp"
#include "recycle_mission/mission_logic.hpp"
#include "recycle_mission/mission_params.hpp"
#include "recycle_mission/run_record.hpp"
#include "recycle_mission/target_select_step.hpp"
#include "recycle_mission/vla_approach.hpp"

namespace recycle_mission
{

using ArmTask = recycle_interfaces::action::ArmTask;
using NavigateToPose = nav2_msgs::action::NavigateToPose;
using ComputePathToPose = nav2_msgs::action::ComputePathToPose;
using Trigger = std_srvs::srv::Trigger;

constexpr double kDeg = M_PI / 180.0;

class MissionManager : public rclcpp::Node
{
  // 작업 하나: 이 종류를 이 구역들에서 수거 (/mission/collect). 둘 다 비면 전부 수거
  struct Task
  {
    std::vector<std::string> classes;
    std::vector<std::string> stations;
    // 회차 기록용 (지시 원문·해석기 원출력·받은 서비스·받은 시각)
    std::string text;
    std::string interpretation;
    std::string source;
    double received = 0.0;
  };

public:
  explicit MissionManager(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("mission_manager", options), steady_(RCL_STEADY_TIME), retries_(0.15), merger_(0.1)
  {
    try {
      p_ = declare_and_load(*this);
    } catch (const std::exception & e) {
      RCLCPP_FATAL(get_logger(), "파라미터 오류: %s", e.what());
      throw;
    }
    retries_ = RetryBook(p_.retry_match_radius_m);
    take_param_snapshot();
    merger_ = ObservationMerger(p_.merge_radius_m);
    for (const auto & c : p_.classes) {
      if (c.bin_pose.empty()) {
        RCLCPP_WARN(get_logger(), "%s.bin_pose 가 비어 있음 — 이 클래스는 수거함 위치를 측정해 넣기 전까지 매번 실패한다",
          c.name.c_str());
      }
    }

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
    try {  // VLM 대상 선택 (vlm_select.*, target_select_step)
      select_step_ = std::make_unique<TargetSelectStep>(*this, *tf_buffer_, p_.odom_frame, p_.map_frame, p_.base_frame);
    } catch (const std::exception & e) {
      RCLCPP_FATAL(get_logger(), "파라미터 오류: %s", e.what());
      throw;
    }
    vla_ = std::make_unique<VlaApproach>(*this, *tf_buffer_, declare_vla_approach(*this));  // PICK 앞 VLA 접근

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
    objects_sub_ = create_subscription<recycle_interfaces::msg::DetectedObjectArray>(
      "/recycle/objects", 10,
      [this](recycle_interfaces::msg::DetectedObjectArray::ConstSharedPtr m) {on_objects(*m);});
    bin_sub_ = create_subscription<recycle_interfaces::msg::DetectedObjectArray>(
      "/recycle/bin_objects", 10,
      [this](recycle_interfaces::msg::DetectedObjectArray::ConstSharedPtr m) {on_bin_objects(*m);});
    station_state_.assign(p_.stations.size(), 0);
    seen_.assign(p_.stations.size(), std::nullopt);
    desc_sub_ = create_subscription<std_msgs::msg::String>(
      "/robot_description", rclcpp::QoS(1).transient_local().reliable(),
      [this](std_msgs::msg::String::ConstSharedPtr m) {on_robot_description(m->data);});
    if (stations() && p_.drop_recover) {
      for (const auto & c : p_.classes) {
        if (c.floor_grasp_height_m > 0.12) {  // floor_* 를 안 줘서 받침대 파지 높이가 그대로 들어옴
          floor_refind_ = false;
          RCLCPP_WARN(get_logger(), "%s.floor_grasp_* 가 없음 (높이 %.3f) — 떨어뜨림은 감지해 멈추기만 하고 바닥에서 다시 집지 않음",
            c.name.c_str(), c.floor_grasp_height_m);
        }
      }
    }
    if (p_.drop_recover && !p_.holding_topic.empty()) {
      holding_sub_ = create_subscription<std_msgs::msg::Bool>(
        p_.holding_topic, rclcpp::QoS(1).reliable().transient_local(), [this](std_msgs::msg::Bool::ConstSharedPtr m) {
          holding_ = m->data;
          if (m->data) {
            holding_seen_true_ = true;
          }
        });
      floor_pub_ = create_publisher<std_msgs::msg::String>(p_.floor_region_topic,
          rclcpp::QoS(1).reliable().transient_local());
    }
    estop_sub_ = create_subscription<std_msgs::msg::Bool>(
      "/safety/estop", 10, [this](std_msgs::msg::Bool::ConstSharedPtr m) {
        if (m->data && state_ != State::IDLE && state_ != State::CONFIG_ERROR) {
          abort_mission("E-stop 수신");  // /safety/estop 은 사람이 보낸다 (say.py·버튼) → aborted
        }
      });

    start_srv_ = create_service<Trigger>(
      "/mission/start", [this](Trigger::Request::ConstSharedPtr, Trigger::Response::SharedPtr r) {
        Task t;
        t.source = "/mission/start";
        t.received = now().seconds();
        r->success = request_task(t, r->message);
      });
    collect_srv_ = create_service<recycle_interfaces::srv::Collect>(
      "/mission/collect", [this](recycle_interfaces::srv::Collect::Request::ConstSharedPtr q,
      recycle_interfaces::srv::Collect::Response::SharedPtr r) {
        const unsigned runs = run_.count();
        r->success = request_task(Task{q->classes, q->stations, q->instruction, q->interpretation, "/mission/collect",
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
    vlm_client_ = create_client<recycle_interfaces::srv::CheckObject>(p_.vlm_service);
    nav_client_ = rclcpp_action::create_client<NavigateToPose>(this, p_.nav2_action);
    path_client_ = rclcpp_action::create_client<ComputePathToPose>(this, "compute_path_to_pose");
    reloc_client_ = create_client<std_srvs::srv::Empty>(p_.relocalize_service);

    using std::chrono::duration;
    control_timer_ = create_wall_timer(duration<double>(1.0 / p_.control_rate_hz), [this] {tick();});
    status_timer_ = create_wall_timer(std::chrono::seconds(1), [this] {publish_status();});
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
    RCLCPP_INFO(get_logger(), "mission_manager 준비. 선속 ≤ %.2f m/s, 각속 ≤ %.2f rad/s, 제어 %.0f Hz",
      p_.go.max_linear, p_.go.max_angular, p_.control_rate_hz);
  }

private:
  // ---------------- 입력 ----------------
  void on_odom(const nav_msgs::msg::Odometry & m)
  {
    pose_ = Pose2d{m.pose.pose.position.x, m.pose.pose.position.y, tf2::getYaw(m.pose.pose.orientation)};
    odom_rx_ = steady_.now();
  }

  bool odom_fresh() const
  {
    return pose_ && (steady_.now() - odom_rx_).seconds() < p_.odom_timeout_s;
  }

  std::string odom_lost() const
  {
    if (!pose_) {
      return "odom 끊김 (받은 적 없음)";
    }
    char buf[64];
    std::snprintf(buf, sizeof(buf), "odom 끊김 (마지막 수신 %.2f s 전)", (steady_.now() - odom_rx_).seconds());
    return buf;
  }

  void on_objects(const recycle_interfaces::msg::DetectedObjectArray & m)
  {
    std::vector<Observation> frame;
    const std::string src = m.header.frame_id.empty() ? p_.odom_frame : m.header.frame_id;
    std::optional<geometry_msgs::msg::TransformStamped> tf;
    const bool select_obs = state_ == State::SEARCH && observing_ &&
      (now() - observe_since_).seconds() >= p_.observe_settle_s;  // VLM 대상 선택용 관측 프레임
    if (src != p_.odom_frame) {
      try {  // 촬영 시각의 TF (VLM 선택 영상과 같은 시각의 위치)
        tf = tf_buffer_->lookupTransform(p_.odom_frame, src, rclcpp::Time(m.header.stamp));
      } catch (const tf2::TransformException & e) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "물체 좌표 변환 실패 (%s→%s): %s",
          src.c_str(), p_.odom_frame.c_str(), e.what());
        if (select_obs) {
          select_step_->note_tf_fail();  // VLM 선택은 이 관측을 믿지 않는다 (보류)
        }
        return;
      }
    }
    // stations: 지금 보는 받침대 위 물체만. 떨어뜨린 물체를 찾는 중이면 임시 바닥 영역(kDropRegion)만
    const std::string & label = drop_ ? kDropRegion : station_;
    const double tf_yaw = tf ? tf2::getYaw(tf->transform.rotation) : 0.0;
    std::vector<TargetSelectStep::Box> boxes;  // VLM 대상 선택 후보의 영상 상자
    std::vector<std::string> no_depth;          // 3D 위치 없는 탐지의 종류 (반사 필터 no_depth)
    for (const auto & o : m.objects) {
      if (stations() && o.source_label != label) {
        continue;
      }
      geometry_msgs::msg::Point pt = o.position;
      if (tf) {
        tf2::doTransform(o.position, pt, *tf);
      }
      if (!std::isfinite(pt.x) || !std::isfinite(pt.y)) {
        no_depth.push_back(o.class_name);
        continue;
      }
      // 바닥에 누운 물체는 높이로 종류를 알 수 없다 → 떨어뜨린 종류로 본다
      const std::string cls = drop_ && stations() ? drop_->cls : o.class_name;
      frame.push_back({cls, pt.x, pt.y, pt.z, o.score, wrap_angle(o.axis_yaw_rad + tf_yaw), o.length_m});
      boxes.push_back({cls, pt.x, pt.y, o.u_min, o.v_min, o.u_max, o.v_max});
    }
    if (select_obs) {
      select_step_->note_frame(rclcpp::Time(m.header.stamp), std::move(boxes), no_depth);
    }
    const bool settled = (now() - observe_since_).seconds() >= p_.observe_settle_s;
    if (!observing_ || !settled) {
      return;
    }
    if (state_ == State::SEARCH) {
      for (const auto & o : frame) {
        merger_.add(o);
      }
    } else if (state_ == State::REOBSERVE) {
      ++frames_seen_;
      if (auto hit = nearest_match(frame, target_.cls, target_.p, p_.reobserve_match_radius_m)) {
        reobs_.push_back(*hit);
      }
    } else if (state_ == State::VERIFY) {
      ++frames_seen_;
      if (nearest_match(frame, target_.cls, target_.p, p_.verify_radius_m)) {
        ++verify_hits_;
      }
    }
  }

  void start_observing()
  {
    observing_ = true;
    observe_since_ = now();
    frames_seen_ = 0;
  }

  void on_robot_description(const std::string & xml)
  {
    vla_->set_robot_description(xml);
    if (!p_.check_grasp_ik) {  // IK 검사는 안 해도 joint1 축 위치(파지점·바닥 파지 자세 계산)는 갱신
      try {
        j1x_ = recycle_kinematics::RobotModel::from_urdf_string(xml).fk(p_.base_frame, "link2").translation().x();
      } catch (const std::exception & e) {
        RCLCPP_WARN(get_logger(), "robot_description 에서 joint1 위치를 못 구함 (기본 %.3f): %s", j1x_, e.what());
      }
      return;
    }
    if (state_ != State::IDLE && state_ != State::DONE && state_ != State::CONFIG_ERROR) {
      RCLCPP_WARN(get_logger(), "실행 중 받은 /robot_description 은 무시 (IDLE/DONE 에서만 다시 검사)");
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
      if (state_ == State::CONFIG_ERROR) {
        state_ = State::IDLE;
      }
      message_ = "grasp_cell IK 검사 통과";
      RCLCPP_INFO(get_logger(), "grasp_cell IK·KeepOut 검사 통과 (%zu 클래스, ±%.3f m)", p_.classes.size(),
        p_.grasp_check_tolerance_m);
    } else {
      grasp_checked_ = false;
      state_ = State::CONFIG_ERROR;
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
  // 작업 요청 (/mission/start = 빈 Task, /mission/collect). 실행 중이면 대기열에 넣고 지금 작업 뒤에 한다.
  bool request_task(const Task & t, std::string & msg)
  {
    for (const auto & c : t.classes) {
      if (p_.find(c) == nullptr) {
        msg = "모르는 종류: " + c + " (mission.yaml classes)";
        RCLCPP_WARN(get_logger(), "작업 거부: %s", msg.c_str());
        return false;
      }
    }
    for (const auto & n : t.stations) {
      if (std::none_of(p_.stations.begin(), p_.stations.end(), [&](const StationParams & st) {return st.name == n;})) {
        msg = "모르는 구역: " + n + " (mission.yaml stations)";
        RCLCPP_WARN(get_logger(), "작업 거부: %s", msg.c_str());
        return false;
      }
    }
    // DONE 직후 대기 작업이 아직 시작되기 전(다음 tick)이면 새 요청도 대기열 뒤로 (순서 유지)
    const bool queued_ahead = state_ == State::DONE && (pending_next_ || !queue_.empty());
    if ((state_ != State::IDLE && state_ != State::DONE && state_ != State::CONFIG_ERROR) || queued_ahead) {
      queue_.push_back(t);
      msg = "대기 " + std::to_string(queue_.size()) + "번째 (" + describe(t) + ") — 지금 작업(" + describe(task_) +
        ") 이 끝나면 시작";
      RCLCPP_INFO(get_logger(), "%s", msg.c_str());
      return true;
    }
    return start_mission(t, msg);
  }

  static std::string join(const std::vector<std::string> & v, const std::string & empty)
  {
    std::string out;
    for (const auto & x : v) {
      out += (out.empty() ? "" : ",") + x;
    }
    return out.empty() ? empty : out;
  }

  static std::string describe(const Task & t)
  {
    return join(t.classes, "전부") + " @ " + join(t.stations, "모든 구역");
  }

  // 작업 시작. 성공 여부를 돌려주고 msg 에 사유
  bool start_mission(const Task & task, std::string & msg)
  {
    const std::string why = [&]() -> std::string {
        if (state_ == State::CONFIG_ERROR) {return message_;}
        if (!grasp_checked_) {return "/robot_description 을 아직 받지 못해 grasp_cell 검사 전";}
        if (state_ != State::IDLE && state_ != State::DONE) {return std::string("이미 실행 중: ") + to_string(state_);}
        if (!odom_fresh()) {return "/odom 없음";}
        if (!arm_client_->action_server_is_ready()) {return "/arm_task 액션 서버 없음";}
        if (p_.require_scan && !scan_fresh()) {return "/scan 없음 (require_scan=true)";}
        {  // 설정 위반(평가 회차의 반사 필터·detector_guard 끄기)을 실행 준비(VLA 서비스) 보다 먼저 알린다
          const RunMeta m = read_run_meta(*this);
          if (check_run_meta(m).empty()) {
            const std::string e = eval_select_violation(m.run_kind, select_step_->arena_enabled(), select_step_->detector_guard());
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
      meta_err = eval_select_violation(meta.run_kind, select_step_->arena_enabled(), select_step_->detector_guard());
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
    begin_run(task, meta);
    held_ = false;
    absent_seen_ = false;
    // 평가 회차는 VLM 대상 선택을 끌 수 없다 (vlm_select.enabled=false 여도 켬)
    select_on_ = vlm_select_required(select_step_->enabled_param(), meta.run_kind);
    if (select_on_ && !select_step_->enabled_param()) {
      RCLCPP_WARN(get_logger(), "run_kind=eval: vlm_select.enabled=false 지만 VLM 대상 선택을 켬");
    }
    clear_pending();
    cycle_ = succeeded_ = failed_ = 0;
    retries_.clear();
    task_ = task;
    only_ = task.classes;
    set_picked(false);
    clear_drop();
    drop_attempts_ = 0;
    // 작업마다 받침대 기록을 새로 (앞 작업에서 "대상 아님" 으로 넘어간 곳도 다시 간다). 지정 구역 밖은 3
    for (size_t i = 0; i < p_.stations.size(); ++i) {
      const bool in = task.stations.empty() ||
        std::find(task.stations.begin(), task.stations.end(), p_.stations[i].name) != task.stations.end();
      station_state_[i] = in ? 0 : 3;
      // 앞 작업에서 이 받침대를 봤고 요청 종류가 없었다면 다시 가지 않는다 (물품은 로봇만 옮긴다)
      if (in && !task.classes.empty() && seen_[i] && !seen_has(i, task.classes)) {
        station_state_[i] = 1;
        RCLCPP_INFO(get_logger(), "%s: 앞서 본 내용 [%s] 에 요청 종류 없음 → 가지 않음", p_.stations[i].name.c_str(),
          join(*seen_[i]).c_str());
      }
    }
    const std::string what = describe(task);
    msg = "시작 (수거 대상: " + what + "). 회차 " + run_.run_id() + ". 기록: " +
      (log_.is_open() ? log_.path() : std::string("(기록 실패)"));
    RCLCPP_INFO(get_logger(), "%s", msg.c_str());
    transition(State::SEARCH, "시작 (" + what + ")");
    publish_footprint();  // 빈손 footprint 로 시작
    return true;
  }

  // 받침대 기억 (이 노드가 뜬 동안). 관측 때 본 종류 목록, 수거하면 하나 뺀다
  bool seen_has(size_t i, const std::vector<std::string> & classes) const
  {
    if (!seen_[i]) {
      return false;
    }
    for (const auto & c : *seen_[i]) {
      if (std::find(classes.begin(), classes.end(), c) != classes.end()) {
        return true;
      }
    }
    return false;
  }

  static std::string join(const std::vector<std::string> & v)
  {
    std::string out;
    for (const auto & x : v) {
      out += (out.empty() ? "" : ",") + x;
    }
    return out.empty() ? "비어 있음" : out;
  }

  void remember_station(size_t i, const std::vector<Cluster> & cs)
  {
    const SelectParams sp = p_.select;  // 종류 필터 없이, 잡음만 거른다
    std::vector<std::string> cls;
    for (const auto & c : cs) {
      if (c.n >= sp.min_observations && c.mean_score() >= sp.min_score) {
        cls.push_back(c.cls);
      }
    }
    seen_[i] = cls;
  }

  // 이번 미션의 선택 조건 (대상 지정 수거면 그 종류만)
  SelectParams select_params() const
  {
    SelectParams s = p_.select;
    if (!only_.empty()) {
      s.classes = only_;
    }
    return s;
  }

  // 설정 지문: 받은 파라미터 파일의 sha256 과, 그 파일(심볼릭 링크면 원본)이 든 git 저장소의 commit.
  // --symlink-install 이면 share/…/mission.yaml 이 소스를 가리켜 git commit 을 얻는다. 못 구하면 "unknown".
  void take_param_snapshot()
  {
    try {
      std::string git_dir;
      for (const auto & f : param_files(*this)) {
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
  void begin_run(const Task & task, const RunMeta & meta)
  {
    Instruction ins{task.text, task.interpretation, task.source, task.classes, task.stations, task.received};
    ParamSnapshot snap = param_snapshot_;
    snap.effective_sha256 = effective_params_sha256(*this);
    snap.arena_polygon_sha256 = select_step_->polygon_sha256();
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
      meta.input_source.c_str(), task.text.c_str());
  }

  // 기록 뿌리 폴더: log_dir, 비면 $LV3_RUN_DIR, 그것도 없으면 ~/lv3_runs (vlm_verifier·say.py 와 같은 규칙)
  std::string run_root() const
  {
    if (!p_.log_dir.empty()) {
      return expand_user(p_.log_dir);
    }
    const char * env = std::getenv("LV3_RUN_DIR");
    return expand_user(env && *env ? env : "~/lv3_runs");
  }

  // 기록 파일에 한 줄 + 같은 줄을 /mission/run_log 로 (bag 에 남아 다른 팀원이 재계산할 수 있게)
  void log_line(const std::string & line, JsonlWriter * to = nullptr)
  {
    (to ? *to : log_).write_line(line);
    try {  // 종료 중(컨텍스트가 내려간 뒤)에는 발행이 실패할 수 있다. 파일 기록은 이미 했다
      std_msgs::msg::String m;
      m.data = line;
      run_log_pub_->publish(m);
    } catch (const std::exception &) {
    }
  }

public:
  // 노드 종료 (Ctrl-C·SIGTERM·소멸자): 열린 회차를 aborted (node_shutdown) 로 닫아 run_end 를 남긴다.
  // SIGKILL·전원 차단은 여기 오지 못한다 → sim/summarize.py 가 run_end 없는 run_start 를 aborted(사유 모름)로 센다.
  void end_run_on_shutdown()
  {
    try {
      if (!run_.active()) {
        return;
      }
      const std::string at = to_string(state_);
      if (cycle_open_) {
        finish_cycle(false, "node_shutdown");
      }
      const std::string j = run_.close_on_shutdown(at, now().seconds(), std::time(nullptr), cycle_, succeeded_,
          failed_);
      log_line(j);
      RCLCPP_WARN(get_logger(), "노드 종료 — 회차 %s 를 aborted (node_shutdown) 로 닫음 (%s 에서)",
        run_.run_id().c_str(), at.c_str());
    } catch (...) {
      // 종료 중에는 아무것도 던지지 않는다
    }
  }

  ~MissionManager() override { end_run_on_shutdown(); }

private:

  // /mission/intervention: 사람 개입을 지금 회차에 남긴다 (로봇은 건드리지 않음). 회차가 없으면 기록만 하고 거부.
  void on_intervention(const recycle_interfaces::srv::Intervention::Request & q,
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
    const Intervention iv{now().seconds(), wall_iso(wall), q.kind, q.reason, to_string(state_)};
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
    RCLCPP_WARN(get_logger(), "사람 개입 [%s] %s: %s (상태 %s) — 자율 성공에서 제외", run_.run_id().c_str(),
      q.kind.c_str(), q.reason.c_str(), to_string(state_));
    publish_status();
  }

  // 이전 미션 단계가 남긴 완료 표시 (정지 직후 다시 시작하면 새 미션의 첫 tick 이 이것을 소비한다)
  void clear_pending()
  {
    pending_ok_.clear();
    pending_fail_.clear();
    pending_search_done_ = false;
    pending_abort_.clear();
    nav_result_.reset();
  }

  // 정지·E-stop: 바퀴 0, 진행 중 액션 취소, IDLE. how = 회차 결과 판정용 (HELD = VLM 보류로 멈춤)
  void abort_mission(const std::string & why, RunEnd how = RunEnd::ABORTED)
  {
    select_step_->cancel();
    held_ = false;  // 보류 중 /mission/stop → IDLE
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
    clear_drop();
    abort_after_recover_.clear();
    if (picked_) {  // 든 채 멈춰도 Nav2 각가속은 빈손 값으로 (수동 주행용). picked_ 는 그대로 (다음 시작 때 초기화)
      picked_ = false;
      apply_nav_accel();
      picked_ = true;
    }
    if (state_ == State::IDLE || state_ == State::CONFIG_ERROR) {
      return;
    }
    RCLCPP_WARN(get_logger(), "미션 중단 (%s) — %s 에서", why.c_str(), to_string(state_));
    const std::string at = to_string(state_);
    close_stage(how == RunEnd::HELD ? "hold" : how == RunEnd::FAILED ? "fail" : "cancel", why);
    if (cycle_open_) {
      finish_cycle(false, why);
    }
    write_mission_end(why, how, at);
    state_ = State::IDLE;
    held_ = how == RunEnd::HELD;
    message_ = "중단: " + why;
    publish_status();
  }

  // ---------------- 출력 ----------------
  void send_cmd(double v, double w)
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

  void request_stop() { stop_left_ = p_.stop_repeat; }

  void publish_status()
  {
    recycle_interfaces::msg::MissionStatus s;
    s.header.stamp = now();
    s.state = held_ ? "HOLD" : to_string(state_);  // HOLD = VLM 보류로 멈춤 (안에서는 IDLE: 이동·팔 없음, 새 지시 받음)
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

  // ---------------- 상태 전이 ----------------
  void transition(State next, const std::string & why)
  {
    const State prev = state_;
    state_ = next;
    state_since_ = now();
    sub_ = 0;
    observing_ = false;
    pending_fail_.clear();
    message_ = why;
    RCLCPP_INFO(get_logger(), "%s → %s (%s)", to_string(prev), to_string(next), why.c_str());
    if ((next == State::IDLE || next == State::DONE) && drop_) {  // 다시 집지 못한 채 끝남 → 알리고 임시 영역 해제
      char buf[160];
      std::snprintf(buf, sizeof(buf), " / 떨어뜨린 %s 가 바닥 (%.2f, %.2f) map 근처에 남음", drop_->cls.c_str(), drop_->at.x,
        drop_->at.y);
      message_ += buf;
      RCLCPP_WARN(get_logger(), "%s", buf + 3);
      clear_drop();
    }
    if (next == State::IDLE && !queue_.empty()) {  // 실패로 멈추면 대기 작업이 나중에 저절로 시작하지 않게
      RCLCPP_WARN(get_logger(), "실패로 정지 — 대기 작업 %zu 개 취소", queue_.size());
      queue_.clear();
      pending_next_ = false;
    }
    if (next != State::IDLE && next != State::DONE && next != State::CONFIG_ERROR) {
      stage_ = StageRecord{to_string(next), now().seconds(), 0.0, "", ""};
      stage_open_ = true;
    }
    switch (next) {
      case State::SEARCH: enter_search(); break;
      case State::STANDOFF: enter_standoff(); break;
      case State::REOBSERVE: reobs_.clear(); vlm_pending_.reset(); request_stop(); break;
      case State::FINAL_MOVE: enter_final_move(); break;
      case State::PICK: enter_pick(); break;
      case State::TO_BIN: enter_to_bin(); break;
      case State::PLACE: enter_place(); break;
      case State::VERIFY: enter_verify(); break;
      case State::RECOVER: enter_recover(); break;
      case State::DONE:
        request_stop();
        if (done_by_limit_) {
          write_mission_end("사이클 한도 (max_cycles=" + std::to_string(p_.max_cycles) + ")", RunEnd::CYCLE_LIMIT,
            fail_stage_);
        } else {
          write_mission_end("목표 없음", RunEnd::DONE, fail_stage_);
        }
        pending_next_ = !queue_.empty();  // 다음 tick 에서 대기 작업 시작
        queue_retries_ = 0;
        queue_retry_at_ = steady_.now();
        break;
      default: break;
    }
    publish_status();
  }

  void close_stage(const std::string & result, const std::string & reason)
  {
    if (!stage_open_) {
      return;
    }
    stage_.end = now().seconds();
    stage_.result = result;
    stage_.reason = reason;
    record_.stages.push_back(stage_);
    stage_open_ = false;
  }

  // 현재 단계 끝. 다음 상태를 정하고 사이클 기록·재시도 처리.
  // stage: 실패 단계 이름을 상태 이름 대신 (PICK 안의 VLA 접근 = APPROACH_VLA)
  void finish(bool ok, const std::string & reason, bool target_found = true, const char * stage = nullptr)
  {
    if (state_ == State::IDLE || state_ == State::DONE || state_ == State::CONFIG_ERROR) {
      return;
    }
    motion_.clear();
    request_stop();
    const State cur = state_;
    close_stage(ok ? "ok" : "fail", reason);
    const bool vlm_rejected = vlm_rejected_;
    vlm_rejected_ = false;
    const bool unobserved = verify_unobserved_;
    verify_unobserved_ = false;
    if (!ok && cur == State::VERIFY && unobserved) {
      ++unconfirmed_;  // 관측을 못 해 완료를 판단할 수 없음 (미확인). 사이클 실패로도 센다
    }
    if (!ok) {
      RCLCPP_WARN(get_logger(), "%s 실패: %s", to_string(cur), reason.c_str());
      if (cur != State::RECOVER) {
        fail_stage_ = stage ? stage : to_string(cur);
        fail_reason_ = fail_stage_ + ": " + reason;
        if (target_valid_) {
          const int n = retries_.record_failure(target_.cls, target_.p);
          if (n > (1 << 19)) {  // retries_.exclude 로 이미 제외됨
            RCLCPP_WARN(get_logger(), "%s (%.2f, %.2f) 제외 (재시도해도 같은 이유)", target_.cls.c_str(), target_.p.x,
              target_.p.y);
            if (!vlm_rejected) {  // 갈 수 없는 자세 등으로 남김 (VLM 이 대상 아님으로 거른 것은 올바른 제외)
              ++remaining_;
            }
          } else if (n > p_.select.max_retries) {
            ++remaining_;
            RCLCPP_WARN(get_logger(), "%s (%.2f, %.2f) %d 회 실패 → 이번 미션에서 제외", target_.cls.c_str(),
              target_.p.x, target_.p.y, n);
          }
        }
      }
    }
    const bool limit = p_.max_cycles > 0 && cycle_ >= static_cast<unsigned>(p_.max_cycles);
    const State next = next_state(cur, ok, target_found, limit);
    // SEARCH 가 목표를 못 찾아 DONE 이면 "목표 없음", VERIFY·RECOVER 뒤 한도로 DONE 이면 "사이클 한도"
    done_by_limit_ = next == State::DONE && cur != State::SEARCH && limit;
    if (cur == State::VERIFY && ok) {
      finish_cycle(true, "");
    }
    if (cur == State::RECOVER) {
      if (cycle_open_) {
        finish_cycle(false, fail_reason_ + (ok ? "" : " / RECOVER: " + reason));
      }
      if (!ok) {
        write_mission_end("RECOVER 실패: " + reason, RunEnd::RECOVER_FAILED, fail_stage_);
      }
    }
    transition(next, ok ? std::string(to_string(cur)) + " 완료" : reason);
  }

  void begin_cycle(const Cluster & c)
  {
    ++cycle_;
    target_ = Target{c.cls, c.mean(), c.mean_z()};
    target_valid_ = true;
    cycle_open_ = true;
    // SEARCH 단계 기록은 record_ 에 이미 쌓여 있다 (enter_search 에서 초기화)
    record_.cycle = cycle_;
    record_.cls = c.cls;
    record_.frame = p_.odom_frame;
    record_.attempt = retries_.failures(c.cls, c.mean()) + 1;
  }

  void finish_cycle(bool success, const std::string & reason)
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
    RCLCPP_INFO(get_logger(), "사이클 %u %s (%s) %.1f s %s", cycle_, success ? "성공" : "실패", record_.cls.c_str(),
      record_.end - record_.start, reason.c_str());
  }

  // 미션(회차) 끝. stage = 실패·중단한 단계 (성공이면 무시). 회차가 이미 닫혔으면 (DONE 뒤 정지 등) 다시 닫지 않는다.
  void write_mission_end(const std::string & why, RunEnd how, const std::string & stage)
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

  // ---------------- 주기 ----------------
  void tick()
  {
    if (pending_next_ && state_ == State::DONE && steady_.now() >= queue_retry_at_) {
      tick_queue();
    }
    if (drop_ && pending_abort_.empty() && state_ != State::RECOVER && (now() - drop_since_).seconds() > p_.drop_timeout_s) {
      // 벽에 붙어 굴러간 물체 등 집을 수 없는 경우 Nav2 재시도로 시간을 끌지 않는다
      char buf[200];
      std::snprintf(buf, sizeof(buf), "떨어뜨린 %s 를 %.0f s 안에 다시 집지 못함 (바닥 (%.2f, %.2f) map 근처) — 정지. "
        "물품을 치우거나 받침대에 올리고 다시 지시해 주세요", drop_->cls.c_str(), p_.drop_timeout_s, drop_->at.x, drop_->at.y);
      RCLCPP_WARN(get_logger(), "%s", buf);
      pending_abort_ = buf;
    }
    if (!pending_abort_.empty()) {  // enter_* 안(transition 도중)에서 정한 정지
      // pending_abort_ 는 모두 자율 동작 실패 (떨어뜨린 물품 다시 집기 실패·시간 초과) → 회차 결과 fail (사람 정지 아님)
      const std::string why = pending_abort_;
      pending_abort_.clear();
      abort_mission(why, RunEnd::FAILED);
      message_ = why;
      publish_status();
      return;
    }
    if (!pending_fail_.empty()) {
      const std::string why = pending_fail_;
      pending_fail_.clear();
      finish(false, why);
    } else if (!pending_ok_.empty()) {
      const std::string why = pending_ok_;
      pending_ok_.clear();
      finish(true, why);
    }
    switch (state_) {
      case State::SEARCH: tick_search(); break;
      case State::STANDOFF: tick_move_state(); break;
      case State::REOBSERVE: tick_reobserve(); break;
      case State::FINAL_MOVE: tick_final_move(); break;
      case State::PICK: if (!tick_vla_approach()) {tick_arm("팔 작업");} break;
      case State::PLACE: tick_arm("팔 작업"); break;
      case State::TO_BIN: tick_to_bin(); break;
      case State::VERIFY: tick_verify(); break;
      case State::RECOVER: tick_recover(); break;
      default: break;
    }
    if (stop_left_ > 0) {
      send_cmd(0.0, 0.0);
      --stop_left_;
    }
  }

  // 대기 작업 시작. 시작 거부 사유(/odom·/scan·/arm_task 없음 등)는 대부분 잠깐이라 1 s 마다 다시 시도하고,
  // queue_retry_max 번 넘게 안 되면 대기 작업을 모두 버리고 사유를 상태 메시지로 알린다 (조용히 버리지 않음).
  void tick_queue()
  {
    if (queue_.empty()) {
      pending_next_ = false;
      return;
    }
    const Task t = queue_.front();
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

  double in_state() const { return (now() - state_since_).seconds(); }
  // 지금 Nav2 목표를 보낸 뒤 지난 시간. 상태 시간(in_state)으로 재면 SEARCH 에서 받침대를 여럿 건너뛸 때
  // 앞 받침대들의 시간이 쌓여 다음 목표가 곧바로 "시간 초과" 가 됐다.
  double nav_elapsed() const { return (now() - nav_sent_).seconds(); }

  // ---------------- 이동 ----------------
  struct Segment
  {
    Pose2d goal;
    bool rotate_only = false;
    double front_half_angle = 0.5;
    bool reverse = false;  // 회전 없이 후진 (reverse_step). 장애물은 뒤쪽 섹터로 본다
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
  } motion_;

  enum class MoveResult { RUNNING, DONE, FAILED };

  void start_motion(std::vector<Segment> segs)
  {
    motion_.clear();
    motion_.segs = std::move(segs);
    begin_segment();
  }

  void begin_segment()
  {
    if (!motion_.active()) {
      return;
    }
    const Segment & seg = motion_.segs[motion_.i];
    motion_.phase = seg.rotate_only || seg.reverse ? GoToPhase::ROTATE_FINAL : GoToPhase::ROTATE_TO_PATH;
    motion_.seg_since = now();
    motion_.blocked_since.reset();
    motion_.stall_ref.reset();
  }

  bool scan_fresh() const { return scan_ && (steady_.now() - scan_rx_).seconds() < p_.scan_timeout_s; }

  MoveResult tick_motion(std::string & why)
  {
    if (!motion_.active()) {
      return MoveResult::DONE;
    }
    if (!odom_fresh()) {
      why = odom_lost();
      return MoveResult::FAILED;
    }
    if ((now() - motion_.seg_since).seconds() > p_.segment_timeout_s) {
      why = "이동 시간 초과 (구간 " + std::to_string(motion_.i + 1) + ")";
      const Pose2d & g = motion_.segs[motion_.i].goal;
      RCLCPP_WARN(get_logger(), "%s: 단계 %s, 남은 거리 %.3f m, 목표 방향 오차 %.3f rad, 현재 (%.3f, %.3f, %.3f) "
        "목표 (%.3f, %.3f, %.3f) odom", why.c_str(), to_string(motion_.phase),
        std::hypot(g.x - pose_->x, g.y - pose_->y), wrap_angle(g.yaw - pose_->yaw), pose_->x, pose_->y, pose_->yaw,
        g.x, g.y, g.yaw);
      return MoveResult::FAILED;
    }
    const Segment & seg = motion_.segs[motion_.i];
    const GoToParams go = motion_params();
    const GoToStep st = seg.reverse ? reverse_step(*pose_, seg.goal, go) :
      goto_step(motion_.phase, *pose_, seg.goal, go);
    if (st.driving()) {
      double front = std::numeric_limits<double>::infinity();
      if (scan_fresh()) {  // 진행 방향 섹터 (후진이면 뒤쪽)
        front = sector_min_range(scan_->ranges, scan_->angle_min, scan_->angle_increment, scan_->range_min,
            scan_->range_max, seg.front_half_angle, p_.scan_yaw_offset_rad + (seg.reverse ? M_PI : 0.0));
      } else if (p_.require_scan) {
        why = "/scan 끊김";
        return MoveResult::FAILED;
      }
      if (front < p_.stop_distance_m) {
        request_stop();
        if (!motion_.blocked_since) {
          motion_.blocked_since = now();
          RCLCPP_WARN(get_logger(), "전방 장애물 %.2f m — 정지 후 대기", front);
        } else if ((now() - *motion_.blocked_since).seconds() > p_.obstacle_wait_s) {
          char buf[64];
          std::snprintf(buf, sizeof(buf), "전방 장애물 %.2f m (%.0f s 대기)", front, p_.obstacle_wait_s);
          why = buf;
          return MoveResult::FAILED;
        }
        return MoveResult::RUNNING;
      }
      motion_.blocked_since.reset();
      // 멈춤 감지: 직진 명령 중인데 stall_s 동안 거의 못 감
      const Vec2 here = position(*pose_);
      if (!motion_.stall_ref || distance(here, motion_.stall_ref->first) > p_.stall_move_m) {
        motion_.stall_ref = std::make_pair(here, now());
      } else if ((now() - motion_.stall_ref->second).seconds() > p_.stall_s) {
        const double left = distance(here, position(seg.goal));
        motion_.stall_ref.reset();
        if (left > p_.stall_accept_m) {
          char buf[96];
          std::snprintf(buf, sizeof(buf), "막혀 멈춤 (구간 %zu, 남은 거리 %.3f m)", motion_.i + 1, left);
          why = buf;
          return MoveResult::FAILED;
        }
        RCLCPP_WARN(get_logger(), "구간 %zu: 목표 %.3f m 앞에서 멈춤 — 도착으로 보고 다음으로", motion_.i + 1, left);
        ++motion_.i;
        if (!motion_.active()) {
          request_stop();
          return MoveResult::DONE;
        }
        begin_segment();
        return MoveResult::RUNNING;
      }
    } else {
      motion_.stall_ref.reset();
    }
    motion_.phase = st.phase;
    if (st.phase == GoToPhase::DONE) {
      ++motion_.i;
      if (!motion_.active()) {
        request_stop();
        return MoveResult::DONE;
      }
      begin_segment();
      return MoveResult::RUNNING;
    }
    send_cmd(limit_drive_accel(st.cmd.v), limit_turn_accel(st.cmd.w));
    return MoveResult::RUNNING;
  }

  void tick_move_state()
  {
    std::string why;
    switch (tick_motion(why)) {
      case MoveResult::DONE: finish(true, ""); break;
      case MoveResult::FAILED: finish(false, why); break;
      default: break;
    }
  }

  // ---------------- SEARCH ----------------
  void enter_search()
  {
    select_step_->cancel();
    merger_.clear();
    target_valid_ = false;
    cycle_open_ = false;
    record_ = CycleRecord{};
    record_.start = stage_.start;
    record_.stages.clear();
    if (stations() && drop_) {
      request_stop();
      start_drop_search();
      return;
    }
    if (stations()) {
      request_stop();
      start_station();
      return;
    }
    search_index_ = 0;
    const double step = p_.search_step_deg;
    search_positions_ = p_.search_max_deg >= 360.0 - 1e-6 ?
      static_cast<int>(std::ceil(360.0 / step - 1e-9)) :
      static_cast<int>(std::floor(p_.search_max_deg / step + 1e-9)) + 1;
    request_stop();
    start_observing();
    sub_ = 0;  // 0 = 멈춰서 관측, 1 = 회전
  }

  void tick_search()
  {
    if (!odom_fresh()) {
      finish(false, odom_lost());
      return;
    }
    if (select_step_->busy()) {  // VLM 대상 선택 응답 대기 (멈춘 채, Nav·팔 없음)
      tick_select();
      return;
    }
    if (stations() && drop_) {
      tick_drop_search();
      return;
    }
    if (stations()) {
      tick_station_search();
      return;
    }
    if (sub_ == 0) {
      if ((now() - observe_since_).seconds() < p_.search_dwell_s) {
        return;
      }
      observing_ = false;
      if (search_index_ + 1 >= search_positions_) {
        select_on_ ? begin_select() : select_and_finish();
        return;
      }
      Pose2d g = *pose_;
      g.yaw = wrap_angle(g.yaw + p_.search_step_deg * kDeg);
      start_motion({Segment{g, true, 0.0}});
      sub_ = 1;
      return;
    }
    std::string why;
    switch (tick_motion(why)) {
      case MoveResult::DONE:
        ++search_index_;
        sub_ = 0;
        start_observing();
        break;
      case MoveResult::FAILED: finish(false, why); break;
      default: break;
    }
  }

  // VLM 대상 선택 시작 (Nav 로 물품에 가기 전). 관측을 멈춘 뒤 부른다. 결과는 tick_select
  void begin_select()
  {
    TargetSelectStep::Request q;
    q.run_id = run_.run_id();
    q.instruction = run_.instruction().text;
    q.requested = only_;
    q.run_kind = run_.meta().run_kind;
    q.test_type = run_.meta().test_type;
    // 최초 판단 = 이 회차에서 아직 수거를 마친 대상이 없음 (첫 사이클이 실패한 뒤의 부재도 보류)
    q.ctx.first_selection = succeeded_ == 0;
    // stations: 지금 받침대(아직 0) 말고도 안 본 곳이 있으면 부재 때 그쪽을 본다. test_type=full 일 때만
    q.ctx.more_places = stations() && std::count(station_state_.begin(), station_state_.end(), 0) > 1;
    q.ctx.allow_next_place = stations() && q.test_type == "full";
    q.quality = select_params();
    message_ = "VLM 대상 선택 중";
    select_step_->start(merger_.clusters(), retries_, q);
  }

  void tick_select()
  {
    const auto r = select_step_->poll();
    if (!r) {
      return;
    }
    log_line(r->log_json);
    const SelectDecision & d = r->decision;
    RCLCPP_INFO(get_logger(), "VLM 대상 선택: %s — %s", to_string(d.action), d.detail.c_str());
    switch (d.action) {
      case SelectAction::GO: select_and_finish(d.cluster); break;
      case SelectAction::HOLD: hold_mission(d.hold_reason, d.detail); break;
      case SelectAction::NEXT_PLACE:
      case SelectAction::DONE:
        absent_seen_ = true;
        if (stations()) {
          station_state_[station_i_] = 1;
          start_station();
        } else {
          finish(true, d.detail, false);
        }
        break;
    }
  }

  // VLM 보류 (모호·부재·VLM 오류): 이동·팔 명령 없이 멈추고 새 지시 또는 /mission/stop 을 기다린다. 회차 결과 hold
  void hold_mission(const std::string & reason, const std::string & detail)
  {
    const std::string why = "보류(" + reason + "): " + detail;
    abort_mission(why, RunEnd::HELD);
    message_ = why + " — 이동·팔 차단, 새 지시 또는 /mission/stop 대기";
    publish_status();
  }

  void select_and_finish(std::optional<size_t> chosen = std::nullopt)
  {
    const auto & cs = merger_.clusters();
    const auto idx = chosen ? chosen : select_target(cs, *pose_, select_params(), retries_);
    std::ostringstream o;
    o << "후보 " << cs.size() << " 묶음";
    if (!idx) {
      o << ", 조건 통과 없음";
      finish(true, o.str(), false);
      return;
    }
    const Cluster & c = cs[*idx];
    begin_cycle(c);
    char buf[160];
    std::snprintf(buf, sizeof(buf), ", 선택 %s (%.3f, %.3f) n=%zu score=%.2f std=%.3f 시도 %d", c.cls.c_str(),
      c.mean().x, c.mean().y, c.n, c.mean_score(), c.std_xy(), record_.attempt);
    o << buf;
    const ClassParams * cp = p_.find(c.cls);
    if (cp == nullptr) {
      finish(false, "클래스 파라미터 없음: " + c.cls);
    } else if (cp->bin_pose.empty()) {
      // 집은 뒤 놓을 곳이 없으면 위험하므로 움직이기 전에 실패시킨다
      finish(false, c.cls + ".bin_pose 가 비어 있음 — config/mission.yaml 에 수거함 위치 [x, y, yaw] 를 측정해 넣을 것");
    } else {
      RCLCPP_INFO(get_logger(), "%s", o.str().c_str());
      finish(true, o.str());
    }
  }

  // ---------------- STANDOFF ----------------
  void enter_standoff()
  {
    if (stations()) {  // 이미 받침대 관측 자세에 있다
      pending_ok_ = "관측 자세 (" + station_ + ")";
      return;
    }
    if (!odom_fresh()) {
      pending_fail_ = odom_lost();
      return;
    }
    const Pose2d g = standoff_pose(*pose_, target_.p, p_.standoff_m);
    start_motion({Segment{g, false, p_.front_half_angle_deg * kDeg}});
  }

  // ---------------- REOBSERVE ----------------
  void tick_reobserve()
  {
    if (!observing_) {
      start_observing();
    }
    if (static_cast<int>(reobs_.size()) >= p_.reobserve_frames) {
      const auto ms = mean_std(reobs_);
      char buf[160];
      std::snprintf(buf, sizeof(buf), "평균 (%.3f, %.3f) std %.3f m (%d/%d 프레임)", ms->mean.x, ms->mean.y, ms->std,
        static_cast<int>(reobs_.size()), frames_seen_);
      if (ms->std > p_.max_position_std_m) {
        finish(false, std::string("위치 흔들림 큼: ") + buf);
        return;
      }
      target_.p = ms->mean;
      target_.z = ms->z;
      if (drop_) {  // 종류는 떨어뜨린 것으로 이미 안다 → VLM 없이. 축 방향은 프레임 평균
        std::vector<double> axes;
        for (const auto & o : reobs_) {
          axes.push_back(o.axis_yaw);
        }
        drop_axis_ = axis_mean(axes).value_or(0.0);
        drop_height_ = 2.0 * ms->z;  // 탐지 z = 바닥 + 높이/2
        const ClassParams & cp = *p_.find(target_.cls);
        if (!floor_size_ok(cp, drop_height_)) {
          finish(false, "바닥 물체 높이가 " + cp.name + " 와 다름 (" + std::to_string(drop_height_) + " m)");
          return;
        }
        // 누운 물체는 축이 프레임마다 일정해야 한다 (끝면만 보이면 주축이 90° 틀릴 수 있음 → 다른 자리에서 다시)
        const bool upright = drop_height_ > p_.drop_upright_min_height_m;
        const double consistency = axis_consistency(axes);
        if (!upright && consistency < p_.drop_axis_min_consistency) {
          finish(false, "바닥 물체 축 방향이 불확실 (일관성 " + std::to_string(consistency) + ")");
          return;
        }
        // 누운 물체는 보이는 길이가 그 종류 길이와 맞아야 한다 (끝면만 보이면 축이 90° 틀림, 다른 종류면 길이가 다름)
        double len = 0.0;
        for (const auto & o : reobs_) {
          len += o.length / static_cast<double>(reobs_.size());
        }
        if (!upright && cp.floor_length_m > 0.0 && std::abs(len - cp.floor_length_m) > p_.drop_length_tol_m) {
          char lb[128];
          std::snprintf(lb, sizeof(lb), "바닥 물체 보이는 길이 %.3f m 가 %s (%.3f m) 와 다름 — 끝면만 보였거나 다른 물품",
            len, cp.name.c_str(), cp.floor_length_m);
          finish(false, lb);
          return;
        }
        // 보이는 면의 점 평균이라 중심이 카메라 쪽으로 치우친다 → 시선 방향으로 보정
        // (누운 원통: 보이는 반원 평균 ≈ 0.8 r, 선 원통: 2r/π ≈ 0.64 r)
        const double r = 0.5 * cp.floor_grasp_width_m;
        const double back = (upright ? 0.64 : 0.8) * r;
        const double bx = target_.p.x - pose_->x, by = target_.p.y - pose_->y, bn = std::hypot(bx, by);
        if (bn > 1e-6) {
          target_.p.x += back * bx / bn;
          target_.p.y += back * by / bn;
        }
        char note[96];
        std::snprintf(note, sizeof(note), ", 축 %.0f°, 높이 %.3f m (%s)", drop_axis_ * 180 / M_PI, drop_height_,
          drop_height_ > p_.drop_upright_min_height_m ? "서 있음" : "누움");
        finish(true, std::string(buf) + note);
        return;
      }
      if (!p_.use_vlm) {
        finish(true, buf);
        return;
      }
      tick_vlm(buf);
      return;
    }
    if (in_state() > p_.reobserve_timeout_s) {
      finish(false, "재관측 프레임 부족 " + std::to_string(reobs_.size()) + "/" + std::to_string(p_.reobserve_frames) +
        " (받은 메시지 " + std::to_string(frames_seen_) + ")");
    }
  }

  // VLM 작업 대상 판단: 재관측으로 위치가 확정된 뒤 1회. 거부되면 이번 미션에서 제외한다.
  void tick_vlm(const std::string & position_note)
  {
    using CheckObject = recycle_interfaces::srv::CheckObject;
    if (!vlm_pending_) {
      if (!vlm_client_->service_is_ready()) {
        finish(false, "VLM 서비스 없음 (" + p_.vlm_service + ")");
        return;
      }
      auto req = std::make_shared<CheckObject::Request>();
      req->class_name = target_.cls;
      req->position.header.frame_id = p_.odom_frame;
      req->position.point.x = target_.p.x;
      req->position.point.y = target_.p.y;
      req->position.point.z = target_.z;
      auto sent = vlm_client_->async_send_request(req);
      vlm_request_id_ = sent.request_id;
      vlm_pending_ = sent.future.share();
      vlm_since_ = steady_.now();
      message_ = "VLM 판단 중";
      return;
    }
    if (vlm_pending_->wait_for(std::chrono::seconds(0)) != std::future_status::ready) {
      if ((steady_.now() - vlm_since_).seconds() > p_.vlm_timeout_s) {
        vlm_client_->remove_pending_request(vlm_request_id_);
        vlm_pending_.reset();
        finish(false, "VLM 응답 시간 초과");
      }
      return;
    }
    const auto res = vlm_pending_->get();
    vlm_pending_.reset();
    char note[160];
    std::snprintf(note, sizeof(note), " / VLM: %s (%.1f s)", res->answer.c_str(), res->latency_s);
    // 대상 지정 수거에서는 VLM 답이 요청 종류와 같아야 집는다 (vlm_verifier enforce 설정과 무관)
    const bool allowed = vlm_allows(res->accepted, res->answer, target_.cls, only_);
    RCLCPP_INFO(get_logger(), "VLM 판단 %s: 요청 %s, 답 %s, 원출력 %s", allowed ? "통과" : "거부",
      target_.cls.c_str(), res->answer.c_str(), res->raw_output.c_str());
    if (!allowed) {
      if (res->answer == "error") {  // 판단을 못 함 (영상·TF·Ollama 문제) → 일반 실패, 재시도 가능
        finish(false, "VLM 판단 불가: " + res->message);
        return;
      }
      retries_.exclude(target_.cls, target_.p);
      if (!only_.empty()) {
        // 대상 지정 수거: 요청한 물건이라는 확인이 안 되면 집지도, 다른 받침대로 가지도 않고 멈춰 다시 묻는다
        const std::string ask = "확인 실패: 요청 " + target_.cls + ", VLM 답 " + res->answer + " (" + station_ +
          ") — 집지 않고 정지. 다시 지시해 주세요";
        RCLCPP_WARN(get_logger(), "%s", ask.c_str());
        // 재관측 뒤 VLM 확인 불일치 = 자율 확인 실패 → 회차 결과 fail (원인은 reason·fail_stage=REOBSERVE).
        // hold 는 VLM 이 대상 선택 단계에서 보류한 경우용 (VLM SelectTarget, 다음 작업)
        abort_mission(ask, RunEnd::FAILED);
        message_ = ask;
        publish_status();
        return;
      }
      vlm_rejected_ = true;
      finish(false, "VLM 판단 거부 (" + res->message + ")" + note);
      return;
    }
    finish(true, position_note + note);
  }

  // ---------------- FINAL_MOVE ----------------
  void enter_final_move()
  {
    if (!odom_fresh()) {
      pending_fail_ = odom_lost();
      return;
    }
    const ClassParams & cp = *p_.find(target_.cls);
    Pose2d g = grasp_pose(*pose_, target_.p, cp.grasp_cell);
    final_cell_ = cp.grasp_cell;
    if (stations() && drop_) {  // 바닥에 떨어진 물체: 축이 팔 방향이 되는 자세 후보 2개, 가까운 것부터
      final_cell_ = cp.floor_grasp_cell;
      drop_cand_ = floor_grasp_poses(target_.p, drop_axis_, cp.floor_grasp_cell, j1x_);
      const Vec2 here = position(*pose_);
      std::stable_sort(drop_cand_.begin(), drop_cand_.end(), [&](const Pose2d & a, const Pose2d & b) {
          return distance(position(pre_pose(a, p_.final_pre_m)), here) < distance(position(pre_pose(b, p_.final_pre_m)), here);
        });
      drop_cand_k_ = 0;
      send_floor_candidate();
      return;
    }
    if (stations()) {  // 받침대가 로봇 왼쪽, 물체가 팔이 닿는 y 에 (받침대 가까운 면이 바퀴 밖)
      const StationParams * st = current_station();
      const auto map_odom = to_odom(Pose2d{0, 0, 0});
      if (!map_odom) {
        pending_fail_ = "map→odom TF 없음 (Nav2/AMCL)";
        return;
      }
      // 쓸 수 있는 면을 순서대로 (첫 번째 = 태그 면 = 관측 자세 쪽, 가장 트여 있음). 닿는 첫 면을 쓴다.
      // 가장 가까운 면을 고르면 벽과 받침대 사이 좁은 구석이 걸려 Nav2 가 끼었다 (Isaac).
      std::vector<double> headings = st->headings;
      if (headings.empty()) {
        headings.push_back(st->stand[2]);
      }
      const double reach = cp.grasp_reach_y_m > 0.0 ? cp.grasp_reach_y_m : p_.grasp_reach_y_m;
      std::optional<StationGrasp> best;
      double best_heading_map = 0.0;
      std::string why;
      for (const double h : headings) {
        const auto stand = to_odom(Pose2d{st->stand[0], st->stand[1], h});
        std::string w;
        const auto sg = station_grasp_pose(target_.p, position(*stand), stand->yaw, p_.stand_half_m, p_.wheel_clear_m,
          p_.grasp_y_min_m, reach, cp.grasp_depth_m, p_.grasp_x_m, &w);
        if (sg) {
          best = sg;
          best_heading_map = h;
          break;
        }
        why = w;
      }
      if (!best) {
        retries_.exclude(target_.cls, target_.p);
        pending_fail_ = why + " (모든 면)";
        return;
      }
      g = best->robot;
      final_cell_ = {p_.grasp_x_m, best->y};
      RCLCPP_INFO(get_logger(), "%s: 파지 면 %.0f°, 물체 y %.3f m", station_.c_str(), best_heading_map * 180 / M_PI,
        best->y);
      // 다른 면일 수 있으니 Nav2 로 그 면의 pre-pose 까지, 마지막은 odom 직선 (tick_final_move)
      final_goal_ = g;
      send_nav(map_pose(odom_to_map(*map_odom, pre_pose(g, p_.final_pre_m))));
      sub_ = 30;
      return;
    }
    // 물체 옆을 지나가므로 마지막 구간은 진행 방향으로 직진만 (전방 섹터 좁게)
    start_motion({
        Segment{pre_pose(g, p_.final_pre_m), false, p_.front_half_angle_deg * kDeg},
        Segment{g, false, p_.final_front_half_angle_deg * kDeg}});
  }

  void tick_final_move()
  {
    if (stations() && sub_ == 30) {  // Nav2 로 pre-pose 이동 중
      if (nav_result_) {
        const auto [ok, msg] = *nav_result_;
        nav_result_.reset();
        nav_active_ = false;
        if (!ok) {
          if (drop_ && ++drop_cand_k_ < drop_cand_.size()) {
            RCLCPP_WARN(get_logger(), "바닥 파지 자리 Nav2 실패 (%s) — 반대 방향 자리로", msg.c_str());
            send_floor_candidate();
            return;
          }
          finish(false, "파지 면 앞 Nav2 실패: " + msg);
          return;
        }
        start_motion({
            Segment{pre_pose(final_goal_, p_.final_pre_m), false, p_.front_half_angle_deg * kDeg},
            Segment{final_goal_, false, p_.final_front_half_angle_deg * kDeg}});
        sub_ = 31;
      } else if (nav_elapsed() > p_.nav2_timeout_s) {
        cancel_nav();
        if (drop_ && ++drop_cand_k_ < drop_cand_.size()) {
          RCLCPP_WARN(get_logger(), "바닥 파지 자리 Nav2 시간 초과 — 반대 방향 자리로");
          send_floor_candidate();
          return;
        }
        finish(false, "파지 면 앞 Nav2 시간 초과");
      }
      return;
    }
    std::string why;
    switch (tick_motion(why)) {
      case MoveResult::DONE: {
          const Vec2 local = to_local(*pose_, target_.p);
          const double err = distance(local, final_cell_);
          char buf[128];
          std::snprintf(buf, sizeof(buf), "물체 base (%.3f, %.3f), cell 오차 %.3f m", local.x, local.y, err);
          finish(err <= p_.final_tolerance_m, buf);
          break;
        }
      case MoveResult::FAILED: finish(false, why); break;
      default: break;
    }
  }

  // ---------------- 팔 ----------------
  void send_arm(const ArmTask::Goal & goal)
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

  void cancel_arm()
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

  void tick_arm(const char * what)
  {
    if (arm_result_) {
      const auto [ok, msg] = *arm_result_;
      arm_result_.reset();
      // PICK 이 빈손으로 끝남 (들어 올린 뒤 빠짐, 닫다가 밀어 넘어뜨림) → 받침대 옆 바닥에 떨어졌을 수 있다
      // (Isaac: 캔이 받침대 뒤 0.3~0.8 m 바닥에 누움). 바닥에 없으면 받침대 탐색으로 돌아간다
      if (!ok && state_ == State::PICK && msg.find("빈손") != std::string::npos) {
        record_drop(false);
      } else if (!ok && state_ == State::PLACE && msg.find("떨어뜨림") != std::string::npos) {
        record_drop(true);  // 수거함 앞에서 놓기 직전 빈손 (holding 감시보다 먼저 판정됨)
      }
      finish(ok, msg);
      return;
    }
    if ((now() - arm_sent_).seconds() > p_.arm_task_timeout_s) {
      cancel_arm();
      finish(false, std::string(what) + " 시간 초과");
    }
  }

  void enter_pick()
  {
    holding_seen_true_ = false;  // 이번 PICK 이 성공해야 운반 중 빈손 감시를 시작
    if (drop_) {
      enter_floor_pick();
      return;
    }
    const ClassParams & cp = *p_.find(target_.cls);
    ArmTask::Goal g;
    g.task = ArmTask::Goal::PICK;
    g.target.header.frame_id = p_.odom_frame;
    // stamp 0 = arm_task_server 가 최신 TF 로 변환 (물체는 odom 에 고정이라 시각 무관)
    // 파지점: 물체 중심에서 팔 방향 안쪽으로 grasp_inward_m (joint1 축 위치는 현재 odom 자세로 계산)
    const Vec2 j1{pose_->x + std::cos(pose_->yaw) * j1x_, pose_->y + std::sin(pose_->yaw) * j1x_};
    const Vec2 gp = stations() ? target_.p : grasp_point(cp, j1, target_.p);
    g.target.point.x = gp.x;
    g.target.point.y = gp.y;
    g.target.point.z = cp.grasp_height_m;  // odom z = 바닥 가정
    g.approach_pitch_rad = cp.approach_pitch_deg * kDeg;
    if (stations()) {  // 빈손 판정·손가락 깊이 (arm_task_server)
      g.object_width_m = cp.grasp_width_m;
      g.grasp_depth_m = cp.grasp_depth_m;
    }
    start_pick(g);
  }

  // 바닥에 떨어진 물체를 위에서. 누워 있으면 축 방향 파지점(긴 물체는 안쪽으로), 서 있으면 윗부분 가운데
  void enter_floor_pick()
  {
    ClassParams cp = *p_.find(target_.cls);
    cp.grasp_inward_m = cp.floor_grasp_inward_m;
    const bool upright = drop_height_ > p_.drop_upright_min_height_m;
    const Vec2 j1{pose_->x + std::cos(pose_->yaw) * j1x_, pose_->y + std::sin(pose_->yaw) * j1x_};
    const Vec2 gp = upright ? target_.p : grasp_point(cp, j1, target_.p);
    ArmTask::Goal g;
    g.task = ArmTask::Goal::PICK;
    g.target.header.frame_id = p_.odom_frame;
    g.target.point.x = gp.x;
    g.target.point.y = gp.y;
    g.target.point.z = upright ? std::max(cp.floor_grasp_height_m, drop_height_ - p_.drop_upright_top_m) :
      cp.floor_grasp_height_m;
    g.approach_pitch_rad = cp.floor_approach_pitch_deg * kDeg;
    // 서 있으면 윗부분(페트는 병목·뚜껑) 폭이 몸통과 달라 폭 판정이 틀린다 → "끝까지 닫힘" 기준만 (폭 0)
    g.object_width_m = upright ? 0.0 : cp.floor_grasp_width_m;
    g.grasp_depth_m = 0.0;
    RCLCPP_INFO(get_logger(), "바닥 파지 (%s): (%.3f, %.3f, %.3f) odom, 접근 %.0f°, 폭 %.3f m", upright ? "서 있음" : "누움",
      gp.x, gp.y, g.target.point.z, cp.floor_approach_pitch_deg, cp.floor_grasp_width_m);
    start_pick(g);
  }

  // ---------------- VLA 접근 (spec §7 6단계·§8-1, 클라이언트는 vla_approach.cpp) ----------------
  // PICK 앞에 VLA 접근 창. 이 회차에서 VLA 를 안 쓰면(연습 + use_vla_approach=false) 기존 계산 경로 그대로
  void start_pick(const ArmTask::Goal & g)
  {
    pick_goal_ = g;
    vla_attempt_ = 0;
    if (!vla_->use_for_run()) {
      vla_phase_ = VlaPhase::OFF;
      send_arm(g);
      return;
    }
    stage_.name = kVlaFailStage;  // 단계 기록: APPROACH_VLA → PICK
    open_vla_window();
  }

  void open_vla_window()
  {
    ++vla_attempt_;
    message_ = "VLA 접근 " + std::to_string(vla_attempt_) + "/" + std::to_string(vla_->params().policy.max_attempts);
    vla_phase_ = VlaPhase::WINDOW;
    vla_->start(pick_goal_, run_.run_id() + "-c" + std::to_string(cycle_) + "-a" + std::to_string(vla_attempt_),
      run_.instruction().text);
  }

  // VLA 접근 중이면 true. 창 결과 → (팔이 멈춘 뒤) PICK · 관측 자세로 되돌려 재시도 · 연습 대신 · 실패
  bool tick_vla_approach()
  {
    switch (vla_phase_) {
      case VlaPhase::OFF:
        return false;
      case VlaPhase::WINDOW: {
          const auto r = vla_->poll();
          if (!r) {
            return true;
          }
          vla_next_ = decide_vla_approach(r->outcome, r->reason, run_.meta().run_kind, vla_attempt_,
              vla_->params().policy);
          log_line(vla_->result_json(*r, run_.run_id(), cycle_, vla_attempt_, to_string(vla_next_.action),
            now().seconds()));
          RCLCPP_INFO(get_logger(), "%s → %s", vla_next_.reason.c_str(), to_string(vla_next_.action));
          if (vla_next_.action == ApproachAction::FAIL) {
            vla_phase_ = VlaPhase::OFF;
            finish(false, vla_next_.reason, true, kVlaFailStage);  // RECOVER 가 팔이 멈춘 뒤 HOME
            return true;
          }
          vla_phase_ = VlaPhase::SETTLE;
          return true;
        }
      case VlaPhase::SETTLE: {
          if (!vla_settled()) {
            return true;
          }
          if (vla_next_.action == ApproachAction::RETRY) {  // spec §12: 관측 자세로 돌아가 다시
            ArmTask::Goal h;
            h.task = vla_->params().retry_arm_task == "carry" ? ArmTask::Goal::CARRY : ArmTask::Goal::HOME;
            vla_phase_ = VlaPhase::RESET;
            message_ = "VLA 재시도 전 관측 자세로";
            send_arm(h);
            return true;
          }
          ArmTask::Goal g = pick_goal_;
          if (vla_next_.action == ApproachAction::FALLBACK) {  // 연습 회차만: 개입으로 남겨 자율 성공에서 뺀다
            const Intervention iv{now().seconds(), wall_iso(std::time(nullptr)), kVlaFallbackKind, vla_next_.reason,
              kVlaFailStage};
            run_.add_intervention(iv);
            log_line(run_.intervention_json(iv));
          } else {
            g.start_from_pregrasp = true;
          }
          close_stage(vla_next_.action == ApproachAction::FALLBACK ? "fallback" : "ok", vla_next_.reason);
          stage_ = StageRecord{to_string(State::PICK), now().seconds(), 0.0, "", ""};
          stage_open_ = true;
          vla_phase_ = VlaPhase::OFF;
          send_arm(g);
          return true;
        }
      case VlaPhase::RESET: {
          if (!arm_result_) {
            if ((now() - arm_sent_).seconds() > p_.arm_task_timeout_s) {
              cancel_arm();
              finish(false, "VLA 재시도 전 관측 자세 시간 초과", true, kVlaFailStage);
            }
            return true;
          }
          const auto [ok, msg] = *arm_result_;
          arm_result_.reset();
          if (!ok) {
            vla_phase_ = VlaPhase::OFF;
            finish(false, "VLA 재시도 전 관측 자세: " + msg, true, kVlaFailStage);
            return true;
          }
          open_vla_window();
          return true;
        }
    }
    return false;
  }

  // 창이 닫힌 뒤 팔이 멈췄나 (Gate arm_busy=false, 관절 속도 ≈ 0). 시간 초과면 PICK·HOME 을 보내지 않고 실패
  bool vla_settled()
  {
    std::string j;
    const Settle s = vla_->settle(run_.run_id(), &j);
    if (!j.empty()) {
      log_line(j);
    }
    if (s == Settle::TIMEOUT) {
      vla_phase_ = VlaPhase::OFF;
      const std::string why = "VLA 창 뒤 팔이 멈추지 않음 (settle_timeout_s) — 다음 팔 명령을 보내지 않음";
      // PICK 안이면 사이클 실패 (APPROACH_VLA) → RECOVER 가 다시 기다림. RECOVER 안이면 복구 실패로 정지
      finish(false, why, true, state_ == State::RECOVER ? nullptr : kVlaFailStage);
      return false;
    }
    return s == Settle::OK;
  }

  // RECOVER: VLA 창 뒤면 팔이 멈춘 다음에 HOME/CARRY (sub_ -1 = 멈춤 기다림)
  bool recover_after_vla(const ArmTask::Goal & g)
  {
    if (!vla_->settle_pending()) {
      return false;
    }
    recover_goal_ = g;
    sub_ = -1;
    return true;
  }

  void tick_recover_settle()
  {
    if (vla_settled()) {
      sub_ = 0;
      send_arm(recover_goal_);
    }
  }

  void enter_place()
  {
    ArmTask::Goal g;
    g.task = ArmTask::Goal::PLACE;
    const ClassParams & cp = *p_.find(target_.cls);
    g.place_pose = cp.place_pose;
    if (stations()) {  // 놓기 전에 아직 쥐고 있는지 (운반 중 떨어뜨림)
      g.object_width_m = cp.grasp_width_m;
      g.grasp_depth_m = cp.grasp_depth_m;
    }
    send_arm(g);
  }

  void enter_recover()
  {
    motion_.clear();
    request_stop();
    cancel_nav();
    cancel_arm();
    // 팔 서버가 빈손을 확인한 실패(놓기 전 빈손·들어 올린 뒤 빈손 등)면 더는 들고 있지 않다
    if (picked_ && (fail_reason_.find("빈손") != std::string::npos ||
      fail_reason_.find("떨어뜨림") != std::string::npos))
    {
      set_picked(false);
    }
    ArmTask::Goal g;
    // 물체를 든 채로 HOME(정면)으로 접으면 매달린 물체가 LiDAR 앞을 가린다 → 옆 운반 자세 유지
    g.task = picked_ ? ArmTask::Goal::CARRY : ArmTask::Goal::HOME;
    if (recover_after_vla(g)) {
      return;
    }
    send_arm(g);
    sub_ = 0;  // 0 = 팔 HOME, 1 = 물러나기
  }

  // 팔 HOME 이 끝난 뒤에만 바퀴를 움직인다. 목표가 카메라 시야 밖(standoff 보다 가까움)이면
  // 물체를 바라보며 standoff 거리로 물러나 다음 SEARCH 에서 다시 보이게 한다 (항상 전진 주행).
  void tick_recover()
  {
    if (sub_ == -1) {
      tick_recover_settle();
      return;
    }
    if (sub_ == 0) {
      if (!arm_result_) {
        tick_arm("팔 HOME");
        return;
      }
      const auto [ok, msg] = *arm_result_;
      arm_result_.reset();
      if (!ok) {
        finish(false, msg);
        return;
      }
      if (!abort_after_recover_.empty()) {  // 팔을 접은 뒤 멈춘다 (RECOVER 실패 → IDLE, 대기 작업 취소)
        const std::string why = abort_after_recover_;
        abort_after_recover_.clear();
        finish(false, why);
        return;
      }
      // odom 이 끊긴 채로 SEARCH 로 돌아가면 SEARCH 가 다시 odom 끊김으로 실패해 RECOVER ↔ SEARCH 를 끝없이 돈다
      // → 복구 실패로 멈춘다 (IDLE)
      if (!odom_fresh()) {
        finish(false, "팔 정리 후에도 " + odom_lost());
        return;
      }
      // 수거함 옆에서 실패하면(놓기 전 빈손 등) 왼쪽 footprint 가 수거함과 겹쳐 Nav2 가 출발하지 못했다
      // (code 6) → 정상 흐름의 VERIFY 처럼 수거함 앞 확인 자세까지 odom 으로 떨어진 뒤 SEARCH
      if (stations() && at_bin_ && target_valid_ && odom_fresh()) {
        at_bin_ = false;
        const ClassParams & cp = *p_.find(target_.cls);
        const auto g = cp.bin_verify_pose.size() == 3 ?
          to_odom(Pose2d{cp.bin_verify_pose[0], cp.bin_verify_pose[1], cp.bin_verify_pose[2]}) : std::nullopt;
        if (g) {
          start_motion({Segment{*g, false, p_.front_half_angle_deg * kDeg}});
          sub_ = 1;
          return;
        }
      }
      // 물품을 든 채 다음 받침대로 가서 또 집으려 하면 안 된다 (수거함 이동 실패 등) → 멈추고 사람에게 알림
      if (picked_ && stations()) {
        finish(false, "물품을 든 채 복구됨 (" + fail_reason_ + ") — 다음 받침대로 가지 않고 정지");
        return;
      }
      // stations 모드는 받침대·벽이 가까워 뒤로 물러나지 않는다 (다음 SEARCH 가 Nav2 로 관측 자세에 간다)
      if (!target_valid_ || stations() ||
        distance(position(*pose_), target_.p) >= p_.standoff_m - p_.go.position_tolerance)
      {
        finish(true, msg);
        return;
      }
      const Pose2d g = verify_pose(*pose_, target_.p, p_.standoff_m, 1e9);
      start_motion({Segment{g, false, p_.front_half_angle_deg * kDeg}});
      sub_ = 1;
      return;
    }
    std::string why;
    switch (tick_motion(why)) {
      case MoveResult::DONE: finish(true, stations() ? "수거함에서 물러남" : "HOME 후 목표에서 물러남"); break;
      case MoveResult::FAILED: finish(false, "물러나기 실패: " + why); break;
      default: break;
    }
  }

  // ---------------- TO_BIN ----------------
  void enter_to_bin()
  {
    nav_active_ = false;
    nav_result_.reset();
    if (drop_) {  // 바닥에서 다시 집음 → 탐색 영역 해제 (수거함 흐름은 그대로)
      RCLCPP_INFO(get_logger(), "떨어뜨린 %s 를 바닥에서 다시 집음", drop_->cls.c_str());
      clear_drop();
    }
    set_picked(true);
    at_bin_ = false;
    sub_ = 0;
    const ClassParams & cp = *p_.find(target_.cls);
    if (cp.bin_pose.size() != 3) {
      nav_result_ = std::make_pair(false, cp.name + ".bin_pose 가 비어 있음 — 수거함 위치를 측정해 넣을 것");
      return;
    }
    if (stations()) {
      // 먼저 들어온 길(pre-pose)로 똑바로 후진: 받침대 옆에서 Nav2 가 제자리 회전하면 왼쪽에 든 물품이
      // 받침대를 쳐서 빠졌다 (Isaac). 그 뒤 Nav2 로 수거함 앞 (final_pre_m 뒤) 까지, 마지막은 odom 직선.
      if (p_.pick_backout_m > 0.0 && odom_fresh()) {
        const Pose2d back{pose_->x - p_.pick_backout_m * std::cos(pose_->yaw),
          pose_->y - p_.pick_backout_m * std::sin(pose_->yaw), pose_->yaw};
        start_motion({Segment{back, false, p_.reverse_half_angle_deg * kDeg, true}});
        sub_ = 19;
        return;
      }
      send_bin_nav(cp);
      return;
    }
    geometry_msgs::msg::PoseStamped goal;
    goal.header.frame_id = p_.bin_frame;
    goal.header.stamp = now();
    goal.pose.position.x = cp.bin_pose[0];
    goal.pose.position.y = cp.bin_pose[1];
    tf2::Quaternion q;
    q.setRPY(0, 0, cp.bin_pose[2]);
    goal.pose.orientation = tf2::toMsg(q);

    if (p_.use_nav2 && nav_client_->action_server_is_ready()) {
      send_nav(goal);
      return;
    }
    if (p_.use_nav2) {
      RCLCPP_WARN(get_logger(), "use_nav2=true 이지만 %s 서버 없음 — odom 직선 이동", p_.nav2_action.c_str());
    }
    if (p_.bin_frame != p_.odom_frame) {
      try {
        const auto tf = tf_buffer_->lookupTransform(p_.odom_frame, p_.bin_frame, tf2::TimePointZero);
        geometry_msgs::msg::PoseStamped out;
        tf2::doTransform(goal, out, tf);
        goal = out;
      } catch (const tf2::TransformException & e) {
        nav_result_ = std::make_pair(false, std::string("bin_frame 변환 실패: ") + e.what());
        return;
      }
    }
    start_motion({Segment{
        Pose2d{goal.pose.position.x, goal.pose.position.y, tf2::getYaw(goal.pose.orientation)}, false,
        p_.front_half_angle_deg * kDeg}});
  }

  void send_nav(const geometry_msgs::msg::PoseStamped & pose)
  {
    const unsigned seq = ++nav_seq_;
    nav_active_ = true;
    nav_sent_ = now();
    NavigateToPose::Goal g;
    g.pose = pose;
    rclcpp_action::Client<NavigateToPose>::SendGoalOptions o;
    o.goal_response_callback = [this, seq](rclcpp_action::ClientGoalHandle<NavigateToPose>::SharedPtr gh) {
        if (seq != nav_seq_) {
          if (gh) {
            nav_client_->async_cancel_goal(gh);
          }
          return;
        }
        if (!gh) {
          nav_result_ = std::make_pair(false, std::string("Nav2 goal 거부"));
        }
        nav_gh_ = gh;
      };
    o.result_callback = [this, seq](const rclcpp_action::ClientGoalHandle<NavigateToPose>::WrappedResult & r) {
        if (seq != nav_seq_) {
          return;
        }
        nav_gh_.reset();
        nav_result_ = std::make_pair(r.code == rclcpp_action::ResultCode::SUCCEEDED,
          "Nav2 code " + std::to_string(static_cast<int>(r.code)));
      };
    nav_client_->async_send_goal(g, o);
  }

  void cancel_nav()
  {
    ++nav_seq_;
    nav_active_ = false;
    if (nav_gh_) {
      nav_client_->async_cancel_goal(nav_gh_);
      nav_gh_.reset();
    }
  }

  void send_bin_nav(const ClassParams & cp)
  {
    const Pose2d b{cp.bin_pose[0], cp.bin_pose[1], cp.bin_pose[2]};
    const auto & a = cp.bin_approach_pose;
    send_nav(map_pose(a.size() == 3 ? Pose2d{a[0], a[1], a[2]} : pre_pose(b, p_.final_pre_m)));
    sub_ = 20;
  }

  void tick_to_bin()
  {
    if (check_drop()) {
      return;
    }
    if (stations() && sub_ == 19) {  // 받침대에서 후진
      std::string why;
      switch (tick_motion(why)) {
        case MoveResult::DONE: send_bin_nav(*p_.find(target_.cls)); break;
        case MoveResult::FAILED: finish(false, "받침대에서 후진 실패: " + why); break;
        default: break;
      }
      return;
    }
    if (stations() && sub_ == 20 && nav_result_) {
      const auto [ok, msg] = *nav_result_;
      nav_result_.reset();
      nav_active_ = false;
      if (!ok) {
        finish(false, "수거함 앞 Nav2 실패: " + msg);
        return;
      }
      sub_ = 22;
      start_relocalize();
      return;
    }
    if (stations() && sub_ == 22) {  // 수거함 위치(map)로 odom 직선 목표를 만들기 전에 위치를 다시 맞춘다
      if (!tick_relocalize()) {
        return;
      }
      const ClassParams & cp = *p_.find(target_.cls);
      const auto g = to_odom(Pose2d{cp.bin_pose[0], cp.bin_pose[1], cp.bin_pose[2]});
      if (!g) {
        finish(false, "map→odom TF 없음");
        return;
      }
      start_motion({Segment{*g, false, p_.final_front_half_angle_deg * kDeg}});
      at_bin_ = true;
      sub_ = 21;
      return;
    }
    if (nav_result_) {
      const auto [ok, msg] = *nav_result_;
      nav_result_.reset();
      nav_active_ = false;
      finish(ok, msg);
      return;
    }
    if (nav_active_) {
      if (nav_elapsed() > p_.nav2_timeout_s) {
        cancel_nav();
        finish(false, "Nav2 시간 초과");
      }
      return;
    }
    tick_move_state();
  }

  // ---------------- Nav2 footprint ----------------
  void publish_footprint()
  {
    if (footprint_pubs_.empty() || state_ == State::IDLE || state_ == State::CONFIG_ERROR) {
      return;  // 미션 밖에서는 launch 기본값 (넓은 쪽) 을 건드리지 않음
    }
    const auto & f = picked_ ? p_.footprint_carry : p_.footprint_empty;
    geometry_msgs::msg::Polygon poly;
    for (size_t i = 0; i + 1 < f.size(); i += 2) {
      geometry_msgs::msg::Point32 pt;
      pt.x = static_cast<float>(f[i]);
      pt.y = static_cast<float>(f[i + 1]);
      poly.points.push_back(pt);
    }
    for (const auto & pub : footprint_pubs_) {
      pub->publish(poly);
    }
    publish_speed_limit();
    apply_nav_accel();
  }

  void publish_speed_limit()
  {
    if (speed_limit_pub_) {  // 든 동안 Nav2(MPPI) 속도도 같은 비율로. 0 = 제한 없음
      nav2_msgs::msg::SpeedLimit lim;
      lim.percentage = true;
      lim.speed_limit = picked_ && p_.carry_speed_scale < 1.0 ? 100.0 * p_.carry_speed_scale : 0.0;
      speed_limit_pub_->publish(lim);
    }
  }

  // 바닥 물체 높이가 떨어뜨린 종류의 누운 높이(폭) 또는 선 높이와 맞는지
  bool floor_size_ok(const ClassParams & c, double h) const
  {
    const bool lying = std::abs(h - c.floor_grasp_width_m) <= p_.drop_size_tol_m;
    const bool upright = c.floor_upright_height_m > 0.0 && std::abs(h - c.floor_upright_height_m) <= p_.drop_size_tol_m;
    return lying || upright;
  }

  // 든 동안 Nav2 MPPI 가속(az_max, ax_max, ax_min)을 낮추고 빈손이면 되돌린다.
  // 실패·Nav2 늦게 뜸은 footprint 타이머(2 s)가 다시 시도
  void apply_nav_accel()
  {
    if (!nav_param_client_) {
      return;
    }
    if (nav_accel_pending_) {  // 응답이 안 오면(controller_server 재시작 등) 5 s 뒤 다시
      if ((steady_.now() - nav_accel_since_).seconds() < 5.0) {
        return;
      }
      nav_accel_pending_ = false;
    }
    if (!nav_param_client_->service_is_ready()) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000, "%s 파라미터 서비스 없음 — 운반 중 가속 미적용",
        p_.nav_controller_node.c_str());
      return;
    }
    std::vector<std::string> unread;  // 빈손 값은 launch 가 준 현재 값 (운영자가 인자로 바꿨을 수 있음)
    for (const auto & a : nav_accels_) {
      if (!a.base) {
        unread.push_back(a.name);
      }
    }
    if (!unread.empty()) {
      nav_accel_pending_ = true;
      nav_accel_since_ = steady_.now();
      nav_param_client_->get_parameters(unread,
        [this, unread](std::shared_future<std::vector<rclcpp::Parameter>> f) {
          nav_accel_pending_ = false;
          const auto v = f.get();
          for (size_t k = 0; k < unread.size(); ++k) {
            for (auto & a : nav_accels_) {
              if (a.name != unread[k]) {
                continue;
              }
              a.base = k < v.size() && v[k].get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE ?
                v[k].as_double() : a.fallback;
              RCLCPP_INFO(get_logger(), "Nav2 %s 빈손 값 %.2f", a.name.c_str(), *a.base);
            }
          }
          apply_nav_accel();
        });
      return;
    }
    std::vector<rclcpp::Parameter> want;
    bool same = true;
    for (const auto & a : nav_accels_) {
      const double w = picked_ ? a.carry : *a.base;
      want.emplace_back(a.name, w);
      same = same && a.set && *a.set == w;
    }
    // 빈손 값은 바뀔 때 한 번만, 운반 값은 2 s 마다 다시 (controller_server 가 재시작돼 yaml 값으로 돌아갔을 수 있음)
    if (!picked_ && same) {
      return;
    }
    nav_accel_pending_ = true;
    nav_accel_since_ = steady_.now();
    nav_param_client_->set_parameters(want,
      [this, want](std::shared_future<std::vector<rcl_interfaces::msg::SetParametersResult>> f) {
        nav_accel_pending_ = false;
        const auto r = f.get();
        bool any = false;
        for (size_t k = 0; k < want.size() && k < nav_accels_.size(); ++k) {
          auto & a = nav_accels_[k];
          const double w = want[k].as_double();
          if (k < r.size() && r[k].successful) {
            if (!a.set || *a.set != w) {
              RCLCPP_INFO(get_logger(), "Nav2 %s = %.2f (%s)", a.name.c_str(), w, picked_ ? "운반 중" : "빈손");
            }
            a.set = w;
            any = true;
          } else {
            RCLCPP_WARN(get_logger(), "Nav2 %s 설정 실패: %s", a.name.c_str(),
              k < r.size() ? r[k].reason.c_str() : "응답 없음");
          }
        }
        if (any) {
          publish_speed_limit();  // MPPI 가 파라미터 갱신 때 속도 제한을 되돌릴 수 있어 다시 보냄
        }
      });
  }

  // 든 동안 odom 회전 명령의 변화율 제한 (제자리 회전 시작·멈춤 때 물품에 걸리는 충격을 줄인다). 정지 명령은 제한 없음
  double limit_turn_accel(double w) const
  {
    if (!picked_ || p_.carry_angular_accel_rps2 <= 0.0) {
      return w;
    }
    const double dw = p_.carry_angular_accel_rps2 / p_.control_rate_hz;
    return std::clamp(w, last_w_ - dw, last_w_ + dw);
  }

  // 든 동안 odom 직진 명령의 증가율 제한 (출발 때 물품에 걸리는 충격). 줄이는 쪽·정지는 제한 없음 (목표를 넘지 않게)
  double limit_drive_accel(double v) const
  {
    if (!picked_ || p_.carry_linear_accel_mps2 <= 0.0) {
      return v;
    }
    if (v * last_v_ < 0.0) {  // 방향이 바뀌면 한 주기 0 을 거친다 (줄이는 쪽이라 제한 없음)
      return 0.0;
    }
    if (std::abs(v) <= std::abs(last_v_)) {
      return v;
    }
    const double dv = p_.carry_linear_accel_mps2 / p_.control_rate_hz;
    return std::clamp(v, last_v_ - dv, last_v_ + dv);
  }

  // odom 직선·회전 이동 한계. 물품을 든 동안은 carry_speed_scale 만큼 느리게
  GoToParams motion_params() const
  {
    GoToParams g = p_.go;
    if (picked_) {
      g.max_linear *= p_.carry_speed_scale;
      g.max_angular *= p_.carry_speed_scale;
      g.min_linear = std::min(g.min_linear, g.max_linear);
      g.min_angular = std::min(g.min_angular, g.max_angular);
    }
    return g;
  }

  void set_picked(bool picked)
  {
    const bool changed = picked != picked_;
    picked_ = picked;
    if (changed) {
      publish_footprint();
    }
  }

  // ---------------- AMCL 재보정 ----------------
  // 멈춘 채 /request_nomotion_update 를 0.3 s 마다 불러 AMCL 이 지금 스캔으로 다시 맞추게 한다.
  void start_relocalize()
  {
    request_stop();
    reloc_since_ = now();
    reloc_last_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
  }

  // true = 끝남 (끔·서비스 없음 포함)
  bool tick_relocalize()
  {
    if (p_.relocalize_s <= 0.0 || !reloc_client_->service_is_ready()) {
      return true;
    }
    if ((now() - reloc_since_).seconds() >= p_.relocalize_s) {
      return true;
    }
    send_cmd(0.0, 0.0);
    if ((now() - reloc_last_).seconds() >= 0.3) {
      reloc_last_ = now();
      reloc_client_->async_send_request(std::make_shared<std_srvs::srv::Empty::Request>());
    }
    return false;
  }

  // ---------------- 운반 중 떨어뜨림 ----------------
  // 이번 PICK 뒤 holding 이 true 였다가 false 가 되면 떨어뜨린 것. 손끝 위치(map)를 기록하고 RECOVER 로
  // (사유에 "떨어뜨림" → 빈손 footprint·속도). stations 모드는 다음 SEARCH 가 그 주변 바닥을 찾는다.
  bool check_drop()
  {
    if (!p_.drop_recover || !picked_ || !holding_seen_true_ || !holding_ || *holding_) {
      return false;
    }
    holding_seen_true_ = false;
    char buf[160];
    if (const auto at = record_drop(true)) {
      std::snprintf(buf, sizeof(buf), "운반 중 떨어뜨림 (그리퍼 빈손 감지, 손끝 map (%.2f, %.2f))", at->x, at->y);
    } else {
      std::snprintf(buf, sizeof(buf), "운반 중 떨어뜨림 (그리퍼 빈손 감지)");
    }
    cancel_nav();
    finish(false, buf);
    return true;
  }

  // 지금 손끝 위치(map)를 떨어뜨린 곳으로 기록 (stations 모드: 다음 SEARCH 가 그 주변 바닥부터 찾는다).
  // certain = 운반·놓기 중 낙하 (확실). false = PICK 빈손 (받침대 위에 그대로일 수도 있음 → 정지 사유로 쓰지 않음)
  std::optional<Vec2> record_drop(bool certain)
  {
    if (!p_.drop_recover || !floor_pub_) {
      return std::nullopt;
    }
    std::optional<Vec2> at;
    try {
      const auto tf = tf_buffer_->lookupTransform(p_.map_frame, p_.ee_frame, tf2::TimePointZero);
      at = Vec2{tf.transform.translation.x, tf.transform.translation.y};
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN(get_logger(), "떨어뜨린 위치 TF 실패 (%s→%s): %s", p_.map_frame.c_str(), p_.ee_frame.c_str(), e.what());
    }
    if (stations() && target_valid_) {
      if (!at) {  // 바닥 어딘가에 물품이 있는데 위치를 모른다 → 팔 정리 뒤 멈추고 사람을 부른다
        if (certain) {
          abort_after_recover_ = target_.cls + " 를 떨어뜨렸는데 위치를 모름 (TF) — 정지. 바닥의 물품을 치우고 다시 지시해 주세요";
        }
      } else if (floor_refind_) {
        if (!drop_) {
          drop_attempts_ = 0;  // 새로 떨어뜨림
          drop_since_ = now();
        }
        drop_ = DropInfo{target_.cls, *at, certain};
        RCLCPP_WARN(get_logger(), "%s 떨어뜨림 — 손끝 map (%.2f, %.2f) 주변 바닥을 찾는다", target_.cls.c_str(), at->x, at->y);
      } else {
        char buf[200];
        std::snprintf(buf, sizeof(buf), "%s 를 떨어뜨림 (손끝 map (%.2f, %.2f) 근처 바닥) — 바닥 다시 집기 꺼짐, 정지. "
          "물품을 치우고 다시 지시해 주세요", target_.cls.c_str(), at->x, at->y);
        if (certain) {
          abort_after_recover_ = buf;
        }
      }
    }
    return at;
  }

  void clear_drop()
  {
    drop_.reset();
    drop_cand_.clear();
    if (floor_pub_) {
      std_msgs::msg::String m;  // 빈 문자열 = 임시 바닥 영역 해제
      floor_pub_->publish(m);
    }
  }

  // 떨어진 곳 주변을 임시 바닥 영역으로 등록하고, 그곳을 바라볼 수 있는 자리(가까운 순)로 Nav2
  void start_drop_search()
  {
    merger_.clear();
    if (++drop_attempts_ > p_.drop_max_attempts) {
      char buf[200];
      std::snprintf(buf, sizeof(buf), "떨어뜨린 %s 를 바닥 (%.2f, %.2f) map 에서 %d 번 시도해도 다시 집지 못함 — 정지. "
        "물품을 받침대에 다시 올리고 다시 지시해 주세요", drop_->cls.c_str(), drop_->at.x, drop_->at.y, p_.drop_max_attempts);
      RCLCPP_WARN(get_logger(), "%s", buf);
      pending_abort_ = buf;
      return;
    }
    std_msgs::msg::String region;
    char spec[160];
    std::snprintf(spec, sizeof(spec), "%s:floor:%.4f,%.4f,0,%.3f,%.3f,0", kDropRegion.c_str(), drop_->at.x, drop_->at.y,
      p_.drop_search_half_m, p_.drop_search_half_m);
    region.data = spec;
    floor_pub_->publish(region);
    const auto map_odom = to_odom(Pose2d{0, 0, 0});
    const Pose2d robot_map = map_odom && pose_ ? odom_to_map(*map_odom, *pose_) : Pose2d{drop_->at.x, drop_->at.y, 0};
    drop_obs_ = observe_poses_around(drop_->at, p_.drop_observe_dist_m, p_.drop_observe_poses, robot_map);
    // 두 번째 시도부터는 둘레 90° 돌아간 자리부터 (앞 시도에서 끝면만 보여 축이 불확실했을 수 있음)
    const std::size_t shift = static_cast<std::size_t>(drop_attempts_ - 1) * drop_obs_.size() / 4;
    std::rotate(drop_obs_.begin(), drop_obs_.begin() + static_cast<long>(shift % drop_obs_.size()), drop_obs_.end());
    drop_obs_k_ = 0;
    drop_tries_ = 0;
    RCLCPP_INFO(get_logger(), "떨어뜨린 %s 찾기 (시도 %d/%d): 영역 %s", drop_->cls.c_str(), drop_attempts_,
      p_.drop_max_attempts, spec);
    go_drop_observe();
  }

  void go_drop_observe()
  {
    if ((drop_obs_k_ >= drop_obs_.size() || drop_tries_ >= p_.drop_observe_tries) && drop_->certain) {
      // 운반 중 떨어진 것이 확실한데 주변에 없다 → 굴러갔다 (Isaac: 누운 캔이 1.1 m 굴러감). 바닥에 두고 다니지 않게 정지
      char buf[220];
      std::snprintf(buf, sizeof(buf), "떨어뜨린 %s 를 바닥 (%.2f, %.2f) map 주변 %.1f m 안에서 못 찾음 — 굴러갔을 수 있음. "
        "정지. 물품을 치우거나 받침대에 올리고 다시 지시해 주세요", drop_->cls.c_str(), drop_->at.x, drop_->at.y,
        p_.drop_search_half_m);
      RCLCPP_WARN(get_logger(), "%s", buf);
      pending_abort_ = buf;
      return;
    }
    if (drop_obs_k_ >= drop_obs_.size() || drop_tries_ >= p_.drop_observe_tries) {
      // PICK 빈손이었고 바닥에 없다 → 받침대 위에 그대로일 수 있으니 평소 받침대 탐색으로 (이 SEARCH 안에서 이어서)
      RCLCPP_WARN(get_logger(), "떨어뜨린 %s 를 바닥에서 못 찾음 (관측 %d 곳, 후보 자리 %zu 곳) — 받침대 탐색으로",
        drop_->cls.c_str(), drop_tries_, drop_obs_k_);
      clear_drop();
      drop_attempts_ = 0;
      merger_.clear();
      start_station();
      return;
    }
    nav_result_.reset();
    send_nav(map_pose(drop_obs_[drop_obs_k_]));
    message_ = "떨어뜨린 물품 찾으러 이동";
    sub_ = 40;
  }

  void tick_drop_search()
  {
    if (sub_ == 40) {  // Nav2 로 관측 자리
      if (nav_result_) {
        const auto [ok, msg] = *nav_result_;
        nav_result_.reset();
        nav_active_ = false;
        if (!ok) {
          RCLCPP_WARN(get_logger(), "떨어뜨림 관측 자리 %zu 로 갈 수 없음 (%s) — 다음 자리", drop_obs_k_ + 1, msg.c_str());
          ++drop_obs_k_;
          go_drop_observe();
          return;
        }
        sub_ = 41;
        start_relocalize();
      } else if (nav_elapsed() > std::min(p_.nav2_timeout_s, p_.drop_nav_timeout_s)) {
        RCLCPP_WARN(get_logger(), "떨어뜨림 관측 자리 %zu Nav2 시간 초과 — 다음 자리", drop_obs_k_ + 1);
        cancel_nav();
        request_stop();
        ++drop_obs_k_;
        go_drop_observe();
      }
      return;
    }
    if (sub_ == 41) {
      if (tick_relocalize()) {
        sub_ = 42;
        merger_.clear();
        start_observing();
      }
      return;
    }
    if ((now() - observe_since_).seconds() < p_.drop_dwell_s) {
      return;
    }
    observing_ = false;
    ++drop_tries_;
    const auto at = to_odom(Pose2d{drop_->at.x, drop_->at.y, 0.0});
    const Vec2 ref = at ? position(*at) : position(*pose_);
    const auto & cs = merger_.clusters();
    std::optional<std::size_t> best;
    const ClassParams & cp = *p_.find(drop_->cls);
    for (std::size_t i = 0; i < cs.size(); ++i) {
      if (cs[i].n < p_.select.min_observations) {
        continue;
      }
      // 떨어뜨린 물품 크기와 맞는 것만 (지도에 없는 장애물 옆면·벽 등은 버림)
      const double h = 2.0 * cs[i].mean_z();
      if (!floor_size_ok(cp, h)) {
        RCLCPP_INFO(get_logger(), "바닥 후보 (%.3f, %.3f) 높이 %.3f m — %s 크기와 달라 버림", cs[i].mean().x, cs[i].mean().y, h,
          cp.name.c_str());
        continue;
      }
      if (!best || distance(cs[i].mean(), ref) < distance(cs[*best].mean(), ref)) {
        best = i;
      }
    }
    if (!best) {
      RCLCPP_INFO(get_logger(), "떨어뜨림 관측 자리 %zu: 바닥 물체 없음 (묶음 %zu)", drop_obs_k_ + 1, cs.size());
      ++drop_obs_k_;
      go_drop_observe();
      return;
    }
    const Cluster & c = cs[*best];
    begin_cycle(c);
    char buf[160];
    std::snprintf(buf, sizeof(buf), "바닥에서 찾음: %s (%.3f, %.3f) odom n=%zu, 떨어진 곳에서 %.2f m", c.cls.c_str(),
      c.mean().x, c.mean().y, c.n, distance(c.mean(), ref));
    RCLCPP_INFO(get_logger(), "%s", buf);
    finish(true, buf);
  }

  void send_floor_candidate()
  {
    const auto map_odom = to_odom(Pose2d{0, 0, 0});
    if (!map_odom) {
      pending_fail_ = "map→odom TF 없음 (Nav2/AMCL)";
      return;
    }
    final_goal_ = drop_cand_[drop_cand_k_];
    RCLCPP_INFO(get_logger(), "바닥 파지 자리 %zu/%zu: odom (%.3f, %.3f, %.0f°)", drop_cand_k_ + 1, drop_cand_.size(),
      final_goal_.x, final_goal_.y, final_goal_.yaw * 180 / M_PI);
    send_nav(map_pose(odom_to_map(*map_odom, pre_pose(final_goal_, p_.final_pre_m))));
    sub_ = 30;
  }

  // odom 자세 → map 자세. map_odom = map 원점의 odom 자세 (to_odom({0,0,0}))
  static Pose2d odom_to_map(const Pose2d & map_odom, const Pose2d & p)
  {
    const double c = std::cos(map_odom.yaw), s = std::sin(map_odom.yaw);
    const double dx = p.x - map_odom.x, dy = p.y - map_odom.y;
    return {c * dx + s * dy, -s * dx + c * dy, wrap_angle(p.yaw - map_odom.yaw)};
  }

  // ---------------- stations 모드 ----------------
  bool stations() const { return p_.mode == "stations"; }

  const StationParams * current_station() const
  {
    for (const auto & st : p_.stations) {
      if (st.name == station_) {
        return &st;
      }
    }
    return nullptr;
  }

  geometry_msgs::msg::PoseStamped map_pose(const Pose2d & p) const
  {
    geometry_msgs::msg::PoseStamped g;
    g.header.frame_id = p_.map_frame;
    g.header.stamp = now();
    g.pose.position.x = p.x;
    g.pose.position.y = p.y;
    tf2::Quaternion q;
    q.setRPY(0, 0, p.yaw);
    g.pose.orientation = tf2::toMsg(q);
    return g;
  }

  // map 자세 → odom 자세 (최신 TF). AMCL 이 map→odom 을 낸다.
  std::optional<Pose2d> to_odom(const Pose2d & p) const
  {
    try {
      const auto tf = tf_buffer_->lookupTransform(p_.odom_frame, p_.map_frame, tf2::TimePointZero);
      geometry_msgs::msg::PoseStamped out;
      tf2::doTransform(map_pose(p), out, tf);
      return Pose2d{out.pose.position.x, out.pose.position.y, tf2::getYaw(out.pose.orientation)};
    } catch (const tf2::TransformException &) {
      return std::nullopt;
    }
  }

  // 남은 받침대 중 현재 위치에서 가장 가까운 곳(Nav2 경로 길이, 없으면 직선)으로. 없으면 SEARCH 를 "목표 없음" 으로 끝낸다.
  void start_station()
  {
    merger_.clear();
    rank_idx_.clear();
    for (size_t i = 0; i < p_.stations.size(); ++i) {
      if (station_state_[i] == 0) {
        rank_idx_.push_back(i);
      }
    }
    if (rank_idx_.empty()) {
      station_.clear();
      pending_search_done_ = true;
      return;
    }
    if (!only_.empty()) {  // 앞서 요청 종류를 본 받침대가 있으면 거기부터 (나머지는 그다음에)
      std::vector<size_t> known;
      for (const size_t i : rank_idx_) {
        if (seen_has(i, only_)) {
          known.push_back(i);
        }
      }
      if (!known.empty() && known.size() < rank_idx_.size()) {
        RCLCPP_INFO(get_logger(), "앞서 %s 를 본 받침대 %zu 곳부터", join(only_).c_str(), known.size());
        rank_idx_ = known;
      }
    }
    rank_len_.assign(rank_idx_.size(), std::nullopt);
    rank_line_.assign(rank_idx_.size(), 0.0);
    for (size_t k = 0; k < rank_idx_.size(); ++k) {
      const auto & o = p_.stations[rank_idx_[k]].observe_pose;
      const auto g = to_odom(Pose2d{o[0], o[1], o[2]});
      rank_line_[k] = g && pose_ ? distance(position(*pose_), position(*g)) : static_cast<double>(k);
    }
    rank_done_ = 0;
    rank_since_ = steady_.now();
    const unsigned seq = ++rank_seq_;
    sub_ = 9;
    if (rank_idx_.size() == 1 || !path_client_->action_server_is_ready()) {
      rank_done_ = rank_idx_.size();  // 경로 계획 없이 직선거리로
      return;
    }
    send_rank_request(0, seq);
  }

  // 받침대 k 까지 경로 계획. planner_server 는 새 요청이 오면 앞 요청을 취소하므로 하나씩 차례로 보낸다
  void send_rank_request(size_t k, unsigned seq)
  {
    if (seq != rank_seq_ || k >= rank_idx_.size()) {
      return;
    }
    const auto & o = p_.stations[rank_idx_[k]].observe_pose;
    ComputePathToPose::Goal g;
    g.goal = map_pose(Pose2d{o[0], o[1], o[2]});
    g.use_start = false;  // 현재 위치에서
    rclcpp_action::Client<ComputePathToPose>::SendGoalOptions opt;
    opt.goal_response_callback = [this, seq, k](rclcpp_action::ClientGoalHandle<ComputePathToPose>::SharedPtr gh) {
        if (!gh && seq == rank_seq_) {
          ++rank_done_;
          send_rank_request(k + 1, seq);
        }
      };
    opt.result_callback = [this, seq, k](const rclcpp_action::ClientGoalHandle<ComputePathToPose>::WrappedResult & r) {
        if (seq != rank_seq_) {return;}
        if (r.code == rclcpp_action::ResultCode::SUCCEEDED && r.result && !r.result->path.poses.empty()) {
          std::vector<Vec2> pts;
          for (const auto & ps : r.result->path.poses) {
            pts.push_back({ps.pose.position.x, ps.pose.position.y});
          }
          rank_len_[k] = path_length(pts);
        }
        ++rank_done_;
        send_rank_request(k + 1, seq);
      };
    path_client_->async_send_goal(g, opt);
  }

  // 경로 길이가 다 오면(또는 시간 초과) 가장 가까운 받침대로 Nav2
  void tick_station_rank()
  {
    if (rank_done_ < rank_idx_.size() && (steady_.now() - rank_since_).seconds() < p_.rank_timeout_s) {
      return;
    }
    ++rank_seq_;  // 늦게 오는 결과 무시
    const auto k = nearest_station(rank_len_, rank_line_);
    std::ostringstream order;
    order.precision(2);
    order << std::fixed;
    for (size_t j = 0; j < rank_idx_.size(); ++j) {
      order << (j ? ", " : "") << p_.stations[rank_idx_[j]].name << " ";
      if (rank_len_[j]) {
        order << *rank_len_[j] << " m";
      } else {
        order << "직선 " << rank_line_[j] << " m";
      }
    }
    RCLCPP_INFO(get_logger(), "다음 받침대: %s (경로 길이: %s)", p_.stations[rank_idx_[*k]].name.c_str(),
      order.str().c_str());
    go_station(rank_idx_[*k]);
  }

  void go_station(size_t i)
  {
    station_i_ = i;
    const StationParams & st = p_.stations[i];
    station_ = st.name;
    nav_result_.reset();
    send_nav(map_pose(Pose2d{st.observe_pose[0], st.observe_pose[1], st.observe_pose[2]}));
    message_ = st.name + " 로 이동";
    RCLCPP_INFO(get_logger(), "%s 관측 자세로 Nav2", st.name.c_str());
    sub_ = 10;
  }

  void tick_station_search()
  {
    if (pending_search_done_) {
      pending_search_done_ = false;
      if (select_on_ && absent_seen_ && succeeded_ == 0) {  // 부재로 넘긴 받침대만 있고 고른 적 없음 → 최초 판단 부재
        hold_mission("absent", "남은 받침대 없음, VLM 이 지시에 맞는 물품을 찾지 못함");
        return;
      }
      finish(true, "모든 받침대 확인", false);
      return;
    }
    if (sub_ == 9) {  // 받침대 순서 정하는 중
      tick_station_rank();
      return;
    }
    if (sub_ == 10) {  // Nav2 이동 중
      if (nav_result_) {
        const auto [ok, msg] = *nav_result_;
        nav_result_.reset();
        nav_active_ = false;
        if (!ok) {
          // 길이 막혔다 (장애물 등). 충돌하지 않도록 멈춘 채 이 받침대를 건너뛴다
          request_stop();
          station_state_[station_i_] = 2;
          RCLCPP_WARN(get_logger(), "%s 로 갈 수 없음 (%s) — 정지 후 건너뜀", station_.c_str(), msg.c_str());
          record_.stages.push_back(StageRecord{"NAV_" + station_, now().seconds(), now().seconds(), "fail", msg});
          start_station();
          return;
        }
        sub_ = 12;
        start_relocalize();
      } else if (nav_elapsed() > p_.nav2_timeout_s) {
        cancel_nav();
        request_stop();
        station_state_[station_i_] = 2;
        RCLCPP_WARN(get_logger(), "%s Nav2 시간 초과 — 정지 후 건너뜀", station_.c_str());
        start_station();
      }
      return;
    }
    if (sub_ == 12) {  // 받침대 영역이 map 기준이라 관측 전에 위치를 다시 맞춘다
      if (tick_relocalize()) {
        sub_ = 11;
        start_observing();
      }
      return;
    }
    if ((now() - observe_since_).seconds() < p_.search_dwell_s) {
      return;
    }
    observing_ = false;
    const auto & cs = merger_.clusters();
    remember_station(station_i_, cs);
    if (select_on_) {
      begin_select();
      return;
    }
    const auto idx = select_target(cs, *pose_, select_params(), retries_);
    if (!idx) {
      std::string seen;
      for (const auto & c : cs) {
        seen += (seen.empty() ? "" : ",") + c.cls;
      }
      RCLCPP_INFO(get_logger(), "%s: 집을 물품 없음 (보인 것 %zu 묶음%s%s)", station_.c_str(), cs.size(),
        seen.empty() ? "" : ": ", seen.c_str());
      station_state_[station_i_] = 1;
      start_station();
      return;
    }
    select_and_finish();
  }

  void on_bin_objects(const recycle_interfaces::msg::DetectedObjectArray & m)
  {
    if (!stations() || state_ != State::VERIFY || sub_ != 1 || !target_valid_) {
      return;
    }
    if ((now() - observe_since_).seconds() < p_.observe_settle_s) {
      return;
    }
    const ClassParams & cp = *p_.find(target_.cls);
    ++bin_frames_;
    for (const auto & o : m.objects) {
      if (o.source_label == cp.bin_region) {
        ++bin_hits_;
        break;
      }
    }
  }

  // ---------------- VERIFY ----------------
  void enter_verify()
  {
    verify_hits_ = 0;
    set_picked(false);
    if (!odom_fresh()) {
      pending_fail_ = odom_lost();
      return;
    }
    if (stations()) {  // 수거함 안을 볼 수 있는 자세로 가서 수거함 영역 탐지로 확인
      const ClassParams & cp = *p_.find(target_.cls);
      const auto g = cp.bin_verify_pose.size() == 3 ?
        to_odom(Pose2d{cp.bin_verify_pose[0], cp.bin_verify_pose[1], cp.bin_verify_pose[2]}) : std::nullopt;
      if (!g) {
        pending_fail_ = cp.name + ".bin_verify_pose 없음 또는 map→odom TF 없음";
        return;
      }
      bin_hits_ = bin_frames_ = 0;
      start_motion({Segment{*g, false, p_.front_half_angle_deg * kDeg}});
      sub_ = 0;
      return;
    }
    const Pose2d g = verify_pose(*pose_, target_.p, p_.verify_min_distance_m, p_.verify_max_distance_m);
    const bool rotate_only = distance(position(*pose_), position(g)) < p_.go.position_tolerance;
    start_motion({Segment{g, rotate_only, p_.front_half_angle_deg * kDeg}});
    sub_ = 0;  // 0 = 이동, 1 = 관측
  }

  void tick_verify()
  {
    if (sub_ == 0) {
      std::string why;
      switch (tick_motion(why)) {
        case MoveResult::DONE:
          at_bin_ = false;
          sub_ = stations() ? 2 : 1;  // stations: 수거함 영역(map) 을 보기 전에 위치를 다시 맞춘다
          if (sub_ == 2) {
            start_relocalize();
            break;
          }
          verify_hits_ = 0;
          start_observing();
          verify_since_ = now();
          break;
        case MoveResult::FAILED: finish(false, why); break;
        default: break;
      }
      return;
    }
    if (sub_ == 2) {
      if (tick_relocalize()) {
        sub_ = 1;
        bin_hits_ = bin_frames_ = 0;
        start_observing();
        verify_since_ = now();
      }
      return;
    }
    if (stations()) {
      if (bin_frames_ >= p_.verify_frames) {
        const std::string r = std::to_string(bin_hits_) + "/" + std::to_string(bin_frames_) + " 프레임에서 수거함 안에 보임";
        // 잡음으로 통과하지 않게 과반 프레임에서 보여야 성공
        if (bin_hits_ >= p_.verify_min_hits && 2 * bin_hits_ > bin_frames_) {
          if (const StationParams * st = current_station()) {
            const size_t i = st - p_.stations.data();
            station_state_[i] = 1;  // 이 받침대 완료
            if (seen_[i]) {  // 기억에서 수거한 것 하나 빼기
              auto & v = *seen_[i];
              const auto it = std::find(v.begin(), v.end(), target_.cls);
              if (it != v.end()) {
                v.erase(it);
              }
            }
          }
          drop_attempts_ = 0;
          finish(true, r);
        } else {
          finish(false, "수거함 안에 물체가 안 보임 (" + r + ")");
        }
      } else if ((now() - verify_since_).seconds() > p_.verify_timeout_s) {
        verify_unobserved_ = true;
        finish(false, "수거함 확인 프레임 부족 " + std::to_string(bin_frames_) + "/" + std::to_string(p_.verify_frames));
      }
      return;
    }
    if (frames_seen_ >= p_.verify_frames) {
      const std::string r = std::to_string(verify_hits_) + "/" + std::to_string(frames_seen_) + " 프레임에서 원위치에 보임";
      if (verify_hits_ >= p_.verify_min_hits) {
        finish(false, "물체가 아직 원위치에 있음 (" + r + ")");
      } else {
        finish(true, r);
      }
      return;
    }
    if ((now() - verify_since_).seconds() > p_.verify_timeout_s) {
      verify_unobserved_ = true;
      finish(false, "확인 프레임 부족 " + std::to_string(frames_seen_) + "/" + std::to_string(p_.verify_frames));
    }
  }

  // ---------------- 멤버 ----------------
  struct Target
  {
    std::string cls;
    Vec2 p;
    double z = 0.0;
  };

  MissionParams p_;
  rclcpp::Clock steady_;
  State state_ = State::IDLE;
  rclcpp::Time state_since_{0, 0, RCL_ROS_TIME};  // 동작 시간은 ROS 시계 (시뮬레이션 시간 기준)
  int sub_ = 0;
  std::string message_;
  std::string pending_fail_;  // enter_* 에서 바로 실패할 때, 다음 tick 에서 finish(false)
  bool grasp_checked_ = false;

  std::optional<Pose2d> pose_;
  rclcpp::Time odom_rx_{0, 0, RCL_STEADY_TIME};
  sensor_msgs::msg::LaserScan::ConstSharedPtr scan_;
  rclcpp::Time scan_rx_{0, 0, RCL_STEADY_TIME};

  bool observing_ = false;
  rclcpp::Time observe_since_{0, 0, RCL_ROS_TIME};  // 동작 시간은 ROS 시계 (시뮬레이션 시간 기준)
  int frames_seen_ = 0;
  std::vector<Observation> reobs_;
  int verify_hits_ = 0;
  rclcpp::Time verify_since_{0, 0, RCL_ROS_TIME};  // 동작 시간은 ROS 시계 (시뮬레이션 시간 기준)
  int search_index_ = 0;
  int search_positions_ = 1;

  Target target_;
  bool target_valid_ = false;
  RetryBook retries_;
  ObservationMerger merger_;

  unsigned cycle_ = 0, succeeded_ = 0, failed_ = 0;
  bool cycle_open_ = false;
  CycleRecord record_;
  StageRecord stage_;
  bool stage_open_ = false;
  std::string fail_reason_;
  std::string fail_stage_;      // 마지막으로 실패한 단계 (회차 결과의 fail_stage)
  std::unique_ptr<VlaApproach> vla_;  // PICK 앞 VLA 접근 (vla_approach.cpp)
  ArmTask::Goal pick_goal_;           // VLA 접근 뒤 보낼 PICK
  int vla_attempt_ = 0;
  enum class VlaPhase { OFF, WINDOW, SETTLE, RESET } vla_phase_ = VlaPhase::OFF;  // 창 → 멈춤 확인 → (재시도: 관측 자세)
  ApproachDecision vla_next_;
  ArmTask::Goal recover_goal_;        // RECOVER: VLA 창 뒤 멈춤 확인 후 보낼 HOME/CARRY
  unsigned remaining_ = 0;      // 이번 회차에서 재시도 한도·갈 수 없음으로 남긴 목표 수 (회차 결과 판정)
  unsigned unconfirmed_ = 0;    // VERIFY 에서 관측을 못 해 (프레임 부족·시간 초과) 실패한 사이클 수
  bool verify_unobserved_ = false;  // 다음 finish(false) 가 VERIFY 관측 불가
  JsonlWriter orphan_log_;      // 회차 밖 개입 (log_dir/no_run/interventions.jsonl)
  bool vlm_rejected_ = false;
  std::unique_ptr<TargetSelectStep> select_step_;
  bool select_on_ = false;     // 이 회차에서 VLM 대상 선택을 쓰나 (eval 은 항상)
  bool held_ = false;          // VLM 보류로 멈춤 (/mission/status state=HOLD)
  bool absent_seen_ = false;   // 이 회차에서 VLM 이 부재로 넘긴 곳이 있음
  bool done_by_limit_ = false;  // 이번 DONE 이 max_cycles 때문 (회차 결과 cycle_limit)
  ParamSnapshot param_snapshot_;  // 시작 때 읽은 파라미터 파일 sha256·git commit (effective 는 회차마다)   // 다음 finish(false) 가 VLM 의 "대상 아님" 거부 (올바른 제외, 포기로 세지 않음)
  RunRecorder run_;
  JsonlWriter log_;

  int stop_left_ = 0;
  double last_w_ = 0.0;  // 마지막으로 보낸 회전 명령 (운반 중 각가속 제한)
  std::shared_ptr<rclcpp::AsyncParametersClient> nav_param_client_;
  double last_v_ = 0.0;  // 마지막으로 보낸 직진 명령 (운반 중 직진 가속 제한)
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
  bool floor_refind_ = true;           // 떨어뜨린 물품을 바닥에서 다시 집기 (floor_* 설정이 있을 때)

  unsigned arm_seq_ = 0;
  rclcpp::Time arm_sent_{0, 0, RCL_ROS_TIME};  // 동작 시간은 ROS 시계 (시뮬레이션 시간 기준)
  std::optional<std::pair<bool, std::string>> arm_result_;
  rclcpp_action::ClientGoalHandle<ArmTask>::SharedPtr arm_gh_;
  unsigned nav_seq_ = 0;
  bool nav_active_ = false;
  std::optional<std::pair<bool, std::string>> nav_result_;
  rclcpp_action::ClientGoalHandle<NavigateToPose>::SharedPtr nav_gh_;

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
  rclcpp::Subscription<recycle_interfaces::msg::DetectedObjectArray>::SharedPtr objects_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr desc_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_;
  rclcpp::Service<Trigger>::SharedPtr start_srv_, stop_srv_;
  rclcpp::Service<recycle_interfaces::srv::Collect>::SharedPtr collect_srv_;
  rclcpp::Service<recycle_interfaces::srv::Intervention>::SharedPtr intervention_srv_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr instruction_pub_, run_log_pub_;
  std::vector<std::string> only_;  // 대상 지정 수거 종류 (비면 전부)
  rclcpp::Client<std_srvs::srv::Empty>::SharedPtr reloc_client_;
  std::vector<rclcpp::Publisher<geometry_msgs::msg::Polygon>::SharedPtr> footprint_pubs_;
  rclcpp::Publisher<nav2_msgs::msg::SpeedLimit>::SharedPtr speed_limit_pub_;
  rclcpp::TimerBase::SharedPtr footprint_timer_;
  rclcpp::Time nav_sent_{0, 0, RCL_ROS_TIME};
  bool at_bin_ = false;  // 수거함 옆 (stations: odom 직선으로 붙은 뒤 ~ VERIFY 로 떠날 때까지)
  rclcpp::Time reloc_since_{0, 0, RCL_ROS_TIME};
  rclcpp::Time reloc_last_{0, 0, RCL_ROS_TIME};
  rclcpp_action::Client<ArmTask>::SharedPtr arm_client_;
  rclcpp::Client<recycle_interfaces::srv::CheckObject>::SharedPtr vlm_client_;
  std::optional<rclcpp::Client<recycle_interfaces::srv::CheckObject>::SharedFuture> vlm_pending_;
  rclcpp::Time vlm_since_{0, 0, RCL_STEADY_TIME};
  int64_t vlm_request_id_ = 0;
  double j1x_ = -0.08;  // base_footprint 기준 joint1 축 x (robot_description 에서 갱신)
  // stations 모드
  std::vector<std::optional<std::vector<std::string>>> seen_;  // 받침대별 마지막 관측 종류 (모르면 nullopt)
  std::vector<int> station_state_;  // 0 대기, 1 완료(비었거나 처리함), 2 갈 수 없음, 3 이번 작업 구역 아님
  // 받침대 순서 (start_station → tick_station_rank)
  rclcpp_action::Client<ComputePathToPose>::SharedPtr path_client_;
  std::vector<size_t> rank_idx_;
  std::vector<std::optional<double>> rank_len_;
  std::vector<double> rank_line_;
  size_t rank_done_ = 0;
  unsigned rank_seq_ = 0;
  rclcpp::Time rank_since_{0, 0, RCL_STEADY_TIME};
  // 작업 대기열 (/mission/collect, /mission/start)
  Task task_;
  std::deque<Task> queue_;
  bool pending_next_ = false;
  static constexpr int kQueueRetryMax = 10;  // 대기 작업 시작 재시도 (1 s 간격)
  int queue_retries_ = 0;
  rclcpp::Time queue_retry_at_{0, 0, RCL_STEADY_TIME};
  size_t station_i_ = 0;
  std::string station_;
  bool pending_search_done_ = false;
  bool picked_ = false;             // 물체를 들고 있음 (RECOVER 때 HOME 대신 CARRY)
  // 운반 중 떨어뜨림
  struct DropInfo
  {
    std::string cls;
    Vec2 at;               // 빈손을 감지한 순간 손끝 위치 (map)
    bool certain = true;   // 운반·놓기 중 낙하 (false = PICK 빈손, 받침대 위에 그대로일 수도 있음)
  };
  inline static const std::string kDropRegion = "Drop";  // region_item_detector 임시 바닥 영역 이름
  std::optional<DropInfo> drop_;
  int drop_attempts_ = 0;           // 떨어뜨린 물품 찾기·집기 시도 (VERIFY 성공·새 작업에서 0)
  std::vector<Pose2d> drop_obs_;    // 관측 자리 후보 (map)
  std::size_t drop_obs_k_ = 0;
  int drop_tries_ = 0;
  std::vector<Pose2d> drop_cand_;   // 바닥 파지 자세 후보 (odom)
  std::size_t drop_cand_k_ = 0;
  double drop_axis_ = 0.0;          // 물체 축 (odom)
  double drop_height_ = 0.0;
  rclcpp::Time drop_since_{0, 0, RCL_ROS_TIME};  // 떨어뜨린 시각 (복구 전체 시간 상한)
  std::optional<bool> holding_;
  bool holding_seen_true_ = false;  // 이번 PICK 뒤 holding=true 를 받음
  std::string pending_abort_;
  std::string abort_after_recover_;  // RECOVER 에서 팔을 접은 뒤 멈출 사유
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr holding_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr floor_pub_;
  Vec2 final_cell_;
  Pose2d final_goal_;
  int bin_hits_ = 0, bin_frames_ = 0;
  std::string pending_ok_;
  rclcpp::Subscription<recycle_interfaces::msg::DetectedObjectArray>::SharedPtr bin_sub_;
  rclcpp_action::Client<NavigateToPose>::SharedPtr nav_client_;
  rclcpp::TimerBase::SharedPtr control_timer_, status_timer_, hb_timer_;
};

}  // namespace recycle_mission

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int rc = 0;
  try {
    auto node = std::make_shared<recycle_mission::MissionManager>();
    rclcpp::spin(node);
    node->end_run_on_shutdown();  // Ctrl-C·SIGTERM 로 spin 이 끝남 → 열린 회차를 aborted 로 닫는다
  } catch (const std::exception & e) {
    std::fprintf(stderr, "mission_manager 종료: %s\n", e.what());
    rc = 1;
  }
  rclcpp::shutdown();
  return rc;
}

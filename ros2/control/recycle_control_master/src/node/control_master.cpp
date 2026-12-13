#include "node/control_master.hpp"

#include <cmath>
#include <cstdio>

#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/utils.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include "recycle_kinematics/robot_model.hpp"
#include "shared/arm_client.hpp"
#include "shared/base_motion.hpp"
#include "drive/carry_guard.hpp"
#include "drive/drive_server.hpp"
#include "drive/nav_client.hpp"
#include "pick/pick_server.hpp"
#include "place/place_server.hpp"
#include "recover/recover_server.hpp"

namespace recycle_mission
{

namespace
{
ControlParams load(ControlMaster & n)
{
  try {
    return declare_control_params(n);
  } catch (const std::exception & e) {
    RCLCPP_FATAL(n.get_logger(), "파라미터 오류: %s", e.what());
    throw;
  }
}
}  // namespace

ControlMaster::ControlMaster(const rclcpp::NodeOptions & options)
: Node("control_master", options), p_(load(*this)),
  interlock_(p_.interlock_still_s, p_.interlock_linear_mps, p_.interlock_angular_rps)
{
  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
  tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
  try {
    vla_ = std::make_unique<VlaApproach>(*this, *tf_buffer_, declare_vla_approach(*this));
  } catch (const std::exception & e) {
    RCLCPP_FATAL(get_logger(), "파라미터 오류: %s", e.what());
    throw;
  }
  motion_ = std::make_unique<BaseMotion>(*this);  // /cmd_vel 유일 발행자 (R1)
  nav_ = std::make_unique<NavClient>(*this);
  arm_ = std::make_unique<ArmClient>(*this);
  carry_ = std::make_unique<CarryGuard>(*this);
  drive_ = std::make_unique<DriveServer>(*this, kDriveAction);
  pick_ = std::make_unique<PickServer>(*this, kPickAction);
  place_ = std::make_unique<PlaceServer>(*this, kPlaceAction);
  recover_ = std::make_unique<RecoverServer>(*this, kRecoverAction);

  hb_pub_ = create_publisher<std_msgs::msg::Empty>("/safety/heartbeat", 10);
  status_pub_ = create_publisher<recycle_interfaces::msg::ControlStatus>(kControlStatusTopic, 10);
  run_log_pub_ = create_publisher<std_msgs::msg::String>(kControlRunLogTopic, rclcpp::QoS(50).reliable());
  action_buzzer_ = declare_parameter<bool>("action_buzzer", false);
  buzzer_pub_ = create_publisher<std_msgs::msg::UInt8>("/recycle/buzzer", rclcpp::QoS(10).reliable());
  odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
    "/odom", rclcpp::SensorDataQoS(), [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {on_odom(*m);});
  scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
    "/scan", rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::LaserScan::ConstSharedPtr m) {
      scan_ = m;
      scan_rx_ = steady_.now();
    });
  if (!p_.holding_topic.empty()) {
    holding_sub_ = create_subscription<std_msgs::msg::Bool>(
      p_.holding_topic, rclcpp::QoS(1).reliable().transient_local(), [this](std_msgs::msg::Bool::ConstSharedPtr m) {
        holding_ = m->data;
        carry_->set_carrying(m->data);
      });
  }
  // R4: E-stop 을 다른 Master 를 거치지 않고 직접 받는다
  estop_sub_ = create_subscription<std_msgs::msg::Bool>(
    "/safety/estop", 10, [this](std_msgs::msg::Bool::ConstSharedPtr m) {on_estop(m->data);});
  gate_sub_ = create_subscription<recycle_interfaces::msg::SafetyStatus>(
    "/safety/status", 10, [this](recycle_interfaces::msg::SafetyStatus::ConstSharedPtr m) {
      // Gate 가 latch 를 풀었으면 (/safety/reset) 새 goal 을 다시 받는다. 방금 건 E-stop 과 엇갈린 상태는 무시 (1 s)
      if (estop_ && !m->estop_latched && (steady_.now() - estop_at_).seconds() > 1.0) {
        estop_ = false;
        RCLCPP_WARN(get_logger(), "E-stop 해제 (Safety Gate) — 새 goal 을 받는다 (이전 goal 은 재개하지 않음)");
        publish_status();
      }
    });
  // R5·R6: mission 생존 신호
  mission_sub_ = create_subscription<recycle_interfaces::msg::MissionStatus>(
    "/mission/status", 10,
    [this](recycle_interfaces::msg::MissionStatus::ConstSharedPtr m) {on_mission_status(*m);});
  desc_sub_ = create_subscription<std_msgs::msg::String>(
    "/robot_description", rclcpp::QoS(1).transient_local().reliable(),
    [this](std_msgs::msg::String::ConstSharedPtr m) {on_robot_description(m->data);});

  using std::chrono::duration;
  control_timer_ = create_wall_timer(duration<double>(1.0 / p_.control_rate_hz), [this] {tick();});
  if (p_.publish_heartbeat) {
    // R5: mission 이 살아 있을 때만 (lease). Gate require_heartbeat 면 끊기는 순간 Gate 가 멈춘다
    hb_timer_ = create_wall_timer(duration<double>(1.0 / p_.heartbeat_rate_hz), [this] {
          if (mission_alive()) {
            hb_pub_->publish(std_msgs::msg::Empty());
          }
        });
  }
  status_timer_ = create_wall_timer(std::chrono::milliseconds(250), [this] {publish_status();});
  RCLCPP_INFO(get_logger(), "control_master 준비: %s · %s · %s · %s. 선속 ≤ %.2f m/s, 각속 ≤ %.2f rad/s, 제어 %.0f Hz, "
    "heartbeat %s (mission lease %.1f s), 인터록 정지 %.2f s", kDriveAction, kPickAction, kPlaceAction, kRecoverAction,
    p_.go.max_linear, p_.go.max_angular, p_.control_rate_hz, p_.publish_heartbeat ? "켬" : "끔", p_.mission_lease_s,
    p_.interlock_still_s);
}

ControlMaster::~ControlMaster()
{
  try {  // 노드가 내려갈 때 바퀴 0 (컨텍스트가 이미 내려갔으면 발행은 실패한다)
    if (rclcpp::ok(get_node_base_interface()->get_context())) {
      motion_->send_cmd(0.0, 0.0);
    }
  } catch (...) {
  }
}

// ---------------- 입력 ----------------
void ControlMaster::on_odom(const nav_msgs::msg::Odometry & m)
{
  pose_ = Pose2d{m.pose.pose.position.x, m.pose.pose.position.y, tf2::getYaw(m.pose.pose.orientation)};
  odom_rx_ = steady_.now();
  if (trail_.empty() || std::hypot(pose_->x - trail_.back().x, pose_->y - trail_.back().y) > 0.03) {
    trail_.push_back(*pose_);
    if (trail_.size() > 40) {trail_.pop_front();}
  }
  interlock_.on_odom(m.twist.twist.linear.x, m.twist.twist.angular.z, odom_rx_.seconds());
}

bool ControlMaster::odom_fresh(double max_age_s) const
{
  return pose_ && (steady_.now() - odom_rx_).seconds() < (max_age_s > 0.0 ? max_age_s : p_.odom_timeout_s);
}

std::string ControlMaster::odom_lost() const
{
  if (!pose_) {
    return "odom 끊김 (받은 적 없음)";
  }
  char buf[64];
  std::snprintf(buf, sizeof(buf), "odom 끊김 (마지막 수신 %.2f s 전)", (steady_.now() - odom_rx_).seconds());
  return buf;
}

bool ControlMaster::scan_fresh() const
{
  return scan_ && (steady_.now() - scan_rx_).seconds() < p_.scan_timeout_s;
}

double ControlMaster::still_for() const
{
  return interlock_.still_for(steady_.now().seconds());
}

bool ControlMaster::arm_motion_allowed() const
{
  return odom_fresh() && !motion_->commanding() && interlock_.still(steady_.now().seconds());
}

std::optional<std::string> ControlMaster::arm_phase_base_motion() const
{
  if (!Interlock::uses_arm(interlock_.active()) || !(arm_->busy() || vla_->active())) {
    return std::nullopt;  // 팔 단계가 아님 (Pick 정렬·Recover 물러나기는 control 이 바퀴를 움직인다)
  }
  if (!interlock_.odom_moving()) {
    return std::nullopt;
  }
  char buf[200];
  std::snprintf(buf, sizeof(buf), "인터록: %s 팔 단계 중 차체가 움직임 (odom v %.3f m/s, w %.3f rad/s > 정지 임계 %.3f·%.3f)",
    Interlock::name(interlock_.active()), interlock_.odom_v(), interlock_.odom_w(), p_.interlock_linear_mps,
    p_.interlock_angular_rps);
  return std::string(buf);
}

std::optional<std::string> ControlMaster::wheels_blocked() const
{
  if (arm_->busy()) {
    return std::string("팔 작업 중");
  }
  if (vla_->active()) {
    return std::string("VLA 창 열림");
  }
  if (vla_->settle_pending()) {
    return std::string("VLA 창 뒤 팔 멈춤 확인 전");
  }
  return std::nullopt;
}

void ControlMaster::on_robot_description(const std::string & xml)
{
  vla_->set_robot_description(xml);
  try {
    j1x_ = recycle_kinematics::RobotModel::from_urdf_string(xml).fk(p_.base_frame, "link2").translation().x();
  } catch (const std::exception & e) {
    RCLCPP_WARN(get_logger(), "robot_description 에서 joint1 위치를 못 구함 (기본 %.3f): %s", j1x_, e.what());
  }
}

void ControlMaster::on_mission_status(const recycle_interfaces::msg::MissionStatus & m)
{
  status_rx_ = steady_.now();
  status_seen_ = true;
  status_run_active_ = m.run_active;
  status_run_id_ = m.run_id;
  update_mission_active();
  if (m.run_active && m.run_id != run_id_) {
    run_id_ = m.run_id;
    vla_->refresh_arm_params();  // 회차마다 arm_task_server 값을 다시 읽는다 (VLA pre-grasp 목표)
  }
}

// R4: E-stop → Nav2·팔·VLA 취소, 바퀴 0, 활성 goal abort. 해제는 Safety Gate /safety/reset (/safety/status
// estop_latched=false) 만 — /safety/estop false 는 무시한다 (Gate latch 가 걸린 채 control 만 풀리지 않게). 해제 뒤에도 재개 없음
void ControlMaster::on_estop(bool on)
{
  if (!on) {
    if (estop_) {
      RCLCPP_WARN(get_logger(), "/safety/estop false 수신 — 무시 (해제는 Safety Gate /safety/reset 만)");
    }
    return;
  }
  const bool first = !estop_;
  estop_ = true;
  estop_at_ = steady_.now();
  if (first) {
    RCLCPP_ERROR(get_logger(), "E-stop 수신 — 바퀴 0, Nav2·팔·VLA 취소, 활성 goal abort");
  }
  halt("E-stop");
  abort_active(Code::SAFETY_STOP, "E-stop (/safety/estop)");
  publish_status();
}

// footprint·Nav2 가속의 "회차 진행 중" (상태 문자열 비교 대신): mission 생존 신호 (lease) 가 살아 있고, 회차가 열려 있고
// (MissionStatus.run_active), 이 control 이 그 회차의 goal 을 받은 뒤. 회차가 닫히면 (완료·보류·정지·오류) 빈손 Nav2 가속으로,
// mission 이 죽으면 (lease 만료) 바로 끝 (나누기 전 footprint_active 와 달리 COMPLETE 뒤에는 이어지지 않음)
void ControlMaster::update_mission_active()
{
  carry_->set_mission_active(mission_alive() && status_run_active_ && !goal_run_id_.empty() &&
    goal_run_id_ == status_run_id_);
}

void ControlMaster::note_goal_run(const std::string & run_id)
{
  goal_run_id_ = run_id;
  update_mission_active();
}

void ControlMaster::publish_record(const std::string & line)
{
  std_msgs::msg::String m;
  m.data = line;
  run_log_pub_->publish(m);
}

bool ControlMaster::mission_alive() const
{
  return status_seen_ && (steady_.now() - status_rx_).seconds() <= p_.mission_lease_s;
}

// ---------------- 정지·받기 ----------------
void ControlMaster::halt(const std::string & why)
{
  motion_->clear();
  motion_->stop_now();  // 하위 취소를 기다리지 않고 바로 0 (R7)
  nav_->cancel();
  arm_->cancel();
  vla_->cancel(why);
}

void ControlMaster::abort_active(uint16_t code, const std::string & why)
{
  drive_->abort_now(code, why);
  pick_->abort_now(code, why);
  place_->abort_now(code, why);
  recover_->abort_now(code, why);
}

std::pair<uint16_t, std::string> ControlMaster::admit(Interlock::Kind k) const
{
  if (estop_) {
    return {Code::SAFETY_STOP, "E-stop 이 걸려 있음 (Safety Gate /safety/reset 뒤 새 goal)"};
  }
  if (!mission_alive()) {
    return {Code::LEASE_EXPIRED, "mission 생존 신호 (/mission/status) 없음"};
  }
  return interlock_.admit(k);
}

void ControlMaster::note_reject(uint16_t code, const std::string & reason, const std::string & action, uint32_t seq,
  const std::string & run_id)
{
  last_reject_code_ = code;
  last_reject_reason_ = reason;
  last_reject_action_ = action;
  last_reject_seq_ = seq;
  last_reject_run_id_ = run_id;
  ++reject_count_;
  RCLCPP_WARN(get_logger(), "REJECT [code %u] %s", code, reason.c_str());
  publish_status();
}

std::optional<std::string> ControlMaster::lease_expired(const rclcpp::Time & accepted_steady, double lease_s) const
{
  const rclcpp::Time ref = status_seen_ && status_rx_ > accepted_steady ? status_rx_ : accepted_steady;
  const double age = (steady_.now() - ref).seconds();
  if (age <= lease_s) {
    return std::nullopt;
  }
  char buf[160];
  std::snprintf(buf, sizeof(buf), "mission 생존 신호 (/mission/status) 가 %.1f s 없음 (lease %.1f s) — lease 만료", age,
    lease_s);
  return std::string(buf);
}

recycle_interfaces::msg::StepTrace ControlMaster::trace(const std::string & name, const rclcpp::Time & start,
  const std::string & outcome, const std::string & note) const
{
  recycle_interfaces::msg::StepTrace s;
  s.name = name;
  s.start = start;
  s.end = now();
  s.outcome = outcome;
  s.note = note;
  return s;
}

// ---------------- 좌표 ----------------
geometry_msgs::msg::PoseStamped ControlMaster::stamped(const std::string & frame, const Pose2d & p) const
{
  geometry_msgs::msg::PoseStamped g;
  g.header.frame_id = frame;
  g.header.stamp = now();
  g.pose.position.x = p.x;
  g.pose.position.y = p.y;
  tf2::Quaternion q;
  q.setRPY(0, 0, p.yaw);
  g.pose.orientation = tf2::toMsg(q);
  return g;
}

// frame 자세 → odom 자세 (최신 TF). map 이면 AMCL 이 map→odom 을 낸다.
std::optional<Pose2d> ControlMaster::to_odom(const std::string & frame, const Pose2d & p) const
{
  if (frame == p_.odom_frame) {
    return p;
  }
  try {
    const auto tf = tf_buffer_->lookupTransform(p_.odom_frame, frame, tf2::TimePointZero);
    geometry_msgs::msg::PoseStamped out;
    tf2::doTransform(stamped(frame, p), out, tf);
    return Pose2d{out.pose.position.x, out.pose.position.y, tf2::getYaw(out.pose.orientation)};
  } catch (const tf2::TransformException &) {
    return std::nullopt;
  }
}

// ---------------- 주기 ----------------
void ControlMaster::tick()
{
  const bool alive = mission_alive();
  if (alive_ && !alive) {  // R5: mission 생존 신호 끊김 → 모두 멈춤 (heartbeat 도 hb_timer_ 에서 멈춤)
    const double age = (steady_.now() - status_rx_).seconds();
    char buf[160];
    std::snprintf(buf, sizeof(buf), "mission 생존 신호 (/mission/status) 가 %.1f s 없음 (mission_lease_s %.1f) — lease 만료",
      age, p_.mission_lease_s);
    RCLCPP_ERROR(get_logger(), "%s: 바퀴 0, Nav2·팔·VLA 취소, 활성 goal abort, heartbeat 중단", buf);
    halt("mission lease 만료");
    abort_active(Code::LEASE_EXPIRED, buf);
  } else if (!alive_ && alive && status_seen_) {
    RCLCPP_INFO(get_logger(), "mission 생존 신호 받음 — heartbeat %s", p_.publish_heartbeat ? "발행" : "꺼짐 (publish_heartbeat)");
  }
  if (alive_ != alive) {
    update_mission_active();  // lease 만료 = 회차 진행 아님 (footprint·Nav2 가속 빈손 값)
  }
  alive_ = alive;
  // R3: 팔 단계 (팔 goal 의 /arm_task · VLA 창) 중 차체가 움직임 (바퀴 명령은 0 — 외부 teleop·RViz Nav2 goal 등) → 멈추고 abort
  if (const auto why = arm_phase_base_motion()) {
    RCLCPP_ERROR(get_logger(), "%s — 바퀴 0, 팔·VLA 취소, 활성 goal abort (INTERLOCK)", why->c_str());
    halt(*why);
    abort_active(Code::INTERLOCK, *why);
  }
  drive_->tick();
  pick_->tick();
  place_->tick();
  recover_->tick();
  motion_->tick_stop();
}

void ControlMaster::beep_result(bool ok, bool canceled)
{
  if (!action_buzzer_ || !buzzer_pub_) {
    return;
  }
  std_msgs::msg::UInt8 m;
  m.data = ok ? 1 : canceled ? 0 : 3;  // OpenCR melody: 1 ON(올라감) · 0 OFF(내려감) · 3 ERROR
  buzzer_pub_->publish(m);
}

void ControlMaster::publish_status()
{
  recycle_interfaces::msg::ControlStatus s;
  s.header.stamp = now();
  s.mission_alive = mission_alive();
  s.heartbeat_active = p_.publish_heartbeat && s.mission_alive;
  s.estop_latched = estop_;
  s.odom_ok = odom_fresh();
  s.scan_ok = !p_.require_scan || scan_fresh();
  s.arm_ready = arm_->ready();
  s.active_goal = Interlock::name(interlock_.active());
  s.active_step = drive_->active() ? drive_->step_name() : pick_->active() ? pick_->step_name() :
    place_->active() ? place_->step_name() : recover_->active() ? recover_->step_name() : "";
  s.holding_known = holding_.has_value();
  s.holding = holding_.value_or(false);
  s.vla_window_open = vla_->active();
  s.vla_settle_pending = vla_->settle_pending();
  s.vla_use_param = vla_->params().use;
  s.vla_enable_ready = vla_->enable_ready();
  s.vla_not_ready = vla_->planner_not_ready();
  s.last_reject_code = last_reject_code_;
  s.last_reject_reason = last_reject_reason_;
  s.last_reject_action = last_reject_action_;
  s.last_reject_seq = last_reject_seq_;
  s.last_reject_run_id = last_reject_run_id_;
  s.reject_count = reject_count_;
  status_pub_->publish(s);
}

}  // namespace recycle_mission

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(recycle_mission::ControlMaster)

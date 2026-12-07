#include "node/perception_master.hpp"

#include <cmath>
#include <cstdio>

#include <tf2/utils.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include "observe/observe_check_server.hpp"
#include "search/search_server.hpp"

namespace recycle_mission
{

namespace
{
constexpr double kTickHz = 20.0;  // goal 진행 판단 주기 (나누기 전 mission control_rate_hz 기본값과 같음)
}

recycle_interfaces::msg::ObjectTarget to_object_target(const Cluster & c, const std::string & frame,
  const rclcpp::Time & stamp)
{
  recycle_interfaces::msg::ObjectTarget t;
  t.class_name = c.cls;
  t.pose.header.frame_id = frame;
  t.pose.header.stamp = stamp;
  t.pose.pose.position.x = c.mean().x;
  t.pose.pose.position.y = c.mean().y;
  t.pose.pose.position.z = c.mean_z();
  t.pose.pose.orientation.w = 1.0;
  t.confidence = c.mean_score();
  t.observations = static_cast<uint32_t>(c.n);
  t.position_std_m = c.std_xy();
  return t;
}

PerceptionMaster::PerceptionMaster(const rclcpp::NodeOptions & options)
: Node("perception_master", options)
{
  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
  tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
  try {
    p_ = declare_perception_params(*this);
    select_step_ = std::make_unique<TargetSelectStep>(*this, *tf_buffer_, p_.odom_frame, p_.map_frame, p_.base_frame);
  } catch (const std::exception & e) {
    RCLCPP_FATAL(get_logger(), "파라미터 오류: %s", e.what());
    throw;
  }
  search_ = std::make_unique<SearchServer>(*this, kSearchObjectAction);
  check_ = std::make_unique<ObserveCheckServer>(*this, kObserveCheckAction);

  objects_sub_ = create_subscription<recycle_interfaces::msg::DetectedObjectArray>(
    "/recycle/objects", 10,
    [this](recycle_interfaces::msg::DetectedObjectArray::ConstSharedPtr m) {on_objects(*m);});
  bin_sub_ = create_subscription<recycle_interfaces::msg::DetectedObjectArray>(
    "/recycle/bin_objects", 10,
    [this](recycle_interfaces::msg::DetectedObjectArray::ConstSharedPtr m) {check_->on_bin_frame(*m);});
  // lease (R6): mission 생존 신호
  status_sub_ = create_subscription<recycle_interfaces::msg::MissionStatus>(
    "/mission/status", 10, [this](recycle_interfaces::msg::MissionStatus::ConstSharedPtr) {status_rx_ = steady_.now();});
  timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / kTickHz), [this] {tick();});
  // 생존 신호 (mission 이 신선도로 서버 사망을 안다 — action server_is_ready 는 늦게 바뀐다)
  status_pub_ = create_publisher<recycle_interfaces::msg::PerceptionStatus>(kPerceptionStatusTopic, 10);
  known_pub_ = create_publisher<geometry_msgs::msg::PoseArray>(
    "/perception/known_items", rclcpp::QoS(1).reliable().transient_local());
  status_timer_ = create_wall_timer(std::chrono::milliseconds(250), [this] {publish_status();});
  RCLCPP_INFO(get_logger(), "perception_master 준비: %s · %s, VLM 확인 %s, VLM 대상 선택 %s (반사 필터 %s)",
    kSearchObjectAction, kObserveCheckAction, p_.use_vlm ? "켬" : "끔", select_step_->enabled_param() ? "켬" : "끔",
    select_step_->arena_enabled() ? "켬" : "끔");
}

PerceptionMaster::~PerceptionMaster() = default;

std::optional<Pose2d> PerceptionMaster::robot_pose(std::string & why, const std::string & frame) const
{
  const std::string & f = frame.empty() ? p_.odom_frame : frame;
  try {
    const auto t = tf_buffer_->lookupTransform(f, p_.base_frame, tf2::TimePointZero);
    return Pose2d{t.transform.translation.x, t.transform.translation.y, tf2::getYaw(t.transform.rotation)};
  } catch (const tf2::TransformException & e) {
    why = f + "→" + p_.base_frame + " TF: " + e.what();
    return std::nullopt;
  }
}

std::optional<std::vector<Vec2>> PerceptionMaster::to_odom(const std::string & frame, const std::vector<Vec2> & pts,
  std::string & why) const
{
  try {
    const auto t = tf_buffer_->lookupTransform(p_.odom_frame, frame, tf2::TimePointZero);
    const Pose2d T{t.transform.translation.x, t.transform.translation.y, tf2::getYaw(t.transform.rotation)};
    std::vector<Vec2> out;
    out.reserve(pts.size());
    for (const auto & q : pts) {
      out.push_back(to_world(T, q));
    }
    return out;
  } catch (const tf2::TransformException & e) {
    why = p_.odom_frame + "→" + frame + " TF: " + e.what();
    return std::nullopt;
  }
}

std::optional<std::string> PerceptionMaster::lease_expired(const rclcpp::Time & accepted_steady, double lease_s) const
{
  const rclcpp::Time ref = status_rx_ > accepted_steady ? status_rx_ : accepted_steady;
  const double age = (steady_.now() - ref).seconds();
  if (age <= lease_s) {
    return std::nullopt;
  }
  char buf[160];
  std::snprintf(buf, sizeof(buf), "mission 생존 신호 (/mission/status) 가 %.1f s 없음 (lease %.1f s) — lease 만료", age,
    lease_s);
  return std::string(buf);
}

recycle_interfaces::msg::StepTrace PerceptionMaster::trace(const std::string & name, const rclcpp::Time & start,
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

// /recycle/objects 한 프레임 → odom (촬영 시각 TF) → Search 관측 · ObserveCheck 재관측/원위치 확인
void PerceptionMaster::on_objects(const recycle_interfaces::msg::DetectedObjectArray & m)
{
  const std::string src = m.header.frame_id.empty() ? p_.odom_frame : m.header.frame_id;
  std::optional<geometry_msgs::msg::TransformStamped> tf;
  if (src != p_.odom_frame) {
    try {  // 촬영 시각의 TF (VLM 선택 영상과 같은 시각의 위치)
      tf = tf_buffer_->lookupTransform(p_.odom_frame, src, rclcpp::Time(m.header.stamp));
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "물체 좌표 변환 실패 (%s→%s): %s",
        src.c_str(), p_.odom_frame.c_str(), e.what());
      search_->on_tf_fail();
      return;
    }
  }
  const double tf_yaw = tf ? tf2::getYaw(tf->transform.rotation) : 0.0;
  std::vector<Observation> frame;
  std::vector<TargetSelectStep::Box> boxes;  // VLM 대상 선택 후보의 영상 상자
  std::vector<std::string> no_depth;          // 3D 위치 없는 탐지의 종류 (반사 필터 no_depth)
  for (const auto & o : m.objects) {
    geometry_msgs::msg::Point pt = o.position;
    if (tf) {
      tf2::doTransform(o.position, pt, *tf);
    }
    if (!std::isfinite(pt.x) || !std::isfinite(pt.y)) {
      no_depth.push_back(o.class_name);
      continue;
    }
    frame.push_back({o.class_name, pt.x, pt.y, pt.z, o.score, wrap_angle(o.axis_yaw_rad + tf_yaw), o.length_m});
    boxes.push_back({o.class_name, pt.x, pt.y, o.u_min, o.v_min, o.u_max, o.v_max});
  }
  search_->on_frame(rclcpp::Time(m.header.stamp), frame, std::move(boxes), no_depth);
  check_->on_frame(frame);
}

void PerceptionMaster::tick()
{
  search_->tick();
  check_->tick();
}

void PerceptionMaster::publish_status()
{
  recycle_interfaces::msg::PerceptionStatus s;
  s.header.stamp = now();
  s.active_goal = search_->active() ? "SearchObject" : check_->active() ? "ObserveCheck" : "";
  status_pub_->publish(s);
}

void PerceptionMaster::publish_known_items(const std::vector<Cluster> & clusters)
{
  geometry_msgs::msg::PoseArray m;
  m.header.frame_id = p_.odom_frame;
  m.header.stamp = now();
  for (const auto & c : clusters) {
    geometry_msgs::msg::Pose q;
    q.position.x = c.mean().x;
    q.position.y = c.mean().y;
    q.orientation.w = 1.0;
    m.poses.push_back(q);
  }
  known_pub_->publish(m);
  RCLCPP_INFO(get_logger(), "바닥 물체 %zu 개 위치를 control 에 알림 (이동 때 피함)", m.poses.size());
}

}  // namespace recycle_mission

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(recycle_mission::PerceptionMaster)

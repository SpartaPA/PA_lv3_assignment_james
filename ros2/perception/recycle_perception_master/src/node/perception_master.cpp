#include "node/perception_master.hpp"

#include <algorithm>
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
// 부저 (OpenCR 펌웨어 멜로디 0 = 내려감). 물체 종류마다 횟수 (수거함 등록은 mission_master 가 1 = 올라감 ×2)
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
  t.axis_yaw_rad = c.axis_yaw;
  t.axis_length_m = c.axis_length;
  return t;
}

PerceptionMaster::PerceptionMaster(const rclcpp::NodeOptions & options)
: Node("perception_master", options)
{
  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
  tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
  try {
    p_ = declare_perception_params(*this);
    object_map_ = ObjectMap(p_.object_map);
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
  // 수거함 위치 (bin_tags, 종류마다 한 메시지, latched) — 수거함 자리의 탐지는 물체가 아니다
  bins_sub_ = create_subscription<recycle_interfaces::msg::DetectedObjectArray>(
    "/recycle/bins", rclcpp::QoS(10).reliable().transient_local(),
    [this](recycle_interfaces::msg::DetectedObjectArray::ConstSharedPtr m) {
      for (const auto & o : m->objects) {
        bins_[o.class_name] = {m->header.frame_id, Vec2{o.position.x, o.position.y}};
      }
    });
  // lease (R6): mission 생존 신호
  status_sub_ = create_subscription<recycle_interfaces::msg::MissionStatus>(
    "/mission/status", 10, [this](recycle_interfaces::msg::MissionStatus::ConstSharedPtr m) {
      status_rx_ = steady_.now();
      // 집기 끝 → 수거함으로: 집은 자리의 점을 종류 상관없이 바로 지운다. 같은 물체가 carton·pet·can 으로
      // 겹쳐 잡힌 점이 남으면 Nav2 scan_items_layer 가 든 로봇 바로 옆을 장애물로 그려 못 움직인다 (12-07 papimon)
      // 12-11 20:53: pick_confirm_target false 면 재관측 (note_target) 을 안 거쳐 picked_spot_ 이 비어 집은 PET 이 지도에 남았다
      // → 든 로봇 자리가 scan_items 장애물 → Nav2 "Start occupied" 로 수거함 5 자리 모두 즉시 실패. 비면 mission 목표 좌표 (odom) 로
      if (m->task == "Drive" && m->drive_target == "BIN" && (picked_spot_ || m->cycle != bin_cleared_cycle_)) {
        const auto & tp = m->target_geometry.pose;
        const bool odom_target = tp.header.frame_id.empty() || tp.header.frame_id == p_.odom_frame;
        if (picked_spot_ || odom_target) {
          const Vec2 spot = picked_spot_ ? *picked_spot_ : Vec2{tp.pose.position.x, tp.pose.position.y};
          object_map_remove("", spot, "집음 (" + m->target_class + ") — 그 자리 모든 종류");
        }
        picked_spot_.reset();
        bin_cleared_cycle_ = m->cycle;
      }
    });
  timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / kTickHz), [this] {tick();});
  // 생존 신호 (mission 이 신선도로 서버 사망을 안다 — action server_is_ready 는 늦게 바뀐다)
  status_pub_ = create_publisher<recycle_interfaces::msg::PerceptionStatus>(kPerceptionStatusTopic, 10);
  known_pub_ = create_publisher<geometry_msgs::msg::PoseArray>(
    "/perception/known_items", rclcpp::QoS(1).reliable().transient_local());
  object_map_pub_ = create_publisher<recycle_interfaces::msg::DetectedObjectArray>(
    "/perception/object_map", rclcpp::QoS(1).reliable().transient_local());
  markers_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
    "/perception/object_map/markers", rclcpp::QoS(1).reliable().transient_local());
  buzzer_pub_ = create_publisher<std_msgs::msg::UInt8>("/recycle/buzzer", rclcpp::QoS(10).reliable());
  status_timer_ = create_wall_timer(std::chrono::milliseconds(250), [this] {publish_status();});
  RCLCPP_INFO(get_logger(), "perception_master 준비: %s · %s, VLM 확인 %s, VLM 대상 선택 %s (반사 필터 %s)",
    kSearchObjectAction, kObserveCheckAction, p_.use_vlm ? "켬" : "끔", select_step_->enabled_param() ? "켬" : "끔",
    select_step_->arena_enabled() ? "켬" : "끔");
  RCLCPP_INFO(get_logger(), "물체 지도 %s (%s, 확정 %d 프레임 · 퍼짐 %.0f cm 이하, 규칙 선택 %s, 스캔마다 비움 %s, 부저 %s)",
    p_.object_map_enabled ? "켬" : "끔", p_.object_map_frame.c_str(), p_.object_map.confirm_observations,
    p_.object_map.confirm_std_m * 100.0, p_.select_from_object_map ? "지도" : "관측 묶음",
    p_.object_map_clear_on_scan ? "예" : "아니오", p_.object_map_beep ? "켬" : "끔");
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
  std::vector<Vec2> bins_odom;                 // 수거함 가운데 (odom) — 그 반경 안 탐지는 버림
  if (p_.bin_exclude_radius_m > 0.0) {
    for (const auto & [cls, b] : bins_) {
      std::string why;
      const auto o = to_odom(b.first.empty() ? p_.object_map_frame : b.first, {b.second}, why);
      if (o) {
        bins_odom.push_back(o->front());
      }
    }
  }
  for (const auto & o : m.objects) {
    geometry_msgs::msg::Point pt = o.position;
    if (tf) {
      tf2::doTransform(o.position, pt, *tf);
    }
    if (!std::isfinite(pt.x) || !std::isfinite(pt.y)) {
      no_depth.push_back(o.class_name);
      continue;
    }
    const auto near_bin = std::find_if(bins_odom.begin(), bins_odom.end(), [&](const Vec2 & b) {
        return std::hypot(pt.x - b.x, pt.y - b.y) < p_.bin_exclude_radius_m;});
    if (near_bin != bins_odom.end()) {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000, "수거함 자리 탐지 버림: %s (%.2f, %.2f) odom",
        o.class_name.c_str(), pt.x, pt.y);
      continue;
    }
    const double axis = o.axis_yaw_rad + tf_yaw;
    const double axis_yaw = 0.5 * std::atan2(std::sin(2.0 * axis), std::cos(2.0 * axis));
    frame.push_back({o.class_name, pt.x, pt.y, pt.z, o.score, axis_yaw, o.length_m});
    boxes.push_back({o.class_name, pt.x, pt.y, o.u_min, o.v_min, o.u_max, o.v_max});
  }
  // 물체 지도: 관측 중인 프레임만 (전체 스캔·근처 다시 보기 OBSERVE, 집기 전 재관측). 이동·집기 중 프레임은 넣지 않는다
  const bool for_map = search_->observing() || check_->observing_target();
  search_->on_frame(rclcpp::Time(m.header.stamp), frame, std::move(boxes), no_depth);
  check_->on_frame(frame);
  if (for_map) {
    feed_object_map(rclcpp::Time(m.header.stamp), frame, no_depth.empty());
  }
}

void PerceptionMaster::tick()
{
  search_->tick();
  check_->tick();
  if (p_.object_map_enabled) {
    const auto before = object_map_.items().size();
    object_map_.prune(now().seconds());
    map_dirty_ = map_dirty_ || object_map_.items().size() != before;
  }
  play_beeps();
}

void PerceptionMaster::publish_status()
{
  recycle_interfaces::msg::PerceptionStatus s;
  s.header.stamp = now();
  s.active_goal = search_->active() ? "SearchObject" : check_->active() ? "ObserveCheck" : "";
  status_pub_->publish(s);
  if (map_dirty_) {  // 지도 발행은 4 Hz 까지
    publish_object_map();
  }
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

// ---------------- 물체 지도 ----------------
std::optional<Pose2d> PerceptionMaster::lookup2d(const std::string & target, const std::string & source,
  const rclcpp::Time & stamp, std::string & why) const
{
  if (target == source) {
    return Pose2d{0.0, 0.0, 0.0};
  }
  geometry_msgs::msg::TransformStamped t;
  try {
    t = tf_buffer_->lookupTransform(target, source, stamp);
  } catch (const tf2::TransformException &) {
    try {  // map→odom 은 느리게 바뀐다 (AMCL). 촬영 시각 값이 없으면 최신 값
      t = tf_buffer_->lookupTransform(target, source, tf2::TimePointZero);
    } catch (const tf2::TransformException & e) {
      why = target + "→" + source + " TF: " + e.what();
      return std::nullopt;
    }
  }
  return Pose2d{t.transform.translation.x, t.transform.translation.y, tf2::getYaw(t.transform.rotation)};
}

void PerceptionMaster::feed_object_map(const rclcpp::Time & stamp, const std::vector<Observation> & frame_odom,
  bool allow_forget)
{
  if (!p_.object_map_enabled) {
    return;
  }
  std::string why;
  const auto T = lookup2d(p_.object_map_frame, p_.odom_frame, stamp, why);
  if (!T) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "물체 지도: 이 프레임 안 넣음 (%s)", why.c_str());
    return;
  }
  // 카메라 위치 (거리 무게). 카메라 TF 가 없으면 차체 위치
  auto cam = lookup2d(p_.object_map_frame, p_.camera_frame, stamp, why);
  if (!cam) {
    cam = lookup2d(p_.object_map_frame, p_.base_frame, stamp, why);
  }
  if (!cam) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "물체 지도: 카메라·차체 위치 모름 (%s)", why.c_str());
    return;
  }
  std::vector<Observation> in_map;
  in_map.reserve(frame_odom.size());
  for (auto o : frame_odom) {
    const Vec2 q = to_world(*T, {o.x, o.y});
    o.x = q.x;
    o.y = q.y;
    const double axis = o.axis_yaw + T->yaw;
    o.axis_yaw = 0.5 * std::atan2(std::sin(2.0 * axis), std::cos(2.0 * axis));
    in_map.push_back(o);
  }
  // 12-09 비어 있는 자리: 지도 항목을 카메라 광학 좌표로 옮겨 영상 안 · 믿을 만한 거리면 "보여야 함"
  std::function<bool(const MapItem &)> visible;
  const auto & om = p_.object_map;
  if (allow_forget && om.forget_misses > 0) {
    std::optional<geometry_msgs::msg::TransformStamped> Tc;
    try {
      Tc = tf_buffer_->lookupTransform(p_.camera_frame, p_.object_map_frame, stamp);
    } catch (const tf2::TransformException &) {
    }
    if (Tc) {  // 광학 좌표: z 앞, x 오른쪽, y 아래. 640×480 → 세로 시야 = 가로 × 3/4
      const double th = std::tan(p_.scan_hfov_deg * M_PI / 360.0) * om.forget_view_margin;
      const double tv = th * 0.75;
      visible = [Tc, th, tv, &om](const MapItem & it) {
          geometry_msgs::msg::Point a, b;
          a.x = it.position().x;
          a.y = it.position().y;
          a.z = it.z();
          tf2::doTransform(a, b, *Tc);
          return b.z > 0.25 && b.z < om.forget_max_range_m && std::abs(b.x) < th * b.z && std::abs(b.y) < tv * b.z;
        };
    }
  }
  const auto newly = object_map_.add_frame(in_map, position(*cam), now().seconds(), visible);
  map_dirty_ = map_dirty_ || !in_map.empty() || !object_map_.forgotten().empty();
  for (const auto & f : object_map_.forgotten()) {
    RCLCPP_INFO(get_logger(), "물체 지도: %s #%u (%.3f, %.3f) 지움 — 보여야 할 자리인데 %d 프레임 %.1f s 동안 안 보임 (밀려남·잘못 탐지)",
      f.cls.c_str(), f.id, f.position().x, f.position().y, f.misses, now().seconds() - f.miss_since);
  }
  for (const auto id : newly) {
    announce_confirmed(id);
  }
}

void PerceptionMaster::announce_confirmed(uint32_t id)
{
  for (const auto & it : object_map_.items()) {
    if (it.id != id) {
      continue;
    }
    RCLCPP_INFO(get_logger(), "물체 지도: %s #%u 확정 %s (%.3f, %.3f) 관측 %d 퍼짐 %.1f cm%s", it.cls.c_str(), it.id,
      p_.object_map_frame.c_str(), it.position().x, it.position().y, it.observations, it.std_xy() * 100.0,
      it.seeded ? " (전체 스캔 물품)" : "");
    if (p_.object_map_beep) {
      if (!beeps_.push(1, 1)) {
        RCLCPP_WARN(get_logger(), "물체 지도: 부저 대기 %zu 묶음이 가득 — %s #%u 소리 생략", beeps_.pending(),
          it.cls.c_str(), it.id);
      }
    }
    return;
  }
}

void PerceptionMaster::play_beeps()
{
  const auto g = beeps_.poll(steady_.now().seconds());
  if (!g) {
    return;
  }
  std_msgs::msg::UInt8 b;
  b.data = g->first;
  for (int i = 0; i < g->second; ++i) {  // recycle_hardware BuzzerQueue 가 차례로 울린다
    buzzer_pub_->publish(b);
  }
}

std::optional<std::vector<Cluster>> PerceptionMaster::object_map_clusters(std::string & why) const
{
  if (!p_.object_map_enabled) {
    why = "물체 지도 꺼짐";
    return std::nullopt;
  }
  const auto T = lookup2d(p_.odom_frame, p_.object_map_frame, now(), why);
  if (!T) {
    return std::nullopt;
  }
  return object_map_.confirmed_clusters([&](const Vec2 & q) {return to_world(*T, q);}, T->yaw);
}

void PerceptionMaster::object_map_clear(const std::string & why)
{
  if (!object_map_.items().empty()) {
    RCLCPP_INFO(get_logger(), "물체 지도 비움 (%zu 항목): %s", object_map_.items().size(), why.c_str());
  }
  object_map_.clear();
  map_dirty_ = true;
}

bool PerceptionMaster::object_map_seed(const std::vector<std::string> & classes, const std::vector<Vec2> & pts,
  const std::string & frame, std::string & why)
{
  if (!p_.object_map_enabled) {
    return true;
  }
  const auto T = lookup2d(p_.object_map_frame, frame, now(), why);
  if (!T) {
    return false;
  }
  object_map_clear("전체 스캔 물품으로 새로 채움");
  // 전체 스캔 도구가 이미 여러 장에서 거른 물품 → 바로 확정
  const int seen = std::max(p_.object_map.confirm_observations, static_cast<int>(p_.select.min_observations));
  for (std::size_t i = 0; i < pts.size() && i < classes.size(); ++i) {
    if (const auto id = object_map_.seed(classes[i], to_world(*T, pts[i]), seen, now().seconds(), false)) {
      announce_confirmed(*id);
    }
  }
  map_dirty_ = true;
  return true;
}

void PerceptionMaster::object_map_remove(const std::string & cls, const Vec2 & odom_xy, const std::string & why)
{
  if (!p_.object_map_enabled) {
    return;
  }
  std::string err;
  const auto T = lookup2d(p_.object_map_frame, p_.odom_frame, now(), err);
  if (!T) {
    RCLCPP_WARN(get_logger(), "물체 지도: %s 지우기 실패 (%s)", cls.c_str(), err.c_str());
    return;
  }
  const Vec2 q = to_world(*T, odom_xy);
  const auto n = object_map_.remove_near(cls, q);
  RCLCPP_INFO(get_logger(), "물체 지도: %s (%.3f, %.3f) 근처 %zu 항목 지움 — %s", cls.c_str(), q.x, q.y, n, why.c_str());
  map_dirty_ = map_dirty_ || n > 0;
}

void PerceptionMaster::publish_object_map()
{
  map_dirty_ = false;
  const auto stamp = now();
  recycle_interfaces::msg::DetectedObjectArray m;
  m.header.frame_id = p_.object_map_frame;
  m.header.stamp = stamp;
  visualization_msgs::msg::MarkerArray ma;
  {
    visualization_msgs::msg::Marker del;
    del.action = visualization_msgs::msg::Marker::DELETEALL;
    ma.markers.push_back(del);
  }
  for (const auto & it : object_map_.items()) {
    const Vec2 q = it.position();
    if (it.confirmed) {
      recycle_interfaces::msg::DetectedObject o;
      o.class_name = it.cls;
      o.source_label = it.seeded ? "seed" : "observed";
      o.score = static_cast<float>(it.mean_score());
      o.position.x = q.x;
      o.position.y = q.y;
      o.position.z = it.z();
      o.axis_yaw_rad = it.axis_yaw;
      o.length_m = it.axis_length;
      m.objects.push_back(o);
    }
    visualization_msgs::msg::Marker s;
    s.header = m.header;
    s.ns = "object_map";
    s.id = static_cast<int>(it.id);
    s.type = visualization_msgs::msg::Marker::CYLINDER;
    s.pose.position.x = q.x;
    s.pose.position.y = q.y;
    s.pose.position.z = 0.03;
    s.pose.orientation.w = 1.0;
    s.scale.x = s.scale.y = 0.08;
    s.scale.z = 0.06;
    s.color.r = it.cls == "carton" ? 1.0F : 0.2F;
    s.color.g = it.cls == "pet" ? 0.9F : 0.5F;
    s.color.b = it.cls == "can" ? 1.0F : 0.2F;
    s.color.a = it.confirmed ? 0.9F : 0.3F;
    ma.markers.push_back(s);
    if (it.axis_length > 0.0) {
      auto axis = s;
      axis.ns = "object_map_axis";
      axis.type = visualization_msgs::msg::Marker::LINE_LIST;
      axis.pose.position.x = axis.pose.position.y = axis.pose.position.z = 0.0;
      axis.scale.x = 0.015;
      axis.points.clear();
      geometry_msgs::msg::Point a;
      geometry_msgs::msg::Point b;
      const double dx = 0.5 * it.axis_length * std::cos(it.axis_yaw);
      const double dy = 0.5 * it.axis_length * std::sin(it.axis_yaw);
      a.x = q.x - dx;
      a.y = q.y - dy;
      a.z = 0.08;
      b.x = q.x + dx;
      b.y = q.y + dy;
      b.z = 0.08;
      axis.points = {a, b};
      ma.markers.push_back(axis);
    }
    auto t = s;
    t.ns = "object_map_text";
    t.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    t.pose.position.z = 0.15;
    t.scale.x = t.scale.y = 0.0;
    t.scale.z = 0.05;
    t.color.r = t.color.g = t.color.b = 1.0F;
    t.color.a = 1.0F;
    char buf[96];
    std::snprintf(buf, sizeof(buf), "%s #%u%s n=%d %.1fcm", it.cls.c_str(), it.id, it.confirmed ? "" : "?",
      it.observations, it.std_xy() * 100.0);
    t.text = buf;
    ma.markers.push_back(t);
  }
  object_map_pub_->publish(m);
  markers_pub_->publish(ma);
}

}  // namespace recycle_mission

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(recycle_mission::PerceptionMaster)

// 화면 맞춤 노드: 깊이 탐지 결과(/solo/object)가 미리 기록한 "목표"에 오도록 로봇을 조금씩 움직인다.
// 실물 검증 2단계. depth_object_node 가 떠 있어야 한다.
//
//   목표 기록 (물체를 집기 자리에 놓고):  ros2 run recycle_solo align_node --ros-args -p mode:=record
//   맞춤:                                 ros2 run recycle_solo align_node
//   맞춤 후 집기까지:                     ros2 run recycle_solo align_node --ros-args -p pick:=true
//   바퀴·오도메트리 시험 (3 cm, 10°):     ros2 run recycle_solo align_node --ros-args -p mode:=odom_test
//
// 방법 (한 바퀴 = 멈춰서 재기 → 움직이기)
//   1. 팔을 look 자세로 두고 물체를 여러 번 재서 평균한다 (위치, 긴 축 각도, 높이 → 서 있음/누워 있음)
//   2. 물체가 목표 자리에 오려면 로봇이 어디에 어느 방향으로 서야 하는지 계산한다
//      - 누워 있음: 긴 축 각도까지 목표와 같게 (손가락이 짧은 폭을 쥐도록)
//      - 서 있음: 방향은 상관없으므로 정면으로 바라보게만
//   3. 거의 맞으면 회전 + 직진, 옆으로 어긋나 있으면 목표 20 cm 뒤로 갔다가 직진으로 들어온다
//      (차동 구동은 옆으로 못 가므로). 움직임은 /odom 으로 잰다
//   4. 위치 ±1.5 cm, 각도 ±15° 안이면 끝
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <tf2/LinearMath/Matrix3x3.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>
#include <rclcpp/rclcpp.hpp>
#include <yaml-cpp/yaml.h>

#include "recycle_solo/solo_paths.hpp"
#include "recycle_solo/arm_client.hpp"
#include "recycle_solo/pose_store.hpp"

namespace recycle_solo
{
namespace
{

using namespace std::chrono_literals;

// 각도를 -π ~ π 로
double wrapPi(double a)
{
  return std::atan2(std::sin(a), std::cos(a));
}

// 긴 축 각도는 앞뒤 구분이 없으므로 -π/2 ~ π/2 로
double wrapHalfPi(double a)
{
  a = wrapPi(a);
  if (a > M_PI / 2) {
    a -= M_PI;
  } else if (a <= -M_PI / 2) {
    a += M_PI;
  }
  return a;
}

double yawOf(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

// 로봇 기준 물체 측정값 (base_footprint)
struct Measure
{
  double x, y, yaw, height;
  double length = 0.0, width = 0.0;  // /solo/object_size 평균 (긴 축·짧은 축 길이)
  double fill = -1.0;  // /solo/object_shape 평균 윗면 채움 (둥근 캔 ≈ 0.79, 네모 종이팩 ≈ 1). 못 받으면 -1
  double elongation = 0.0;  // /solo/object_shape 평균 덩어리 길쭉함 (긴 축 / 짧은 축 표준편차)
};

// 물체 자세별 목표 (base_footprint 기준 물체가 있어야 할 자리)
struct Target
{
  double x, y, yaw;
};

class Align
{
public:
  Align(rclcpp::Node & node, ArmClient & arm)
  : node_(node), arm_(arm),
    poses_(node.declare_parameter<std::string>(
        "poses_file", recycle_solo::solo_ws() + "/data/poses.yaml"))
  {
    targets_file_ = node.declare_parameter<std::string>(
      "targets_file", recycle_solo::solo_ws() + "/data/targets.yaml");
    mode_ = node.declare_parameter<std::string>("mode", "align");  // align, record, odom_test
    pick_ = node.declare_parameter<bool>("pick", false);           // 맞춘 뒤 집기까지
    // 방위·거리만 맞춘다 (누운 물체도 긴 축은 안 맞추고 standing 목표 자리로 제자리 회전 + 앞뒤만).
    // 미션 pick_method:=act 용: 누운 물체의 긴 축은 ACT·IK 가 맞추므로, 물체 둘레를 크게 돌다 직진 한도(0.5 m)에
    // 걸려 멈추지 않게 한다 (12-09 미션: 직각으로 누운 종이팩에서 직진 0.63 m 로 두 번 멈춤)
    bearing_only_ = node.declare_parameter<bool>("bearing_only", false);
    bearing_only_tolerance_ = node.declare_parameter<double>("bearing_only_tolerance", 0.015);  // m
    // standing 목표보다 이만큼 가깝게 선다 (12-09: 0.23 m 에 선 페트병을 ACT 가 "멀다"(마스크 중심 cy 0.39 < 0.45)로 포기)
    bearing_only_closer_ = node.declare_parameter<double>("bearing_only_closer", 0.025);  // m
    tall_closer_ = node.declare_parameter<double>("tall_closer", 0.03);            // m, 키 큰 세운 물체(페트)만 더 가까이
    tall_min_height_ = node.declare_parameter<double>("tall_min_height", 0.16);    // m, 캔 0.13·종이팩 0.12 보다 크게
    look_pose_ = node.declare_parameter<std::string>("look_pose", "look");
    standing_min_height_ = node.declare_parameter<double>("standing_min_height", 0.09);
    // 서 있는 물체는 그리퍼가 위에서 감싸야 해서 여유가 작다 (0.9 cm 어긋남에 윗면을 눌러 실패, 12-07 실물)
    position_tolerance_ = node.declare_parameter<double>("position_tolerance", 0.015);  // 누워 있음
    standing_position_tolerance_ = node.declare_parameter<double>("standing_position_tolerance", 0.007);
    yaw_tolerance_ = node.declare_parameter<double>("yaw_tolerance_deg", 15.0) * M_PI / 180.0;
    // 누운 물체에서 남은 회전이 이보다 작고 옆 어긋남도 작으면 돌지 않고 앞뒤만 맞춘다 (도).
    // 12-11 미션: 벽 옆에서 0.9° 만 남았는데 "돌면 차체가 닿을 장애물" 로 맞춤 실패 (집기 허용은 ±15°)
    skip_turn_ = node.declare_parameter<double>("skip_turn_deg", 3.0) * M_PI / 180.0;
    // 서 있는 상자(종이팩)를 모서리 쪽에서 집도록 면과 정면 사이 각을 이만큼으로 맞춘다 (0 이면 안 함, 90° 주기).
    // 12-13 종이팩 집기 사진 8 장: 면이 정면이면 4/4 실패(손가락 끝이 면을 밀어냄), 모서리(약 45°)면 3/4 성공
    corner_ = node.declare_parameter<double>("corner_deg", 0.0) * M_PI / 180.0;
    corner_tolerance_ = node.declare_parameter<double>("corner_tolerance_deg", 12.0) * M_PI / 180.0;
    backoff_ = node.declare_parameter<double>("backoff", 0.20);  // 옆으로 어긋나면 이만큼 뒤에서 들어온다
    max_rounds_ = node.declare_parameter<int>("max_rounds", 6);
    // 누운 물체가 이 거리(로봇 가운데→물체 가운데) 안인데 turn_backoff_min_turn 넘게 돌아야 하면 먼저 물러난다.
    // 앞 모서리 반지름 0.20 m + 병 반 길이 0.10 m + 여유. 라이다는 누운 물체를 못 봐서 회전 검사가 못 막는다
    // (12-12 실물: 0.25 m 앞 누운 페트병 옆에서 60~134° 돌며 6 바퀴 동안 치고 밀어 축이 -64° → -28° 로 돌아감)
    turn_backoff_distance_ = node.declare_parameter<double>("turn_backoff_distance", 0.34);
    turn_backoff_min_turn_ = node.declare_parameter<double>("turn_backoff_min_turn_deg", 15.0) * M_PI / 180.0;
    // 누운 물체의 긴 축(odom 기준)이 바퀴 사이에 이보다 크게 바뀌면 물체가 밀렸거나 잘려 보인 것 → 더 쫓지 않고 멈춤
    max_axis_jump_ = node.declare_parameter<double>("max_axis_jump_deg", 30.0) * M_PI / 180.0;
    // 한 번에 움직이는 한도. 넘으면 계산이 잘못된 것으로 보고 움직이지 않는다
    // 가로로 누운 물체를 돌아 들어갈 때 0.51~0.54 m (12-10 미션에서 0.50 한도로 세 번 멈춤), 12-09 에는 0.63 m 가 필요했다.
    // 반대쪽 끝으로 돌 때는 더 길다 (12-10 9 회차 계산 0.66 m)
    max_drive_ = node.declare_parameter<double>("max_drive", 0.80);
    // 물체가 목표 자리에서 이보다 멀면 다른 물체로 보고 맞추지 않는다 (Nav2 가 물체 앞까지 데려온 뒤 쓰는 단계)
    max_offset_ = node.declare_parameter<double>("max_offset", 0.15);
    max_turn_ = node.declare_parameter<double>("max_turn_deg", 180.0) * M_PI / 180.0;
    samples_ = node.declare_parameter<int>("samples", 5);        // 한 번 잴 때 평균할 탐지 개수
    linear_speed_ = node.declare_parameter<double>("linear_speed", 0.05);   // m/s
    angular_speed_ = node.declare_parameter<double>("angular_speed", 0.3);  // rad/s
    gripper_open_ = node.declare_parameter<double>("gripper_open", -0.014);
    gripper_close_ = node.declare_parameter<double>("gripper_close", 0.019);
    gripper_empty_min_ = node.declare_parameter<double>("gripper_empty_min", 0.007);
    // 이보다 벌어져 있으면 닫히지 않은 것. 12-08~10 쥔 값은 -0.0072 이상, 벌린 값은 -0.014
    gripper_unclosed_max_ = node.declare_parameter<double>("gripper_unclosed_max", -0.011);
    // 맞춘 뒤 물체 종류·집기 결과를 쓰는 파일 (미션 노드가 읽는다)
    result_file_ = node.declare_parameter<std::string>(
      "result_file", recycle_solo::solo_ws() + "/data/last_pick.yaml");
    // 종류 판단 기준 (깊이 크기). 페트 500 ml 높이 약 21 cm, 캔 지름 6.6 cm, 종이팩 두께 3.5~5 cm
    pet_min_length_ = node.declare_parameter<double>("pet_min_length", 0.17);
    // 깊이 탐지가 보는 가장 가까운 x (depth_object_node roi_x_min 과 같게)
    near_limit_ = node.declare_parameter<double>("near_limit", 0.18);       // 서 있으면 높이, 누우면 긴 축
    // 누운 캔·종이팩 (12-08 실측, look 자세 0.35 m 앞, 아래 materialOf 표)
    carton_max_lying_length_ = node.declare_parameter<double>("carton_max_lying_length", 0.140);
    // 이보다 크면 쓰레기가 아님 (looksLikeItem). 12-07~08 실측 최대: 서 있음 바닥 0.084 m (상자 한 면 0.23), 누운 페트 0.18·0.06 m
    item_max_standing_length_ = node.declare_parameter<double>("item_max_standing_length", 0.13);
    item_max_lying_length_ = node.declare_parameter<double>("item_max_lying_length", 0.27);
    item_max_lying_width_ = node.declare_parameter<double>("item_max_lying_width", 0.12);
    can_min_lying_ratio_ = node.declare_parameter<double>("can_min_lying_ratio", 1.1);   // 폭 ÷ 두께
    can_max_lying_ratio_ = node.declare_parameter<double>("can_max_lying_ratio", 1.45);
    carton_max_lying_height_ = node.declare_parameter<double>("carton_max_lying_height", 0.045);
    carton_min_lying_fill_ = node.declare_parameter<double>("carton_min_lying_fill", 0.945);
    carton_min_fill_ = node.declare_parameter<double>("carton_min_fill", 0.825);  // 서 있을 때 윗면 채움 (원 0.79, 사각형 1)
    carton_max_height_ = node.declare_parameter<double>("carton_max_height", 0.131);  // 서 있는 종이팩 0.125, 캔 0.137
    carton_max_width_ = node.declare_parameter<double>("carton_max_width", 0.0555);  // 서 있을 때 짧은 변
    carton_min_elongation_ = node.declare_parameter<double>("carton_min_elongation", 1.5);  // 종이팩 1.9~2.7, 캔 1.1~1.2

    // 라이다로 뒤·옆을 보며 움직인다. 바퀴가 벽에 막혀 헛돌면 /odom 은 계속 움직였다고 해서,
    // 좁은 곳에서 후진하다 벽에 박고도 계속 후진했다 (12-07 실물)
    body_rear_ = node.declare_parameter<double>("body_rear", -0.205);   // 차체 뒤 끝 (base_footprint x, m)
    body_front_ = node.declare_parameter<double>("body_front", 0.125);
    body_half_width_ = node.declare_parameter<double>("body_half_width", 0.16);
    body_margin_ = node.declare_parameter<double>("body_margin", 0.045);  // 차체 + 이만큼 안의 점은 자기 부품으로 보고 무시
    stop_distance_ = node.declare_parameter<double>("stop_distance", 0.05);  // 장애물이 이만큼 가까우면 멈춤
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(node.get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
    scan_sub_ = node.create_subscription<sensor_msgs::msg::LaserScan>(
      "/scan", rclcpp::SensorDataQoS(), [this](const sensor_msgs::msg::LaserScan & msg) {onScan(msg);});

    cmd_pub_ = node.create_publisher<geometry_msgs::msg::TwistStamped>("/cmd_vel", 10);
    odom_sub_ = node.create_subscription<nav_msgs::msg::Odometry>(
      "/odom", 10, [this](const nav_msgs::msg::Odometry & msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        odom_ = msg.pose.pose;
      });
    size_sub_ = node.create_subscription<geometry_msgs::msg::Vector3Stamped>(
      "/solo/object_size", 10, [this](const geometry_msgs::msg::Vector3Stamped & msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        sizes_.push_back(msg.vector);
      });
    shape_sub_ = node.create_subscription<geometry_msgs::msg::Vector3Stamped>(
      "/solo/object_shape", 10, [this](const geometry_msgs::msg::Vector3Stamped & msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        fills_.push_back(msg.vector.x);
        elongations_.push_back(msg.vector.y);
      });
    object_sub_ = node.create_subscription<geometry_msgs::msg::PoseStamped>(
      "/solo/object", 10, [this](const geometry_msgs::msg::PoseStamped & msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        objects_.push_back({msg.pose.position.x, msg.pose.position.y,
            yawOf(msg.pose.orientation), msg.pose.position.z});
      });
  }

  // 끝까지 성공하면 true
  bool run()
  {
    if (mode_ == "odom_test") {
      return waitFor([this] {std::lock_guard<std::mutex> lock(mutex_); return odom_.has_value();}, 5s) &&
             odomTest();
    }
    if (!lookPose()) {
      return false;
    }
    if (mode_ == "record") {
      return record();
    }
    if (!align() || !remeasureIfClipped()) {
      return false;
    }
    // 쓰레기(캔·페트·종이팩) 크기가 아니면 집지 않는다. 12-08 미션: 장애물로 쓰는 종이 상자의 한 면(23 × 7 cm, 높이 21 cm)을
    // "서 있음 + 높이 17 cm 이상" 이라 페트로 보고 집으려 했다. 서 있는 쓰레기의 바닥은 캔 6.8·종이팩 9·페트 7 cm 정도다
    if (!looksLikeItem(kind_, last_)) {
      RCLCPP_WARN(
        logger(), "쓰레기 크기가 아님 (%s, 크기 %.3f × %.3f m, 높이 %.3f m) — 집지 않음",
        kind_ == "lying" ? "누워 있음" : "서 있음", last_.length, last_.width, last_.height);
      writeResult("not_item", false);
      return false;
    }
    const std::string material = materialOf(kind_, last_);
    RCLCPP_INFO(
      logger(), "종류: %s (%s, 크기 %.3f × %.3f m, 높이 %.3f m, 폭÷높이 %.2f, 윗면 채움 %.2f, 길쭉함 %.1f)",
      material.c_str(), kind_ == "lying" ? "누워 있음" : "서 있음", last_.length, last_.width, last_.height,
      last_.height > 0.0 ? last_.width / last_.height : 0.0, last_.fill, last_.elongation);
    const bool held = pick_ && pick();
    writeResult(material, held);
    return !pick_ || held;
  }

private:
  bool lookPose()
  {
    const auto look = poses_.pose(look_pose_);
    if (!look) {
      RCLCPP_ERROR(logger(), "자세 파일에 %s 자세가 없음 (teach 로 저장)", look_pose_.c_str());
      return false;
    }
    if (!waitFor([this] {return arm_.armPosition().has_value();}, 10s)) {
      RCLCPP_ERROR(logger(), "/joint_states 가 안 옴");
      return false;
    }
    RCLCPP_INFO(logger(), "팔을 %s 자세로", look_pose_.c_str());
    return arm_.moveArm(*look);
  }

  // 물체를 집기 자리에 놓고 잰 값을 목표로 저장한다 (서 있음/누워 있음 따로)
  bool record()
  {
    const auto m = measure();
    if (!m) {
      return false;
    }
    const std::string kind = kindOf(*m);
    auto targets = loadTargets();
    targets[kind] = {m->x, m->y, m->yaw};
    YAML::Emitter out;
    out << YAML::BeginMap;
    for (const auto & [name, t] : targets) {
      out << YAML::Key << name << YAML::Value << YAML::Flow << YAML::BeginSeq << t.x << t.y << t.yaw
          << YAML::EndSeq;
    }
    out << YAML::EndMap;
    std::ofstream(targets_file_) << out.c_str() << "\n";
    RCLCPP_INFO(
      logger(), "목표 저장 (%s): x %.3f y %.3f 긴 축 %+.1f° → %s",
      kind.c_str(), m->x, m->y, m->yaw * 180.0 / M_PI, targets_file_.c_str());
    return true;
  }

  bool align()
  {
    const auto targets = loadTargets();
    // 바퀴마다 잰 긴 축 중 가장 긴 값. 가까이 맞춘 자리에서는 누운 페트병 앞쪽 끝이 깊이 탐지 범위
    // (roi_x_min 0.18 m) 밖으로 잘려 0.18 m 병이 0.14 m 로 재져 캔으로 판단했다 (12-07 실물).
    // 첫 바퀴(더 먼 자리)에서는 잘리지 않으므로 가장 긴 값으로 종류를 판단한다
    double longest = 0.0;
    std::optional<double> prev_axis;  // 지난 바퀴 누운 물체 긴 축 (odom 기준)
    for (int round = 1; round <= max_rounds_ && rclcpp::ok(); ++round) {
      const auto m = measure();
      if (!m) {
        // 첫 측정부터 안 보이면 물체가 그 자리에 없는 것이다 (밀려났거나 치워짐). 미션이 기억에서 빼도록 알린다.
        // 12-11 미션: 없는 쓰레기 자리로 두 번 가서 두 번 다 "물체가 안 보임"
        if (round == 1) {
          writeResult("not_seen", false);
        }
        return false;
      }
      longest = std::max(longest, m->length);
      const std::string kind = kindOf(*m);
      const bool lying = kind == "lying";
      const auto it = targets.find(bearing_only_ ? std::string("standing") : kind);
      if (it == targets.end()) {
        RCLCPP_ERROR(logger(), "%s 목표가 없음 (mode:=record 로 먼저 기록)", kind.c_str());
        return false;
      }
      Target t = it->second;
      // 12-14 사용자 "집을 때 거리가 멂": 세운 페트(높이 0.17~0.22 m)는 목표 0.216 m 에 서도 ACT 가 0.256~0.260 m 로 재
      // "멂" 으로 거부 (집은 세운 물체 0.205~0.254 m). 키 큰 세운 물체만 tall_closer 만큼 더 다가선다 (캔·종이팩은 그대로)
      if (kind == "standing" && m->height >= tall_min_height_) {
        t.x -= tall_closer_;
      }
      if (bearing_only_) {
        const double r = std::hypot(t.x, t.y);
        if (r > bearing_only_closer_) {
          t.x *= (r - bearing_only_closer_) / r;
          t.y *= (r - bearing_only_closer_) / r;
        }
      }
      kind_ = kind;
      if (lying) {
        const auto pose = odom();
        if (pose) {
          const double axis = wrapHalfPi(m->yaw + yawOf(pose->orientation));
          if (prev_axis && std::abs(wrapHalfPi(axis - *prev_axis)) > max_axis_jump_) {
            RCLCPP_WARN(
              logger(), "누운 물체 긴 축이 지난 바퀴보다 %.0f° 바뀜 (한도 %.0f°) — 밀렸거나 잘려 보임, 더 쫓지 않고 멈춤",
              std::abs(wrapHalfPi(axis - *prev_axis)) * 180.0 / M_PI, max_axis_jump_ * 180.0 / M_PI);
            return false;
          }
          prev_axis = axis;
        }
      }

      // 로봇이 서야 할 방향 h (지금 로봇 기준 회전량)
      //   누워 있음: 물체 긴 축이 목표 각도로 보이게 → h = 지금 긴 축 - 목표 긴 축
      //   서 있음: 물체가 목표와 같은 방위에 보이게
      //   누워 있음이라도, 방위만 맞추는 제자리 회전 뒤 긴 축이 yaw_tolerance 안이면 서 있음처럼 방위로 맞춘다.
      //   옆 어긋남을 물러났다 들어오는 동작으로 고치면 실제로는 1/4 정도만 옮겨져서 (12-07 페트병, /odom 은 정상)
      //   맞춤이 끝나지 않았다. 제자리 회전 + 앞뒤는 서 있는 물체에서 한두 번에 맞았다.
      const double bearing_turn = wrapPi(std::atan2(m->y, m->x) - std::atan2(t.y, t.x));
      const double lying_turn = wrapHalfPi(m->yaw - t.yaw);
      // 모서리 맞춤 (서 있는 상자): 로봇이 h 돌면 보이는 긴 축은 m->yaw - h. 90° 마다 같은 모양이라 가까운 쪽 모서리로
      const bool corner = corner_ > 0.0 && !lying && !bearing_only_;
      const double corner_turn = std::remainder(m->yaw - corner_, M_PI / 2);
      const bool use_bearing = bearing_only_ || (!lying && !corner) ||
        (lying ? std::abs(wrapHalfPi(m->yaw - bearing_turn - t.yaw)) < yaw_tolerance_ :
        std::abs(std::remainder(m->yaw - bearing_turn - corner_, M_PI / 2)) < corner_tolerance_);
      const double h = use_bearing ? bearing_turn : (lying ? lying_turn : corner_turn);
      // 로봇이 서야 할 자리 P (지금 로봇 기준): 물체 - (h 만큼 돌린 목표 위치)
      const double px = m->x - (std::cos(h) * t.x - std::sin(h) * t.y);
      const double py = m->y - (std::sin(h) * t.x + std::cos(h) * t.y);
      // P 를 h 방향 기준으로 본 앞뒤·옆 거리
      const double along = std::cos(h) * px + std::sin(h) * py;
      const double side = -std::sin(h) * px + std::cos(h) * py;

      RCLCPP_INFO(
        logger(), "[%d] %s: 물체 x %.3f y %.3f 긴 축 %+.1f° | 할 일: 회전 %+.1f°, 앞뒤 %+.3f, 옆 %+.3f m",
        round, lying ? "누워 있음" : "서 있음", m->x, m->y, m->yaw * 180.0 / M_PI,
        h * 180.0 / M_PI, along, side);

      // 다른 물체 판단은 물체와 목표 자리 사이 거리로 한다. 로봇이 갈 자리 P 로 재면, 누운 물체가 많이 돌아 있을 때
      // 물체 둘레를 크게 돌아야 해서 P 가 멀어진다 (12-07 실물: 물체는 1 cm 옆, 63° 돌아 있는데 P 0.26 m)
      // 같은 거리를 아래 완료 판단(position_error)에도 쓴다
      const double offset = std::hypot(m->x - t.x, m->y - t.y);
      // 12-14 00:43: Lens 위치가 짧아 Nav2 가 0.54 m 앞에서 멈췄고, 정면(옆 3.5 cm) 그 종이팩을 "다른 물체" 로 거부해 집기 실패.
      // 정면 ±8 cm 로 곧게 더 먼 물체는 같은 대상으로 보고 다가간다 (12-13~14 거부 21 건 중 4 건, 옆 15~22 cm 다른 물체는 그대로 거부)
      const bool straight_ahead = std::abs(m->y - t.y) < 0.08 && m->x > t.x && m->x - t.x < max_offset_ + 0.15;
      if (offset > max_offset_ && !straight_ahead) {
        RCLCPP_ERROR(
          logger(), "물체가 예상 자리에서 %.2f m 떨어짐 (한도 %.2f m) — 다른 물체를 본 것 같아 움직이지 않음",
          offset, max_offset_);
        return false;
      }
      // 완료 판단은 물체 기준: 물체가 목표 자리에서 position_tolerance 안, 누워 있으면 긴 축도 yaw_tolerance 안.
      // (로봇이 가야 할 자리 P 로 판단하면, 서 있는 물체는 제자리 회전만 남은 3.7 cm 어긋남도 완료로 봤다, 12-07 실물)
      const double position_error = offset;
      const double yaw_error = lying && !bearing_only_ ? std::abs(wrapHalfPi(m->yaw - t.yaw)) :
        (corner && std::abs(std::remainder(m->yaw - corner_, M_PI / 2)) >= corner_tolerance_ ? M_PI : 0.0);
      const double tolerance = bearing_only_ ? bearing_only_tolerance_ :
        (lying ? position_tolerance_ : standing_position_tolerance_);
      if (position_error < tolerance && yaw_error < yaw_tolerance_) {
        RCLCPP_INFO(
          logger(), "맞춤 완료 (%d 바퀴): 목표와 위치 %.3f m, 긴 축 %.1f°",
          round, position_error, yaw_error * 180.0 / M_PI);
        last_ = *m;
        last_.length = longest;
        return true;
      }
      if (std::abs(side) < tolerance) {
        // 옆은 맞음: 제자리 회전 후 앞뒤만.
        // 누운 물체는 회전이 아주 작고 그만큼 돌지 않아 생기는 옆 어긋남(거리 × 각)이 허용의 절반 안이면 돌지 않는다.
        // 벽 옆에서는 1° 회전도 회전 검사에 걸려 실패한다. 서 있는 물체는 허용 0.7 cm 라 이렇게 하면 끝나지 않아 뺀다
        const bool small_turn = lying && std::abs(h) < skip_turn_ &&
          std::abs(h) * std::hypot(m->x, m->y) < 0.5 * position_tolerance_;
        if (small_turn) {
          RCLCPP_INFO(logger(), "  회전 %+.1f° 는 작아서 건너뜀 → 앞뒤만", h * 180.0 / M_PI);
        }
        if (!small_turn && backOffBeforeTurn(*m, lying || corner, h)) {
          continue;
        }
        if (!small_turn && !turn(h)) {
          // 12-13 20:20 페트: 서 있는 물체 앞 1.9° 만 남았는데 옆 장애물로 회전 중단 → 맞춤 실패, 다른 자리 돌다 2 분 허비.
          // 서 있는 물체는 ACT 가 물체를 다시 재서 팔 방향으로 맞추니, 작은 회전이 막히면 앞뒤만 맞추고 끝낸다
          if (lying || std::abs(h) >= skip_turn_ || !drive(along)) {
            return false;
          }
          RCLCPP_INFO(logger(), "맞춤 완료 (%d 바퀴): 회전 %+.1f° 는 막혀 건너뜀 (ACT 가 팔로 맞춤)", round, h * 180.0 / M_PI);
          last_ = *m;
          last_.length = longest;
          return true;
        }
        if (!drive(along)) {
          return false;
        }
      } else {
        // 옆으로 어긋남: P 에서 h 방향으로 backoff 만큼 뒤인 곳으로 갔다가, h 로 돌고, 직진해 들어온다.
        // 누운 물체는 긴 축 양 끝 어느 쪽에서 들어가도 되므로 가까운 쪽이 막혔으면 반대쪽 끝으로 돈다
        // (12-10 미션: 같은 쪽이 두 번 막혀 포기하고 건너뜀)
        Detour way = detourTo(*m, t, h);
        if ((lying || corner) && !use_bearing && !detourClear(way, *m)) {
          // 누운 물체는 반대쪽 끝, 상자 모서리는 옆 모서리
          const Detour other = detourTo(*m, t, wrapPi(h + (lying ? M_PI : (corner_turn > 0 ? -M_PI / 2 : M_PI / 2))));
          if (std::abs(other.distance) <= max_drive_ && detourClear(other, *m)) {
            RCLCPP_INFO(
              logger(), "  가까운 쪽 끝이 막힘 → 반대쪽 끝으로 (회전 %+.0f°, %+.2f m)", other.first_turn * 180.0 / M_PI,
              other.distance);
            way = other;
          } else {
            RCLCPP_WARN(logger(), "  물체 양쪽 끝이 다 좁음 → 가까운 쪽으로 해 봄 (막히면 멈춤)");
          }
        }
        // 두 번째 회전은 바퀴 시작 방향 기준으로 h 에 맞춘다: 후진하며 틀어진 방향도 여기서 지운다 (12-07 페트병 4~8° 쌓임)
        if (backOffBeforeTurn(*m, lying || corner, way.first_turn)) {
          continue;
        }
        const auto round_start = odom();
        if (!round_start) {
          return false;
        }
        const double start_yaw = yawOf(round_start->orientation);
        if (!turn(way.first_turn) || !drive(way.distance, true)) {
          return false;
        }
        const auto after = odom();
        if (!after || !turn(wrapPi(start_yaw + way.heading - yawOf(after->orientation))) || !drive(backoff_))
        {
          return false;
        }
      }
    }
    RCLCPP_WARN(logger(), "%d 바퀴 안에 못 맞춤", max_rounds_);
    return false;
  }

  // 누운 물체가 가까운데 크게 돌아야 하면 물러나기만 하고 true (다음 바퀴에 다시 잼). 못 물러나면 false (그대로 진행)
  bool backOffBeforeTurn(const Measure & m, bool lying, double angle)
  {
    const double d = std::hypot(m.x, m.y);
    if (!lying || std::abs(angle) < turn_backoff_min_turn_ || d >= turn_backoff_distance_) {
      return false;
    }
    // 최소 8 cm: 기준 바로 안쪽이면 2 cm 만 물러나 효과가 없었다 (12-12 실물 0.335 m)
    const double back = std::max(0.08, turn_backoff_distance_ - d + 0.02);
    RCLCPP_INFO(
      logger(), "  누운 물체가 %.2f m 앞인데 %+.0f° 돌아야 함 → 먼저 %.2f m 물러남", d, angle * 180.0 / M_PI, back);
    return drive(-back);
  }

  // 물체를 돌아 들어가는 길 (지금 로봇 기준): first_turn 돌고 distance 가고 (- 는 후진) heading 을 보고 backoff 직진
  struct Detour
  {
    double heading, first_turn, distance;
  };

  // 물체가 목표 자리 t 에 heading 방향으로 보이게 서는 길
  Detour detourTo(const Measure & m, const Target & t, double heading) const
  {
    const double c = std::cos(heading), s = std::sin(heading);
    const double bx = m.x - (c * t.x - s * t.y) - backoff_ * c;
    const double by = m.y - (s * t.x + c * t.y) - backoff_ * s;
    const double bearing = std::atan2(by, bx);
    const double distance = std::hypot(bx, by);
    // 가려는 곳이 뒤쪽이면 돌아서 가지 않고 후진한다
    const bool reverse = std::abs(bearing) > M_PI / 2;
    return {heading, reverse ? wrapPi(bearing - M_PI) : bearing, reverse ? -distance : distance};
  }

  // 길을 따라 차체를 조금씩 옮겨 보며 라이다 점(+ stop_distance)이나 물체(가운데·양 끝 + 3 cm)에 닿지 않으면 true
  bool detourClear(const Detour & way, const Measure & m)
  {
    std::vector<std::pair<double, double>> points;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      points = scan_points_;
    }
    const double ex = 0.5 * m.length * std::cos(m.yaw), ey = 0.5 * m.length * std::sin(m.yaw);
    const std::array<std::pair<double, double>, 3> object{{{m.x, m.y}, {m.x + ex, m.y + ey}, {m.x - ex, m.y - ey}}};
    // 로봇이 (x, y, yaw) 에 섰을 때 점이 차체 + margin 안인지
    const auto hits = [this](const std::pair<double, double> & p, double x, double y, double yaw, double margin) {
        const double dx = p.first - x, dy = p.second - y;
        const double bx = std::cos(yaw) * dx + std::sin(yaw) * dy, by = -std::sin(yaw) * dx + std::cos(yaw) * dy;
        return bx > body_rear_ - margin && bx < body_front_ + margin && std::abs(by) < body_half_width_ + margin;
      };
    const auto clear_at = [&](double x, double y, double yaw) {
        for (const auto & p : points) {
          const bool arm_zone = p.first > body_front_ && p.first < 0.35 && std::abs(p.second) < 0.10;  // look 자세의 팔
          if (!arm_zone && hits(p, x, y, yaw, stop_distance_)) {
            return false;
          }
        }
        return std::none_of(object.begin(), object.end(), [&](const auto & p) {return hits(p, x, y, yaw, 0.03);});
      };
    const double end_x = way.distance * std::cos(way.first_turn), end_y = way.distance * std::sin(way.first_turn);
    const double second_turn = wrapPi(way.heading - way.first_turn);
    constexpr int kSteps = 30;
    for (int i = 0; i <= kSteps; ++i) {
      const double f = static_cast<double>(i) / kSteps;
      if (!clear_at(0.0, 0.0, f * way.first_turn) || !clear_at(f * end_x, f * end_y, way.first_turn) ||
        !clear_at(end_x, end_y, way.first_turn + f * second_turn))
      {
        return false;
      }
    }
    return true;
  }

  // 맞춘 뒤 pick_standing / pick_lying 순서를 실행하고 그리퍼 값으로 쥐었는지 본다
  bool pick()
  {
    const std::string name = "pick_" + kind_;
    const auto steps = poses_.sequence(name);
    if (!steps) {
      RCLCPP_ERROR(logger(), "자세 파일에 %s 순서가 없음", name.c_str());
      return false;
    }
    for (const auto & step : *steps) {
      RCLCPP_INFO(logger(), "▶ %s", step.c_str());
      if (step == "open") {
        arm_.moveGripper(gripper_open_);
        std::this_thread::sleep_for(300ms);
        // 그리퍼가 안 벌어졌으면 팔을 뻗지 않는다 (물체를 밀기만 한다)
        const auto opened = arm_.gripperPosition();
        if (!opened || std::abs(*opened - gripper_open_) > 0.005) {
          RCLCPP_ERROR(
            logger(), "집기 실패 — 그리퍼가 안 벌어짐 (지금 %.4f, 목표 %.4f)", opened.value_or(NAN), gripper_open_);
          return false;
        }
      } else if (step == "close") {
        arm_.moveGripper(gripper_close_);  // 물체에 막히면 실패로 끝날 수 있다 → 값으로 판단
      } else if (const auto pose = poses_.pose(step)) {
        if (!arm_.moveArm(*pose)) {
          RCLCPP_ERROR(logger(), "자세 이동 실패: %s", step.c_str());
          return false;
        }
      } else {
        RCLCPP_ERROR(logger(), "없는 자세: %s", step.c_str());
        return false;
      }
    }
    std::this_thread::sleep_for(300ms);
    const auto gripper = arm_.gripperPosition();
    // 12-10 11 회차: 그리퍼 제어가 꺼져 벌어진 채(-0.0246)인데 빈손 기준만 봐서 "성공" 으로 나옴
    if (!gripper || *gripper < gripper_unclosed_max_) {
      RCLCPP_ERROR(
        logger(), "집기 실패 — 그리퍼가 안 닫힘 (지금 %.4f, %.3f 보다 벌어짐)", gripper.value_or(NAN),
        gripper_unclosed_max_);
      return false;
    }
    const bool held = *gripper < gripper_empty_min_;
    RCLCPP_INFO(
      logger(), "집기 %s (그리퍼 %.4f, 빈손 기준 %.3f 이상)", held ? "성공" : "실패 — 빈손",
      *gripper, gripper_empty_min_);
    return held;
  }

  // 깊이 크기로 종류를 정한다: can, pet, carton
  //   서 있음: 높이가 pet_min_length 이상이면 페트. 아니면 윗면이 네모(길쭉)하면 종이팩, 둥글면 캔
  //   누워 있음: 긴 축이 pet_min_length 이상이면 페트. 아니면 길이·폭÷두께·납작함 표시 중 둘 이상이면 종이팩
  std::string materialOf(const std::string & kind, const Measure & m) const
  {
    if (kind == "standing") {
      if (m.height >= pet_min_length_) {
        return "pet";
      }
      // 종이팩 표시 넷 중 둘 이상이면 종이팩. 12-08 실측 (0.33 m 앞, 종이팩은 두 방향):
      //            윗면 채움   높이          길쭉함
      //   캔       0.80~0.81  0.136~0.139  1.1~1.2
      //   종이팩   0.84~0.90  0.123~0.127  1.9~2.7
      // 크기 비율(긴 변/짧은 변)은 종이팩이 1.17~1.5 로 흔들려 캔(1.1)과 못 갈랐다 (미션에서 캔으로 판단)
      // 12-10 미션: 종이팩이 윗면 채움 0.84, 높이 0.133, 길쭉함 1.3 으로 재져 캔이 됨 → 짧은 변도 본다.
      // 12-08~10 짧은 변: 캔 0.057~0.065, 종이팩 0.045~0.054
      const int votes = (m.fill >= carton_min_fill_) + (m.height < carton_max_height_) +
        (m.elongation >= carton_min_elongation_) + (m.width > 0.0 && m.width < carton_max_width_);
      return votes >= 2 ? "carton" : "can";
    }
    if (m.length >= pet_min_length_) {
      return "pet";
    }
    // 종이팩 표시 셋 중 둘 이상이면 종이팩. 12-08 실측 (look 자세 0.35 m 앞, 8 번씩):
    //                  길이   폭     두께   폭÷두께  윗면 채움
    //   캔             0.149  0.064  0.051  1.25     0.89~0.93
    //   종이팩 납작    0.131  0.067  0.040  1.7      0.92~0.93
    //   종이팩 옆으로  0.128  0.052  0.055  0.95     0.96~0.98
    // 예전 기준(두께 0.055 이상 캔)은 누운 캔을 0.054 로 재 종이팩으로 판단했고, 옆으로 세운 종이팩은 캔이 된다
    const double ratio = m.height > 0.0 ? m.width / m.height : 0.0;
    const int votes = (m.length < carton_max_lying_length_) +
      (ratio < can_min_lying_ratio_ || ratio > can_max_lying_ratio_) +
      (m.height < carton_max_lying_height_ || m.fill >= carton_min_lying_fill_);
    return votes >= 2 ? "carton" : "can";
  }

  // 서 있음: 바닥 긴 변 item_max_standing_length 이하. 누워 있음: 긴 변 item_max_lying_length·짧은 변 item_max_lying_width 이하
  bool looksLikeItem(const std::string & kind, const Measure & m) const
  {
    if (kind == "standing") {
      return m.length <= item_max_standing_length_;
    }
    return m.length <= item_max_lying_length_ && m.width <= item_max_lying_width_;
  }

  void writeResult(const std::string & material, bool held) const
  {
    YAML::Node out;
    out["material"] = material;
    out["kind"] = kind_;
    out["held"] = held;
    out["length"] = last_.length;
    out["width"] = last_.width;
    out["height"] = last_.height;
    std::ofstream(result_file_) << out << "\n";
  }

  // 멈춘 상태에서 새 탐지 samples 개를 모아 평균한다 (긴 축은 2배 각의 평균)
  // 누운 물체 앞쪽 끝이 깊이 탐지 범위 가까운 끝에 걸려 있으면 긴 축이 잘려 재진다 (12-07 실물: 0.18 m 페트병이
  // 맞춤 자리에서 0.14 m → 캔). 그럴 때만 앞끝이 범위 안으로 들어오게 물러나서 다시 재고, 같은 거리만큼 돌아온다
  bool remeasureIfClipped()
  {
    if (kind_ != "lying" || last_.length >= pet_min_length_) {
      return true;
    }
    const double near_end = last_.x - 0.5 * last_.length * std::abs(std::cos(last_.yaw)) -
      0.5 * last_.width * std::abs(std::sin(last_.yaw));
    if (near_end > near_limit_ + 0.01) {
      return true;
    }
    const double back = std::clamp(near_limit_ + 0.04 - near_end, 0.04, 0.10);
    RCLCPP_INFO(
      logger(), "앞쪽 끝 x %.3f m 가 탐지 범위 끝에 걸림 → %.2f m 물러나 길이 다시 재기", near_end, back);
    if (!drive(-back)) {
      return false;
    }
    const auto m = measure();
    if (m) {
      RCLCPP_INFO(logger(), "  다시 잰 길이 %.3f m (전 %.3f m)", m->length, last_.length);
      last_.length = std::max(last_.length, m->length);
    }
    return drive(back);
  }

  std::optional<Measure> measure()
  {
    std::this_thread::sleep_for(500ms);  // 멈춘 직후 흔들림이 가라앉게
    {
      std::lock_guard<std::mutex> lock(mutex_);
      objects_.clear();
      sizes_.clear();
      fills_.clear();
      elongations_.clear();
    }
    const auto enough_samples = [this] {
        std::lock_guard<std::mutex> lock(mutex_);
        return objects_.size() >= static_cast<size_t>(samples_);
      };
    if (!waitFor(enough_samples, 10s)) {
      RCLCPP_ERROR(logger(), "물체가 안 보임 (depth_object_node 가 떠 있는지, 물체가 화면 안인지 확인)");
      return std::nullopt;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    Measure sum{0, 0, 0, 0};
    double c = 0, s = 0;
    for (const auto & o : objects_) {
      sum.x += o.x;
      sum.y += o.y;
      sum.height += o.height;
      c += std::cos(2 * o.yaw);
      s += std::sin(2 * o.yaw);
    }
    const double n = static_cast<double>(objects_.size());
    Measure result{sum.x / n, sum.y / n, 0.5 * std::atan2(s, c), sum.height / n};
    for (const auto & size : sizes_) {
      result.length += size.x / sizes_.size();
      result.width += size.y / sizes_.size();
    }
    if (!fills_.empty()) {
      result.fill = 0.0;
      for (const double f : fills_) {
        result.fill += f / fills_.size();
      }
    }
    for (const double e : elongations_) {
      result.elongation += e / elongations_.size();
    }
    return result;
  }

  std::string kindOf(const Measure & m) const
  {
    return m.height >= standing_min_height_ ? "standing" : "lying";
  }

  std::map<std::string, Target> loadTargets() const
  {
    std::map<std::string, Target> targets;
    if (!std::filesystem::exists(targets_file_)) {
      return targets;
    }
    try {
      for (const auto & item : YAML::LoadFile(targets_file_)) {
        const auto v = item.second.as<std::vector<double>>();
        if (v.size() == 3) {
          targets[item.first.as<std::string>()] = {v[0], v[1], v[2]};
        }
      }
    } catch (const YAML::Exception & e) {
      RCLCPP_ERROR(logger(), "목표 파일을 못 읽음: %s", e.what());
    }
    return targets;
  }

  // 제자리 회전 (rad, + 는 왼쪽). /odom 방향으로 잰다
  bool turn(double angle)
  {
    if (std::abs(angle) < 0.01) {
      return true;
    }
    if (std::abs(angle) > max_turn_) {
      RCLCPP_ERROR(logger(), "회전 %.0f° 는 너무 큼 (한도 %.0f°) — 멈춤", angle * 180 / M_PI, max_turn_ * 180 / M_PI);
      return false;
    }
    const auto start = odom();
    if (!start) {
      return false;
    }
    const double start_yaw = yawOf(start->orientation);
    const bool ok = move(
      "회전", angle, 0.01, 0.005,
      [&](const geometry_msgs::msg::Pose & now) {return angle - wrapPi(yawOf(now.orientation) - start_yaw);},
      [&](double error, geometry_msgs::msg::Twist & cmd) {
        // 오차에 비례해 느려지되 너무 느리면 안 움직이므로 하한
        cmd.angular.z = std::copysign(std::clamp(1.5 * std::abs(error), 0.08, angular_speed_), error);
      });
    if (const auto end = odom()) {
      RCLCPP_INFO(
        logger(), "  회전 명령 %+.1f° → /odom %+.1f°", angle * 180 / M_PI,
        wrapPi(yawOf(end->orientation) - start_yaw) * 180 / M_PI);
    }
    return ok;
  }

  // 직진 (m, - 는 후진). /odom 위치로 잰다
  // check_front: 전진할 때 앞 장애물도 본다. 물체를 돌아가는 구간용 (물체로 다가가는 직진은 물체가 앞에 있어 안 본다)
  bool drive(double distance, bool check_front = false)
  {
    if (std::abs(distance) < 0.003) {
      return true;
    }
    if (std::abs(distance) > max_drive_) {
      RCLCPP_ERROR(logger(), "직진 %.2f m 는 너무 큼 (한도 %.2f m) — 멈춤", distance, max_drive_);
      return false;
    }
    if (distance < 0) {
      const double free = freeBehind();
      if (-distance > free - stop_distance_) {
        RCLCPP_ERROR(
          logger(), "뒤가 %.2f m 밖에 안 비어서 %.2f m 후진 못 함 — 멈춤", free, -distance);
        return false;
      }
    }
    check_front = check_front && distance > 0;
    if (check_front) {
      const double free = freeAhead();
      if (distance > free - stop_distance_) {
        RCLCPP_ERROR(
          logger(), "앞이 %.2f m 밖에 안 비어서 %.2f m 전진 못 함 — 멈춤", free, distance);
        return false;
      }
    }
    const auto start = odom();
    if (!start) {
      return false;
    }
    const double heading = yawOf(start->orientation);
    auto moved = [&](const geometry_msgs::msg::Pose & now) {
        return std::cos(heading) * (now.position.x - start->position.x) +
               std::sin(heading) * (now.position.y - start->position.y);
      };
    const bool ok = move(
      "직진", distance, 0.003, 0.002,
      [&](const geometry_msgs::msg::Pose & now) {return distance - moved(now);},
      [&](double error, geometry_msgs::msg::Twist & cmd) {
        cmd.linear.x = std::copysign(std::clamp(1.5 * std::abs(error), 0.02, linear_speed_), error);
        // 출발 방향을 붙잡는다: 직진 중 틀어지면 반대로 돌려 준다
        if (const auto now = odom()) {
          cmd.angular.z = std::clamp(2.0 * wrapPi(heading - yawOf(now->orientation)), -0.3, 0.3);
        }
      },
      check_front);
    if (const auto end = odom()) {
      RCLCPP_INFO(
        logger(), "  직진 명령 %+.3f m → /odom %+.3f m (방향 틀어짐 %+.1f°)", distance, moved(*end),
        wrapPi(yawOf(end->orientation) - heading) * 180 / M_PI);
    }
    return ok;
  }

  // 20 Hz 로 속도를 보내다가 남은 오차가 tolerance 안이면 멈춘다 (게이트는 0.3 s 끊기면 멈춤).
  // 안전장치: 오차가 처음보다 커지면 (반대로 움직임) 또는 1.5 s 동안 줄지 않으면 (안 움직임) 바로 멈춘다
  template<typename ErrorOf, typename Command>
  bool move(
    const char * what, double goal, double tolerance, double progress,
    ErrorOf error_of, Command command, bool check_front = false)
  {
    const auto begin = std::chrono::steady_clock::now();
    const auto deadline = begin + std::chrono::duration<double>(std::abs(goal) / (goal == 0 ? 1 : 0.02) + 5.0);
    double best = std::abs(goal);  // 지금까지 가장 작은 남은 오차
    auto last_progress = begin;
    std::string failure = "시간 안에 안 끝남";
    bool done = false;
    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
      const auto now = odom();
      if (!now) {
        failure = "/odom 없음";
        break;
      }
      const double error = error_of(*now);
      if (std::abs(error) < tolerance) {
        done = true;
        break;
      }
      if (const auto why = blocked(what, goal, error)) {
        failure = *why;
        break;
      }
      if (check_front && freeAhead() < stop_distance_) {
        failure = "앞에 장애물";
        break;
      }
      if (std::abs(error) > std::abs(goal) + 5 * tolerance) {
        failure = "반대로 움직임 (오차가 커짐, /odom 방향 확인)";
        break;
      }
      const auto t = std::chrono::steady_clock::now();
      if (std::abs(error) < best - progress) {
        best = std::abs(error);
        last_progress = t;
      } else if (t - last_progress > 1500ms) {
        failure = "1.5 s 동안 진전 없음 (막혔거나 /odom 이 안 바뀜)";
        break;
      }
      geometry_msgs::msg::Twist twist;
      command(error, twist);
      publishVelocity(twist);
      std::this_thread::sleep_for(50ms);
    }
    for (int i = 0; i < 5; ++i) {  // 확실히 멈추게 0 을 몇 번
      publishVelocity(geometry_msgs::msg::Twist{});
      std::this_thread::sleep_for(50ms);
    }
    if (!done) {
      RCLCPP_ERROR(logger(), "%s 중단: %s", what, failure.c_str());
    }
    return done;
  }

  // 지금 시각·base_link 를 붙여 /cmd_vel 로 보낸다
  void publishVelocity(const geometry_msgs::msg::Twist & twist)
  {
    geometry_msgs::msg::TwistStamped cmd;
    cmd.header.stamp = node_.now();
    cmd.header.frame_id = "base_link";
    cmd.twist = twist;
    cmd_pub_->publish(cmd);
  }

  // 라이다 점을 base_footprint 좌표로 담아 둔다 (라이다 위치는 TF 에서 한 번 읽음)
  void onScan(const sensor_msgs::msg::LaserScan & msg)
  {
    if (!scan_pose_) {
      try {
        const auto t = tf_buffer_->lookupTransform("base_footprint", msg.header.frame_id, tf2::TimePointZero).transform;
        tf2::Quaternion q(t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w);
        double roll, pitch, yaw;
        tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
        scan_pose_ = std::array<double, 3>{t.translation.x, t.translation.y, yaw};
      } catch (const tf2::TransformException &) {
        return;
      }
    }
    std::vector<std::pair<double, double>> points;
    const auto & [sx, sy, syaw] = *scan_pose_;
    for (size_t i = 0; i < msg.ranges.size(); ++i) {
      const double range = msg.ranges[i];
      if (!std::isfinite(range) || range < msg.range_min) {
        continue;
      }
      const double a = syaw + msg.angle_min + i * msg.angle_increment;
      const double x = sx + range * std::cos(a), y = sy + range * std::sin(a);
      const bool on_body = x > body_rear_ - body_margin_ && x < body_front_ + body_margin_ &&
        std::abs(y) < body_half_width_ + body_margin_;
      if (!on_body) {
        points.emplace_back(x, y);
      }
    }
    std::lock_guard<std::mutex> lock(mutex_);
    scan_points_ = std::move(points);
    scan_time_ = std::chrono::steady_clock::now();
  }

  // 차체 뒤 끝(+ 여유) 뒤로 차체 폭 안에서 가장 가까운 장애물까지 거리 (m)
  double freeBehind()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    double free = 1.0;
    const double rear = body_rear_ - body_margin_;
    for (const auto & [x, y] : scan_points_) {
      if (x < rear && std::abs(y) < body_half_width_ + 0.02) {
        free = std::min(free, rear - x);
      }
    }
    return free;
  }

  // 차체 앞 끝(+ 여유) 앞으로 차체 폭 안에서 가장 가까운 장애물까지 거리 (m)
  // 앞 가운데 가까운 곳(x 0.35 m, 좌우 0.10 m 안)은 look 자세의 팔이 라이다에 걸릴 수 있어 뺀다
  double freeAhead()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    double free = 1.0;
    const double front = body_front_ + body_margin_;
    for (const auto & [x, y] : scan_points_) {
      const bool arm_zone = x < 0.35 && std::abs(y) < 0.10;
      if (x > front && !arm_zone && std::abs(y) < body_half_width_ + 0.02) {
        free = std::min(free, x - front);
      }
    }
    return free;
  }

  // 움직이는 중 막혔으면 이유. 후진: 바로 뒤. 회전: 남은 회전각(remaining)만큼 차체를 3° 씩 돌려 보며
  // 차체 사각형(+ stop_distance)에 들어오는 점이 있으면 막힘 (앞의 물체 자리는 뺌).
  // 예전에는 모서리가 쓰는 원(반지름 0.31 m) 안이면 다 막아서, 옆 24 cm 장애물 때문에 +20° 회전도 못 했다 (12-07 미션)
  std::optional<std::string> blocked(const std::string & what, double goal, double remaining)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (std::chrono::steady_clock::now() - scan_time_ > 1s) {
      return std::string("라이다 /scan 이 1 초 넘게 안 옴");
    }
    const bool reversing = what == "직진" && goal < 0;
    const bool turning = what == "회전";
    const double rear = body_rear_ - body_margin_;
    const double step = 3.0 * M_PI / 180.0;
    const int steps = static_cast<int>(std::ceil(std::abs(remaining) / step));
    const auto hits_body = [&](double x, double y) {
        for (int i = 0; i <= steps; ++i) {
          // 로봇이 a 만큼 돈 뒤 차체 기준으로 본 점 = 점을 -a 만큼 돌린 것
          const double a = remaining * i / std::max(steps, 1);
          const double bx = std::cos(a) * x + std::sin(a) * y;
          const double by = -std::sin(a) * x + std::cos(a) * y;
          if (bx > body_rear_ - stop_distance_ && bx < body_front_ + stop_distance_ &&
            std::abs(by) < body_half_width_ + stop_distance_)
          {
            return true;
          }
        }
        return false;
      };
    for (const auto & [x, y] : scan_points_) {
      if (reversing && x < rear && x > rear - stop_distance_ && std::abs(y) < body_half_width_ + 0.02) {
        return "뒤 " + std::to_string(static_cast<int>((rear - x) * 100)) + " cm 에 장애물";
      }
      const bool object_zone = x > body_front_ && std::abs(y) < 0.10;
      if (turning && !object_zone && hits_body(x, y)) {
        return "돌면 차체가 닿을 장애물 (x " + std::to_string(static_cast<int>(x * 100)) +
               " cm, y " + std::to_string(static_cast<int>(y * 100)) + " cm)";
      }
    }
    return std::nullopt;
  }

  // 물체 없이 바퀴와 /odom 만 시험: 3 cm 전진·후진, 10° 왼쪽·오른쪽
  bool odomTest()
  {
    RCLCPP_INFO(logger(), "오도메트리 시험: 3 cm 전진 → 후진, 10° 왼쪽 → 오른쪽 (로봇 주변 비우기)");
    return drive(0.03) && drive(-0.03) && turn(10 * M_PI / 180) && turn(-10 * M_PI / 180);
  }

  std::optional<geometry_msgs::msg::Pose> odom()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!odom_) {
      RCLCPP_ERROR_THROTTLE(logger(), *node_.get_clock(), 2000, "/odom 이 안 옴");
    }
    return odom_;
  }

  template<typename Condition>
  bool waitFor(Condition condition, std::chrono::seconds timeout)
  {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
      if (condition()) {
        return true;
      }
      std::this_thread::sleep_for(100ms);
    }
    return false;
  }

  rclcpp::Logger logger() const {return node_.get_logger();}

  rclcpp::Node & node_;
  ArmClient & arm_;
  PoseStore poses_;
  std::string targets_file_, mode_, look_pose_, kind_;
  bool pick_;
  double standing_min_height_, position_tolerance_, standing_position_tolerance_, yaw_tolerance_, backoff_;
  double skip_turn_, corner_, corner_tolerance_;
  double turn_backoff_distance_, turn_backoff_min_turn_, max_axis_jump_;
  int max_rounds_, samples_;
  bool bearing_only_ = false;
  double bearing_only_tolerance_ = 0.015;
  double bearing_only_closer_ = 0.025;
  double tall_closer_ = 0.03, tall_min_height_ = 0.16;
  double max_drive_, max_turn_, max_offset_;
  double linear_speed_, angular_speed_;
  double gripper_open_, gripper_close_, gripper_empty_min_, gripper_unclosed_max_;

  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr object_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Vector3Stamped>::SharedPtr size_sub_, shape_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  std::optional<std::array<double, 3>> scan_pose_;
  std::vector<std::pair<double, double>> scan_points_;
  std::chrono::steady_clock::time_point scan_time_{};
  double body_rear_, body_front_, body_half_width_, body_margin_, stop_distance_;
  std::vector<geometry_msgs::msg::Vector3> sizes_;
  std::vector<double> fills_, elongations_;
  Measure last_{0, 0, 0, 0};  // 맞춤이 끝났을 때의 측정 (종류 판단용)
  std::string result_file_;
  double near_limit_;
  double pet_min_length_, carton_min_fill_;
  double item_max_standing_length_, item_max_lying_length_, item_max_lying_width_;
  double carton_max_lying_length_, can_min_lying_ratio_, can_max_lying_ratio_, carton_max_lying_height_,
    carton_min_lying_fill_;
  double carton_max_height_, carton_min_elongation_, carton_max_width_;
  std::mutex mutex_;
  std::optional<geometry_msgs::msg::Pose> odom_;
  std::vector<Measure> objects_;
};

}  // namespace
}  // namespace recycle_solo

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("align_node");
  recycle_solo::ArmClient arm(*node);
  recycle_solo::Align align(*node, arm);

  // 노드는 뒤에서 spin, 앞에서는 순서대로 맞춤 절차를 진행한다
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::thread spinner([&executor]() {executor.spin();});

  const bool ok = align.run();

  executor.cancel();
  spinner.join();
  rclcpp::shutdown();
  return ok ? 0 : 1;
}

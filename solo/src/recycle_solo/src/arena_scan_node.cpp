// 경기장 스캔 노드 (3단계-2·3): scan_high 자세(카메라를 높이 든 자세, teach 로 저장)에서 팔 joint1 을
// sweep_min~sweep_max 까지 sweep_step 씩 돌리며, 각도마다 팔이 멈춘 뒤 dwell 초 동안의 영상만 쓴다
// (움직이는 중에는 흔들리고 TF 가 늦다). 위치는 모두 /amcl_pose 로 지도(map) 좌표로 바꾼다.
//
// 1) 수거함: AprilTag(36h11) ID 30 = 캔, 31 = 페트, 32 = 종이팩. 태그 크기를 몰라도 되게 태그 안쪽 깊이 중앙값으로
//    거리를 잰다. → data/bins.yaml (이전에 찾은 것은 남기고 다시 찾은 것만 바꾼다)
// 2) 바닥 물체: 깊이 점마다 바닥 평면(RANSAC) 위 높이를 재서, 바닥보다 높은 점을 지도 격자(grid)에 모은다.
//    지도 벽 근처·수거함 근처는 뺀다. 다 돌면 격자 덩어리마다 위치·크기·높이를 재서
//    작고 낮으면 item(쓰레기), 크거나 높으면 obstacle(장애물)로 data/objects.yaml 에 쓴다 (매번 새로).
//    쓰레기 종류(캔·페트·종이팩)는 여기서 정하지 않는다: 물체 앞에 가서 가까이 본다 (12-07 사용자 결정).
//   ros2 run recycle_solo arena_scan_node
#include <algorithm>
#include <atomic>
#include <ctime>
#include <filesystem>
#include <thread>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <random>
#include <set>
#include <string>
#include <vector>

#include <ament_index_cpp/get_package_share_path.hpp>
#include <cv_bridge/cv_bridge.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <image_transport/image_transport.hpp>
#include <opencv2/aruco.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2/LinearMath/Matrix3x3.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/LinearMath/Transform.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>
#include <yaml-cpp/yaml.h>

#include "recycle_solo/solo_paths.hpp"
#include "recycle_solo/arm_client.hpp"
#include "recycle_solo/pose_store.hpp"

namespace
{
// 태그 ID → 수거함 종류
const std::map<int, std::string> kBinNames = {{30, "can"}, {31, "pet"}, {32, "carton"}};

// 바닥 위 높이를 잰 점 하나 (지도 기준)
struct FloorPoint
{
  double x, y, height;
  double angle;  // 찍을 때 joint1 각도 (rad, 디버그용)
};

double median(std::vector<double> values)
{
  std::nth_element(values.begin(), values.begin() + values.size() / 2, values.end());
  return values[values.size() / 2];
}
}  // namespace

class ArenaScanNode : public rclcpp::Node
{
public:
  ArenaScanNode()
  : Node("arena_scan_node"), arm_(*this), tf_buffer_(get_clock()), tf_listener_(tf_buffer_)
  {
    min_samples_ = declare_parameter<int>("min_samples", 3);
    bin_max_range_ = declare_parameter<double>("bin_max_range", 1.2);  // 이보다 멀리서 본 태그는 위치에 안 씀 (m)
    bin_min_range_ = declare_parameter<double>("bin_min_range", 0.25);  // 이보다 가까이서 본 태그는 안 씀
    bin_max_jump_ = declare_parameter<double>("bin_max_jump", 0.10);  // 저장된 자리에서 이보다 멀면 안 받음
    // 태그가 다른 수거함 자리에서 이 안에 보이면 두 수거함이 맞바뀐 것으로 본다 (자리 사이는 0.4 m 넘게 떨어져 있음)
    bin_swap_distance_ = declare_parameter<double>("bin_swap_distance", 0.15);
    refresh_bins_ = declare_parameter<bool>("refresh_bins", false);  // true 면 이미 아는 수거함 자리도 새로 잰 값으로  // 태그마다 이보다 적게 잡히면 저장하지 않음
    scan_pose_ = declare_parameter<std::string>("scan_pose", "scan_high");
    poses_file_ = declare_parameter<std::string>(
      "poses_file", recycle_solo::solo_ws() + "/data/poses.yaml");
    sweep_min_ = declare_parameter<double>("sweep_min_deg", -120.0) * M_PI / 180.0;
    sweep_max_ = declare_parameter<double>("sweep_max_deg", 120.0) * M_PI / 180.0;
    // 12-08: 20° 13 각도 × (이동 1.4 + 기다림 1 + 모음 2 s) = 한 자세 약 65 s 로 느렸다 → 30° 9 각도, 0.5 + 1 s.
    // 카메라 가로 시야가 약 70° 라 30° 간격이면 이웃 각도와 절반쯤 겹친다. 깊이는 1 초에 약 6 장 들어온다
    sweep_step_ = declare_parameter<double>("sweep_step_deg", 30.0) * M_PI / 180.0;
    dwell_ = declare_parameter<double>("dwell", 1.0);  // 각도마다 영상 모으는 시간 (s)
    dwell_max_ = declare_parameter<double>("dwell_max", 4.0);  // 영상이 늦으면 이때까지 기다림 (s)
    min_frames_ = declare_parameter<int>("min_frames", 4);     // 각도마다 이만큼은 모은다
    settle_ = declare_parameter<double>("settle", 0.5);  // 팔이 선 뒤 영상 모으기 전에 기다리는 시간 (s)
    sweep_reverse_ = declare_parameter<bool>("sweep_reverse", false);  // true 면 큰 각도부터 (앞 스캔이 끝난 쪽에서 시작)
    return_to_base_ = declare_parameter<bool>("return_to_base", true);  // 끝나고 팔을 스캔 자세 가운데로 되돌릴지
    show_ = declare_parameter<bool>("show", true);     // 영상 창에 찾은 태그 표시 (팔 방향 맞출 때)
    bins_file_ = declare_parameter<std::string>(
      "bins_file", recycle_solo::solo_ws() + "/data/bins.yaml");
    dictionary_ = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_APRILTAG_36h11);

    // 바닥 물체 파라미터
    objects_file_ = declare_parameter<std::string>(
      "objects_file", recycle_solo::solo_ws() + "/data/objects.yaml");
    map_yaml_ = declare_parameter<std::string>(
      "map_yaml", (ament_index_cpp::get_package_share_path("recycle_solo") / "config/nav/arena_slam.yaml").string());
    pixel_step_ = declare_parameter<int>("pixel_step", 4);            // 깊이 픽셀을 몇 칸마다 쓸지
    // 카메라에서 이보다 먼 점은 버림 (m). 2.5 m 에서는 먼 바닥·벽 잡음 덩어리가 많았다 (12-07 실물)
    max_range_ = declare_parameter<double>("max_range", 2.0);
    min_height_ = declare_parameter<double>("min_height", 0.025);     // 바닥 위 이보다 높아야 물체 (m)
    max_height_ = declare_parameter<double>("max_height", 0.45);      // 이보다 높은 점은 버림 (m)
    floor_band_ = declare_parameter<double>("floor_band", 0.08);
    self_radius_ = declare_parameter<double>("self_radius", 0.36);  // base_footprint 에서 이 거리 안 점은 로봇 자신  // 바닥 평면 맞출 때 쓰는 점 높이 (base_footprint ±)
    plane_tolerance_ = declare_parameter<double>("plane_tolerance", 0.015);
    // 지도 벽에서 이만큼은 뺌 (m). 8 cm 로는 먼 벽·칸막이 끝이 높이 36~39 cm 얇은 덩어리로 잡혔지만 (12-07) 그런 덩어리는
    // item_max_height 0.28 m 를 넘어 장애물로 분류된다. 12 cm 로는 벽에 붙은 캔·종이팩을 통째로 버렸다 (12-08 미션) → 5 cm
    wall_margin_ = declare_parameter<double>("wall_margin", 0.05);
    // 수거함 태그에서 이만큼은 뺌 (m). 20 cm 로는 수거함 몸통 앞부분이 물체로 잡혔다 (12-07 실물)
    // 12-09: 0.30 이면 수거함에 넣은 페트병(위로 튀어나옴)이 태그에서 0.33 m 에 쓰레기로 잡혀 다시 집으러 갔다
    bin_margin_ = declare_parameter<double>("bin_margin", 0.40);
    // 영상 시각의 TF 가 올 때까지 기다리는 시간. 팔 관절 TF 가 Wi-Fi 로 영상보다 0.5 s 넘게 늦게 오기도 해서
    // 0.3 s 로는 스캔마다 6~11 장을 버렸다 (12-07 미션, "extrapolation into the future")
    tf_wait_ = declare_parameter<double>("tf_wait", 1.0);
    grid_ = declare_parameter<double>("grid", 0.02);                  // 모으는 격자 한 칸 (m)
    min_hits_ = declare_parameter<int>("min_hits", 3);                // 칸에 이만큼 찍혀야 물체 칸
    // 덩어리가 이만큼 다른 팔 각도에서 보여야 물체 (한 각도에서만 보인 높이 5 cm 잡음이 있었다, 12-07 실물.
    // 화각 69°·20° 간격이라 진짜 물체는 보통 2~3 각도에서 보인다)
    min_views_ = declare_parameter<int>("min_views", 2);
    min_cells_ = declare_parameter<int>("min_cells", 6);              // 덩어리가 이보다 작으면 잡음 (4~5 칸 잡음 있었음)
    item_max_size_ = declare_parameter<double>("item_max_size", 0.25);     // 긴 변이 이보다 크면 장애물 (m)
    item_max_height_ = declare_parameter<double>("item_max_height", 0.28); // 이보다 높으면 장애물 (m)
    // 짧은 변이 이보다 크면 장애물 (m). 박스 22 × 19 cm 가 긴 변 기준만으로는 물체로 잡혔다 (12-07 실물, 캔은 11 cm 이하)
    item_max_width_ = declare_parameter<double>("item_max_width", 0.13);
    // 벽에서 wall_piece_distance 안, 폭이 wall_piece_max_width 이하인 덩어리는 벽 조각 (아래 분류 참고)
    wall_piece_max_width_ = declare_parameter<double>("wall_piece_max_width", 0.03);
    wall_piece_distance_ = declare_parameter<double>("wall_piece_distance", 0.15);
    pole_min_height_ = declare_parameter<double>("pole_min_height", 0.18);
    pole_distance_ = declare_parameter<double>("pole_distance", 0.10);
    item_min_wall_ = declare_parameter<double>("item_min_wall", 0.12);
    skip_wall_m_ = declare_parameter<double>("skip_wall_m", 0.55);  // 그 방향 라이다 거리(중앙값)가 이보다 가까우면 스캔 각도 건너뜀 (0 = 끔)  // 지도 벽에서 이보다 가까운 덩어리는 물체로 안 봄 (m)
    loadMap();

    info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      "/camera/aligned_depth_to_color/camera_info", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        info_ = msg;
      });
    // AMCL 위치는 Nav2 쪽에서 wifi_relay_node 가 로봇 도메인으로 옮겨 준다 (움직일 때만 갱신, 마지막 값 유지)
    recheck_class_ = declare_parameter<std::string>("recheck_class", "");  // 미션이 찾는 종류 (빈 값 = 다시 보기 안 함)
    clipped_sub_ = create_subscription<std_msgs::msg::String>(
      "/recycle/objects_clipped", 10, [this](std_msgs::msg::String::ConstSharedPtr msg) {
        // act_pick_server 는 사진을 찍은 뒤 팔이 안 움직였을 때만 낸다 (still_since) → 탐지가 1 초쯤 늦게 와도 팔은 아직 그 각도
        if (!recheck_class_.empty() && sweeping_ && msg->data.find("\"" + recheck_class_ + "\"") != std::string::npos) {
          std::lock_guard<std::mutex> lock(mutex_);
          clipped_angles_.insert(sweep_angle_);
        }
      });
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      "/scan", rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::LaserScan::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        scan_ = msg;
      });
    pose_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/amcl_pose", rclcpp::QoS(5).reliable().transient_local(),
      [this](geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        robot_pose_ = msg;
      });
  }

  // image_transport 구독은 shared_from_this 가 필요해서 생성 뒤에 만든다
  void start()
  {
    depth_sub_ = image_transport::create_subscription(
      *this, "/camera/aligned_depth_to_color/image_raw",
      [this](const sensor_msgs::msg::Image::ConstSharedPtr & msg) {
        {
          std::lock_guard<std::mutex> lock(mutex_);
          depth_ = msg;
        }
        if (collecting_) {
          collectFloorPoints(msg);
        }
      },
      "compressedDepth", rclcpp::SensorDataQoS());
    color_sub_ = image_transport::create_subscription(
      *this, "/camera/color/image_raw",
      [this](const sensor_msgs::msg::Image::ConstSharedPtr & msg) {onColor(msg);},
      "compressed", rclcpp::SensorDataQoS());
  }

  bool finished() const {return finished_;}
  bool failed() const {return failed_;}

  // 팔을 돌리며 태그를 모으고 저장한다 (다른 스레드에서 부른다: 팔 명령은 결과를 기다리며 멈춘다)
  void sweep()
  {
    recycle_solo::PoseStore store(poses_file_);
    const auto base = store.pose(scan_pose_);
    if (!base) {
      RCLCPP_ERROR(get_logger(), "자세 %s 가 없음 (teach 로 카메라를 높이 든 자세를 저장)", scan_pose_.c_str());
      finished_ = true;
      return;
    }
    // 켜자마자는 /joint_states 를 아직 못 받았을 수 있다 (12-07 실물) → 5 초까지 기다린다
    for (int i = 0; i < 50 && rclcpp::ok() && !arm_.armPosition(); ++i) {
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    RCLCPP_INFO(
      get_logger(), "팔을 %s 자세로 두고 joint1 %.0f°~%.0f° 를 %.0f° 씩 돌며 태그 30 캔, 31 페트, 32 종이팩을 찾음",
      scan_pose_.c_str(), sweep_min_ * 180 / M_PI, sweep_max_ * 180 / M_PI, sweep_step_ * 180 / M_PI);
    int total_frames = 0;
    std::vector<std::pair<double, cv::Mat>> shots;  // 각도별 마지막 컬러 영상 (끝에 한 장으로 묶어 저장)
    std::vector<double> angles;
    for (double angle = sweep_min_; angle <= sweep_max_ + 1e-6; angle += sweep_step_) {
      angles.push_back(angle);
    }
    if (sweep_reverse_) {
      std::reverse(angles.begin(), angles.end());
    }
    // 한 각도: 팔을 pose + angle 로 두고 dwell 동안 모은다. 팔 이동이 끝내 안 되면 false
    const auto look = [&](const recycle_solo::ArmJoints & pose, double angle) -> bool {
      auto target = pose;
      target[0] = pose[0] + angle;
      // 게이트가 가끔 거부한다: Pi 가 바빠 joint_states 가 0.5 s 넘게 늦으면 "joint_states 가 오래됨"
      // (12-08 Pi 부하 4.6, controller_manager overrun). 1 초 간격으로 세 번까지 다시 보낸다
      bool moved = arm_.moveArm(target);
      for (int retry = 0; !moved && retry < 3 && rclcpp::ok(); ++retry) {
        std::this_thread::sleep_for(std::chrono::seconds(1));
        moved = arm_.moveArm(target);
      }
      if (!moved) {
        // 그래도 안 되면 남은 각도는 건너뛰고 지금까지 모은 것으로 저장한다.
        // 예전에는 저장 없이 끝나서 미션이 지난 objects.yaml 을 읽었다 (12-08: 11 각도 모은 바닥 점을 버림)
        RCLCPP_ERROR(get_logger(), "팔 이동 실패 — 남은 각도는 건너뛰고 지금까지 모은 것으로 저장");
        return false;
      }
      // Wi-Fi 로 늦게 도착하는, 팔이 움직이던 때 찍힌 영상이 지나가게 (아래 TF 도 영상 찍힌 시각으로 읽는다)
      std::this_thread::sleep_for(std::chrono::duration<double>(settle_));
      RCLCPP_INFO(get_logger(), "joint1 %+.0f°: %.1f 초 동안 찾는 중", angle * 180 / M_PI, dwell_);
      sweep_angle_ = angle;
      stats_.reset();
      collecting_ = true;
      // dwell 동안 모으고, 깊이 영상이 min_frames 장이 안 되면 dwell_max 까지 더 기다린다.
      // 12-08 미션: Wi-Fi 로 영상이 늦어 scan_high 9 각도 중 5 곳이 0~1 장이라 물체를 못 찾았다
      const auto started = std::chrono::steady_clock::now();
      while (rclcpp::ok()) {
        const double waited = std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
        if (waited >= dwell_max_ || (waited >= dwell_ && stats_.frames.load() >= min_frames_)) {
          break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
      }
      collecting_ = false;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!view_.empty()) {
          shots.emplace_back(angle, view_.clone());
        }
      }
      // 각도마다 바닥 점을 몇 개 모았는지 (12-07 미션: 스캔 두 번 모두 바닥 점 0 개였는데 이유를 알 수 없었다)
      RCLCPP_INFO(
        get_logger(), "  깊이 %d 장: TF 실패 %d, 점 부족 %d, 바닥 못 찾음 %d → 바닥 위 점 %d 개 (지도 빈 곳 밖 %d 개 뺌)",
        stats_.frames.load(), stats_.tf_fail.load(), stats_.few_points.load(), stats_.no_floor.load(),
        stats_.kept.load(), stats_.outside.load());
      total_frames += stats_.frames.load();
      return true;
    };
    skipWallAngles(angles, base->at(0));
    sweeping_ = true;  // 이 동안 온 "위쪽 끝에 잘림" 알림만 각도로 기록
    for (const double angle : angles) {
      if (!rclcpp::ok() || !look(*base, angle)) {
        break;
      }
    }
    sweeping_ = false;
    recheckClipped(store, look);
    if (total_frames == 0) {
      // 카메라가 끊기면 영상이 하나도 안 와서 "물체 0 개" 로 저장하고, 미션은 쓰레기가 없다고 끝냈다
      // (12-08: 스캔 시작 8 초 만에 Pi 에서 "The device has been disconnected!"). 저장하지 않고 실패로 끝낸다
      RCLCPP_ERROR(get_logger(), "깊이 영상을 한 장도 못 받음 — 카메라 연결 확인 (저장 안 함)");
      failed_ = true;
      if (return_to_base_) {
        arm_.moveArm(*base);
      }
      finished_ = true;
      return;
    }
    save();
    saveObjects();
    saveShots(shots);
    if (return_to_base_) {
      arm_.moveArm(*base);
    }
    finished_ = true;
  }

  // 영상 창 (메인 스레드에서 부른다)
  void showWindow()
  {
    cv::Mat frame;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      frame = view_;
    }
    if (show_ && !frame.empty()) {
      cv::imshow("arena_scan", frame);
    }
    if (show_) {
      cv::waitKey(30);
    }
  }

private:
  // 각도별 사진을 3 열로 묶어 data/debug/<objects 파일 이름>_<시각>.jpg 로 저장한다.
  // 스캔에서 쓰레기를 못 찾았을 때 카메라에 무엇이 보였는지 보려고 (12-08: 캔을 못 보고 밀고 감)
  void saveShots(const std::vector<std::pair<double, cv::Mat>> & shots)
  {
    if (shots.empty()) {
      return;
    }
    const int w = 320, h = 240, columns = 3;
    const int rows = (static_cast<int>(shots.size()) + columns - 1) / columns;
    cv::Mat sheet(rows * h, columns * w, CV_8UC3, cv::Scalar(0, 0, 0));
    for (size_t i = 0; i < shots.size(); ++i) {
      cv::Mat tile;
      cv::resize(shots[i].second, tile, cv::Size(w, h));
      const std::string label = "joint1 " + std::to_string(static_cast<int>(std::lround(shots[i].first * 180 / M_PI))) + " deg";
      cv::putText(tile, label, cv::Point(8, 24), cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(0, 0, 0), 4);
      cv::putText(tile, label, cv::Point(8, 24), cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(0, 255, 255), 2);
      tile.copyTo(sheet(cv::Rect((i % columns) * w, (i / columns) * h, w, h)));
    }
    const std::filesystem::path objects(objects_file_);
    char stamp[32];
    const std::time_t now = std::time(nullptr);
    std::strftime(stamp, sizeof(stamp), "%Y%m%d_%H%M%S", std::localtime(&now));
    const auto file = objects.parent_path() / "debug" / (objects.stem().string() + "_" + stamp + ".jpg");
    std::filesystem::create_directories(file.parent_path());
    if (cv::imwrite(file.string(), sheet)) {
      RCLCPP_INFO(get_logger(), "스캔 사진 %zu 장 저장: %s", shots.size(), file.c_str());
    }
  }

  void onColor(const sensor_msgs::msg::Image::ConstSharedPtr & msg)
  {
    sensor_msgs::msg::Image::ConstSharedPtr depth;
    sensor_msgs::msg::CameraInfo::ConstSharedPtr info;
    geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr robot_pose;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      depth = depth_;
      info = info_;
      robot_pose = robot_pose_;
    }
    cv::Mat color;
    try {
      color = cv_bridge::toCvCopy(msg, "bgr8")->image;
    } catch (const cv_bridge::Exception & e) {
      RCLCPP_WARN(get_logger(), "영상 변환 실패: %s", e.what());
      return;
    }
    std::vector<int> ids;
    std::vector<std::vector<cv::Point2f>> corners;
    cv::aruco::detectMarkers(color, dictionary_, corners, ids);
    cv::aruco::drawDetectedMarkers(color, corners, ids);
    {
      std::lock_guard<std::mutex> lock(mutex_);
      view_ = color;
    }
    if (ids.empty() || !collecting_) {
      return;
    }
    if (!depth || !info) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "깊이 영상 또는 camera_info 를 아직 못 받음");
      return;
    }
    if (!robot_pose) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "/amcl_pose 를 아직 못 받음 (nav.launch.py 가 떠 있나?)");
      return;
    }
    cv::Mat depth_image;
    try {
      depth_image = cv_bridge::toCvShare(depth, "16UC1")->image;
    } catch (const cv_bridge::Exception & e) {
      RCLCPP_WARN(get_logger(), "깊이 변환 실패: %s", e.what());
      return;
    }
    // 카메라 → base_footprint (영상 시각의 TF)
    tf2::Transform camera_to_base;
    try {
      const auto t = tf_buffer_.lookupTransform(
        "base_footprint", depth->header.frame_id, tf2_ros::fromMsg(depth->header.stamp),
        tf2::durationFromSec(tf_wait_)).transform;
      camera_to_base.setOrigin({t.translation.x, t.translation.y, t.translation.z});
      camera_to_base.setRotation({t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w});
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "TF 없음: %s", e.what());
      return;
    }
    // base_footprint → map (AMCL 위치)
    const auto & p = robot_pose->pose.pose;
    tf2::Transform base_to_map;
    base_to_map.setOrigin({p.position.x, p.position.y, 0.0});
    base_to_map.setRotation({p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w});

    const double fx = info->k[0], fy = info->k[4], cx = info->k[2], cy = info->k[5];
    for (size_t i = 0; i < ids.size(); ++i) {
      const auto name = kBinNames.find(ids[i]);
      if (name == kBinNames.end()) {
        continue;
      }
      // 태그 안쪽 픽셀의 깊이 중앙값 (0 = 측정 없음은 뺀다)
      const cv::Rect box = cv::boundingRect(corners[i]) & cv::Rect(0, 0, depth_image.cols, depth_image.rows);
      std::vector<double> depths;
      for (int v = box.y; v < box.y + box.height; ++v) {
        for (int u = box.x; u < box.x + box.width; ++u) {
          const uint16_t d = depth_image.at<uint16_t>(v, u);
          if (d > 0 && cv::pointPolygonTest(corners[i], cv::Point2f(u, v), false) >= 0) {
            depths.push_back(d * 0.001);
          }
        }
      }
      if (depths.size() < 10) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "태그 %d: 깊이 값이 부족함", ids[i]);
        continue;
      }
      const double z = median(depths);
      cv::Point2f center(0, 0);
      for (const auto & c : corners[i]) {
        center += c * 0.25f;
      }
      const tf2::Vector3 in_camera((center.x - cx) * z / fx, (center.y - cy) * z / fy, z);
      const tf2::Vector3 in_base = camera_to_base * in_camera;
      const tf2::Vector3 in_map = base_to_map * in_base;
      std::lock_guard<std::mutex> lock(mutex_);
      auto & list = found_[name->second];
      list.push_back({in_map.x(), in_map.y(), std::hypot(in_base.x(), in_base.y())});
      RCLCPP_INFO(
        get_logger(), "  태그 %d (%s): 로봇 기준 x %.2f y %.2f, 지도 x %.2f y %.2f (%zu 번째)", ids[i],
        name->second.c_str(), in_base.x(), in_base.y(), in_map.x(), in_map.y(), list.size());
    }
  }

  // 수거함 자리 세 곳은 고정이고 어느 종류가 어디 있는지만 바뀐다. 태그가 저장된 자기 자리가 아니라 다른 수거함
  // 자리에서 보이면 두 자리를 맞바꾼다. 자리 좌표는 저장된 값을 그대로 쓰므로 bin_max_range 보다 멀리서 본 것도 쓴다.
  // (12-10 미션: 페트·종이팩을 맞바꿨는데 bin_max_jump 에 걸려 버려져서 종이팩을 페트 수거함에 넣음)
  // 맞바꾼 횟수를 돌려준다
  int swapMovedBins(YAML::Node & root)
  {
    int swapped = 0;
    for (const auto & [name, points] : found_) {
      std::vector<double> xs, ys;
      for (const auto & p : points) {
        if (p.range >= bin_min_range_) {
          xs.push_back(p.x);
          ys.push_back(p.y);
        }
      }
      if (!root[name] || static_cast<int>(xs.size()) < min_samples_) {
        continue;
      }
      const double x = median(xs), y = median(ys);
      std::string nearest;
      double nearest_distance = bin_swap_distance_;
      for (const auto & [id, bin] : kBinNames) {
        if (!root[bin]) {
          continue;
        }
        const double d = std::hypot(x - root[bin][0].as<double>(), y - root[bin][1].as<double>());
        if (d < nearest_distance) {
          nearest = bin;
          nearest_distance = d;
        }
      }
      if (nearest.empty() || nearest == name) {
        continue;
      }
      RCLCPP_WARN(
        get_logger(), "수거함 %s 태그가 %s 자리에서 보임 (x %.3f y %.3f, %zu 번) → 두 수거함 자리를 맞바꿈",
        name.c_str(), nearest.c_str(), x, y, xs.size());
      // YAML::Node 는 대입하면 같은 값을 가리키므로 복사본으로 바꾼다
      const YAML::Node mine = YAML::Clone(root[name]);
      const YAML::Node other = YAML::Clone(root[nearest]);
      root[name] = other;
      root[nearest] = mine;
      ++swapped;
    }
    return swapped;
  }

  void save()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    // 이전 스캔에서 찾은 수거함은 남긴다 (자리를 옮겨 다시 스캔해서 못 찾은 것을 채운다, 12-07 사용자 요청).
    // bins.yaml 은 수거함마다 [x, y, 잰 거리]. 이번에 더 가까이서(bin_max_range 안) 잰 값이면 바꾼다
    YAML::Node root;
    try {
      root = YAML::LoadFile(bins_file_);
    } catch (const YAML::Exception &) {
      root = YAML::Node();
    }
    int updated = refresh_bins_ ? 0 : swapMovedBins(root);
    for (const auto & [id, bin] : kBinNames) {
      if (found_.count(bin) == 0 || static_cast<int>(found_[bin].size()) < min_samples_) {
        RCLCPP_WARN(get_logger(), "태그 %d (%s) 를 충분히 못 찾음 — 저장 안 함", id, bin.c_str());
      }
    }
    for (const auto & [name, points] : found_) {
      // 멀리서 비스듬히 본 태그는 위치가 어긋난다 (12-07 미션: 13 cm). bin_max_range 안에서 본 것만 쓴다
      std::vector<double> xs, ys, ranges;
      for (const auto & p : points) {
        // 너무 가까우면 태그가 화면 밖으로 잘리거나 깊이가 틀린다 (12-10: 0.16 m 에서 33 cm 틀림)
        if (p.range <= bin_max_range_ && p.range >= bin_min_range_) {
          xs.push_back(p.x);
          ys.push_back(p.y);
          ranges.push_back(p.range);
        }
      }
      if (static_cast<int>(xs.size()) < min_samples_) {
        if (!points.empty()) {
          RCLCPP_INFO(
            get_logger(), "수거함 %s: %.1f m 안에서 본 것이 %zu 번뿐 — 저장 안 함", name.c_str(), bin_max_range_, xs.size());
        }
        continue;
      }
      const double x = median(xs), y = median(ys), range = median(ranges);
      // 저장된 값이 이번보다 가까이서 잰 것이면 남긴다. 잰 거리가 없는 예전 값은 바꾼다.
      // (12-08 미션: 전날 잰 값을 계속 유지해서 수거함 두 개가 12 cm 어긋난 채 넣다가 밖에 떨어뜨림)
      if (root[name] && !refresh_bins_) {
        const double old_x = root[name][0].as<double>(), old_y = root[name][1].as<double>();
        const double old_range = root[name].size() > 2 ? root[name][2].as<double>() : 1e9;
        // 이미 아는 자리에서 크게 다르면 잘못 읽은 것으로 본다 (12-10 미션: 0.16 m 에서 잘못 읽어 캔 수거함이 33 cm 옮겨짐,
        // 12-09 에도 페트·종이팩이 같은 식으로 망가짐). 수거함을 진짜 옮겼으면 refresh_bins:=true 로 다시 잰다
        const double jump = std::hypot(x - old_x, y - old_y);
        if (jump > bin_max_jump_) {
          RCLCPP_WARN(
            get_logger(), "수거함 %s: 이번 x %.3f y %.3f (%.2f m 에서) 가 저장된 값에서 %.2f m 떨어짐 (한도 %.2f m) — 잘못 읽은 것으로 보고 버림",
            name.c_str(), x, y, range, jump, bin_max_jump_);
          continue;
        }
        if (old_range < range - 0.05) {
          RCLCPP_INFO(
            get_logger(), "수거함 %s: 이번 x %.3f y %.3f (%.2f m 에서), 저장된 값 x %.3f y %.3f (%.2f m 에서) 를 유지",
            name.c_str(), x, y, range, old_x, old_y, old_range);
          continue;
        }
        RCLCPP_INFO(
          get_logger(), "수거함 %s: 저장된 값 x %.3f y %.3f 에서 %.2f m 옮김", name.c_str(), old_x, old_y,
          std::hypot(x - old_x, y - old_y));
      }
      root[name] = YAML::Node(YAML::NodeType::Sequence);
      root[name].SetStyle(YAML::EmitterStyle::Flow);
      ++updated;
      root[name].push_back(x);
      root[name].push_back(y);
      root[name].push_back(range);
      RCLCPP_INFO(get_logger(), "수거함 %s: 지도 x %.3f y %.3f (%.2f m 에서 %zu 번)", name.c_str(), x, y, range, xs.size());
    }
    for (const auto & [id, bin] : kBinNames) {
      if (!root[bin]) {
        RCLCPP_WARN(get_logger(), "아직 모르는 수거함: %s (태그 %d) — 다른 자리에서 다시 스캔", bin.c_str(), id);
      }
    }
    if (updated == 0) {
      RCLCPP_WARN(get_logger(), "찾은 수거함이 없어 %s 를 바꾸지 않음", bins_file_.c_str());
      return;
    }
    std::ofstream(bins_file_) << root << "\n";
    RCLCPP_INFO(get_logger(), "저장: %s", bins_file_.c_str());
  }

  // ---------- 바닥 물체 ----------

  // 지도(pgm)를 읽어 "벽에서 wall_margin 넘게 떨어진 빈 칸" 표를 만든다
  void loadMap()
  {
    try {
      const YAML::Node info = YAML::LoadFile(map_yaml_);
      map_resolution_ = info["resolution"].as<double>();
      map_origin_x_ = info["origin"][0].as<double>();
      map_origin_y_ = info["origin"][1].as<double>();
      std::string image = info["image"].as<std::string>();
      if (image.front() != '/') {
        image = map_yaml_.substr(0, map_yaml_.find_last_of('/') + 1) + image;
      }
      const cv::Mat map = cv::imread(image, cv::IMREAD_GRAYSCALE);
      if (map.empty()) {
        throw std::runtime_error("지도 영상을 못 읽음: " + image);
      }
      // trinary 지도: 빈 칸 254, 모름 205, 벽 0. 빈 칸에서 가장 가까운 빈 칸 아닌 곳까지 거리
      const cv::Mat free = map > 250;
      cv::Mat distance;
      cv::distanceTransform(free, distance, cv::DIST_L2, 3);
      wall_distance_ = distance * map_resolution_;
      open_area_ = wall_distance_ > wall_margin_;
      RCLCPP_INFO(get_logger(), "지도 %s (%d×%d 칸, %.3f m)", image.c_str(), map.cols, map.rows, map_resolution_);
    } catch (const std::exception & e) {
      RCLCPP_ERROR(get_logger(), "지도를 못 읽어 벽 근처를 빼지 못함: %s", e.what());
    }
  }

  // 지도 좌표에서 가장 가까운 벽까지 거리 (m). 지도가 없거나 밖이면 아주 큰 값
  double wallDistance(double x, double y) const
  {
    if (wall_distance_.empty()) {
      return 1e9;
    }
    const int u = static_cast<int>(std::floor((x - map_origin_x_) / map_resolution_));
    const int v = wall_distance_.rows - 1 - static_cast<int>(std::floor((y - map_origin_y_) / map_resolution_));
    if (u < 0 || v < 0 || u >= wall_distance_.cols || v >= wall_distance_.rows) {
      return 1e9;
    }
    return wall_distance_.at<float>(v, u);
  }

  // 12-12 pa3: 관측 지점(낮은 자세)에서 먼 캔이 사진 위쪽 끝에 얇게 잘려 Lens 탐지가 버려졌다 (act_pick_server sliver).
  // 그 각도에서 요청 종류(recheck_class)가 잘려 보였으면, 그 각도만 높은 자세(scan_high)로 다시 본다
  template<typename Look>
  void recheckClipped(recycle_solo::PoseStore & store, const Look & look)
  {
    std::vector<double> again;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      again.assign(clipped_angles_.begin(), clipped_angles_.end());
    }
    if (again.empty() || recheck_class_.empty() || scan_pose_ == "scan_high") {
      return;
    }
    const auto high = store.pose("scan_high");
    if (!high) {
      return;
    }
    std::string list;
    for (const double a : again) {list += " " + std::to_string(static_cast<int>(std::lround(a * 180 / M_PI))) + "°";}
    RCLCPP_INFO(get_logger(), "%s 가 사진 위쪽 끝에 잘려 보인 각도를 높은 자세로 다시 봄:%s", recheck_class_.c_str(), list.c_str());
    for (const double a : again) {
      if (!rclcpp::ok() || !look(*high, a)) {
        break;
      }
    }
  }

  // 12-12 pa3: 관측 지점마다 ±120° 를 다 돌아 6 장 중 3 장이 벽·기둥만 찍혔다. 그 방향 ±12° 의 라이다 거리 중앙값이
  // skip_wall_m 보다 가까우면 (벽·칸막이가 바로 앞) 그 각도는 건너뛴다. 라이다는 지도에 없는 칸막이도 보고, 라이다 높이보다
  // 낮은 쓰레기는 안 본다. 기둥처럼 가는 것은 중앙값이라 무시된다. 라이다가 없거나 skip_wall_m 0 이면 전부 돈다
  void skipWallAngles(std::vector<double> & angles, double joint1_base)
  {
    if (skip_wall_m_ <= 0.0) {
      return;
    }
    // 켜자마자 스캔을 시작하면 라이다가 아직 한 장도 안 와 있다 (12-12 22:11: 조용히 전부 돎) → 3 초까지 기다린다
    sensor_msgs::msg::LaserScan::ConstSharedPtr scan;
    for (int i = 0; i < 30 && rclcpp::ok(); ++i) {
      {
        std::lock_guard<std::mutex> lock(mutex_);
        scan = scan_;
      }
      if (scan) {
        break;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    if (!scan) {
      RCLCPP_WARN(get_logger(), "라이다(/scan)를 3 초 동안 못 받음 — 벽 각도를 건너뛰지 않고 다 봄");
      return;
    }
    tf2::Transform lidar_to_base;
    try {
      // 켜자마자는 tf_static 도 아직 없다 (12-12 22:49 "base_scan does not exist") → 2 초까지 기다린다
      const auto t = tf_buffer_.lookupTransform(
        "base_footprint", scan->header.frame_id, tf2::TimePointZero, tf2::durationFromSec(2.0)).transform;
      lidar_to_base.setOrigin({t.translation.x, t.translation.y, t.translation.z});
      lidar_to_base.setRotation({t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w});
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN(get_logger(), "라이다 TF 없음 — 벽 각도를 건너뛰지 않음: %s", e.what());
      return;
    }
    std::vector<std::pair<double, double>> points;  // base 기준 (방향, 거리)
    for (size_t i = 0; i < scan->ranges.size(); ++i) {
      const double r = scan->ranges[i];
      if (!std::isfinite(r) || r < scan->range_min || r > scan->range_max) {
        continue;
      }
      const double a = scan->angle_min + i * scan->angle_increment;
      const tf2::Vector3 pt = lidar_to_base * tf2::Vector3(r * std::cos(a), r * std::sin(a), 0.0);
      const double d = std::hypot(pt.x(), pt.y());
      if (d > 0.20) {  // 차체·팔 자기 점은 뺀다
        points.emplace_back(std::atan2(pt.y(), pt.x()), d);
      }
    }
    std::vector<double> kept;
    std::string skipped;
    for (const double angle : angles) {
      std::vector<double> near;
      for (const auto & [bearing, d] : points) {
        if (std::abs(std::remainder(bearing - (joint1_base + angle), 2 * M_PI)) < 12.0 * M_PI / 180.0) {
          near.push_back(d);
        }
      }
      if (near.empty()) {
        kept.push_back(angle);
        continue;
      }
      std::nth_element(near.begin(), near.begin() + near.size() / 2, near.end());
      if (near[near.size() / 2] >= skip_wall_m_) {
        kept.push_back(angle);
      } else {
        char buf[48];
        std::snprintf(buf, sizeof(buf), " %+.0f°(%.2f m)", angle * 180 / M_PI, near[near.size() / 2]);
        skipped += buf;
      }
    }
    if (kept.empty()) {  // 사방이 막혔으면 예전처럼 다 돈다
      RCLCPP_WARN(get_logger(), "모든 각도에서 벽이 %.2f m 안 — 건너뛰지 않고 다 봄", skip_wall_m_);
      return;
    }
    if (!skipped.empty()) {
      RCLCPP_INFO(get_logger(), "벽이 %.2f m 안이라 건너뜀:%s", skip_wall_m_, skipped.c_str());
    }
    angles = kept;
  }

  // 지도 좌표가 벽에서 충분히 떨어진 빈 곳인가
  bool inOpenArea(double x, double y) const
  {
    if (open_area_.empty()) {
      return true;
    }
    const int u = static_cast<int>(std::floor((x - map_origin_x_) / map_resolution_));
    const int v = open_area_.rows - 1 - static_cast<int>(std::floor((y - map_origin_y_) / map_resolution_));
    return u >= 0 && v >= 0 && u < open_area_.cols && v < open_area_.rows && open_area_.at<uint8_t>(v, u) != 0;
  }

  // 깊이 한 장 → 바닥 위 높이를 잰 점들을 지도 기준으로 모은다
  void collectFloorPoints(const sensor_msgs::msg::Image::ConstSharedPtr & msg)
  {
    sensor_msgs::msg::CameraInfo::ConstSharedPtr info;
    geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr robot_pose;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      info = info_;
      robot_pose = robot_pose_;
    }
    ++stats_.frames;
    if (!info || !robot_pose) {
      ++stats_.tf_fail;
      return;
    }
    cv::Mat depth;
    tf2::Transform camera_to_base;
    try {
      depth = cv_bridge::toCvShare(msg, "16UC1")->image;
      // 영상이 찍힌 시각의 TF 로 바꾼다. 최신 TF 를 쓰면, 늦게 도착한 영상이 이미 돌아간 팔 각도로 계산되어
      // 한 각도(+20°)에서 찍힌 점 전체가 23 cm 어긋났다 (12-07 실물, floor_points.csv 각도별 비교)
      const auto t = tf_buffer_.lookupTransform(
        "base_footprint", msg->header.frame_id, tf2_ros::fromMsg(msg->header.stamp),
        tf2::durationFromSec(tf_wait_)).transform;
      camera_to_base.setOrigin({t.translation.x, t.translation.y, t.translation.z});
      camera_to_base.setRotation({t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w});
    } catch (const std::exception & e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "깊이 또는 TF 없음: %s", e.what());
      ++stats_.tf_fail;
      return;
    }
    // 깊이 → base_footprint 점 (로봇 몸 위·너무 높은 점 제외)
    const double fx = info->k[0], fy = info->k[4], cx = info->k[2], cy = info->k[5];
    std::vector<tf2::Vector3> points;
    for (int v = 0; v < depth.rows; v += pixel_step_) {
      for (int u = 0; u < depth.cols; u += pixel_step_) {
        const double d = depth.at<uint16_t>(v, u) * 0.001;
        if (!(d > 0.15 && d < max_range_)) {
          continue;
        }
        const tf2::Vector3 p = camera_to_base * tf2::Vector3((u - cx) * d / fx, (v - cy) * d / fy, d);
        // 로봇 자기 몸. scan_low 로 팔을 옆·뒤(±60~120°)로 돌리면 차체 둘레 0.2~0.3 m, 높이 0.14 m 에 자기 부품이
        // 찍혀 쓰레기 6 개로 잡혔다 (12-08 floor_points.csv 를 차체 기준으로 본 값) → 둘레 self_radius 안은 뺀다
        const bool on_robot = std::hypot(p.x(), p.y()) < self_radius_;
        if (!on_robot && p.z() < max_height_) {
          points.push_back(p);
        }
      }
    }
    // 바닥 평면 (RANSAC, 2단계 깊이 탐지와 같은 방식). 먼 바닥은 카메라 각도 오차로 떠 보이므로 장마다 맞춘다
    if (points.size() < 200) {
      ++stats_.few_points;
      return;
    }
    // 평면은 base_footprint 높이 ±floor_band 안 점으로만 맞춘다. 경기장 가운데에서는 1 m 앞 벽이 화면 대부분이라
    // 바닥이 전체 점의 14 % 뿐이어서 "전체의 1/5 이상" 조건에 모든 장이 걸렸다 (12-07 미션: 스캔 두 번 바닥 점 0 개)
    std::vector<tf2::Vector3> low;
    for (const auto & p : points) {
      if (std::abs(p.z()) < floor_band_) {
        low.push_back(p);
      }
    }
    if (low.size() < 200) {
      ++stats_.no_floor;
      return;
    }
    std::mt19937 random(0);
    std::uniform_int_distribution<size_t> pick(0, low.size() - 1);
    tf2::Vector3 best_normal(0, 0, 1);
    double best_offset = 0.0;
    size_t best_count = 0;
    for (int i = 0; i < 150; ++i) {
      const tf2::Vector3 a = low[pick(random)];
      tf2::Vector3 normal = (low[pick(random)] - a).cross(low[pick(random)] - a);
      if (normal.length() < 1e-9) {
        continue;
      }
      normal.normalize();
      if (normal.z() < 0.0) {
        normal = -normal;
      }
      if (normal.z() < 0.95) {
        continue;  // 18° 넘게 기운 평면은 바닥이 아님
      }
      const double offset = normal.dot(a);
      size_t count = 0;
      for (const auto & p : low) {
        if (std::abs(normal.dot(p) - offset) < plane_tolerance_) {
          ++count;
        }
      }
      if (count > best_count) {
        best_count = count;
        best_normal = normal;
        best_offset = offset;
      }
    }
    if (best_count < low.size() / 3) {
      ++stats_.no_floor;
      return;  // 낮은 점도 대부분 평면이 아니면 (바닥이 거의 안 보이는 장) 건너뜀
    }
    // 바닥 위 높이 → 지도 좌표
    const auto & pose = robot_pose->pose.pose;
    tf2::Transform base_to_map;
    base_to_map.setOrigin({pose.position.x, pose.position.y, 0.0});
    base_to_map.setRotation({pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w});
    std::vector<FloorPoint> found;
    for (const auto & p : points) {
      const double height = best_normal.dot(p) - best_offset;
      if (height < min_height_) {
        continue;
      }
      const tf2::Vector3 m = base_to_map * p;
      if (!inOpenArea(m.x(), m.y())) {
        ++stats_.outside;
      } else {
        found.push_back({m.x(), m.y(), height, sweep_angle_});
      }
    }
    stats_.kept += static_cast<int>(found.size());
    std::lock_guard<std::mutex> lock(mutex_);
    floor_points_.insert(floor_points_.end(), found.begin(), found.end());
  }

  // 모은 점 → 격자 덩어리 → data/objects.yaml
  void saveObjects()
  {
    std::vector<FloorPoint> points;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      points = floor_points_;
    }
    // 수거함 자리 (bins.yaml) 근처는 뺀다
    std::vector<std::pair<double, double>> bins;
    try {
      for (const auto & item : YAML::LoadFile(bins_file_)) {
        bins.emplace_back(item.second[0].as<double>(), item.second[1].as<double>());
      }
    } catch (const YAML::Exception &) {
    }
    // 격자 범위 = 지도 범위
    const double x0 = map_origin_x_, y0 = map_origin_y_;
    const int cols = open_area_.empty() ? 150 : static_cast<int>(open_area_.cols * map_resolution_ / grid_) + 1;
    const int rows = open_area_.empty() ? 150 : static_cast<int>(open_area_.rows * map_resolution_ / grid_) + 1;
    cv::Mat hits = cv::Mat::zeros(rows, cols, CV_32S);
    std::map<std::pair<int, int>, std::map<int, int>> cell_views;  // 칸 → (팔 각도(°) → 점 수)
    cv::Mat top = cv::Mat::zeros(rows, cols, CV_32F);
    for (const auto & p : points) {
      const bool near_bin = std::any_of(bins.begin(), bins.end(), [&](const auto & b) {
          return std::hypot(p.x - b.first, p.y - b.second) < bin_margin_;
        });
      const int c = static_cast<int>((p.x - x0) / grid_), r = static_cast<int>((p.y - y0) / grid_);
      if (near_bin || c < 0 || r < 0 || c >= cols || r >= rows) {
        continue;
      }
      hits.at<int>(r, c) += 1;
      cell_views[{r, c}][static_cast<int>(std::lround(p.angle * 180 / M_PI))] += 1;
      top.at<float>(r, c) = std::max(top.at<float>(r, c), static_cast<float>(p.height));
    }
    const cv::Mat occupied = hits >= min_hits_;
    cv::Mat labels, stats, centroids;
    const int count = cv::connectedComponentsWithStats(occupied, labels, stats, centroids, 8);

    YAML::Node root(YAML::NodeType::Sequence);
    int items = 0, obstacles = 0;
    for (int label = 1; label < count; ++label) {
      if (stats.at<int>(label, cv::CC_STAT_AREA) < min_cells_) {
        continue;
      }
      std::vector<cv::Point2f> cells;
      std::vector<double> heights;
      std::map<int, int> views;  // 이 덩어리를 본 팔 각도 → 점 수
      for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) {
          if (labels.at<int>(r, c) == label) {
            cells.emplace_back(x0 + (c + 0.5) * grid_, y0 + (r + 0.5) * grid_);
            heights.push_back(top.at<float>(r, c));
            for (const auto & [angle, n] : cell_views[{r, c}]) {
              views[angle] += n;
            }
          }
        }
      }
      // 점이 5 개 이상 찍힌 각도 수
      const int view_count = static_cast<int>(std::count_if(
          views.begin(), views.end(), [](const auto & v) {return v.second >= 5;}));
      if (view_count < min_views_) {
        continue;
      }
      // 크기 = 칸들을 감싸는 가장 작은 회전 사각형 (+ 한 칸)
      const cv::RotatedRect box = cv::minAreaRect(cells);
      const double length = std::max(box.size.width, box.size.height) + grid_;
      const double width = std::min(box.size.width, box.size.height) + grid_;
      // 높이 = 칸 최고 높이들의 90 % 값 (튀는 점 하나에 안 끌려가게)
      std::sort(heights.begin(), heights.end());
      const double height = heights[static_cast<size_t>(0.9 * (heights.size() - 1))];
      // 벽 가까운 폭 한두 칸짜리 줄은 벽 아래쪽·기둥 받침이다: scan_low 는 벽 아래만 보여 낮은 얇은 덩어리로 잡히고,
      // 위치가 몇 cm 어긋나면 wall_margin 을 지난다 (12-08 미션: 지도 벽에서 6 cm, 14 × 2 cm, 높이 6 cm "쓰레기" 로 감).
      // 캔·종이팩은 폭 4 cm 이상이고 벽에 붙은 것은 어차피 못 집는다
      // 벽 바로 앞(pole_distance 안)의 높은 덩어리는 벽 기둥·받침이다 (12-08: 벽에서 7 cm, 높이 0.20·0.23 m 를 쓰레기로 봄).
      // 벽에 붙어 선 페트병도 여기에 걸리지만 그런 자리는 어차피 집을 수 없다
      const double wall = wallDistance(box.center.x, box.center.y);
      // 지도 벽에서 item_min_wall 안의 덩어리도 벽 아래·기둥 받침·패널 너머로 본다 (12-10 미션: 벽에서 6·8·10 cm 의
      // "물체" 세 개가 다 가짜였고 진짜 쓰레기는 30 cm 넘게 떨어져 있었다. 벽에 붙은 쓰레기는 어차피 못 집는다)
      const bool wall_piece = (width <= wall_piece_max_width_ + 1e-6 && wall < wall_piece_distance_) ||
        (height >= pole_min_height_ && wall < pole_distance_) || wall < item_min_wall_;
      const bool item = !wall_piece && length < item_max_size_ && width < item_max_width_ && height < item_max_height_;
      (item ? items : obstacles) += 1;
      YAML::Node object;
      object["kind"] = item ? "item" : "obstacle";
      object["x"] = box.center.x;
      object["y"] = box.center.y;
      object["length"] = length;
      object["width"] = width;
      object["height"] = height;
      root.push_back(object);
      RCLCPP_INFO(
        get_logger(), "%s: 지도 x %.2f y %.2f, 크기 %.2f × %.2f m, 높이 %.2f m (칸 %d, 각도 %d 곳)",
        item ? "물체" : (wall_piece ? "장애물 (벽 조각·기둥)" : "장애물"), box.center.x, box.center.y, length, width, height,
        stats.at<int>(label, cv::CC_STAT_AREA), view_count);
    }
    std::ofstream(objects_file_) << root << "\n";
    // 디버그: 모은 바닥 점 전부 (각도별로 어긋나는지 볼 때)
    std::ofstream csv(objects_file_.substr(0, objects_file_.find_last_of('/')) + "/debug/floor_points.csv");
    csv << "x,y,height,angle_deg\n";
    for (const auto & p : points) {
      csv << p.x << "," << p.y << "," << p.height << "," << p.angle * 180 / M_PI << "\n";
    }
    RCLCPP_INFO(
      get_logger(), "바닥 점 %zu 개 → 물체 %d, 장애물 %d. 저장: %s", points.size(), items, obstacles,
      objects_file_.c_str());
  }

  recycle_solo::ArmClient arm_;
  int min_samples_;
  double bin_max_range_;
  bool refresh_bins_;
  double bin_min_range_ = 0.25, bin_max_jump_ = 0.10, bin_swap_distance_ = 0.15;
  std::string scan_pose_, poses_file_;
  double sweep_min_, sweep_max_, sweep_step_, dwell_, settle_, dwell_max_;
  int min_frames_;
  bool sweep_reverse_, return_to_base_;
  std::atomic<bool> collecting_{false};
  struct Stats
  {
    std::atomic<int> frames{0}, tf_fail{0}, few_points{0}, no_floor{0}, kept{0}, outside{0};
    void reset()
    {
      for (auto * c : {&frames, &tf_fail, &few_points, &no_floor, &kept, &outside}) {
        *c = 0;
      }
    }
  };
  Stats stats_;  // 각도 하나에서 바닥 점 모으기 결과
  bool show_;
  std::string bins_file_;
  std::string objects_file_, map_yaml_;
  int pixel_step_, min_hits_, min_cells_, min_views_;
  double tf_wait_, floor_band_, self_radius_;
  double max_range_, min_height_, max_height_, plane_tolerance_, wall_margin_, bin_margin_, grid_;
  double item_max_size_, item_max_height_, item_max_width_, wall_piece_max_width_, wall_piece_distance_;
  double pole_min_height_, pole_distance_;
  double map_resolution_ = 0.02, map_origin_x_ = 0.0, map_origin_y_ = 0.0;
  double item_min_wall_ = 0.12;
  double skip_wall_m_ = 0.55;
  std::string recheck_class_;
  std::set<double> clipped_angles_;
  std::atomic<bool> sweeping_{false};  // 요청 종류가 위쪽 끝에 잘려 보인 각도 (rad)
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr clipped_sub_;
  sensor_msgs::msg::LaserScan::ConstSharedPtr scan_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  cv::Mat open_area_;  // 지도 칸마다 1 = 벽에서 충분히 떨어진 빈 곳
  cv::Mat wall_distance_;  // 지도 칸마다 가장 가까운 벽까지 거리 (m, CV_32F)
  std::vector<FloorPoint> floor_points_;
  std::atomic<double> sweep_angle_{0.0};
  cv::Ptr<cv::aruco::Dictionary> dictionary_;
  std::mutex mutex_;
  sensor_msgs::msg::Image::ConstSharedPtr depth_;
  sensor_msgs::msg::CameraInfo::ConstSharedPtr info_;
  geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr robot_pose_;
  cv::Mat view_;
  // 수거함 태그 관측: 지도 위치와 그때 로봇에서 태그까지 거리
  struct TagSeen
  {
    double x, y, range;
  };
  std::map<std::string, std::vector<TagSeen>> found_;
  std::atomic<bool> finished_{false};
  std::atomic<bool> failed_{false};
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_sub_;
  image_transport::Subscriber depth_sub_, color_sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ArenaScanNode>();
  node->start();
  // 영상 처리는 다른 스레드, 창은 이 스레드에서
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  std::thread spinner([&executor]() {executor.spin();});
  std::thread sweeper([&node]() {node->sweep();});
  while (rclcpp::ok() && !node->finished()) {
    node->showWindow();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  cv::destroyAllWindows();
  sweeper.join();
  executor.cancel();
  spinner.join();
  const bool failed = node->failed();
  rclcpp::shutdown();
  return failed ? 1 : 0;
}

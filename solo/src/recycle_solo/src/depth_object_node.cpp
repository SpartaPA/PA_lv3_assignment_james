// 깊이 탐지 노드: 손목 카메라 깊이 영상에서 로봇 앞 바닥 위의 물체 하나를 찾는다 (화면 맞춤용).
// 종류는 모른다. 위치·긴 축 방향·높이(서 있음/누워 있음)만 낸다.
//   ros2 run recycle_solo depth_object_node
//
// 방법
//   1. 깊이 점을 TF 로 base_footprint 좌표로 옮기고 로봇 앞 관심 영역 안의 점만 남긴다
//   2. 바닥 평면을 RANSAC 으로 맞추고, 평면보다 floor_margin 이상 높은 점만 남긴다
//      (TF 의 바닥 z 0 을 그대로 믿지 않는다: 카메라 각도 1° 오차로 먼 바닥이 1~2 cm 떠 보였음, 12-07 실물)
//   3. 1 cm 격자에 찍어 붙어 있는 덩어리를 나누고, 기준점(집기 자리)에 가장 가까운 덩어리를 물체로 본다
//   4. 덩어리 점들의 평균 = 위치, 주성분 방향 = 긴 축, 가장 높은 점 = 높이
// 출력: /solo/object (geometry_msgs/PoseStamped, frame base_footprint)
//   position.x, y = 물체 중심, position.z = 물체 높이, orientation = 긴 축 방향 (yaw, -90°~90°)
#include <algorithm>
#include <cmath>
#include <memory>
#include <mutex>
#include <optional>
#include <random>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <cv_bridge/cv_bridge.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <image_transport/image_transport.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>

namespace recycle_solo
{

class DepthObjectNode : public rclcpp::Node
{
public:
  DepthObjectNode()
  : Node("depth_object_node"),
    tf_buffer_(get_clock()),
    tf_listener_(tf_buffer_)
  {
    base_frame_ = declare_parameter<std::string>("base_frame", "base_footprint");
    // 관심 영역 (base_footprint 기준, m): 로봇 앞 팔이 닿는 근처
    roi_x_min_ = declare_parameter<double>("roi_x_min", 0.18);  // 더 가까이는 로봇 자신·손가락 그림자 가장자리 (12-07 실물 x 0.12, 0.15)
    roi_x_max_ = declare_parameter<double>("roi_x_max", 0.60);
    roi_y_half_ = declare_parameter<double>("roi_y_half", 0.25);
    floor_margin_ = declare_parameter<double>("floor_margin", 0.015);  // 바닥 평면보다 이만큼 높아야 물체
    plane_tolerance_ = declare_parameter<double>("plane_tolerance", 0.006);  // 바닥 평면에 속한다고 볼 거리
    ransac_iterations_ = declare_parameter<int>("ransac_iterations", 200);
    top_band_ = declare_parameter<double>("top_band", 0.015);  // 윗면 모양을 볼 때 가장 높은 곳에서 이만큼 안의 점
    max_height_ = declare_parameter<double>("max_height", 0.35);       // 이보다 높으면 물체 아님 (팔·벽)
    // 카메라에서 이 거리보다 가까운 점은 버린다 (그리퍼 손가락), 먼 점도 버린다
    min_range_ = declare_parameter<double>("min_range", 0.15);
    max_range_ = declare_parameter<double>("max_range", 1.0);
    cell_ = declare_parameter<double>("cell", 0.01);                    // 격자 한 칸 (m)
    min_cells_ = declare_parameter<int>("min_cells", 6);                // 이보다 작은 덩어리는 잡음
    standing_min_height_ = declare_parameter<double>("standing_min_height", 0.09);
    pixel_step_ = declare_parameter<int>("pixel_step", 2);  // 픽셀을 몇 칸마다 쓸지
    // 덩어리가 여럿이면 이 점(집기 자리, base_footprint)에 가장 가까운 것을 물체로 본다
    reference_x_ = declare_parameter<double>("reference_x", 0.23);
    reference_y_ = declare_parameter<double>("reference_y", 0.0);
    const auto depth_topic = declare_parameter<std::string>(
      "depth_topic", "/camera/aligned_depth_to_color/image_raw");
    const auto info_topic = declare_parameter<std::string>(
      "info_topic", "/camera/aligned_depth_to_color/camera_info");
    // Wi-Fi 로 받으므로 기본은 압축 깊이 (raw 는 6 fps 에도 약 3.7 MB/s)
    const auto transport = declare_parameter<std::string>("depth_transport", "compressedDepth");

    publisher_ = create_publisher<geometry_msgs::msg::PoseStamped>("/solo/object", 10);
    // 같은 물체의 크기: x = 긴 축 길이, y = 짧은 축 길이, z = 높이 (m). 종류 판단(캔·페트·종이팩)에 쓴다
    size_publisher_ = create_publisher<geometry_msgs::msg::Vector3Stamped>("/solo/object_size", 10);
    // 윗면 모양: x = 윗면 점의 볼록 껍질 넓이 / 그것을 감싸는 가장 작은 사각형 넓이 (둥근 캔 ≈ 0.79, 네모 종이팩 ≈ 1),
    // z = 윗면 점 수. 서 있는 종이팩(6.1 × 5.2 cm)과 캔(7.3 × 6.3 cm)은 크기·긴 변 비율로 못 가른다 (12-08 미션)
    shape_publisher_ = create_publisher<geometry_msgs::msg::Vector3Stamped>("/solo/object_shape", 10);
    info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      info_topic, rclcpp::SensorDataQoS(),
      [this](const sensor_msgs::msg::CameraInfo & msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        info_ = msg;
      });
    depth_sub_ = image_transport::create_subscription(
      *this, depth_topic,
      [this](const sensor_msgs::msg::Image::ConstSharedPtr & msg) {onDepth(*msg);},
      transport, rclcpp::SensorDataQoS());
    RCLCPP_INFO(get_logger(), "깊이 %s (%s) → /solo/object", depth_topic.c_str(), transport.c_str());
  }

private:
  struct Point
  {
    double x, y, z;
  };

  void onDepth(const sensor_msgs::msg::Image & msg)
  {
    std::optional<sensor_msgs::msg::CameraInfo> info;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      info = info_;
    }
    if (!info) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "camera_info 를 아직 못 받음");
      return;
    }

    // 카메라 → base_footprint. 노트북과 Pi 시계가 다를 수 있어 가장 최근 TF 를 쓴다 (화면 맞춤 중 팔은 멈춰 있음)
    Eigen::Isometry3d camera_to_base;
    try {
      camera_to_base = tf2::transformToEigen(
        tf_buffer_.lookupTransform(base_frame_, msg.header.frame_id, tf2::TimePointZero));
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "TF 없음: %s", e.what());
      return;
    }

    const std::vector<Point> points = aboveFloor(roiPoints(msg, *info, camera_to_base));
    publishNearestBlob(points, msg.header.stamp);
  }

  // 깊이 영상 → 관심 영역 안의 점 (base_footprint 기준, 바닥 포함)
  std::vector<Point> roiPoints(
    const sensor_msgs::msg::Image & msg, const sensor_msgs::msg::CameraInfo & info,
    const Eigen::Isometry3d & camera_to_base) const
  {
    // 깊이는 16UC1 (mm) 또는 32FC1 (m)
    cv_bridge::CvImageConstPtr image;
    try {
      image = cv_bridge::toCvShare(std::make_shared<sensor_msgs::msg::Image>(msg));
    } catch (const cv_bridge::Exception & e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "깊이 영상 변환 실패: %s", e.what());
      return {};
    }
    const cv::Mat & depth = image->image;
    const bool millimeters = depth.type() == CV_16UC1;

    const double fx = info.k[0], fy = info.k[4], cx = info.k[2], cy = info.k[5];
    std::vector<Point> points;
    for (int v = 0; v < depth.rows; v += pixel_step_) {
      for (int u = 0; u < depth.cols; u += pixel_step_) {
        const double d = millimeters ? depth.at<uint16_t>(v, u) * 0.001 : depth.at<float>(v, u);
        if (!(d > min_range_ && d < max_range_)) {
          continue;  // 0 (깊이 없음), 너무 가깝거나 먼 점
        }
        const Eigen::Vector3d p = camera_to_base * Eigen::Vector3d((u - cx) * d / fx, (v - cy) * d / fy, d);
        const bool in_roi = p.x() > roi_x_min_ && p.x() < roi_x_max_ && std::abs(p.y()) < roi_y_half_;
        if (in_roi && std::abs(p.z()) < max_height_) {
          points.push_back({p.x(), p.y(), p.z()});
        }
      }
    }
    return points;
  }

  // 바닥 평면을 맞추고, 평면보다 floor_margin 이상 높은 점만 돌려준다. z 는 "평면 위 높이"로 바꾼다
  std::vector<Point> aboveFloor(const std::vector<Point> & points)
  {
    if (points.size() < 100) {
      return {};
    }
    // RANSAC: 점 3 개로 평면을 만들어, 평면 가까이(plane_tolerance)에 있는 점이 가장 많은 평면을 고른다
    std::mt19937 random(0);  // 매번 같은 결과가 나오게 고정
    std::uniform_int_distribution<size_t> pick(0, points.size() - 1);
    auto vec = [](const Point & p) {return Eigen::Vector3d(p.x, p.y, p.z);};
    Eigen::Vector3d best_normal(0.0, 0.0, 1.0);
    double best_offset = 0.0;  // 평면: normal · p = offset
    size_t best_count = 0;
    for (int i = 0; i < ransac_iterations_; ++i) {
      const Eigen::Vector3d a = vec(points[pick(random)]);
      Eigen::Vector3d normal = (vec(points[pick(random)]) - a).cross(vec(points[pick(random)]) - a);
      if (normal.norm() < 1e-9) {
        continue;
      }
      normal.normalize();
      if (normal.z() < 0.0) {
        normal = -normal;  // 위를 향하게
      }
      if (normal.z() < 0.9) {
        continue;  // 25° 넘게 기운 평면은 바닥이 아님 (물체 옆면 등)
      }
      const double offset = normal.dot(a);
      size_t count = 0;
      for (const auto & p : points) {
        if (std::abs(normal.dot(vec(p)) - offset) < plane_tolerance_) {
          ++count;
        }
      }
      if (count > best_count) {
        best_count = count;
        best_normal = normal;
        best_offset = offset;
      }
    }

    std::vector<Point> above;
    for (const auto & p : points) {
      const double height = best_normal.dot(vec(p)) - best_offset;
      if (height > floor_margin_ && height < max_height_) {
        above.push_back({p.x, p.y, height});
      }
    }
    RCLCPP_DEBUG(
      get_logger(), "바닥 평면 법선 (%.3f, %.3f, %.3f), 바닥 점 %zu/%zu",
      best_normal.x(), best_normal.y(), best_normal.z(), best_count, points.size());
    return above;
  }

  // 점을 격자에 찍어 기준점에 가장 가까운 덩어리를 찾고, 위치·긴 축·높이를 발행한다
  void publishNearestBlob(const std::vector<Point> & points, const builtin_interfaces::msg::Time & stamp)
  {
    const int cols = static_cast<int>(std::ceil(2.0 * roi_y_half_ / cell_));
    const int rows = static_cast<int>(std::ceil((roi_x_max_ - roi_x_min_) / cell_));
    auto cellOf = [&](const Point & p) {
        const int r = std::clamp(static_cast<int>((p.x - roi_x_min_) / cell_), 0, rows - 1);
        const int c = std::clamp(static_cast<int>((p.y + roi_y_half_) / cell_), 0, cols - 1);
        return cv::Point(c, r);
      };

    cv::Mat grid = cv::Mat::zeros(rows, cols, CV_8UC1);
    for (const auto & p : points) {
      grid.at<uint8_t>(cellOf(p)) = 255;
    }
    cv::Mat labels, stats, centroids;
    const int count = cv::connectedComponentsWithStats(grid, labels, stats, centroids, 8);
    // 기준점(집기 자리)에 가장 가까운 덩어리를 고른다. 가장 큰 덩어리를 고르면 뒤쪽 벽·다른 물체를 잡는다 (12-07 실물)
    int best = 0;  // 0 은 배경
    double best_distance = 0.0;
    int blobs = 0;
    for (int i = 1; i < count; ++i) {
      const int area = stats.at<int>(i, cv::CC_STAT_AREA);  // 덩어리 칸 수
      if (area < min_cells_) {
        continue;  // 너무 작은 덩어리는 잡음
      }
      ++blobs;
      // 격자 중심(열 = y, 행 = x) → m
      const double blob_x = roi_x_min_ + (centroids.at<double>(i, 1) + 0.5) * cell_;
      const double blob_y = -roi_y_half_ + (centroids.at<double>(i, 0) + 0.5) * cell_;
      const double distance = std::hypot(blob_x - reference_x_, blob_y - reference_y_);
      if (best == 0 || distance < best_distance) {
        best = i;
        best_distance = distance;
      }
    }
    if (best == 0) {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000, "물체 없음 (점 %zu 개)", points.size());
      return;
    }

    // 고른 덩어리에 속한 점들의 평균·공분산·최고 높이
    Eigen::Vector2d mean = Eigen::Vector2d::Zero();
    Eigen::Matrix2d covariance = Eigen::Matrix2d::Zero();
    double height = 0.0;
    int n = 0;
    for (const auto & p : points) {
      if (labels.at<int>(cellOf(p)) == best) {
        mean += Eigen::Vector2d(p.x, p.y);
        height = std::max(height, p.z);
        ++n;
      }
    }
    mean /= n;
    for (const auto & p : points) {
      if (labels.at<int>(cellOf(p)) == best) {
        const Eigen::Vector2d d = Eigen::Vector2d(p.x, p.y) - mean;
        covariance += d * d.transpose();
      }
    }
    // 가장 큰 고유값의 고유벡터 = 긴 축. 방향은 앞뒤 구분이 없으므로 -90°~90° 로 맞춘다
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> solver(covariance / n);
    const Eigen::Vector2d axis = solver.eigenvectors().col(1);
    double yaw = std::atan2(axis.y(), axis.x());
    if (yaw > M_PI / 2) {
      yaw -= M_PI;
    } else if (yaw <= -M_PI / 2) {
      yaw += M_PI;
    }
    // 길쭉한 정도 (긴 축 / 짧은 축). 1 에 가까우면 둥글어서 방향이 의미 없다 (서 있는 원통)
    const double elongation = std::sqrt(solver.eigenvalues()(1) / std::max(solver.eigenvalues()(0), 1e-9));
    const bool standing = height >= standing_min_height_;

    geometry_msgs::msg::PoseStamped out;
    out.header.stamp = stamp;
    out.header.frame_id = base_frame_;
    out.pose.position.x = mean.x();
    out.pose.position.y = mean.y();
    out.pose.position.z = height;
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, yaw);
    out.pose.orientation.x = q.x();
    out.pose.orientation.y = q.y();
    out.pose.orientation.z = q.z();
    out.pose.orientation.w = q.w();
    publisher_->publish(out);

    // 긴 축·짧은 축 방향으로 점을 투영한 폭 (+ 한 칸)
    double along_min = 1e9, along_max = -1e9, across_min = 1e9, across_max = -1e9;
    const Eigen::Vector2d across(-axis.y(), axis.x());
    for (const auto & p : points) {
      if (labels.at<int>(cellOf(p)) == best) {
        const Eigen::Vector2d d = Eigen::Vector2d(p.x, p.y) - mean;
        along_min = std::min(along_min, d.dot(axis));
        along_max = std::max(along_max, d.dot(axis));
        across_min = std::min(across_min, d.dot(across));
        across_max = std::max(across_max, d.dot(across));
      }
    }
    geometry_msgs::msg::Vector3Stamped size;
    size.header = out.header;
    size.vector.x = along_max - along_min + cell_;
    size.vector.y = across_max - across_min + cell_;
    size.vector.z = height;
    size_publisher_->publish(size);

    // 윗면(가장 높은 곳에서 top_band 안) 점의 바닥 투영 모양
    std::vector<cv::Point2f> top;
    for (const auto & p : points) {
      if (labels.at<int>(cellOf(p)) == best && p.z > height - top_band_) {
        top.emplace_back(static_cast<float>(p.x), static_cast<float>(p.y));
      }
    }
    if (top.size() >= 30) {
      std::vector<cv::Point2f> hull;
      cv::convexHull(top, hull);
      const double rect_area = cv::minAreaRect(top).size.area();
      geometry_msgs::msg::Vector3Stamped shape;
      shape.header = out.header;
      shape.vector.x = rect_area > 1e-6 ? cv::contourArea(hull) / rect_area : 0.0;
      shape.vector.y = elongation;
      shape.vector.z = static_cast<double>(top.size());
      shape_publisher_->publish(shape);
      RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), 1000, "  윗면 모양: 채움 %.2f (둥글면 약 0.79, 네모면 약 1), 점 %zu 개",
        shape.vector.x, top.size());
    }

    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 1000,
      "물체: x %.3f y %.3f m, 긴 축 %+.1f°, 높이 %.3f m (%s), 크기 %.3f × %.3f m, 길쭉함 %.1f, 점 %d 개 (덩어리 %d 개 중 기준점에 가장 가까운 것)",
      mean.x(), mean.y(), yaw * 180.0 / M_PI, height, standing ? "서 있음" : "누워 있음",
      size.vector.x, size.vector.y, elongation, n, blobs);
  }

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr publisher_;
  rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr size_publisher_;
  rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr shape_publisher_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;
  image_transport::Subscriber depth_sub_;
  std::mutex mutex_;
  std::optional<sensor_msgs::msg::CameraInfo> info_;

  std::string base_frame_;
  double roi_x_min_, roi_x_max_, roi_y_half_;
  double floor_margin_, max_height_, min_range_, max_range_, top_band_;
  double plane_tolerance_;
  int ransac_iterations_;
  double cell_;
  int min_cells_;
  double standing_min_height_;
  int pixel_step_;
  double reference_x_, reference_y_;
};

}  // namespace recycle_solo

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<recycle_solo::DepthObjectNode>());
  rclcpp::shutdown();
  return 0;
}

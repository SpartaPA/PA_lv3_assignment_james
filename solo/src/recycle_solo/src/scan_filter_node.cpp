// 스캔 필터 노드: 라이다에 찍힌 로봇 자기 부품을 지운 스캔을 낸다 (/scan → /scan_nav). Nav2 는 /scan_nav 를 쓴다.
// pa05 는 라이다 뒤쪽 0.15~0.22 m (차체 뒤 끝) 에 자기 부품이 찍혀, collision_monitor 가 이미 부딪힌
// 장애물로 보고 속도를 0 으로 묶었다 (팀 실측 2026-12-04). 차체 안에는 실제 장애물이 있을 수 없으므로 지운다.
//   1) min_range 보다 가까운 점 → inf
//   2) 차체 사각형(footprint + margin) 안에 떨어지는 점 → inf. 라이다 위치는 TF 로 한 번 읽는다.
#include <cmath>
#include <limits>
#include <optional>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <tf2/LinearMath/Matrix3x3.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>

class ScanFilterNode : public rclcpp::Node
{
public:
  ScanFilterNode()
  : Node("scan_filter_node"), tf_buffer_(get_clock()), tf_listener_(tf_buffer_)
  {
    min_range_ = declare_parameter<double>("min_range", 0.12);
    // 차체 사각형 (base_footprint 기준, nav2_params.yaml footprint 와 같게)
    x_min_ = declare_parameter<double>("x_min", -0.205);
    x_max_ = declare_parameter<double>("x_max", 0.125);
    y_half_ = declare_parameter<double>("y_half", 0.16);
    margin_ = declare_parameter<double>("margin", 0.02);
    base_frame_ = declare_parameter<std::string>("base_frame", "base_footprint");
    publisher_ = create_publisher<sensor_msgs::msg::LaserScan>("scan_nav", rclcpp::SensorDataQoS());
    subscription_ = create_subscription<sensor_msgs::msg::LaserScan>(
      "scan", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::LaserScan::UniquePtr msg) {onScan(std::move(msg));});
    RCLCPP_INFO(get_logger(), "/scan → /scan_nav: %.2f m 보다 가까운 점, 차체 안 점 제거", min_range_);
  }

private:
  struct ScanPose
  {
    double x, y, yaw;
  };

  void onScan(sensor_msgs::msg::LaserScan::UniquePtr msg)
  {
    if (!scan_pose_) {
      scan_pose_ = lookupScanPose(msg->header.frame_id);
    }
    const double inf = std::numeric_limits<double>::infinity();
    for (size_t i = 0; i < msg->ranges.size(); ++i) {
      const double r = msg->ranges[i];
      if (!std::isfinite(r)) {
        continue;
      }
      if (r < min_range_) {
        msg->ranges[i] = inf;
        continue;
      }
      if (scan_pose_) {  // TF 가 아직 없으면 min_range 만 적용
        const double a = scan_pose_->yaw + msg->angle_min + i * msg->angle_increment;
        const double x = scan_pose_->x + r * std::cos(a);
        const double y = scan_pose_->y + r * std::sin(a);
        if (x > x_min_ - margin_ && x < x_max_ + margin_ && std::abs(y) < y_half_ + margin_) {
          msg->ranges[i] = inf;
        }
      }
    }
    msg->range_min = std::max<float>(msg->range_min, min_range_);
    publisher_->publish(std::move(msg));
  }

  // base_footprint 에서 본 라이다 위치. 라이다는 차체에 고정이라 한 번만 읽는다
  std::optional<ScanPose> lookupScanPose(const std::string & scan_frame)
  {
    try {
      const auto t = tf_buffer_.lookupTransform(base_frame_, scan_frame, tf2::TimePointZero).transform;
      tf2::Quaternion q(t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w);
      double roll, pitch, yaw;
      tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
      RCLCPP_INFO(
        get_logger(), "라이다 위치 %s 기준 x %.3f y %.3f yaw %.0f°", base_frame_.c_str(),
        t.translation.x, t.translation.y, yaw * 180.0 / M_PI);
      return ScanPose{t.translation.x, t.translation.y, yaw};
    } catch (const tf2::TransformException &) {
      return std::nullopt;
    }
  }

  double min_range_, x_min_, x_max_, y_half_, margin_;
  std::string base_frame_;
  std::optional<ScanPose> scan_pose_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr publisher_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr subscription_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ScanFilterNode>());
  rclcpp::shutdown();
  return 0;
}

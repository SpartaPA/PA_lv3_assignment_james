// 받침대·수거함 영역 위 물품 탐지 (깊이 + TF, 학습 모델 없음).
//
// 깊이 픽셀을 map 좌표로 옮겨, 지도에 고정된 영역(받침대 윗면, 수거함 바닥) 위로 솟은 점을 영역별로 모은다.
// 높이로 클래스를 정한다 (예: 종이팩 < 0.115 m < 캔 < 0.17 m < 페트).
//   받침대 → /recycle/objects      (mission 이 목표로 사용, source_label = 영역 이름)
//   수거함 → /recycle/bin_objects  (놓은 뒤 확인)
//   바닥   → /recycle/objects      (운반 중 떨어뜨린 물체 재탐색. source_label = 바닥 영역 이름, 물체마다 하나)
// 바닥 영역은 mission 이 /recycle/floor_regions (std_msgs/String, transient_local) 로 그때그때 준다.
// 실물은 regions 파라미터에 경기장 전체 고정 바닥 영역도 둔다 (project3_arena_real.yaml → search 모드 후보).
//   "이름:floor:cx,cy,yaw_deg,half_x,half_y,surface_z" 를 ';' 로 이어 붙임, 빈 문자열 = 해제.
// 바닥 점 중 /map 의 점유 칸(벽·블록) 근처는 버린다. 모든 물품에 수평 주축(axis_yaw_rad, length_m)을 채운다.
#include <algorithm>
#include <chrono>
#include <cctype>
#include <cmath>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <vector>

#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"
#include "recycle_interfaces/msg/detected_object_array.hpp"
#include "recycle_perception/depth_projection.hpp"
#include "recycle_perception/region_items.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_eigen/tf2_eigen.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"

namespace recycle_perception
{

using recycle_interfaces::msg::DetectedObject;
using recycle_interfaces::msg::DetectedObjectArray;

class RegionItemDetector : public rclcpp::Node
{
public:
  RegionItemDetector()
  : Node("region_item_detector")
  {
    map_frame_ = declare_parameter("map_frame", std::string("map"));
    output_frame_ = declare_parameter("output_frame", std::string("odom"));
    stride_ = std::max(1, static_cast<int>(declare_parameter("pixel_stride", 3)));
    max_range_ = declare_parameter("max_range_m", 2.5);
    min_range_ = declare_parameter("min_range_m", 0.2);
    depth_unit_ = declare_parameter("depth_unit_m", 0.001);
    period_ = 1.0 / declare_parameter("max_rate_hz", 5.0);
    params_.edge_margin = declare_parameter("edge_margin_m", params_.edge_margin);
    params_.min_height = declare_parameter("min_height_m", params_.min_height);
    params_.min_points = static_cast<int>(declare_parameter("min_points", static_cast<int64_t>(params_.min_points)));
    params_.floor_max_height = declare_parameter("floor_max_height_m", params_.floor_max_height);
    params_.floor_exclude_margin = declare_parameter("floor_exclude_margin_m", params_.floor_exclude_margin);
    params_.floor_cluster_cell = declare_parameter("floor_cluster_cell_m", params_.floor_cluster_cell);
    floor_clearance_ = declare_parameter("floor_map_clearance_m", 0.05);
    // 잘못된 값은 조용히 아무것도 못 찾거나 0 으로 나누므로 시작 때 거부
    const bool ok = max_range_ > min_range_ && min_range_ >= 0.0 && depth_unit_ > 0.0 && std::isfinite(period_) &&
      period_ > 0.0 && params_.min_points >= 1 && params_.floor_cluster_cell > 0.0 && floor_clearance_ >= 0.0;
    if (!ok) {
      throw std::invalid_argument(
              "파라미터 범위 오류: max_range_m > min_range_m >= 0, depth_unit_m > 0, max_rate_hz > 0, "
              "min_points >= 1, floor_cluster_cell_m > 0, floor_map_clearance_m >= 0");
    }
    for (const auto & s : declare_parameter("regions", std::vector<std::string>{})) {
      const auto r = parse_region(s);
      if (!r) {
        throw std::invalid_argument("regions 형식 오류 (이름:stand|bin|floor:cx,cy,yaw_deg,half_x,half_y,surface_z): " + s);
      }
      regions_.push_back(*r);
    }
    for (const auto & s : declare_parameter("height_classes", std::vector<std::string>{})) {
      const auto c = parse_height_class(s);
      if (!c) {
        throw std::invalid_argument("height_classes 형식 오류 (클래스:lo:hi[:center_offset]): " + s);
      }
      classes_.push_back(*c);
    }
    if (regions_.empty()) {
      RCLCPP_WARN(get_logger(), "regions 가 비어 있어 바닥 영역을 받기 전까지 아무것도 찾지 않습니다");
    }
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    stands_pub_ = create_publisher<DetectedObjectArray>(declare_parameter("stand_topic", std::string("/recycle/objects")), 10);
    bins_pub_ = create_publisher<DetectedObjectArray>(declare_parameter("bin_topic", std::string("/recycle/bin_objects")), 10);
    info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      declare_parameter("camera_info_topic", std::string("/camera/color/camera_info")), rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr m) {
        std::lock_guard<std::mutex> lock(mutex_);
        info_ = m;
      });
    depth_sub_ = create_subscription<sensor_msgs::msg::Image>(
      declare_parameter("depth_topic", std::string("/camera/aligned_depth_to_color/image_raw")),
      rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::Image::ConstSharedPtr m) {on_depth(m);});
    const auto latched = rclcpp::QoS(1).reliable().transient_local();
    floor_sub_ = create_subscription<std_msgs::msg::String>(
      declare_parameter("floor_regions_topic", std::string("/recycle/floor_regions")), latched,
      [this](std_msgs::msg::String::ConstSharedPtr m) {on_floor_regions(m->data);});
    map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      declare_parameter("map_topic", std::string("/map")), latched,
      [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr m) {
        if (m->header.frame_id != map_frame_) {
          RCLCPP_WARN_ONCE(get_logger(), "지도 frame(%s) 이 map_frame(%s) 과 다름 — 같은 것으로 보고 사용",
          m->header.frame_id.c_str(), map_frame_.c_str());
        }
        std::lock_guard<std::mutex> lock(mutex_);
        map_ = m;
      });
    RCLCPP_INFO(get_logger(), "영역 %zu 개, 높이 클래스 %zu 개 → %s 기준", regions_.size(), classes_.size(),
      output_frame_.c_str());
  }

private:
  // "이름:floor:cx,cy,yaw_deg,half_x,half_y,surface_z;..." → 바닥 영역 목록 교체. 하나라도 틀리면 메시지 전체 무시.
  void on_floor_regions(const std::string & data)
  {
    std::vector<Region> floors;
    std::stringstream ss(data);
    std::string spec;
    while (std::getline(ss, spec, ';')) {
      spec.erase(std::remove_if(spec.begin(), spec.end(), [](unsigned char c) {return std::isspace(c);}), spec.end());
      if (spec.empty()) {
        continue;
      }
      const auto r = parse_region(spec);
      if (!r || r->kind != "floor") {
        RCLCPP_WARN(get_logger(), "바닥 영역 형식 오류, 메시지 무시 (이름:floor:cx,cy,yaw_deg,half_x,half_y,surface_z): %s",
          spec.c_str());
        return;
      }
      floors.push_back(*r);
    }
    RCLCPP_INFO(get_logger(), "바닥 영역 %zu 개%s", floors.size(), floors.empty() ? " (해제)" : "");
    std::lock_guard<std::mutex> lock(mutex_);
    floor_regions_ = std::move(floors);
  }

  // 지도에서 (x, y) 둘레 clearance 안 (정사각형) 에 점유 칸이 있으면 막힘. 지도 밖도 막힘.
  static bool map_blocked(const nav_msgs::msg::OccupancyGrid & m, double clearance, double x, double y)
  {
    const auto & o = m.info.origin;
    const double res = m.info.resolution;
    const int w = static_cast<int>(m.info.width), h = static_cast<int>(m.info.height);
    if (res <= 0.0 || w <= 0 || h <= 0 || m.data.size() < static_cast<size_t>(w) * static_cast<size_t>(h)) {
      return true;  // 잘못된 지도 → 바닥 점을 쓰지 않음
    }
    const double oyaw = std::atan2(2.0 * (o.orientation.w * o.orientation.z + o.orientation.x * o.orientation.y),
      1.0 - 2.0 * (o.orientation.y * o.orientation.y + o.orientation.z * o.orientation.z));
    const double c = std::cos(oyaw), s = std::sin(oyaw);
    const double dx = x - o.position.x, dy = y - o.position.y;
    const double gx = c * dx + s * dy, gy = -s * dx + c * dy;
    const int ix = static_cast<int>(std::floor(gx / res)), iy = static_cast<int>(std::floor(gy / res));
    if (ix < 0 || iy < 0 || ix >= w || iy >= h) {
      return true;
    }
    const int r = static_cast<int>(std::ceil(clearance / res));
    for (int j = std::max(0, iy - r); j <= std::min(h - 1, iy + r); ++j) {
      for (int i = std::max(0, ix - r); i <= std::min(w - 1, ix + r); ++i) {
        if (m.data[static_cast<size_t>(j) * w + i] >= 65) {  // -1 (모름) 은 막지 않음
          return true;
        }
      }
    }
    return false;
  }

  void on_depth(const sensor_msgs::msg::Image::ConstSharedPtr & msg)
  {
    const rclcpp::Time stamp(msg->header.stamp, get_clock()->get_clock_type());
    if (last_) {
      const double dt = (stamp - *last_).seconds();
      if (dt < 0.0) {
        // bag 다시 재생·sim 재시작으로 시간이 뒤로 가면 last_ 가 미래에 남아 영원히 건너뛰던 것 → 다시 시작
        RCLCPP_WARN(get_logger(), "깊이 영상 시각이 %.2f s 뒤로 감 → 주기 기준을 다시 잡음", -dt);
        last_.reset();
      } else if (dt < period_) {
        return;
      }
    }
    sensor_msgs::msg::CameraInfo::ConstSharedPtr info;
    nav_msgs::msg::OccupancyGrid::ConstSharedPtr map;
    std::vector<Region> regions = regions_;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      info = info_;
      map = map_;
      regions.insert(regions.end(), floor_regions_.begin(), floor_regions_.end());
    }
    if (!info) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "camera_info 를 아직 받지 못함");
      return;
    }
    const auto enc = parse_depth_encoding(msg->encoding);
    if (!enc || msg->is_bigendian) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "지원하지 않는 깊이 인코딩: %s", msg->encoding.c_str());
      return;
    }
    Eigen::Isometry3d map_T_cam, out_T_map;
    try {
      map_T_cam = tf2::transformToEigen(tf_buffer_->lookupTransform(map_frame_, msg->header.frame_id, stamp,
          rclcpp::Duration::from_seconds(0.1)));
      out_T_map = tf2::transformToEigen(tf_buffer_->lookupTransform(output_frame_, map_frame_, stamp,
          rclcpp::Duration::from_seconds(0.1)));
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "TF 실패, 프레임 버림: %s", e.what());
      return;
    }
    last_ = stamp;
    DepthView view{msg->data.data(), static_cast<int>(msg->width), static_cast<int>(msg->height), msg->step, *enc,
      depth_unit_};
    const double fx = info->k[0], fy = info->k[4], cx = info->k[2], cy = info->k[5];
    // 바닥 영역 = mission 이 준 임시 영역 + 파라미터의 고정 바닥 영역 (실물 경기장 전체). 둘 다 지도로 거른다
    const bool has_floor = std::any_of(regions.begin(), regions.end(), [](const Region & r) {return r.kind == "floor";});
    FloorBlocked blocked;
    if (has_floor && map) {
      const double clr = floor_clearance_;
      blocked = [map, clr](double x, double y) {return map_blocked(*map, clr, x, y);};
    } else if (has_floor) {
      RCLCPP_WARN_ONCE(get_logger(), "지도(map_topic) 를 아직 받지 못해 바닥 점을 지도로 거르지 않음");
    }
    // 출력 frame 기준 축 방향 = map 기준 + out_T_map 의 z 축 회전
    const Eigen::Matrix3d rot = out_T_map.rotation();
    const double yaw_offset = std::atan2(rot(1, 0), rot(0, 0));
    RegionAccumulator acc(std::move(regions), params_, std::move(blocked));
    for (int v = 0; v < view.height; v += stride_) {
      for (int u = 0; u < view.width; u += stride_) {
        const double z = view.at(u, v);
        if (z < min_range_ || z > max_range_) {
          continue;
        }
        acc.add(map_T_cam * Eigen::Vector3d((u - cx) * z / fx, (v - cy) * z / fy, z));
      }
    }
    DetectedObjectArray stands, bins;
    stands.header.stamp = bins.header.stamp = msg->header.stamp;
    stands.header.frame_id = bins.header.frame_id = output_frame_;
    for (const auto & it : acc.items(classes_, map_T_cam.translation())) {
      DetectedObject o;
      o.class_name = it.class_name;
      o.source_label = it.region;
      o.score = static_cast<float>(std::min(1.0, it.points / 150.0));
      const Eigen::Vector3d p = out_T_map * it.center;
      o.position.x = p.x();
      o.position.y = p.y();
      o.position.z = p.z();
      o.width_m = static_cast<float>(it.width);
      o.height_m = static_cast<float>(it.height);
      o.axis_yaw_rad = static_cast<float>(wrap_axis(it.axis_yaw + yaw_offset));
      o.length_m = static_cast<float>(it.length);
      (it.kind == "bin" ? bins : stands).objects.push_back(o);
    }
    stands_pub_->publish(stands);  // 빈 배열도 발행 (물체가 사라졌는지 확인용)
    bins_pub_->publish(bins);
  }

  std::string map_frame_, output_frame_;
  int stride_;
  double max_range_, min_range_, depth_unit_, period_, floor_clearance_;
  RegionParams params_;
  std::vector<Region> regions_;        // 파라미터 (고정)
  std::vector<Region> floor_regions_;  // /recycle/floor_regions (mutex_)
  std::vector<HeightClass> classes_;
  std::optional<rclcpp::Time> last_;
  std::mutex mutex_;
  sensor_msgs::msg::CameraInfo::ConstSharedPtr info_;
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr map_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<DetectedObjectArray>::SharedPtr stands_pub_, bins_pub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr floor_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
};

}  // namespace recycle_perception

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<recycle_perception::RegionItemDetector>());
  rclcpp::shutdown();
  return 0;
}

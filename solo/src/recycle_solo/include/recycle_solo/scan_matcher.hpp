// 라이다 점을 SLAM 지도 벽에 맞춰 로봇 위치를 찾는다 (멈춰 있을 때 AMCL 위치 보정용). 경기장 안 장애물 점은 무시하고,
// 벽 너머로 떨어지는 점은 깎는다.
// (12-08: 11 cm·4° 어긋났다고 본 측정은 늦은 /amcl_pose 를 쓴 것이었고, Nav2 TF 로는 맞는 점 99 % 였다)
//   ScanMatcher matcher;  matcher.loadMap(yaml 경로);
//   const auto fit = matcher.match(로봇 기준 라이다 점, AMCL 위치);   // fit.x, fit.y, fit.yaw, fit.score
#pragma once

#include <cmath>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <yaml-cpp/yaml.h>

namespace recycle_solo
{

struct Pose2D
{
  double x = 0.0, y = 0.0, yaw = 0.0;
  // (벽에서 hit_distance 안인 점 - outside_weight × 경기장 밖에 떨어진 점) / 전체 점.
  // 경기장 안 빈 칸에 떨어진 점(상자·다른 로봇일 수 있음)은 0 점. 최대 1, 음수도 나옴
  double score = 0.0;
};

class ScanMatcher
{
public:
  // trinary 지도(벽 0, 빈 칸 254)를 읽어 칸마다 가장 가까운 벽까지 거리(m)를 만든다
  void loadMap(const std::string & yaml_path)
  {
    const YAML::Node info = YAML::LoadFile(yaml_path);
    resolution_ = info["resolution"].as<double>();
    origin_x_ = info["origin"][0].as<double>();
    origin_y_ = info["origin"][1].as<double>();
    std::string image = info["image"].as<std::string>();
    if (image.front() != '/') {
      image = yaml_path.substr(0, yaml_path.find_last_of('/') + 1) + image;
    }
    const cv::Mat map = cv::imread(image, cv::IMREAD_GRAYSCALE);
    if (map.empty()) {
      throw std::runtime_error("지도 영상을 못 읽음: " + image);
    }
    const cv::Mat not_wall = map >= 100;
    cv::distanceTransform(not_wall, wall_distance_, cv::DIST_L2, 3);
    wall_distance_ *= resolution_;
    inside_ = map >= 250;  // 빈 칸(254) = 경기장 안. 모름(205) = 벽 너머 밖
    // 경기장 밖(모르는 칸·지도 가장자리)까지 거리: 바깥벽과 안쪽 칸막이를 가르는 데 쓴다
    const cv::Mat known = (map >= 250) | (map < 50);
    cv::Mat padded, dist;
    cv::copyMakeBorder(known, padded, 1, 1, 1, 1, cv::BORDER_CONSTANT, cv::Scalar(0));
    cv::distanceTransform(padded, dist, cv::DIST_L2, 3);
    outside_distance_ = dist(cv::Rect(1, 1, map.cols, map.rows)).clone() * resolution_;

  }

  bool loaded() const {return !wall_distance_.empty();}

  // 지도 벽까지 거리 (m). 지도 밖이면 -1
  double wallDistance(double x, double y) const {return lookup(wall_distance_, x, y);}
  // 경기장 밖(벽 너머 모르는 칸·지도 가장자리)까지 거리 (m). 바깥벽 앞이면 작고, 안쪽 칸막이 옆이면 크다. 지도 밖이면 -1
  double outsideDistance(double x, double y) const {return lookup(outside_distance_, x, y);}

  // 로봇 기준 점들을 pose 에 놓았을 때의 점수 (Pose2D::score 설명).
  // 12-08 미션: 상자·다른 로봇이 많아 맞는 위치에서도 벽에 맞는 점이 42 % 뿐이었고, 37 cm 틀린 자리가 51 % 로
  // 더 높았다. 라이다는 벽을 뚫고 못 보므로 점이 벽 너머(경기장 밖)에 떨어지는 자리는 틀린 자리 → 크게 깎는다.
  // 벽보다 앞에서 멈춘 점은 장애물일 수 있어 깎지 않는다
  double score(const std::vector<std::pair<double, double>> & points, const Pose2D & pose) const
  {
    if (points.empty()) {
      return 0.0;
    }
    const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
    int hits = 0, outside = 0;
    for (const auto & [px, py] : points) {
      const double x = pose.x + c * px - s * py;
      const double y = pose.y + s * px + c * py;
      const int u = static_cast<int>(std::floor((x - origin_x_) / resolution_));
      const int v = wall_distance_.rows - 1 - static_cast<int>(std::floor((y - origin_y_) / resolution_));
      if (u < 0 || v < 0 || u >= wall_distance_.cols || v >= wall_distance_.rows) {
        ++outside;
      } else if (wall_distance_.at<float>(v, u) < hit_distance_) {
        ++hits;
      } else if (!inside_.at<uchar>(v, u)) {
        ++outside;
      }
    }
    return (hits - outside_weight_ * outside) / points.size();
  }

  // start 둘레에서 가장 잘 맞는 위치: 먼저 2 cm·1° 간격으로 넓게, 다음 0.5 cm·0.25° 간격으로 좁게 찾는다.
  // wide 면 그 전에 ±0.6 m·±30° 를 4 cm·2° 간격으로 먼저 찾는다 (12-08: AMCL 이 40 cm 어긋난 채 확신하고 있었음)
  Pose2D match(const std::vector<std::pair<double, double>> & points, const Pose2D & start, bool wide = false) const
  {
    Pose2D best = start;
    best.score = score(points, start);
    if (wide) {
      search(points, best, 0.6, 0.04, 30.0, 2.0);
    }
    search(points, best, 0.16, 0.02, 8.0, 1.0);
    search(points, best, 0.02, 0.005, 1.0, 0.25);
    return best;
  }

private:
  void search(
    const std::vector<std::pair<double, double>> & points, Pose2D & best,
    double range, double step, double range_deg, double step_deg) const
  {
    const Pose2D center = best;
    for (double dx = -range; dx <= range + 1e-9; dx += step) {
      for (double dy = -range; dy <= range + 1e-9; dy += step) {
        for (double dt = -range_deg; dt <= range_deg + 1e-9; dt += step_deg) {
          Pose2D candidate{center.x + dx, center.y + dy, center.yaw + dt * M_PI / 180.0, 0.0};
          candidate.score = score(points, candidate);
          if (candidate.score > best.score) {
            best = candidate;
          }
        }
      }
    }
  }

  double lookup(const cv::Mat & m, double x, double y) const
  {
    const int u = static_cast<int>(std::floor((x - origin_x_) / resolution_));
    const int v = m.rows - 1 - static_cast<int>(std::floor((y - origin_y_) / resolution_));
    if (u < 0 || v < 0 || u >= m.cols || v >= m.rows) {
      return -1.0;
    }
    return m.at<float>(v, u);
  }
  cv::Mat wall_distance_;  // CV_32F, m
  cv::Mat outside_distance_;  // CV_32F, m
  cv::Mat inside_;         // CV_8U, 경기장 안 빈 칸이면 255
  double resolution_ = 0.02, origin_x_ = 0.0, origin_y_ = 0.0;
  double hit_distance_ = 0.05;
  double outside_weight_ = 2.0;
};

}  // namespace recycle_solo

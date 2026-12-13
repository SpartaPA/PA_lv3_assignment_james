// 알려진 영역(받침대 윗면, 수거함 바닥) 위로 솟은 깊이 점을 모아 물품을 찾고 높이로 분류한다.
// 바닥(floor) 영역은 운반 중 떨어뜨린 물체를 다시 찾는 임시 탐색 영역이다 (물체가 여럿일 수 있어 군집으로 나눈다).
// 학습 모델 없이 동작한다. ROS 메시지에 의존하지 않는다 (gtest 대상).
#pragma once

#include <functional>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Geometry>

namespace recycle_perception
{

// 지도(map) 기준 직사각형 영역. 받침대: 윗면 높이 surface_z. 수거함·바닥: 바닥 높이.
struct Region
{
  std::string name;   // 예: Space1, BinCan, Drop1
  std::string kind;   // stand | bin | floor
  double cx{0.0}, cy{0.0}, yaw{0.0};
  double half_x{0.1}, half_y{0.1};
  double surface_z{0.0};
};

// 높이 [lo, hi) → 클래스
struct HeightClass
{
  std::string name;
  double lo{0.0}, hi{0.0};
  double center_offset{0.0};  // 보이는 면 → 물체 중심 (시선 수평 방향으로) [m]
};

struct RegionParams
{
  double edge_margin{0.008};   // 영역 가장자리 안쪽만 [m]
  double min_height{0.015};    // 윗면에서 이만큼 위의 점만 [m]
  double max_height{0.40};
  int min_points{25};
  double top_percentile{0.95};  // 높이 = 이 백분위 점 높이 − surface_z (튀는 점 제외)
  // 바닥 영역 전용
  double floor_max_height{0.25};      // 바닥에서 이 높이까지의 점만 (누운·선 물체) [m]
  double floor_exclude_margin{0.03};  // 받침대·수거함 직사각형을 이만큼 넓힌 안쪽 점은 바닥 물체가 아님 [m]
  double floor_cluster_cell{0.02};    // 군집 격자 크기 (8-이웃으로 연결) [m]
};

struct RegionItem
{
  std::string region;
  std::string kind;
  std::string class_name;  // 높이 구간에 없으면 "unknown"
  Eigen::Vector3d center;  // map 기준 (z = 물체 높이의 절반 + surface_z)
  double height{0.0};
  double width{0.0};       // 보이는 점의 수평 폭 (시선에 수직)
  double axis_yaw{0.0};    // 보이는 점 xy 의 주축 방향 (map 기준, [-pi/2, pi/2)) — 팔 정렬용
  double length{0.0};      // 주축 방향으로 본 점의 길이 [m]
  int points{0};
};

// 바닥 점을 버릴지 (map x, y). 예: 지도의 벽·장애물 칸
using FloorBlocked = std::function<bool (double x, double y)>;

// 영역별로 점을 모으는 누적기. 한 프레임마다 새로 만든다.
// 받침대·수거함: 영역당 물품 하나 (점을 모두 모은다). 바닥: 영역 안 점을 군집으로 나눠 군집마다 물품 하나.
class RegionAccumulator
{
public:
  // floor_blocked: 바닥 영역 점에만 적용 (비어 있으면 막지 않음)
  RegionAccumulator(std::vector<Region> regions, RegionParams params, FloorBlocked floor_blocked = {});
  // p: map 기준 점. 받침대·수거함 영역을 먼저 보고, 아니면 바닥 영역에 넣는다.
  void add(const Eigen::Vector3d & p);
  // camera: map 기준 카메라 위치 (보이는 면 → 중심 보정 방향)
  std::vector<RegionItem> items(const std::vector<HeightClass> & classes, const Eigen::Vector3d & camera) const;

private:
  // 영역 r 의 로컬 직사각형 안인지 (margin > 0 이면 안쪽으로 줄임, < 0 이면 넓힘)
  static bool inside(const Region & r, const Eigen::Vector3d & p, double margin);
  RegionItem make_item(const Region & r, const std::vector<Eigen::Vector3d> & pts,
    const std::vector<HeightClass> & classes, const Eigen::Vector3d & camera) const;

  std::vector<Region> regions_;
  RegionParams p_;
  FloorBlocked floor_blocked_;
  std::vector<std::vector<Eigen::Vector3d>> points_;
};

// 각도를 [-pi/2, pi/2) 로 (축은 방향이 없으므로 pi 주기)
double wrap_axis(double a);

// "이름:종류:cx,cy,yaw_deg,half_x,half_y,surface_z" → Region (종류 = stand | bin | floor)
std::optional<Region> parse_region(const std::string & spec);
// "클래스:lo:hi[:center_offset]" → HeightClass
std::optional<HeightClass> parse_height_class(const std::string & spec);

}  // namespace recycle_perception

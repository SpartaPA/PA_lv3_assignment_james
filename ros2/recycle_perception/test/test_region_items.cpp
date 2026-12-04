#include <gtest/gtest.h>

#include <cmath>
#include <fstream>
#include <string>
#include <tuple>
#include <vector>

#include "recycle_perception/region_items.hpp"

using namespace recycle_perception;

namespace
{
// 받침대 (발제 공간1 과 같은 치수) 와 높이 클래스
Region stand()
{
  return *parse_region("Space1:stand:0.7,5.65,0,0.1025,0.1025,0.07");
}
std::vector<HeightClass> classes()
{
  return {*parse_height_class("carton:0.06:0.115:0.024"), *parse_height_class("can:0.115:0.17:0.017"),
    *parse_height_class("pet:0.17:0.30:0.021")};
}
// 카메라 쪽(−X)에서 본 세운 원기둥의 앞쪽 반면 점
void cylinder_front(RegionAccumulator & acc, double cx, double cy, double r, double z0, double h)
{
  for (double z = z0 + 0.005; z <= z0 + h; z += 0.005) {
    for (double a = M_PI / 2; a <= 3 * M_PI / 2; a += 0.1) {
      acc.add({cx + r * std::cos(a), cy + r * std::sin(a), z});
    }
  }
}
// 바닥에 누운 원기둥의 윗쪽 반면 점 (축 방향 yaw, 중심 cx, cy, 바닥 z0)
void cylinder_lying(RegionAccumulator & acc, double cx, double cy, double yaw, double r, double len, double z0)
{
  const Eigen::Vector2d u(std::cos(yaw), std::sin(yaw)), n(-std::sin(yaw), std::cos(yaw));
  for (double t = -len / 2; t <= len / 2 + 1e-9; t += 0.005) {
    for (double a = 0.0; a <= M_PI + 1e-9; a += 0.1) {
      const Eigen::Vector2d xy = Eigen::Vector2d(cx, cy) + u * t + n * (r * std::cos(a));
      acc.add({xy.x(), xy.y(), z0 + r + r * std::sin(a)});
    }
  }
}
Region floor_region()
{
  return *parse_region("Drop1:floor:1.5,1.5,0,0.4,0.4,0.0");
}
}  // namespace

TEST(Region, ParseRejectsBadSpecs)
{
  EXPECT_FALSE(parse_region("Space1:stand:0.7,5.65"));
  EXPECT_FALSE(parse_region("Space1:shelf:0.7,5.65,0,0.1,0.1,0.07"));
  EXPECT_FALSE(parse_height_class("can:0.2:0.1"));
  EXPECT_TRUE(parse_height_class("can:0.115:0.17"));
}

TEST(Region, ClassifiesCanByHeightAndFindsCenter)
{
  RegionAccumulator acc({stand()}, RegionParams{});
  cylinder_front(acc, 0.72, 5.66, 0.0265, 0.07, 0.134);  // 슬림 캔
  const auto items = acc.items(classes(), {0.0, 5.66, 0.09});
  ASSERT_EQ(items.size(), 1u);
  EXPECT_EQ(items[0].class_name, "can");
  EXPECT_NEAR(items[0].height, 0.134, 0.01);
  EXPECT_NEAR(items[0].center.x(), 0.72, 0.008);  // 보이는 면 → 중심 보정
  EXPECT_NEAR(items[0].center.y(), 5.66, 0.005);
  EXPECT_NEAR(items[0].width, 0.053, 0.006);
}

TEST(Region, PetAndCartonHeights)
{
  RegionAccumulator a({stand()}, RegionParams{});
  cylinder_front(a, 0.7, 5.65, 0.0325, 0.07, 0.21);
  EXPECT_EQ(a.items(classes(), {0.0, 5.65, 0.09})[0].class_name, "pet");
  RegionAccumulator b({stand()}, RegionParams{});
  cylinder_front(b, 0.7, 5.65, 0.0275, 0.07, 0.095);
  EXPECT_EQ(b.items(classes(), {0.0, 5.65, 0.09})[0].class_name, "carton");
}

TEST(Region, IgnoresStandTopFloorAndOutside)
{
  RegionAccumulator acc({stand()}, RegionParams{});
  for (double x = 0.6; x < 0.8; x += 0.005) {
    acc.add({x, 5.65, 0.071});  // 받침대 윗면
    acc.add({x, 5.65, 0.0});    // 바닥
    acc.add({x + 0.5, 5.65, 0.15});  // 영역 밖
  }
  EXPECT_TRUE(acc.items(classes(), {0.0, 5.65, 0.09}).empty());
}

TEST(Region, RotatedRegion)
{
  Region r = *parse_region("Space2:stand:3.73,5.5,-90,0.1025,0.1025,0.07");
  RegionAccumulator acc({r}, RegionParams{});
  cylinder_front(acc, 3.70, 5.48, 0.0265, 0.07, 0.134);
  EXPECT_EQ(acc.items(classes(), {3.7, 4.9, 0.09}).size(), 1u);
}

TEST(Floor, ParseFloorSpec)
{
  const auto r = parse_region("Drop1:floor:1.5,1.5,30,0.4,0.3,0.0");
  ASSERT_TRUE(r);
  EXPECT_EQ(r->kind, "floor");
  EXPECT_NEAR(r->yaw, M_PI / 6, 1e-9);
  EXPECT_NEAR(r->half_y, 0.3, 1e-9);
}

TEST(Floor, ExcludesStandBodyKeepsFloorObject)
{
  // 받침대를 덮는 바닥 영역: 받침대 옆면(바닥 높이 0~0.07) 과 둘레 여유 안 점은 바닥 물체가 아니다
  const Region f = *parse_region("Drop1:floor:0.7,5.65,0,0.5,0.5,0.0");
  RegionAccumulator acc({stand(), f}, RegionParams{});
  for (double y = 5.55; y <= 5.75; y += 0.004) {
    for (double z = 0.02; z <= 0.07; z += 0.004) {
      acc.add({0.7 - 0.1025, y, z});         // 받침대 앞면
      acc.add({0.7 - 0.1025 - 0.02, y, z});  // 여유(0.03) 안
    }
  }
  cylinder_lying(acc, 0.4, 5.3, 0.0, 0.033, 0.12, 0.0);  // 받침대에서 떨어진 바닥 물체
  const auto items = acc.items(classes(), {0.0, 5.65, 0.3});
  ASSERT_EQ(items.size(), 1u);
  EXPECT_EQ(items[0].kind, "floor");
  EXPECT_EQ(items[0].region, "Drop1");
  EXPECT_NEAR(items[0].center.x(), 0.4, 0.01);
  EXPECT_NEAR(items[0].center.y(), 5.3, 0.01);
}

TEST(Floor, StandItemUnchangedWithFloorRegion)
{
  // 바닥 영역이 있어도 받침대 위 물품은 받침대 물품으로 (기존 동작)
  const Region f = *parse_region("Drop1:floor:0.7,5.65,0,0.5,0.5,0.0");
  RegionAccumulator acc({f, stand()}, RegionParams{});
  cylinder_front(acc, 0.72, 5.66, 0.0265, 0.07, 0.134);
  const auto items = acc.items(classes(), {0.0, 5.66, 0.09});
  ASSERT_EQ(items.size(), 1u);
  EXPECT_EQ(items[0].kind, "stand");
  EXPECT_EQ(items[0].class_name, "can");
}

TEST(Floor, TwoSeparatedObjectsGiveTwoItems)
{
  RegionAccumulator acc({floor_region()}, RegionParams{});
  cylinder_lying(acc, 1.3, 1.4, 0.0, 0.033, 0.12, 0.0);
  cylinder_lying(acc, 1.7, 1.6, M_PI / 2, 0.033, 0.12, 0.0);
  acc.add({1.5, 1.5, 0.005});  // 바닥면 (min_height 아래)
  const auto items = acc.items(classes(), {0.8, 1.5, 0.3});
  ASSERT_EQ(items.size(), 2u);
  const auto & a = items[0].center.x() < items[1].center.x() ? items[0] : items[1];
  const auto & b = items[0].center.x() < items[1].center.x() ? items[1] : items[0];
  EXPECT_NEAR(a.center.x(), 1.3, 0.01);
  EXPECT_NEAR(a.center.y(), 1.4, 0.01);
  EXPECT_NEAR(b.center.x(), 1.7, 0.01);
  EXPECT_NEAR(b.center.y(), 1.6, 0.01);
  EXPECT_NEAR(a.center.z(), a.height / 2.0, 1e-9);
  EXPECT_NEAR(a.height, 0.066, 0.006);
}

TEST(Floor, BlockedPredicateExcludesPoints)
{
  RegionAccumulator acc({floor_region()}, RegionParams{}, [](double x, double) {return x > 1.5;});
  cylinder_lying(acc, 1.3, 1.4, 0.0, 0.033, 0.12, 0.0);
  cylinder_lying(acc, 1.7, 1.6, M_PI / 2, 0.033, 0.12, 0.0);  // 막힌 곳 (지도 장애물)
  const auto items = acc.items(classes(), {0.8, 1.5, 0.3});
  ASSERT_EQ(items.size(), 1u);
  EXPECT_NEAR(items[0].center.x(), 1.3, 0.01);
}

TEST(Floor, AxisOfLyingCylinderAt30Deg)
{
  RegionAccumulator acc({floor_region()}, RegionParams{});
  cylinder_lying(acc, 1.5, 1.5, M_PI / 6, 0.033, 0.20, 0.0);
  const auto items = acc.items(classes(), {0.8, 1.5, 0.3});
  ASSERT_EQ(items.size(), 1u);
  EXPECT_NEAR(items[0].axis_yaw, M_PI / 6, 3.0 * M_PI / 180.0);
  EXPECT_NEAR(items[0].length, 0.20, 0.02);
  EXPECT_GE(items[0].axis_yaw, -M_PI / 2);
  EXPECT_LT(items[0].axis_yaw, M_PI / 2);
}

TEST(Floor, AxisWrapsToHalfPi)
{
  EXPECT_NEAR(wrap_axis(M_PI / 2), -M_PI / 2, 1e-9);
  EXPECT_NEAR(wrap_axis(M_PI * 5 / 6), -M_PI / 6, 1e-9);
  EXPECT_NEAR(wrap_axis(-M_PI * 5 / 6), M_PI / 6, 1e-9);
  EXPECT_NEAR(wrap_axis(0.3), 0.3, 1e-9);
}

// ---------- 실물 경기장 영역 파일 (recycle_bringup config/project3_arena_real.yaml) ----------
namespace
{
struct RealArena
{
  std::vector<Region> regions;
  std::vector<HeightClass> classes;
  RegionParams params;
  bool ok{true};
};
// 주석이 아닌 줄의 "..." 문자열을 regions / height_classes 로 읽는다 (yaml 라이브러리 없이, 이 파일 형식만)
RealArena load_real_arena()
{
  RealArena a;
  std::ifstream f(REAL_ARENA_YAML);
  if (!f) {
    a.ok = false;
    return a;
  }
  std::string line;
  while (std::getline(f, line)) {
    const auto first = line.find_first_not_of(' ');
    if (first == std::string::npos || line[first] == '#') {
      continue;
    }
    const bool cls_line = line.find("height_classes:") != std::string::npos;
    if (line.find("min_height_m:") != std::string::npos) {
      a.params.min_height = std::stod(line.substr(line.find(':') + 1));
    }
    if (line.find("floor_max_height_m:") != std::string::npos) {
      a.params.floor_max_height = std::stod(line.substr(line.find(':') + 1));
    }
    for (auto q = line.find('"'); q != std::string::npos; q = line.find('"', q + 1)) {
      const auto e = line.find('"', q + 1);
      if (e == std::string::npos) {
        a.ok = false;
        break;
      }
      const std::string spec = line.substr(q + 1, e - q - 1);
      if (cls_line) {
        const auto c = parse_height_class(spec);
        a.ok = a.ok && c.has_value();
        if (c) {a.classes.push_back(*c);}
      } else {
        const auto r = parse_region(spec);
        a.ok = a.ok && r.has_value();
        if (r) {a.regions.push_back(*r);}
      }
      q = e;
    }
  }
  return a;
}
// 카메라 쪽(−X)에서 본 세운 상자의 앞면 점 (가로 width, 깊이 depth, 높이 h, 바닥 z0)
void box_front(RegionAccumulator & acc, double cx, double cy, double width, double depth, double z0, double h)
{
  for (double z = z0 + 0.005; z <= z0 + h + 1e-9; z += 0.005) {
    for (double y = -width / 2; y <= width / 2 + 1e-9; y += 0.005) {
      acc.add({cx - depth / 2, cy + y, z});
    }
  }
}
// 바닥에 누운 상자의 윗면 점 (높이 h)
void box_top(RegionAccumulator & acc, double cx, double cy, double lx, double ly, double h)
{
  for (double x = -lx / 2; x <= lx / 2 + 1e-9; x += 0.005) {
    for (double y = -ly / 2; y <= ly / 2 + 1e-9; y += 0.005) {
      acc.add({cx + x, cy + y, h});
    }
  }
}
const RegionItem * near_item(const std::vector<RegionItem> & items, double x, double y)
{
  for (const auto & it : items) {
    if (std::hypot(it.center.x() - x, it.center.y() - y) < 0.05) {
      return &it;
    }
  }
  return nullptr;
}
}  // namespace

TEST(RealArena, ParsesOneFloorRegionAndClasses)
{
  const auto a = load_real_arena();
  ASSERT_TRUE(a.ok) << REAL_ARENA_YAML;
  ASSERT_EQ(a.regions.size(), 1u);  // 수거함은 실측 전 (TODO) — 바닥 영역만
  EXPECT_EQ(a.regions[0].kind, "floor");
  EXPECT_NEAR(a.regions[0].surface_z, 0.0, 1e-9);
  ASSERT_EQ(a.classes.size(), 3u);
  // 누운 물체 (33~50 mm) 의 윗면이 남아야 한다
  EXPECT_LT(a.params.min_height, 0.033);
  EXPECT_GT(a.params.floor_max_height, 0.17);
}

TEST(RealArena, FloorRegionInsideMissionArenaPolygon)
{
  const auto a = load_real_arena();
  ASSERT_EQ(a.regions.size(), 1u);
  // mission.yaml vlm_select.arena.polygon (반시계)
  const std::vector<Eigen::Vector2d> poly{{-2.186, -0.755}, {0.093, -0.644}, {-0.001, 1.282}, {-2.280, 1.170}};
  const Region & r = a.regions[0];
  const double c = std::cos(r.yaw), s = std::sin(r.yaw);
  for (const double sx : {-1.0, 1.0}) {
    for (const double sy : {-1.0, 1.0}) {
      const Eigen::Vector2d p(r.cx + c * sx * r.half_x - s * sy * r.half_y, r.cy + s * sx * r.half_x + c * sy * r.half_y);
      for (size_t i = 0; i < poly.size(); ++i) {
        const Eigen::Vector2d e = poly[(i + 1) % poly.size()] - poly[i], d = p - poly[i];
        // 왼쪽(안쪽)으로 벽에서 3 cm 이상
        EXPECT_GT((e.x() * d.y() - e.y() * d.x()) / e.norm(), 0.03) << "모서리 " << p.transpose();
      }
    }
  }
}

TEST(RealArena, UprightMeasuredItemsClassifiedLyingAreUnknown)
{
  const auto a = load_real_arena();
  ASSERT_TRUE(a.ok);
  RegionAccumulator acc(a.regions, a.params);
  // 세운 물체 (12-03 실측, 옆면만 보임 = 가장 낮게 나오는 경우)
  cylinder_front(acc, -1.5, 0.0, 0.025, 0.0, 0.130);    // 캔 Ø50 × 130
  cylinder_front(acc, -1.0, 0.0, 0.024, 0.0, 0.170);    // 페트 Ø48 × 170
  box_front(acc, -0.5, 0.0, 0.045, 0.033, 0.0, 0.120);  // 종이팩 45×33 × 120
  // 누운 물체: 높이로 종류를 알 수 없음 → unknown
  cylinder_lying(acc, -1.5, 0.6, 0.0, 0.025, 0.12, 0.0);  // 누운 캔 (윗면 50 mm)
  box_top(acc, -0.8, 0.6, 0.12, 0.045, 0.033);            // 누운 종이팩 (윗면 33 mm)
  const auto items = acc.items(a.classes, {-2.0, 0.3, 0.25});
  ASSERT_EQ(items.size(), 5u);
  const std::vector<std::tuple<double, double, std::string>> want{
    {-1.5, 0.0, "can"}, {-1.0, 0.0, "pet"}, {-0.5, 0.0, "carton"}, {-1.5, 0.6, "unknown"}, {-0.8, 0.6, "unknown"}};
  for (const auto & [x, y, cls] : want) {
    const RegionItem * it = near_item(items, x, y);
    ASSERT_NE(it, nullptr) << x << "," << y;
    EXPECT_EQ(it->class_name, cls) << x << "," << y << " height " << it->height;
    EXPECT_EQ(it->region, "Arena");
  }
}

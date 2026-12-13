#include <gtest/gtest.h>

#include "recycle_mission_core/logic/beep_pacer.hpp"
#include "recycle_mission_core/logic/object_map.hpp"

using recycle_mission::ObjectMap;
using recycle_mission::ObjectMapParams;
using recycle_mission::Observation;
using recycle_mission::Vec2;

namespace
{
Observation obs(const std::string & cls, double x, double y, double score = 0.8)
{
  Observation o;
  o.cls = cls;
  o.x = x;
  o.y = y;
  o.score = score;
  return o;
}
const Vec2 kCam{0.0, 0.0};
}  // namespace

TEST(ObjectMap, ConfirmsAfterEnoughConsistentFrames)
{
  ObjectMap m;  // confirm 3 frames, std <= 0.04
  EXPECT_TRUE(m.add_frame({obs("can", 0.50, 0.10)}, kCam, 0.0).empty());
  EXPECT_TRUE(m.add_frame({obs("can", 0.51, 0.10)}, kCam, 0.1).empty());
  const auto newly = m.add_frame({obs("can", 0.50, 0.11)}, kCam, 0.2);
  ASSERT_EQ(newly.size(), 1u);
  ASSERT_EQ(m.items().size(), 1u);
  EXPECT_TRUE(m.items()[0].confirmed);
  EXPECT_NEAR(m.items()[0].position().x, 0.503, 0.005);
  // 확정은 한 번만 알린다
  EXPECT_TRUE(m.add_frame({obs("can", 0.50, 0.10)}, kCam, 0.3).empty());
}

TEST(ObjectMap, ScatteredDetectionsDoNotConfirm)
{
  ObjectMapParams p;
  p.gate_m = 0.2;
  ObjectMap m(p);
  m.add_frame({obs("pet", 0.50, 0.00)}, kCam, 0.0);
  m.add_frame({obs("pet", 0.60, 0.10)}, kCam, 0.1);
  EXPECT_TRUE(m.add_frame({obs("pet", 0.45, -0.10)}, kCam, 0.2).empty());  // 퍼짐 > 0.04
  EXPECT_FALSE(m.items()[0].confirmed);
}

TEST(ObjectMap, TwoCloseObjectsInOneFrameStaySeparate)
{
  ObjectMap m;
  for (int k = 0; k < 3; ++k) {
    m.add_frame({obs("carton", 0.50, 0.00), obs("carton", 0.50, 0.09)}, kCam, 0.1 * k);
  }
  ASSERT_EQ(m.items().size(), 2u);  // 예전 merger 는 반경 0.10 안이라 하나로 합쳤다
  EXPECT_EQ(m.confirmed().size(), 2u);
}

TEST(ObjectMap, ClassesNeverMerge)
{
  ObjectMap m;
  m.add_frame({obs("can", 0.5, 0.0), obs("pet", 0.5, 0.0)}, kCam, 0.0);
  EXPECT_EQ(m.items().size(), 2u);
}

TEST(ObjectMap, FarObservationsAreIgnoredAndNearOnesWeighMore)
{
  ObjectMap m;  // max_range 2.5, full weight <= 0.6
  m.add_frame({obs("can", 3.0, 0.0)}, kCam, 0.0);
  EXPECT_TRUE(m.items().empty());
  m.add_frame({obs("can", 1.20, 0.0)}, kCam, 0.0);   // 무게 0.25
  m.add_frame({obs("can", 1.24, 0.0)}, Vec2{0.8, 0.0}, 0.1);  // 카메라 가까이 (0.44 m) → 무게 1
  EXPECT_NEAR(m.items()[0].position().x, (0.25 * 1.20 + 1.0 * 1.24) / 1.25, 1e-9);
}

TEST(ObjectMap, SeedConfirmsWhenSeenEnoughAndMergesWithLive)
{
  ObjectMap m;
  EXPECT_FALSE(m.seed("pet", {1.0, 1.0}, 1, 0.0).has_value());   // 한 장만 → 임시
  const auto id = m.seed("can", {2.0, 0.0}, 3, 0.0);
  ASSERT_TRUE(id.has_value());
  m.add_frame({obs("can", 2.02, 0.0)}, Vec2{1.6, 0.0}, 1.0);     // 같은 물체 → 같은 항목
  EXPECT_EQ(m.items().size(), 2u);
}

TEST(ObjectMap, RemoveNearAndPrune)
{
  ObjectMap m;
  for (int k = 0; k < 3; ++k) {
    m.add_frame({obs("can", 0.5, 0.0), obs("can", 0.5, 0.5)}, kCam, 0.1 * k);
  }
  m.add_frame({obs("pet", 0.3, 0.3)}, kCam, 0.0);  // 임시
  EXPECT_EQ(m.remove_near("can", {0.52, 0.0}), 1u);
  EXPECT_EQ(m.remove_near("pet", {0.5, 0.5}), 0u);  // 종류가 다르면 안 지움
  m.prune(100.0);
  ASSERT_EQ(m.items().size(), 1u);                   // 임시 pet 은 오래돼 버림, 확정 can 은 남음
  EXPECT_EQ(m.items()[0].cls, "can");
}

TEST(ObjectMap, ConfirmedClustersFeedOldSelector)
{
  ObjectMap m;
  for (int k = 0; k < 3; ++k) {
    m.add_frame({obs("can", 0.5, 0.2, 0.9)}, kCam, 0.1 * k);
  }
  const auto cs = m.confirmed_clusters([](const Vec2 & p) {return Vec2{p.x + 1.0, p.y};});  // map→odom 예
  ASSERT_EQ(cs.size(), 1u);
  EXPECT_NEAR(cs[0].mean().x, 1.5, 1e-9);
  EXPECT_EQ(cs[0].n, 3u);
  EXPECT_NEAR(cs[0].max_score, 0.9, 1e-9);
}

TEST(ObjectMap, KeepsFirstValidAxisAndTransformsIt)
{
  ObjectMap m;
  Observation first = obs("pet", 0.5, 0.2, 0.9);
  first.axis_yaw = 0.25;
  first.length = 0.18;
  Observation later = first;
  later.axis_yaw = -0.7;
  later.length = 0.22;
  m.add_frame({first}, kCam, 0.0);
  m.add_frame({later}, kCam, 0.1);
  m.add_frame({later}, kCam, 0.2);

  ASSERT_EQ(m.items().size(), 1u);
  EXPECT_NEAR(m.items()[0].axis_yaw, 0.25, 1e-9);
  EXPECT_NEAR(m.items()[0].axis_length, 0.18, 1e-9);
  const auto cs = m.confirmed_clusters([](const Vec2 & p) {return p;}, M_PI / 2.0);
  ASSERT_EQ(cs.size(), 1u);
  EXPECT_NEAR(cs[0].axis_yaw, -M_PI / 2.0 + 0.25, 1e-9);
  EXPECT_NEAR(cs[0].axis_length, 0.18, 1e-9);
}

TEST(BeepPacer, GroupsAreSpacedSoCountsCanBeHeard)
{
  recycle_mission::BeepPacer b;
  EXPECT_TRUE(b.push(0, 3));  // 페트
  EXPECT_TRUE(b.push(1, 2));  // 수거함
  auto g = b.poll(10.0);
  ASSERT_TRUE(g);
  EXPECT_EQ(g->first, 0);
  EXPECT_EQ(g->second, 3);
  EXPECT_FALSE(b.poll(10.0 + 3 * recycle_mission::BeepPacer::kEachS));  // 아직 쉼
  g = b.poll(10.0 + 3 * recycle_mission::BeepPacer::kEachS + recycle_mission::BeepPacer::kGroupGapS);
  ASSERT_TRUE(g);
  EXPECT_EQ(g->first, 1);
  EXPECT_FALSE(b.poll(100.0));  // 비었음
  for (std::size_t i = 0; i < recycle_mission::BeepPacer::kMaxGroups; ++i) {
    EXPECT_TRUE(b.push(0, 1));
  }
  EXPECT_FALSE(b.push(0, 1));  // 가득
}

// ---------- 12-09: 붙어 있는 물체 · 밀려난 물체 ----------
namespace
{
const auto kAll = [](const recycle_mission::MapItem &) {return true;};
}

// 밀려난 물체: 옛 자리가 보이는데 계속 비면 지워지고, 새 자리는 하나만 남는다
TEST(ObjectMap, ForgetsPushedObjectOldSpot)
{
  ObjectMapParams p;
  p.confirm_observations = 1;
  ObjectMap m(p);
  m.add_frame({obs("pet", 0.80, 0.00)}, kCam, 0.0, kAll);
  double t = 0.0;
  for (int k = 0; k < 10; ++k) {  // 밀려서 0.30 m 옆으로
    t += 0.3;
    m.add_frame({obs("pet", 0.80, 0.30)}, kCam, t, kAll);
  }
  ASSERT_EQ(m.items().size(), 1u);
  EXPECT_NEAR(m.items()[0].position().y, 0.30, 1e-6);
  EXPECT_EQ(m.forgotten().size(), 0u);  // 지운 건 앞 프레임에서
}

// 붙어 있는 두 물체 (중심 7 cm): 둘 다 보이는 동안 둘 다 남고, 하나를 집으면 하나만 지워진다
TEST(ObjectMap, AdjacentObjectsStaySeparate)
{
  ObjectMapParams p;
  p.confirm_observations = 1;
  p.remove_radius_m = 0.15;
  ObjectMap m(p);
  for (int k = 0; k < 10; ++k) {
    m.add_frame({obs("can", 0.80, 0.00), obs("can", 0.80, 0.07)}, kCam, 0.3 * k, kAll);
  }
  ASSERT_EQ(m.items().size(), 2u);
  EXPECT_EQ(m.remove_near("", {0.80, 0.00}), 1u);
  ASSERT_EQ(m.items().size(), 1u);
  EXPECT_NEAR(m.items()[0].position().y, 0.07, 1e-6);
}

// 앞 물체에 가려진 뒤 물체는 안 보여도 지우지 않는다. 시야 밖도 지우지 않는다
TEST(ObjectMap, OccludedOrOutOfViewIsNotForgotten)
{
  ObjectMapParams p;
  p.confirm_observations = 1;
  ObjectMap m(p);
  m.add_frame({obs("can", 1.00, 0.00), obs("pet", 0.60, 0.01)}, kCam, 0.0, kAll);
  for (int k = 1; k <= 10; ++k) {
    m.add_frame({obs("pet", 0.60, 0.01)}, kCam, 0.3 * k, kAll);   // can 은 pet 뒤
  }
  EXPECT_EQ(m.items().size(), 2u);
  for (int k = 11; k <= 20; ++k) {
    m.add_frame({}, kCam, 0.3 * k, {});                         // 시야 판단 없음 = 안 지움
  }
  EXPECT_EQ(m.items().size(), 2u);
}

// 전체 스캔 결과로 채울 때 붙은 두 물체를 합치지 않는다
TEST(ObjectMap, SeedWithoutMergeKeepsAdjacent)
{
  ObjectMap m;
  m.seed("can", {0.80, 0.00}, 3, 0.0, false);
  m.seed("can", {0.80, 0.07}, 3, 0.0, false);
  EXPECT_EQ(m.items().size(), 2u);
}

// 12-10 경기장 밖 탐지 버리기 (시뮬: 경기장 y ≤ 2.0 인데 y 2.45·2.55 에 가짜 페트)
TEST(ObjectMapArena, DropsOnlyFarOutside)
{
  const std::vector<recycle_mission::Vec2> poly{{0.0, 0.0}, {2.0, 0.0}, {2.0, 2.0}, {0.0, 2.0}};
  std::vector<recycle_mission::Observation> obs(4);
  obs[0].x = 0.36; obs[0].y = 1.29;   // 안
  obs[1].x = 0.54; obs[1].y = 2.55;   // 밖 0.55 m → 버림
  obs[2].x = 1.00; obs[2].y = 2.05;   // 밖 0.05 m (margin 0.10 안) → 남김
  obs[3].x = 1.01; obs[3].y = 2.45;   // 밖 0.45 m → 버림
  EXPECT_EQ(recycle_mission::drop_outside_arena(obs, poly, 0.10), 2u);
  ASSERT_EQ(obs.size(), 2u);
  EXPECT_DOUBLE_EQ(obs[0].y, 1.29);
  EXPECT_DOUBLE_EQ(obs[1].y, 2.05);
}

TEST(ObjectMapArena, NoPolygonOrNegativeMarginKeepsAll)
{
  std::vector<recycle_mission::Observation> obs(1);
  obs[0].x = 9.0; obs[0].y = 9.0;
  EXPECT_EQ(recycle_mission::drop_outside_arena(obs, {}, 0.10), 0u);
  const std::vector<recycle_mission::Vec2> poly{{0.0, 0.0}, {2.0, 0.0}, {2.0, 2.0}};
  EXPECT_EQ(recycle_mission::drop_outside_arena(obs, poly, -1.0), 0u);
  EXPECT_EQ(obs.size(), 1u);
}

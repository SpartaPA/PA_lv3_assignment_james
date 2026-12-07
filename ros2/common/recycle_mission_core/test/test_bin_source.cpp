// 수거함 위치 출처: 관측 → 자세, 회차 시작 때 관측·yaml 고르기
#include <gtest/gtest.h>

#include "recycle_mission_core/logic/bin_source.hpp"

using recycle_mission::BinPoses;
using recycle_mission::LiveBin;
using recycle_mission::choose_bin;

namespace
{
LiveBin west_wall_bin(double stamp)
{
  LiveBin b;
  b.x = -2.0;
  b.y = 0.7;
  b.facing = 0.0;  // 서쪽 벽, 입구가 +x
  b.stamp_s = stamp;
  b.n = 4;
  b.near_m = 1.2;
  b.label = "tag32";
  return b;
}
}  // namespace

TEST(BinSource, LivePosesFaceTheBin)
{
  const BinPoses p = choose_bin(west_wall_bin(100.0), {}, {}, 110.0, 600.0, true, 0.22, 0.45);
  ASSERT_EQ(p.pose.size(), 3u);
  EXPECT_NEAR(p.pose[0], -1.78, 1e-9);
  EXPECT_NEAR(p.pose[1], 0.7, 1e-9);
  EXPECT_NEAR(std::fabs(p.pose[2]), M_PI, 1e-9);  // 수거함(−x) 을 바라봄
  EXPECT_NEAR(p.approach[0], -1.55, 1e-9);
  EXPECT_NE(p.origin.find("관측 tag32 4 회"), std::string::npos);
}

TEST(BinSource, StaleLiveFallsBackToYamlOnlyWhenAllowed)
{
  const std::vector<double> yp{-1.9, 0.69, 3.1}, ya{-1.66, 0.7, 3.1};
  const BinPoses fb = choose_bin(west_wall_bin(0.0), yp, ya, 1000.0, 600.0, true, 0.22, 0.45);
  EXPECT_EQ(fb.pose, yp);
  EXPECT_EQ(fb.approach, ya);
  EXPECT_NE(fb.origin.find("오래됨"), std::string::npos);
  const BinPoses strict = choose_bin(west_wall_bin(0.0), yp, ya, 1000.0, 600.0, false, 0.22, 0.45);
  EXPECT_TRUE(strict.pose.empty());
  EXPECT_TRUE(strict.approach.empty());
}

TEST(BinSource, NeverSeen)
{
  const BinPoses none = choose_bin(std::nullopt, {}, {}, 10.0, 600.0, true, 0.22, 0.45);
  EXPECT_TRUE(none.pose.empty());
  EXPECT_NE(none.origin.find("못 봄"), std::string::npos);
  const std::vector<double> yp{-1.9, 0.69, 3.1};
  EXPECT_EQ(choose_bin(std::nullopt, yp, {}, 10.0, 600.0, true, 0.22, 0.45).pose, yp);
}

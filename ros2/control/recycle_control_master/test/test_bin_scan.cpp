#include <gtest/gtest.h>

#include <utility>
#include <vector>

#include "shared/bin_scan.hpp"


// 12-09: 라이다로 수거함 앞면·양 끝면 → 넣기 점 좌우 보정 (태그 가운데가 어긋난 경우)
TEST(BinScanFit, CentersOnBinFrontFaceEnds)
{
  using recycle_mission::fit_bin_from_scan;
  std::vector<std::pair<double, double>> pts;
  for (double y = -0.10; y <= 0.20 + 1e-9; y += 0.01) {pts.push_back({0.25, y}); }   // 앞면 x=0.25, 폭 0.30, 가운데 y=+0.05
  pts.push_back({0.80, 0.0});                                                          // 뒤 벽 (창 밖)
  const auto f = fit_bin_from_scan(pts, 0.36, 0.0);
  ASSERT_TRUE(f.found) << f.note;
  EXPECT_NEAR(f.y, 0.05, 0.01);
  EXPECT_NEAR(f.x, 0.36, 0.011);   // 앞면 0.25 + 0.11
  EXPECT_NEAR(f.width, 0.30, 0.02);
}

TEST(BinScanFit, KeepsTargetWhenNoBinLikeFace)
{
  using recycle_mission::fit_bin_from_scan;
  std::vector<std::pair<double, double>> pts{{0.30, 0.0}, {0.30, 0.01}};
  const auto f = fit_bin_from_scan(pts, 0.36, 0.02);
  EXPECT_FALSE(f.found);
  EXPECT_DOUBLE_EQ(f.y, 0.02);
}

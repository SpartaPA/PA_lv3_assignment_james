// 기준값: 이식 전 scripts/gripper_linkage_state.py 의 solve_linkage (numpy) 출력.
#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "turtlebot3_manipulation_description/gripper_linkage.hpp"

using turtlebot3_manipulation_description::solve_linkage;

struct Ref
{
  double q;
  double a[3];
};

static const Ref kRef[] = {
  {-0.01, {0.548756850963151, -0.373677232072003, -0.373677251853344}},  // q_min 으로 잘림
  {-0.003, {0.548756850963151, -0.373677232072003, -0.373677251853344}},
  {0.0, {0.0, 0.0, 0.0}},
  {0.005, {-0.468512680922528, 0.380971277790858, 0.380971296582521}},
  {0.01, {-0.816954058636573, 0.71716446778965, 0.717164500162741}},
  {0.015, {-1.13170951311379, 1.06233739509271, 1.06233743834969}},
  {0.02, {-1.45975466057265, 1.45945547191993, 1.45945552364788}},
  {0.03, {-1.45975466057265, 1.45945547191993, 1.45945552364788}},  // q_max 로 잘림
};

TEST(GripperLinkage, MatchesPythonReference)
{
  for (const auto & r : kRef) {
    auto a = solve_linkage(r.q);
    ASSERT_TRUE(a.has_value()) << "q=" << r.q;
    for (int k = 0; k < 3; ++k) EXPECT_NEAR((*a)[k], r.a[k], 1e-9) << "q=" << r.q << " k=" << k;
  }
}

TEST(GripperLinkage, RejectsNonFinite)
{
  EXPECT_FALSE(solve_linkage(std::numeric_limits<double>::quiet_NaN()).has_value());
  EXPECT_FALSE(solve_linkage(std::numeric_limits<double>::infinity()).has_value());
}

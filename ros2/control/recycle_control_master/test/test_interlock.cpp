// Interlock (control_master, R3·R7): 활성 goal 하나만 · 팔 ↔ 바퀴 교차는 INTERLOCK, 같은 쪽은 BUSY,
// 정지 판단 (바퀴 명령 0 · odom 정지가 still_s 이어짐). ROS 없음.
#include <gtest/gtest.h>

#include "safety/interlock.hpp"
#include "recycle_interfaces/msg/failure_code.hpp"

using recycle_mission::Interlock;
using Code = recycle_interfaces::msg::FailureCode;
using K = Interlock::Kind;

TEST(Interlock, OneActiveGoal)
{
  Interlock il(0.5, 0.01, 0.02);
  EXPECT_EQ(il.admit(K::DRIVE).first, Code::NONE);
  il.begin(K::DRIVE);
  // 주행 중 팔 goal → INTERLOCK (T6), 주행 중 주행 → BUSY
  EXPECT_EQ(il.admit(K::PICK).first, Code::INTERLOCK);
  EXPECT_EQ(il.admit(K::PLACE).first, Code::INTERLOCK);
  EXPECT_EQ(il.admit(K::RECOVER).first, Code::INTERLOCK);
  EXPECT_EQ(il.admit(K::DRIVE).first, Code::BUSY);
  il.end();
  il.begin(K::PICK);
  EXPECT_EQ(il.admit(K::DRIVE).first, Code::INTERLOCK);
  EXPECT_EQ(il.admit(K::PLACE).first, Code::BUSY);
  EXPECT_NE(il.admit(K::DRIVE).second.find("Pick"), std::string::npos);
  il.end();
  EXPECT_EQ(il.admit(K::DRIVE).first, Code::NONE);
}

TEST(Interlock, StillnessNeedsZeroCommandAndStoppedOdom)
{
  Interlock il(0.5, 0.01, 0.02);
  EXPECT_EQ(il.still_for(10.0), 0.0);  // odom 받기 전: 정지로 보지 않는다
  il.on_odom(0.0, 0.0, 1.0);
  EXPECT_NEAR(il.still_for(1.3), 0.3, 1e-9);
  EXPECT_FALSE(il.still(1.3));
  EXPECT_TRUE(il.still(1.6));
  il.on_cmd(0.05, 0.0, 2.0);  // 바퀴 명령 → 정지 아님
  EXPECT_EQ(il.still_for(3.0), 0.0);
  il.on_cmd(0.0, 0.0, 3.0);   // 명령 0 → 다시 잼
  EXPECT_NEAR(il.still_for(3.2), 0.2, 1e-9);
  il.on_odom(0.02, 0.0, 3.3);  // 아직 미끄러짐 → 정지 아님
  EXPECT_EQ(il.still_for(3.4), 0.0);
  il.on_odom(0.005, 0.01, 3.5);  // 문턱 아래
  EXPECT_NEAR(il.still_for(4.1), 0.6, 1e-9);
  EXPECT_TRUE(il.still(4.1));
  il.on_odom(0.0, 0.05, 4.2);  // 회전
  EXPECT_FALSE(il.still(5.0));
}

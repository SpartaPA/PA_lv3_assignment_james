#include <gtest/gtest.h>

#include "recycle_hardware/buzzer_queue.hpp"

using robotis::recycle_hardware::BuzzerQueue;

TEST(BuzzerQueue, PlaysInOrderAfterEachSoundEnds)
{
  BuzzerQueue q;
  ASSERT_TRUE(q.push(0));
  ASSERT_TRUE(q.push(0));
  ASSERT_TRUE(q.push(1));
  EXPECT_EQ(q.poll(10.0), 0);
  EXPECT_FALSE(q.poll(10.3));                    // 앞 소리(0.49 s) + 쉼(0.2 s) 전
  EXPECT_EQ(q.poll(10.0 + 0.49 + 0.2), 0);      // 두 번째 같은 소리 = 횟수
  EXPECT_EQ(q.poll(20.0), 1);
  EXPECT_FALSE(q.poll(30.0));
}

TEST(BuzzerQueue, LongSoundsBlockLonger)
{
  BuzzerQueue q;
  q.push(3);
  q.push(1);
  EXPECT_EQ(q.poll(0.0), 3);
  EXPECT_FALSE(q.poll(3.0));                     // ERROR 3.47 s 동안 다음 소리 없음
  EXPECT_EQ(q.poll(3.47 + 0.2), 1);
}

TEST(BuzzerQueue, RejectsUnknownAndOverflow)
{
  BuzzerQueue q;
  EXPECT_FALSE(q.push(4));                       // BUTTON1: 펌웨어가 소리를 내지 않음
  for (std::size_t i = 0; i < BuzzerQueue::kMaxQueued; ++i) {
    EXPECT_TRUE(q.push(0));
  }
  EXPECT_FALSE(q.push(0));
}

TEST(BuzzerQueue, DirectPlayDelaysQueue)
{
  BuzzerQueue q;
  q.played_directly(1, 5.0);                      // 시작음
  q.push(0);
  EXPECT_FALSE(q.poll(5.5));
  EXPECT_EQ(q.poll(5.0 + 0.49 + 0.2), 0);
}

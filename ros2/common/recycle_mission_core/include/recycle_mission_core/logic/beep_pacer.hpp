// 부저 묶음 간격 (2026-12-07). "소리 v 를 k 번" 묶음을 차례로 내보내되, 묶음 사이를 띄워 횟수를 셀 수 있게 한다.
// OpenCR 펌웨어 멜로디: 0 = 내려감 · 1 = 올라감 (각 0.49 s). recycle_hardware BuzzerQueue 가 한 번에 받은 k 개를
// 0.2 s 간격으로 차례로 울린다. ROS 를 모른다 (시각은 초, 노드가 steady 시계로 넣는다).
#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>
#include <utility>

namespace recycle_mission
{

class BeepPacer
{
public:
  static constexpr double kEachS = 0.49 + 0.2;  // 멜로디 + BuzzerQueue 간격
  static constexpr double kGroupGapS = 1.0;     // 묶음 사이 쉼
  static constexpr std::size_t kMaxGroups = 12;

  // 묶음 넣기. 가득 차면 false
  bool push(uint8_t sound, int count)
  {
    if (groups_.size() >= kMaxGroups || count < 1) {
      return false;
    }
    groups_.emplace_back(sound, count);
    return true;
  }
  // 지금 낼 묶음 (없거나 아직 앞 묶음이 울리는 중이면 nullopt). 꺼내면 다음 묶음 시각을 잡는다
  std::optional<std::pair<uint8_t, int>> poll(double now_s)
  {
    if (groups_.empty() || now_s < next_s_) {
      return std::nullopt;
    }
    const auto g = groups_.front();
    groups_.pop_front();
    next_s_ = now_s + g.second * kEachS + kGroupGapS;
    return g;
  }
  std::size_t pending() const { return groups_.size(); }

private:
  std::deque<std::pair<uint8_t, int>> groups_;
  double next_s_ = -1e18;
};

}  // namespace recycle_mission

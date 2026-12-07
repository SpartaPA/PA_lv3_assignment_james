// OpenCR 부저 차례 재생 (2026-12-07).
// 펌웨어(turtlebot3_manipulation_fast)는 소리가 나는 도중에 sound 레지스터를 다시 쓰면 음표 번호가 이어져 소리가 꼬인다.
// 그래서 받은 소리를 차례로 쌓아 두고, 앞 소리 길이 + 간격이 지난 뒤에 다음 소리를 낸다.
// 같은 소리를 여러 번 보내면 그 횟수만큼 울린다 (물체 종류별 횟수 구분에 씀).
#ifndef RECYCLE_HARDWARE__BUZZER_QUEUE_HPP_
#define RECYCLE_HARDWARE__BUZZER_QUEUE_HPP_

#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>

namespace robotis
{
namespace recycle_hardware
{

class BuzzerQueue
{
public:
  static constexpr uint8_t kMaxSound = 3;   // 펌웨어가 소리를 내는 값: 0 OFF·1 ON·2 LOW_BATTERY·3 ERROR (4·5 는 소리 없음)
  static constexpr std::size_t kMaxQueued = 16;
  static constexpr double kGapS = 0.2;      // 소리 사이 쉼

  // 펌웨어 makeMelody/onMelody 기준 길이 [s]: 음표 길이 1000/d ms × 1.3 의 합
  //   ON·OFF: 8분음표 3개 = 3 × 162.5 ms, ERROR: 3분음표 8개 = 8 × 433 ms,
  //   LOW_BATTERY: 온음표 4개 + 8분 쉼 4개 = 4 × 1300 + 4 × 162.5 ms
  static double duration_s(uint8_t sound)
  {
    switch (sound) {
      case 0:
      case 1:
        return 0.49;
      case 2:
        return 5.85;
      case 3:
        return 3.47;
      default:
        return 0.0;
    }
  }

  // 받은 소리를 쌓는다. 모르는 값이거나 가득 차면 false
  bool push(uint8_t sound)
  {
    if (sound > kMaxSound || queue_.size() >= kMaxQueued) {
      return false;
    }
    queue_.push_back(sound);
    return true;
  }

  // now_s 에 낼 소리 (없으면 nullopt). 내면 다음 소리는 이 소리 길이 + 간격 뒤
  std::optional<uint8_t> poll(double now_s)
  {
    if (queue_.empty() || now_s < next_s_) {
      return std::nullopt;
    }
    const uint8_t s = queue_.front();
    queue_.pop_front();
    next_s_ = now_s + duration_s(s) + kGapS;
    return s;
  }

  // 시작음처럼 큐 밖에서 직접 낸 소리도 다음 소리를 기다리게 한다
  void played_directly(uint8_t sound, double now_s) { next_s_ = now_s + duration_s(sound) + kGapS; }

  std::size_t size() const { return queue_.size(); }

private:
  std::deque<uint8_t> queue_;
  double next_s_ = 0.0;
};

}  // namespace recycle_hardware
}  // namespace robotis

#endif  // RECYCLE_HARDWARE__BUZZER_QUEUE_HPP_

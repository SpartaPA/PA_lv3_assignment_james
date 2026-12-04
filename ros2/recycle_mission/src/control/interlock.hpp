// Interlock (control_master): 활성 goal 하나만 받는 실행자 + 팔–바퀴 인터록 (안전 검토 R3·R7·R8).
//   - 활성 goal 이 있으면 새 goal 은 REJECT: 팔 goal(Pick·Place·Recover) ↔ Drive 는 INTERLOCK, 같은 쪽은 BUSY.
//     이전 goal 의 종료(succeed·abort·canceled) 를 보내기 전에는 슬롯이 비지 않는다 (cancel 받은 goal 포함, R7).
//   - 팔 명령 (팔 goal 의 팔 단계·VLA 창) 은 바퀴 명령이 0 이고 odom 속도 ≈ 0 이 interlock_still_s 이어진 뒤에만.
//   - 바퀴 0 아닌 명령은 팔 작업·VLA 창 (+ 창 뒤 팔 멈춤 확인 전) 중에는 내지 않는다 (BaseMotion::send_cmd 가 묻는다).
// 순수 상태 (ROS 시계 값만 받는다) — 단위 시험 대상.
#pragma once

#include <cstdint>
#include <string>
#include <utility>

namespace recycle_mission
{

class Interlock
{
public:
  enum class Kind { NONE, DRIVE, PICK, PLACE, RECOVER };
  static const char * name(Kind k);
  // 팔을 쓰는 goal (Recover 는 팔 다음 바퀴지만 팔 쪽으로 본다)
  static bool uses_arm(Kind k) { return k == Kind::PICK || k == Kind::PLACE || k == Kind::RECOVER; }

  Interlock(double still_s, double still_linear, double still_angular)
  : still_s_(still_s), still_linear_(still_linear), still_angular_(still_angular) {}

  // 새 goal 을 받아도 되나. {0, ""} = 받음, 아니면 {FailureCode, 사유}
  std::pair<uint16_t, std::string> admit(Kind k) const;
  void begin(Kind k) { active_ = k; }
  void end() { active_ = Kind::NONE; }
  Kind active() const { return active_; }

  // 정지 판단 입력. t = 초 (같은 시계)
  void on_odom(double v, double w, double t);
  void on_cmd(double v, double w, double t);
  // 바퀴 명령 0 · odom 정지가 이어진 시간 [s] (지금 움직이면 0)
  double still_for(double t) const;
  bool still(double t) const { return still_for(t) >= still_s_; }
  // 마지막 odom 속도가 정지 임계를 넘나 (팔 단계 중 외부 움직임 감시)
  bool odom_moving() const { return odom_seen_ && moving_odom_; }
  double odom_v() const { return odom_v_; }
  double odom_w() const { return odom_w_; }
  double still_s() const { return still_s_; }

private:
  double still_s_, still_linear_, still_angular_;
  Kind active_ = Kind::NONE;
  bool odom_seen_ = false;
  bool moving_odom_ = true;
  bool moving_cmd_ = false;
  double still_since_ = 0.0;  // 둘 다 멈춘 시각
  double odom_v_ = 0.0, odom_w_ = 0.0;
};

}  // namespace recycle_mission

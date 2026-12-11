// BaseMotion (control_master): 미션 쪽 /cmd_vel 의 유일한 발행자 (R1 — 그 밖의 미션 바퀴 명령은 control 이 보낸 Nav2 goal 의 collision_monitor 출력뿐) + odom 직선·회전 이동 (회전 → 직진 → 회전).
// 옮겨 온 곳: mission_manager task_drive.cpp (start_motion·begin_segment·tick_motion·limit_*_accel·motion_params),
//            mission_manager.cpp (send_cmd·request_stop·stop_repeat 0 반복).
// 바퀴 명령 루프 안에서 전방 장애물 정지·대기, odom/scan 끊김, 멈춤(stall) 을 판단한다 (R2).
// 0 아닌 명령은 ControlMaster::wheels_blocked() (팔 작업·VLA 창 중) 이면 내지 않고 0 을 낸다 (R3·R8).
#pragma once

#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/twist_stamped.hpp>
#include <rclcpp/rclcpp.hpp>

#include "recycle_mission_core/logic/mission_logic.hpp"

namespace recycle_mission
{

class ControlMaster;

class BaseMotion
{
public:
  struct Segment
  {
    Pose2d goal;
    bool rotate_only = false;
    double front_half_angle = 0.5;
    // 전방 장애물 판단에서 뺄 점 (odom). Pick 이 집을 물체 — 물체 앞 grasp_cell 까지 다가가므로
    std::optional<Vec2> ignore_odom;
    double ignore_r = 0.0;
    bool reverse = false;  // 회전 없이 후진 (들어온 길로 물러나기)
    // 지나가는 점 (12-11 실물: 0.3 m 웨이포인트마다 0 까지 줄였다가 제자리 회전 → 주행이 끊김).
    // 가까이 (kPassM) 오면 서지 않고 다음 구간으로, 속도는 남은 경로 전체 길이로 정한다
    bool pass = false;
  };
  enum class Result { RUNNING, DONE, FAILED };

  explicit BaseMotion(ControlMaster & m);

  // carrying: 물품을 든 채 (carry_speed_scale · 가속 제한)
  void start(std::vector<Segment> segs, bool carrying);
  void clear();
  bool active() const { return i_ < segs_.size(); }
  // 한 주기. FAILED 면 why·code (FailureCode)
  Result tick(std::string & why, uint16_t & code);

  // /cmd_vel 한 번 (R1). 0 아닌 명령이 막혀 있으면 0 을 낸다
  void send_cmd(double v, double w);
  // 다음 주기부터 stop_repeat 번 0
  void request_stop();
  // 지금 0 하나 + stop_repeat 번 (cancel·E-stop·lease 만료: 하위 취소를 기다리지 않는다, R7)
  void stop_now();
  // 매 주기 (ControlMaster::tick): 남은 0 반복
  void tick_stop();
  bool commanding() const { return last_v_ != 0.0 || last_w_ != 0.0; }
  bool blocked() const { return blocked_since_.has_value(); }  // 전방 장애물로 멈춰 기다리는 중

private:
  void begin_segment();
  GoToParams params() const;
  double limit_turn_accel(double w) const;
  double limit_drive_accel(double v) const;

  ControlMaster & m_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr pub_;
  std::vector<Segment> segs_;
  std::size_t i_ = 0;
  bool carrying_ = false;
  GoToPhase phase_ = GoToPhase::ROTATE_TO_PATH;
  double turn_dir_ = 0.0;  // 벽 때문에 바꾼 회전 방향 (0 = 짧은 쪽)
  bool turn_near_ = false;  // 이번 회전에서 목표 근처에 닿음 → 지나치면 제어기 부호(짧은 쪽)로 되돌아감
  rclcpp::Time seg_since_{0, 0, RCL_ROS_TIME};
  std::optional<rclcpp::Time> blocked_since_;
  std::optional<rclcpp::Time> odom_stale_since_;  // odom 이 늦어 멈추고 기다리는 중 (Wi-Fi 지연 대응)
  std::optional<std::pair<Vec2, rclcpp::Time>> stall_ref_;  // 멈춤 감지 기준 (위치, 시각)
  int stop_left_ = 0;
  double last_w_ = 0.0;  // 마지막으로 보낸 회전 명령 (운반 중 각가속 제한)
  double last_v_ = 0.0;  // 마지막으로 보낸 직진 명령 (운반 중 직진 가속 제한)
};

}  // namespace recycle_mission

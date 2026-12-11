// DriveServer (control_master): Drive action — 베이스 이동. 바퀴 명령은 BaseMotion (/cmd_vel 유일 발행자) 만.
//   OBJECT   물체 앞 standoff_m (현재 위치→물체 방향), odom 직선
//   BIN      final_pose 없음: use_nav2 이고 서버가 있으면 Nav2 로 target, 아니면 odom 직선 (target → odom TF)
//            final_pose 있음 (nav2_approach): Nav2 로 target (수거함 앞) → RELOCALIZE (AMCL) → odom 직선 final_pose
//   HEADING  제자리 회전 (target yaw, frame 이 base_frame 이면 지금 방향 기준 상대)
//   ARM_LOOK 바퀴는 그대로, 팔 joint1 을 target yaw 로 (joint2~4 = arm_look_q234, look_keep_pose 면 지금 값).
//            look_restore = 둘러보기 전 자세로
//   VIEW     view_max_m > 0: target 을 바라보며 [view_min_m, view_max_m] (verify_pose), 아니면 target 자세 → RELOCALIZE
// Action: SET_DRIVE_GOAL → PLAN_PATH → PATH_CHECK → FOLLOW_PATH [→ RELOCALIZE → FOLLOW_PATH] → ARRIVE_CHECK.
// PATH_MONITOR (전방 장애물 정지·대기, odom/scan 끊김, 운반 중 낙하) 는 FOLLOW_PATH 중 바퀴 루프 안 (R2).
// 옮겨 온 곳: mission_manager task_drive.cpp (enter_drive·begin_follow_path·tick_drive·arrive·check_drop),
//            task_search.cpp (회전), task_place.cpp (begin_confirm_in_bin 의 보는 자세 이동).
// 사유 문자열은 나누기 전과 같다 (회차 기록 reason).
#pragma once

#include <limits>

#include <string>
#include <utility>
#include <vector>

#include <deque>

#include <geometry_msgs/msg/pose_array.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>

#include "recycle_interfaces/action/drive.hpp"
#include "recycle_interfaces/msg/detected_object_array.hpp"
#include "safety/goal_server.hpp"

namespace recycle_mission
{

class DriveServer : public GoalServer<recycle_interfaces::action::Drive>
{
public:
  DriveServer(ControlMaster & m, const std::string & action_name);

private:
  enum class Route { ODOM, NAV2, NAV2_APPROACH };
  bool use_global_path_ = true;     // 12-11: Nav2 는 전역 경로만 구하고 추종은 odom 웨이포인트 (MPPI 안 씀). false = 기존 Nav2 주행
  bool path_pending_ = false;
  rclcpp::Time path_since_{0, 0, RCL_ROS_TIME};
  void tick_path();
  bool approach_gp_ = false;    // 수거함 앞 Nav2 구간도 전역 경로로 (끝나면 재보정 → odom 직선)
  bool backed_off_ = false;      // 회전 공간 없음 → 후진 한 번 (goal 마다)
  bool backoff_resume_ = false;  // 후진 중 (끝나면 begin_follow_path)
  bool gp_active_ = false;       // 전역 경로 웨이포인트를 따라가는 중
  bool blk_on_ = false;
  rclcpp::Time blk_since_{0, 0, RCL_ROS_TIME};
  int replans_ = 0;
  double st_x_ = 0.0, st_y_ = 0.0;
  rclcpp::Time st_t_{0, 0, RCL_ROS_TIME};
  bool st_on_ = false;
  enum class Phase { MOVE, RELOCALIZE, FINAL, LOOK };

  std::pair<uint16_t, std::string> check_goal(const Goal & g) override;
  void start() override;
  void step() override;
  void on_finish(bool ok) override;
  void fill_feedback(Feedback & fb) override;

  void begin_follow_path(const std::string & note);
  void arrive(const std::string & note);
  bool check_drop();
  std::optional<Vec2> target_odom(std::string & why) const;
  void start_look();
  void step_look();
  void send_arm(const std::vector<double> & q, const std::string & note);
  void start_object_move();
  bool retarget();  // true 면 실패로 goal 을 끝냈으므로 이번 step 도 즉시 끝낸다
  // 물체 앞 odom 직선이 다른 바닥 물체(/perception/known_items, odom)를 지나가면 옆으로 비켜 가는 경유점 하나를 넣는다.
  // 라이다(전방 섹터)는 캔·종이팩 높이를 못 봐서 직선이 물체를 밀어냈다 (12-07 18:06 papimon)
  std::optional<std::vector<BaseMotion::Segment>> object_segments(const Pose2d & here, const Pose2d & g,
    const Vec2 & target,
    double front, std::string & note) const;
  std::optional<Pose2d> choose_axis_standoff(const Pose2d & here, const Vec2 & target, double axis_yaw,
    double standoff, std::string & note);

  // ARM_LOOK: /arm_controller/joint_trajectory (Safety Gate 를 거침) 로 4 관절 목표를 보내고 /joint_states 로 도착 확인
  rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr look_pub_;
  rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr look_grip_pub_;
  double look_gripper_ = std::numeric_limits<double>::quiet_NaN();  // 둘러보기·되돌리기 때 그리퍼 목표 (NaN = 안 건드림)
  double look_gripper_min_ = std::numeric_limits<double>::quiet_NaN();  // 로봇별 검증 범위 (NaN = 해당 경계 안 씀)
  double look_gripper_max_ = std::numeric_limits<double>::quiet_NaN();
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joints_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseArray>::SharedPtr known_sub_;
  struct Body { double x, y, yaw, half; };            // 물체 몸통 (map): 중심·장축 방향·반길이
  rclcpp::Subscription<recycle_interfaces::msg::DetectedObjectArray>::SharedPtr map_sub_;
  std::vector<Body> bodies_map_;                   // /perception/object_map 의 장축·길이 (몸통 회피용)
  std::vector<Vec2> known_items_;                  // 탐색에서 확정된 바닥 물체 (odom, 마지막 값)
  double avoid_clearance_m_ = 0.24;                // 경로 선분 ↔ 물체 중심 최소 거리 (차체 반폭 0.17 + 물체 반 0.05 + 여유)
  double avoid_target_radius_m_ = 0.20;            // 대상 물체 이만큼 안의 점은 대상 자신으로 보고 피하지 않음
  std::optional<std::vector<double>> q_;           // 지금 joint1~4
  std::optional<std::vector<double>> look_home_;   // 첫 ARM_LOOK 전 자세 (look_restore 로 돌아갈 곳)
  bool look_restore_pending_ = false;              // 복원 도착을 확인한 뒤에만 look_home_ 을 지운다
  std::vector<double> look_target_;
  std::vector<double> look_q234_;
  std::vector<double> look_q234_variants_;
  double look_min_s_ = 1.5;                         // [s] 관측 자세 한 번 이동 최소 시간
  double look_speed_ = 0.8;                         // [rad/s] ACT 스트림 외 관측·복구 팔 동작
  rclcpp::Time look_t0_;
  double look_dur_ = 0.0;

  // 물체로 갈 때 팔 자세 (12-07): 손목 카메라가 앞 바닥을 보게 해 가는 동안 /recycle/objects 로 목표를 고친다.
  // 비우면 안 씀. 라이다보다 낮은 캔·종이팩(서 있든 누웠든)을 이동 중에 계속 본다
  std::vector<double> drive_look_q_;
  bool object_pending_ = false;                    // 팔이 drive_look_q 에 도착하면 물체 앞으로 출발
  std::optional<Vec2> obj_target_;                 // 지금 가는 물체 (odom) — 이동 중 탐지로 고침
  std::string object_class_;                       // 이동 중 보정할 현재 목표 종류
  std::optional<double> object_approach_yaw_;      // 장축 접근에서 고른 방향. 중심 좌표가 갱신돼도 유지
  double retarget_radius_m_ = 0.30;                // 이만큼 안의 탐지를 같은 물체로 봄
  double retarget_min_shift_m_ = 0.04;             // 이보다 작게 옮겨지면 목표 그대로
  double retarget_agree_m_ = 0.08;                 // 탐지 두 번이 이만큼 안에서 맞아야 믿음
  int retargets_ = 0;
  rclcpp::Subscription<recycle_interfaces::msg::DetectedObjectArray>::SharedPtr det_sub_;
  std::deque<std::pair<rclcpp::Time, Vec2>> det_hits_;  // 대상 근처 최근 탐지 (odom)

  Route route_ = Route::ODOM;
  Phase phase_ = Phase::MOVE;
  std::vector<BaseMotion::Segment> segs_;
  geometry_msgs::msg::PoseStamped nav_goal_;
  std::string final_frame_;
  Pose2d final_;
  bool relocalize_after_ = false;  // VIEW 자세 모드: 도착 뒤 AMCL 재보정
  bool carrying_ = false;
  bool blocked_ = false;
  std::string plan_note_;
};

}  // namespace recycle_mission

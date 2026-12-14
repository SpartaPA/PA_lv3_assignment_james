// 미션 노드 (3단계-4): 스캔 → 가장 가까운 쓰레기 앞으로 → 맞추고 집기 → 그 종류 수거함 앞으로 → 넣기 → 다시 스캔.
// 쓰레기가 더 없으면 끝난다.
//
// 이미 실물에서 확인한 노드를 그대로 실행해서 쓴다:
//   - arena_scan_node  : 수거함 data/bins.yaml, 바닥 물체 data/objects_<스캔 자세>.yaml
//   - depth_object_node: 미션 동안 계속 띄워 둔다 (/solo/object, /solo/object_size)
//   - align_node pick:=true : 맞추고 종류를 정하고 집는다 → data/last_pick.yaml
// 주행은 Nav2 NavigateToPose 액션 (Nav2 는 노트북 안 도메인 local_domain 에 있다).
// 팔(넣기 순서 drop)과 지도 위치(/amcl_pose)는 로봇 도메인에서 쓴다.
//
//   ros2 run recycle_solo mission_node
#include <csignal>
#include <sys/types.h>
#include <sys/wait.h>
#include <signal.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <iomanip>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <thread>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav2_msgs/action/back_up.hpp>
#include <nav2_msgs/action/drive_on_heading.hpp>
#include <nav2_msgs/action/spin.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>
#include <ament_index_cpp/get_package_share_path.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <nav2_msgs/srv/clear_costmap_except_region.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>
#include <yaml-cpp/yaml.h>

#include "recycle_solo/solo_paths.hpp"
#include "recycle_solo/arm_client.hpp"
#include "recycle_solo/pose_store.hpp"
#include "recycle_solo/amcl_tracker.hpp"
#include "recycle_solo/scan_matcher.hpp"
#include "recycle_solo/instruction.hpp"
#include "recycle_solo/target_logic.hpp"
#include "recycle_solo/blind_spot.hpp"

using namespace std::chrono_literals;
using NavigateToPose = nav2_msgs::action::NavigateToPose;
using BackUp = nav2_msgs::action::BackUp;
using Spin = nav2_msgs::action::Spin;
using DriveOnHeading = nav2_msgs::action::DriveOnHeading;

namespace
{
struct Item
{
  double x, y;
};

struct RobotPose
{
  double x, y, yaw;
};

// Ctrl+C·SIGTERM 을 받았는지 (main 의 신호 처리기가 켠다)
volatile std::sig_atomic_t g_stop_requested = 0;

// 명령을 실행하고 끝날 때까지 기다린다. 성공(종료 코드 0)이면 true.
// std::system 은 기다리는 동안 미션의 SIGINT 를 무시해서 Ctrl+C 가 사라졌다 (12-09: 정지 처리를 넣었는데도 안 꺼짐).
// 직접 fork 해서 기다리고, Ctrl+C 가 오면 자식 묶음(스캔·맞춤·ACT 와 그 하위)에 SIGINT 를 보내고 false
bool runCommand(const std::string & command, int * exit_code = nullptr)
{
  const pid_t pid = fork();
  if (pid == 0) {
    setpgid(0, 0);  // 자식과 그 하위를 한 묶음으로 (한 번에 신호를 보내려고)
    execl("/bin/sh", "sh", "-c", command.c_str(), static_cast<char *>(nullptr));
    std::_Exit(127);
  }
  if (pid < 0) {
    return false;
  }
  setpgid(pid, pid);
  int status = 0;
  while (true) {
    const pid_t r = waitpid(pid, &status, WNOHANG);
    if (r == pid) {
      if (exit_code) {*exit_code = WIFEXITED(status) ? WEXITSTATUS(status) : -1;}
      return WIFEXITED(status) && WEXITSTATUS(status) == 0;
    }
    if (r < 0) {
      return false;
    }
    if (g_stop_requested) {
      kill(-pid, SIGINT);
      std::this_thread::sleep_for(std::chrono::milliseconds(1000));
      kill(-pid, SIGKILL);
      waitpid(pid, &status, 0);
      return false;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
}
}  // namespace

// 벽에서 뗄 때 차체와 쓰레기 가운데 사이에 둘 거리 (m). 누운 페트병 반 길이 약 0.10 + 여유
constexpr double kItemClearance = 0.12;
// 차체 사각형 (base_footprint 기준, nav2_params.yaml footprint 와 같게)
constexpr double kBodyRear = -0.205, kBodyFront = 0.125, kBodyHalfWidth = 0.16;
// 팔 기구 (models/robot/recycle_bot.urdf, URDF 관절각): base_footprint 에서 joint1 축 x -0.080, joint2 높이 0.1775,
// link3 (0.024, 0.128), link4 0.124, 손끝 end_effector_link (0.1353, -0.0016). 물건을 쥐는 패드 가운데는 손끝 3 cm 뒤
constexpr double kArmAxisX = -0.080, kJoint2Z = 0.1775, kLink3X = 0.024, kLink3Z = 0.128, kLink4 = 0.124;
constexpr double kPadX = 0.1353 - 0.03, kPadZ = -0.0016;
// 넣기 전 직접 직진: 차체 사각형에서 라이다 점까지 이 값 - 1 cm 보다 가까워지면 멈춘다 (moveBody floor)
constexpr double kDropApproachFloor = 0.03;
// 이보다 가까운 Nav2 목표는 직접 주행 (moveBody). floor: 차체-라이다 점이 이 값 - 1 cm 보다 가까워지면 멈춤
// 12-09: 0.40 이면 42 cm 목표(경기장 가운데)에서 Nav2 가 0.006 m/s 로 기어 3 번 막히고 미션이 0 개로 끝났다
constexpr double kDirectGoalRange = 0.60;
constexpr double kDirectGoalFloor = 0.05;
// 직접 주행(moveBody) 직진 속도 m/s. 0.05 는 0.38 m 에 24 s 걸려 0.10 으로 올림 (12-10 사용자 요청)
constexpr double kDirectSpeed = 0.20;  // 12-14 사용자: 0.10 → 0.20 m/s (감속 1.5 m/s² 정지 약 1.3 cm + 라이다 지연)
// 주행 중 /joint_states 가 이만큼 안 오면 로봇 드라이버가 죽은 것으로 본다 (s). 무선이 4.5 s 까지 끊긴 적이 있어 그보다 길게
constexpr double kDriverTimeout = 6.0;

class Mission
{
public:
  // Ctrl+C 때 부른다 (main 의 감시 스레드, ROS 가 아직 살아 있을 때): 바퀴 0, Nav2 목표 취소, 깊이 탐지 끄기.
  // 미션은 std::system 으로 자식(스캔·맞춤·ACT)을 기다리는 동안 SIGINT 를 무시하고, Nav2 기다림에도 시간 제한이 길어
  // Ctrl+C 로 안 꺼졌다 (12-09 두 번)
  void stopNow()
  {
    geometry_msgs::msg::TwistStamped zero;
    zero.header.stamp = robot_.now();
    zero.header.frame_id = "base_link";
    for (int i = 0; i < 3; ++i) {
      cmd_pub_->publish(zero);
    }
    if (nav_) {nav_->async_cancel_all_goals();}
    if (drive_) {drive_->async_cancel_all_goals();}
    if (backup_) {backup_->async_cancel_all_goals();}
    if (spin_) {spin_->async_cancel_all_goals();}
    if (depth_pid_ > 0) {kill(depth_pid_, SIGINT);}
  }

  Mission(rclcpp::Node & robot, rclcpp::Node & local)
  : robot_(robot), local_(local), arm_(robot)
  {
    data_ = robot.declare_parameter<std::string>("data_dir", recycle_solo::solo_ws() + "/data");
    // 물체 앞에 설 거리 (물체 중심 ~ 로봇 중심, m). 집기 자리는 약 0.23 m. 조금 멀리 서고 align_node 가 들어간다
    approach_distance_ = robot.declare_parameter<double>("approach_distance", 0.38);
    // 주행 중 이 시간 동안 5 cm·10° 도 못 움직이면 막힘 → escape_distance 물러나 다시 (escape_tries 번까지)
    // 12-13 사용자: 주행 시간 최소화. MPPI 가 바퀴가 못 도는 작은 명령(v 0.002, w 0.04)만 내며 15 초씩 선 적이 회차마다 3~7 번
    stuck_time_ = robot.declare_parameter<double>("stuck_time", 5.0);
    escape_distance_ = robot.declare_parameter<double>("escape_distance", 0.15);
    escape_tries_ = robot.declare_parameter<int>("escape_tries", 0);  // 12-11 lv3.sh 값: 막혀도 직접 후진·직진으로 빠져나오지 않음 (다른 로봇 충돌)
    // 차체 가운데에서 라이다 점까지 이만큼은 비어야 제자리에서 돌아도 모서리가 안 닿는다
    // (차체 뒤 모서리 hypot(0.205, 0.16) = 0.26 m + 여유). 출발 전·막혔을 때 이보다 가까우면 먼저 벽에서 뗀다
    // 12-11 lv3.sh 값 0: 출발 전 벽에서 떼기(직접 바퀴 명령, costmap 안 봄)를 끔 (오른쪽 벽 충돌)
    turn_clearance_ = robot.declare_parameter<double>("turn_clearance", 0.0);
    // 자리에서 제자리로 돌 공간을 볼 반지름 (차체 뒤 모서리 0.26 m + 여유). 접근·들어가기 전 자리, 사각지대 설 자리에 씀.
    // turn_clearance 는 lv3.sh 가 0 으로 꺼서 12-13 밤 회차에서는 이 검사들이 반지름 0 으로 돌았다 → 따로 둠
    turn_room_ = robot.declare_parameter<double>("turn_room", 0.30);
    // 맞춤 실패 뒤 다시 맞추기 전에 가운데에서 이만큼 안 점이 없게 뗀다
    align_retry_clearance_ = robot.declare_parameter<double>("align_retry_clearance", 0.0);  // lv3.sh 값 (turn_clearance 와 같이 끔)
    cmd_pub_ = robot.create_publisher<geometry_msgs::msg::TwistStamped>("/cmd_vel", 10);
    // 쓰레기가 refine_distance 보다 멀면 refine_standoff 앞에서 refine_scan_pose 로 다시 잰다 (refineItem)
    refine_distance_ = robot.declare_parameter<double>("refine_distance", 0.9);  // 12-12: 이보다 멀면 다가가 다시 잼 (Lens 대상도)
    // 12-13: 0.5 로 줄였던 것(401805c)은 "Lens 가 짧다"는 틀린 판단 → 0.7 로 되돌림 (줄자: Lens 맞고 깊이가 멂)
    refine_standoff_ = robot.declare_parameter<double>("refine_standoff", 0.7);  // scan_low 로 다시 보는 거리
    // 12-13 02:06: 멀리(1.1 m)서 잰 Lens-0 캔 위치가 0.2 m 짧아 0.7 m 앞에서 다시 보니 캔이 0.9 m, 사진 맨 위 끝에 잘려 놓침.
    // 0.5 m 면 그 오차여도 0.7 m 안팎 (같은 회차 Lens 가 캔을 잘 잡은 거리 0.68~0.80 m)
    refine_match_ = robot.declare_parameter<double>("refine_match", 0.45);
    refine_scan_pose_ = robot.declare_parameter<std::string>("refine_scan_pose", "scan_low");
    // 수거함 앞에 설 거리 (태그 ~ 로봇 중심, m)
    // 넣기 자세가 닿는 거리 (로봇 중심 ~ 수거함 태그, m): drop_near / drop_far 를 teach 할 때 세운 거리
    // 12-09: 0.30 은 차체 앞이 수거함 몸통(앞뒤 20 cm)을 2.5 cm 파고드는 자리였다. 차체 앞을 수거함 앞벽 3.5 cm 앞에 두고 다시 teach
    drop_near_reach_ = robot.declare_parameter<double>("drop_near_reach", 0.33);  // 12-12 lv3.sh 값: 0.36 이면 수거함 앞에 못 미쳐 떨어짐
    drop_far_reach_ = robot.declare_parameter<double>("drop_far_reach", 0.40);
    // 손끝이 떨어질 곳 = 수거함 입구 가운데: 태그에서 경기장 쪽(-x)으로 bin_center_offset (수거함 몸통 0.27~0.33 m 의 가운데쯤).
    // drop_near·drop_far 는 정면에서 태그 0.30·0.40 m 에 서서 넣도록 맞춘 자세라, 로봇에서 손끝까지는
    // drop_near_reach - bin_center_offset (0.18 m), drop_far_reach - bin_center_offset (0.28 m) 로 본다.
    // 예전에는 태그까지 거리만 봐서 옆에서 넣으면 손끝이 태그 옆 0.2 m (수거함 밖) 에 떨어질 수 있었다 (12-08 검토)
    bin_center_offset_ = robot.declare_parameter<double>("bin_center_offset", 0.12);
    drop_tip_tolerance_ = robot.declare_parameter<double>("drop_tip_tolerance", 0.06);  // 손끝이 입구 가운데에서 이만큼 안
    // 넣기 직전 drop_near 손끝이 입구 가운데에서 이보다 벗어나 있으면 앞뒤로 움직여 맞춘다 (adjustForDrop)
    drop_tip_target_ = robot.declare_parameter<double>("drop_tip_target", 0.02);
    // 12-12 pa3: 넣기 자세를 그 자리에서 IK 로 계산. 저장 자세 drop_near(pa05 teach)는 캔(패드 가운데)이 로봇 중심 앞
    // 0.19 m 에 떨어지는데, 차체는 수거함에 태그 0.355 m 보다 못 붙어 캔이 수거함 앞벽 테두리에 걸리거나 밖으로 떨어졌다.
    // IK 는 패드 가운데를 수거함 안쪽 가운데(태그에서 bin_depth/2)에, 안 닿으면 닿는 만큼(벽에서 drop_margin 안) 보낸다
    drop_ik_ = robot.declare_parameter<bool>("drop_ik", true);
    drop_height_ = robot.declare_parameter<double>("drop_height", 0.25);   // 패드 가운데 높이: 수거함 15 cm + 캔 반 길이 위
    drop_margin_ = robot.declare_parameter<double>("drop_margin", 0.045);  // 캔 반지름 3.3 cm + 1 cm
    drop_ik_reach_ = 0.0;
    for (double d = 0.15; d <= 0.45; d += 0.002) {
      for (const double pitch_deg : kDropPitchesDeg) {
        if (armPlaneIk(d, drop_height_, pitch_deg * M_PI / 180.0)) {
          drop_ik_reach_ = d;
        }
      }
    }
    // 수거함 몸통 (12-09 실측: 높이 15 cm, 앞뒤 20 cm). 태그 면에서 경기장 쪽으로 bin_depth, 옆으로 ±bin_half_width.
    // 차체 사각형이 이 몸통에서 bin_clearance 안으로 들어가는 자리에는 서지 않는다. 라이다(바닥 위 약 13 cm)가
    // 15 cm 수거함 윗부분을 놓쳐, 직접 직진이 수거함을 밀고 비볐다 (12-09 미션: 로봇 -10° 돌고 캔을 수거함 밖에 놓음)
    bin_depth_ = robot.declare_parameter<double>("bin_depth", 0.20);
    bin_half_width_ = robot.declare_parameter<double>("bin_half_width", 0.10);
    bin_clearance_ = robot.declare_parameter<double>("bin_clearance", 0.03);
    max_drop_turn_ = robot.declare_parameter<double>("max_drop_turn_deg", 70.0) * M_PI / 180.0;
    max_items_ = robot.declare_parameter<int>("max_items", 10);          // 이만큼 집으면 끝 (안전장치)
    // 스캔에서 확실히 보이는 거리 (이 안에서 안 보이면 없어진 것으로 본다)
    seen_min_range_ = robot.declare_parameter<double>("seen_min_range", 0.35);
    seen_max_range_ = robot.declare_parameter<double>("seen_max_range", 1.0);
    // 미션 스캔 자세 (차례로, 찾은 쓰레기는 합침). scan_high: 카메라 0.49 m·19° 아래, 수거함 태그와 먼 바닥 (앞 0.56 m 안은
    // 못 봄). scan_low: 0.31 m·36° 아래, 바닥 약 0.2~1.16 m. 12-08: scan_low 하나로는 수거함과 먼 쓰레기를 못 봄 → 둘 다
    arena_scan_poses_ = robot.declare_parameter<std::vector<std::string>>(
      "scan_poses", std::vector<std::string>{"scan_high", "scan_low"});
    // 경기장 가운데 (arena_slam 외벽 x -2.27~0.07, y -0.76~1.30 의 가운데)
    center_x_ = robot.declare_parameter<double>("center_x", -1.20);  // lv3.sh RESCAN_X 와 같게 (12-13: 수거함에서 0.75 m)
    // 집기 실패 뒤 차체 가운데에서 가장 가까운 점이 이보다 가까우면 가운데로 가서 스캔 (m)
    scan_wall_clearance_ = robot.declare_parameter<double>("scan_wall_clearance", 0.40);
    center_y_ = robot.declare_parameter<double>("center_y", 0.20);
    // 12-13 사용자: 쓰레기를 못 찾으면 고정 관측 지점 4 곳·180° 뒤 스캔 대신, 이번 미션 스캔이 못 본 바닥 중
    // 가장 큰 덩어리를 보는 자리 한 곳만 지도(global costmap)에서 계산해 가서 search 한다 (blind_spot.hpp)
    blind_max_range_ = robot.declare_parameter<double>("blind_max_range", 1.5);
    max_failures_ = robot.declare_parameter<int>("max_failures", 2);
    // 로봇 가운데에서 이 거리 안의 기억한 쓰레기는 costmap 장애물로 넣지 않는다 (m).
    // 12-11 미션: 기억한 쓰레기 (-0.91, 0.25) 가 로봇 10 cm 옆이라 Nav2 가 "Start occupied" 로 출발도 못 하고,
    // 수거함 가는 길을 막아 넣을 자리 다섯 곳 모두 실패. 멀리 있는 쓰레기는 그대로 넣어 밀고 지나가지 않게 한다 (12-08)
    items_ignore_radius_ = robot.declare_parameter<double>("items_ignore_radius", 0.25);
    // 12-14 사용자: 홈 복귀 중 새로 놓인 장애물(상자) 옆면을 1~2 mm 로 스치며 지나감 (MPPI 가 원으로 충돌 검사).
    // 지도 벽·수거함·쓰레기가 아닌 라이다 점(동적 장애물)에만 costmap 에 여유 반경을 더 찍는다. 다른 동작은 그대로
    dynamic_margin_ = robot.declare_parameter<double>("dynamic_margin", 0.04);    // 동적 장애물 둘레 여유 (m), 0 이면 끔
    dynamic_range_ = robot.declare_parameter<double>("dynamic_range", 1.0);       // 차체에서 이 거리 안 점만
    dynamic_wall_gap_ = robot.declare_parameter<double>("dynamic_wall_gap", 0.10);  // 지도 벽에서 이보다 가까우면 벽
    // 07:06 성공 회차 bag 재생: 벽 0.10 m·쓰레기 0.30 m·3 칸 이상이면 미션 중 0 장, 홈 복귀 상자는 접촉 2 초 전부터 잡힘
    dynamic_min_cells_ = robot.declare_parameter<int>("dynamic_min_cells", 3);
    pet_same_spot_ = robot.declare_parameter<double>("pet_same_spot", 0.16);  // Lens pet 자리와 맞춰 선 물체가 이 안이면 같은 물체  // 12-12: 0.35 → 0.25 (차체 모서리 약 0.21 m 바깥이면 장애물로 둠)
    // 쓰레기 고르기: 접근 자리 점수 100 (어느 방향도 못 들어감) 당 이 거리(m)만큼 먼 것으로 친다
    // 12-11 미션: 1.0 이면 로봇 바로 옆 벽 옆 쓰레기(1 m 넘게 가까움)가 트인 쓰레기보다 먼저 골라졌다 → 2.0
    crowded_penalty_ = robot.declare_parameter<double>("crowded_penalty", 2.0);
    // 쓰레기 고르기: 실패 한 번마다 이 거리(m)만큼 먼 것으로 친다
    failed_penalty_ = robot.declare_parameter<double>("failed_penalty", 1.5);
    // 이 횟수만큼 연달아 스캔해도 하나도 못 넣으면 미션을 끝낸다 (남은 게 못 집는 쓰레기·오탐뿐일 때).
    // 12-11 미션: 벽 옆 쓰레기 하나가 남자 오탐을 쫓아다니며 스캔만 되풀이해 사람이 껐다
    max_idle_scans_ = robot.declare_parameter<int>("max_idle_scans", 6);
    // 넣을 자리 costmap 비용 상한 (이보다 높은 자리는 다른 자리가 없을 때만)
    max_drop_cost_ = robot.declare_parameter<double>("max_drop_cost", 70.0);
    // 넣은 뒤 후진 못 한 자리 둘레 이 반경(m) 안 후보는 넣을 자리로 쓰지 않는다
    bad_drop_radius_ = robot.declare_parameter<double>("bad_drop_radius", 0.10);
    loadBadDropSpots();
    // 스캔 때 팔 관절 속도 (rad/s). 기본 0.3 이면 30° 한 칸에 1.7 초, 한 자세에 1 분이 넘었다 (12-11 사용자: 너무 느림).
    // 일반 Safety Gate 상한 0.6, 스트림 게이트 1.35 → 둘 다 넘지 않게 0.55
    scan_arm_speed_ = robot.declare_parameter<double>("scan_arm_speed", 1.1);  // 12-14 사용자: 최대로 (Gate 1.2 rad/s 에 여유 0.1)
    // VLM(Lens-0 서버) 판단 때 스캔 각도마다 머무는 시간 (s). Lens 한 장 0.9~1.5 s 라 1 s 면 답이 오기 전에 팔이 돌아
    // "motion_or_pick" 으로 버려진다 (12-11 20:43 회차: 캔을 두 번 보고도 둘 다 버려 absent)
    vlm_scan_dwell_ = robot.declare_parameter<double>("vlm_scan_dwell", 3.0);
    // 스캔 joint1 간격 (도). 12-11: 30° 9 각도 × 2 자세 = 107 s 라 lv3.sh 에서 45° 로 (카메라 화각 약 69° 라 겹침)
    scan_sweep_step_ = robot.declare_parameter<double>("scan_sweep_step", 30.0);
    // 같은 쓰레기로 보는 실패 자리 반경 (m). 스캔마다 위치가 10~17 cm 흔들려서 0.10 이면 같은 쓰레기를 세 번 넘게 골랐다
    // (12-11 미션: 벽 옆 누운 쓰레기 (-1.25, 0.77) → (-1.18, 0.93) → (-1.19, 0.90) 로 세 번 맞춤 실패)
    failure_radius_ = robot.declare_parameter<double>("failure_radius", 0.20);
    // 이보다 낮은 장애물은 그 자리 쓰레기를 빼지 않는다 (캔·종이팩은 서도 15 cm 안팎, 상자는 20 cm 넘음)
    obstacle_min_height_ = robot.declare_parameter<double>("obstacle_min_height", 0.18);
    obstacle_item_margin_ = robot.declare_parameter<double>("obstacle_item_margin", 0.05);  // updateKnown     // 같은 자리에서 이만큼 실패하면 건너뜀
    carry_pose_ = robot.declare_parameter<std::string>("carry_pose", "carry");
    // 가까운 자리(drop_near_reach)에서 쓰는 넣기 자세 이름. drop_near 는 손끝 앞 0.20 m, 높이 0.30 m (팔이 수거함 옆 벽에
    // 걸리지 않게 drop_far 와 같은 높이, 12-07 실물 확인). 예전 낮은 자세는 drop_near_low
    drop_near_pose_ = robot.declare_parameter<std::string>("drop_near_pose", "drop_near");
    // 수거함 앞 자리가 비었는지 볼 때 차체 둘레 여유 (m), 수거함 자리 하나로 가는 데 기다리는 시간 (s)
    spot_margin_ = robot.declare_parameter<double>("spot_margin", 0.03);
    // 직접 주행(경로 계산 없음) 가는 길·마지막 회전에서 차체가 벽·장애물과 이만큼은 떨어져야 직접 간다. 아니면 Nav2
    // (12-13 20:45 지도로 재 보니 칸막이 끝 옆 넣기 앞 자리에서 돌 때 4.1 cm 까지 붙음, 실물은 오도메트리로 4 cm 더 감)
    direct_margin_ = robot.declare_parameter<double>("direct_margin", 0.08);
    // 12-14 01:24: 종이팩 윗면(6.8 × 4.9 cm)이 정사각형에 가까워 긴 축이 67→52→24→36° 로 흔들려 모서리 맞춤이 6 바퀴씩 두 번 안 끝남
    // (약 4 분 뒤 실패) → 끔. 스캔된 대로 정면에서 집는다 (0 = 끔)
    corner_deg_ = robot.declare_parameter<double>("carton_corner_deg", 0.0);
    // 수거함으로 갈 때 먼저 거치는 트인 곳 (지도: 벽 0.66 m, 수거함 몸통 0.55 m, 칸막이 끝 0.67 m — 제자리로 돌 여유).
    // center (-1.65, 0.05) 는 수거함 몸통 0.30 m 라 돌 여유가 4 cm 뿐
    vlm_wall_min_ = robot.declare_parameter<double>("vlm_wall_min", 0.12);  // 바깥벽 이 거리 안 Lens-0 탐지는 맨 마지막 순서 (m)
    vlm_outside_near_ = robot.declare_parameter<double>("vlm_outside_near", 0.25);  // 경기장 밖까지 이보다 가까우면 바깥벽 (칸막이 옆 0.50)
    // 페트는 깊이 맞춤 없이 Lens 위치에서 이 거리(로봇 가운데 ~ 물체)까지 다가가 ACT, 멀면 act_far_step 씩 pet_far_tries 번
    pet_stand_ = robot.declare_parameter<double>("pet_stand", 0.26);
    pet_far_tries_ = robot.declare_parameter<int>("pet_far_tries", 5);
    can_drop_inset_ = robot.declare_parameter<double>("can_drop_inset", 0.03);  // 캔 수거함 넣을 목표를 벽 쪽으로 (m)
    drop_via_x_ = robot.declare_parameter<double>("drop_via_x", -1.40);
    drop_via_y_ = robot.declare_parameter<double>("drop_via_y", 0.10);
    drop_nav_timeout_ = robot.declare_parameter<double>("drop_nav_timeout", 30.0);
    max_drop_tries_ = robot.declare_parameter<int>("max_drop_tries", 6);
    drop_retries_ = robot.declare_parameter<int>("drop_retries", 2);  // 못 넣으면 가운데로 물러나 처음부터 다시 넣는 횟수
    staging_distance_ = robot.declare_parameter<double>("staging_distance", 0.30);  // 넣을 자리 뒤 이만큼에서 곧게 들어감
    // can / pet / carton 을 주면 미션 대신 그 수거함에 넣는 동작만 시험한다
    drop_test_ = robot.declare_parameter<std::string>("drop_test", "");
    // 12-11 사용자: lv3.sh stop = 미션 멈추고 시작점(홈)으로 복귀. go_home 이면 팔 접고 home_x/y/yaw 로 가서 끝
    go_home_ = robot.declare_parameter<bool>("go_home", false);
    home_x_ = robot.declare_parameter<double>("home_x", -0.37);  // 설치도 출발 자리에 놓았을 때 벽 맞춤으로 잰 실제 자리 (12-13 세 회차 평균)
    home_y_ = robot.declare_parameter<double>("home_y", 0.93);
    home_yaw_ = robot.declare_parameter<double>("home_yaw", 3.23);
    return_home_ = robot.declare_parameter<bool>("return_home", true);  // 미션 끝에 홈으로 (12-13)  // 수거함 둘레 자리를 몇 곳까지 시도할지
    back_after_drop_ = robot.declare_parameter<double>("back_after_drop", 0.15);  // 넣은 뒤 후진 (m)
    bin_approach_ = robot.declare_parameter<double>("bin_approach_deg", 180.0) * M_PI / 180.0;  // 수거함 정면 접근 방향 (지도)
    gripper_open_ = robot.declare_parameter<double>("gripper_open", -0.014);
    // 집기 방법: align = 저장한 자세로 집기 (기존), act = 팀원 Lens-0 + ACT 집기 (scripts/act_pick.sh, 12-09 추가)
    pick_method_ = robot.declare_parameter<std::string>("pick_method", "act");  // lv3.sh 값: 팀 ACT 서버 (Lens-0 + ACT)
    // ACT 가 못 집으면 같은 자리에서 기존 집기로 한 번 더 해 본다
    act_fallback_ = robot.declare_parameter<bool>("act_fallback", false);  // lv3.sh 값
    act_pick_script_ = robot.declare_parameter<std::string>(
      "act_pick_script", recycle_solo::solo_ws() + "/scripts/act_pick_action.py");  // lv3.sh 값
    // 12-11 지시·VLM·회차 기록 (팀 미션에서 옮김). command 를 비우면 예전 solo 동작 그대로 (기록도 안 함)
    //   command: "페트병 수거해줘" → 페트만, 하나 넣으면 끝 / "전부 수거해줘" → 남은 것 전부
    command_ = robot.declare_parameter<std::string>("command", "");
    requested_ = recycle_solo::requested_class(command_);
    // 첫 스캔 사진을 Lens-0 에 물어 요청 종류가 없으면(부재)·종류 지정인데 한 사진에 2 개 이상이면(모호) 보류 → 이동·집기 안 함
    vlm_check_ = robot.declare_parameter<bool>("vlm_check", true);  // lv3.sh 값 (VLM=1)
    vlm_hold_ambiguous_ = robot.declare_parameter<bool>("vlm_hold_ambiguous", false);  // 12-11 lv3.sh 값: 같은 종류가 여럿 보여도 진행
    // Lens-0 위치를 깊이 덩어리로 옮길 반경 (m). 12-12 pa3: Lens-0 위치가 0.5 m 틀림 → 0.6. 옆 다른 물체에 붙는 경우
    // (12-12 캔 0.15 m 옆 종이팩)는 집기 직전 ACT 서버의 Lens-0 종류 재확인(detect.verify_class)이 거른다
    // 12-13 줄자 실측: Lens 위치 42.4 cm = 실제 42 cm, 깊이 53.5 cm (깊이가 거리에 따라 5~10%+ 멂) →
    // Lens 대상을 깊이 덩어리로 옮기지 않는다 (0 = 옮기지 않음). 옮기면 목표가 물체 뒤로 가 밟고 지나갔다
    vlm_snap_radius_ = robot.declare_parameter<double>("vlm_snap_radius", 0.0);
    // ACT 가 "too close" 로 못 재면 물러날 거리 (m, 0 = 안 물러남). 누운 물체 파지 범위 차체 앞 0.17~0.29 m 라 조금만
    act_near_backoff_ = robot.declare_parameter<double>("act_near_backoff", 0.05);
    // ACT 전 깊이 맞춤의 누운 물체 긴 축 허용 (°, align_node yaw_tolerance_deg). 0 이면 align_node 기본값 (15°).
    // 12-12 pa3: 15° 경계에서 완료돼 누운 페트 긴 축이 15° 틀어진 채 ACT → 8°
    // 12-14: 8 → 12°. 위에서 집을 때 손가락 사이 폭 = 지름 / cos(틀어짐): 손가락 벌림 7.5 cm(여유 5 mm)면 캔 19.5°·페트 21.8° 까지
    // 들어감 (12° 캔 6.75 cm). 12-12 의 15° 실패는 그때 집는 위치가 5~9 cm 짧던 탓일 수 있으나 확정 못 해 15° 까지는 안 풂
    align_yaw_tolerance_ = robot.declare_parameter<double>("align_yaw_tolerance_deg", 12.0);
    // 맞춤이 막히면 다른 접근 자리로 다시 가 보는 횟수, 접근 중 일찍 멈춰도 되려면 ±grasp_turn 돌 때 차체 여유 (m)
    reapproach_tries_ = robot.declare_parameter<int>("reapproach_tries", 2);
    grasp_room_ = robot.declare_parameter<double>("grasp_room", 0.08);  // align_node(0.05)보다 넉넉히: 12-12 녹화로 0.08·25° 에서만 구석(못 돎)과 성공 자리(돎)가 갈림
    grasp_turn_ = robot.declare_parameter<double>("grasp_turn_deg", 25.0) * M_PI / 180.0;
    // 맞춤 전 긴 축 재접근: 이 높이 밑이면 누운 것, 긴 축이 정면과 이보다 틀어지면 긴 축 방향 자리로 다시 감
    axis_lying_height_ = robot.declare_parameter<double>("axis_lying_height", 0.09);
    axis_turn_limit_ = robot.declare_parameter<double>("axis_turn_limit_deg", 20.0) * M_PI / 180.0;
    // ACT 가 "물체가 멂" 이면 다가갈 거리 (m)
    act_far_step_ = robot.declare_parameter<double>("act_far_step", 0.025);  // 12-13 20:23: 0.05 면 서 있는 물체 집기 범위(가운데 0.20~0.25 m)를 건너뜀 (0.256 → 0.200 너무 가까움)
    lens_script_ = robot.declare_parameter<std::string>("lens_script", recycle_solo::solo_ws() + "/scripts/lens_ask.sh");
    // VLM 판단 출처: server = 스캔하는 동안 팀 ACT 서버(act_pick_server) 의 Lens-0 탐지 /recycle/objects 를 모음
    // (scripts/vlm_watch.py, GPU 를 더 안 씀, 종류별 물체 위치까지) / sheet = 스캔 묶음 사진을 Lens-0 에 한 번 물음 (lens_script)
    vlm_source_ = robot.declare_parameter<std::string>("vlm_source", "server");
    vlm_watch_script_ = robot.declare_parameter<std::string>(
      "vlm_watch_script", recycle_solo::solo_ws() + "/scripts/vlm_watch.py");
    runs_dir_ = robot.declare_parameter<std::string>("runs_dir", data_ + "/runs");

    nav_ = rclcpp_action::create_client<NavigateToPose>(&local, "navigate_to_pose");
    backup_ = rclcpp_action::create_client<BackUp>(&local, "backup");
    spin_ = rclcpp_action::create_client<Spin>(&local, "spin");
    drive_ = rclcpp_action::create_client<DriveOnHeading>(&local, "drive_on_heading");
    // AMCL 은 노트북 도메인에서 돈다 → /initialpose 는 local 노드로 보낸다
    // 수거함 둘레 자리를 고를 때 벽·수거함 몸통·장애물과 겹치는지 본다 (Nav2 가 보는 것과 같게)
    costmap_sub_ = local.create_subscription<nav_msgs::msg::OccupancyGrid>(
      "/global_costmap/costmap", rclcpp::QoS(1).reliable().transient_local(),
      [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        costmap_ = msg;
      });
    // 기억한 쓰레기를 Nav2 costmap 의 scan_items_layer (/scan_items_cloud, 지우기 없음) 에 장애물로 알린다.
    // 라이다보다 낮은 캔을 Nav2 가 못 보고 밀고 갔다 (12-08 미션). 12-12: 집으러 가는 대상도 넣음
    items_cloud_pub_ = local.create_publisher<sensor_msgs::msg::PointCloud2>("/scan_items_cloud", 10);
    clear_global_ = local.create_client<nav2_msgs::srv::ClearCostmapExceptRegion>("/global_costmap/clear_except_global_costmap");
    clear_local_ = local.create_client<nav2_msgs::srv::ClearCostmapExceptRegion>("/local_costmap/clear_except_local_costmap");
    items_timer_ = local.create_wall_timer(1s, [this]() {publishItems();});
    initial_pose_pub_ = local.create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("/initialpose", 10);
    // 위치 보정: 맞춘 자리가 이 비율 이상 맞고, 지금보다 이만큼 더 맞을 때만 AMCL 을 고친다
    // 12-09: 0.3 이면 위치가 크게 틀린 채 시작한 미션에서 31·39 점짜리 엉뚱한 자리(35° 회전, 38 cm 이동)를 받아들여
    // 수거함이 로봇 뒤에 있다고 계산했다. 0.6 미만이면 안 받고, 보정 전·후 모두 0.6 미만이면 위치를 잃은 것으로 보고 미션을 멈춘다
    relocalize_min_score_ = robot.declare_parameter<double>("relocalize_min_score", 0.6);
    relocalize_min_gain_ = robot.declare_parameter<double>("relocalize_min_gain", 0.08);
    relocalize_wide_below_ = robot.declare_parameter<double>("relocalize_wide_below", 0.7);
    const auto map_yaml = robot.declare_parameter<std::string>(
      "map_yaml", (ament_index_cpp::get_package_share_path("recycle_solo") / "config/nav/arena_slam.yaml").string());
    try {
      matcher_.loadMap(map_yaml);
    } catch (const std::exception & e) {
      RCLCPP_ERROR(logger(), "위치 보정용 지도를 못 읽음 (보정 없이 진행): %s", e.what());
    }
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(robot.get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_, &robot, false);
    // /amcl_pose 는 5 cm·0.1 rad 움직여야 갱신된다 → 그 뒤 odom 변화를 더해 지금 위치로 쓴다
    tracker_ = std::make_unique<recycle_solo::AmclTracker>(*tf_buffer_);
    pose_sub_ = robot.create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/amcl_pose", rclcpp::QoS(5).reliable().transient_local(),
      [this](const geometry_msgs::msg::PoseWithCovarianceStamped & msg) {tracker_->update(msg);});
    // 12-12 사용자: 주행하면서 카메라로 보일 텐데 왜 들이받나 → 손목 깊이 탐지(depth_object_node, 미션 동안 켜 둠)를
    // 맞춤뿐 아니라 주행에도 쓴다. 두 번 연달아 같은 자리에 보이면 기억한 쓰레기로 넣어 costmap 장애물이 되게 한다
    object_sub_ = robot.create_subscription<geometry_msgs::msg::PoseStamped>(
      "/solo/object", 10, [this](const geometry_msgs::msg::PoseStamped & msg) {onDepthObject(msg);});
    object_size_sub_ = robot.create_subscription<geometry_msgs::msg::Vector3Stamped>(
      "/solo/object_size", 10, [this](const geometry_msgs::msg::Vector3Stamped & msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (pending_seen_ && std::abs(pending_seen_->stamp - rclcpp::Time(msg.header.stamp).seconds()) < 1e-6) {
          pending_seen_->length = std::max(msg.vector.x, msg.vector.y);
          last_seen_object_ = pending_seen_;
          pending_seen_.reset();
        }
      });
    scan_sub_ = robot.create_subscription<sensor_msgs::msg::LaserScan>(
      "/scan", rclcpp::SensorDataQoS(), [this](const sensor_msgs::msg::LaserScan & msg) {onScan(msg);});
  }

  bool run()
  {
    if (!nav_->wait_for_action_server(10s)) {
      RCLCPP_ERROR(logger(), "Nav2 navigate_to_pose 가 없음 (nav.launch.py 가 떠 있나?)");
      return false;
    }
    if (go_home_) {
      RCLCPP_INFO(logger(), "시작점 복귀: (%.2f, %.2f) %.0f°", home_x_, home_y_, home_yaw_ * 180.0 / M_PI);
      const bool home = moveArm(carry_pose_) && navigate(home_x_, home_y_, home_yaw_);
      stopNow();
      RCLCPP_INFO(logger(), "시작점 복귀 %s", home ? "도착" : "실패 (그 자리에서 멈춤)");
      return home;
    }
    if (!drop_test_.empty()) {
      // 넣기만 시험: 스캔·집기 없이 지금 자리에서 그 수거함으로 가서 넣는 동작만 한다 (그리퍼에 든 것을 놓음)
      RCLCPP_INFO(logger(), "넣기 시험: %s 수거함", drop_test_.c_str());
      const bool dropped = moveArm(carry_pose_) && dropInto(drop_test_);
      RCLCPP_INFO(logger(), "넣기 시험 %s", dropped ? "성공" : "실패");
      return dropped;
    }
    if (!gripperWorks()) {
      return false;
    }
    // 맞춤용 깊이 탐지를 미션 동안 띄워 둔다
    depth_pid_ = fork();
    if (depth_pid_ == 0) {
      execlp("ros2", "ros2", "run", "recycle_solo", "depth_object_node", static_cast<char *>(nullptr));
      std::_Exit(127);
    }
    int picked = 0;
    bool ok = true;
    // 12-11 지시가 있으면 회차 기록을 남긴다 (팀 지표: 자율 성공률·사이클 타임·처리량)
    const bool instructed = !command_.empty();
    const double run_t0 = recycle_solo::wall_now();
    std::string outcome, outcome_reason;
    int cycle = 0;
    bool vlm_done = false;
    if (instructed) {
      if (log_.open(runs_dir_)) {
        setenv("SOLO_RUN_DIR", log_.dir().c_str(), 1);  // 집기 스크립트 (act_pick_action.py) 가 같은 회차 기록에 덧붙인다
        RCLCPP_INFO(logger(), "지시: \"%s\" → 요청 %s, 회차 기록 %s", command_.c_str(),
          requested_.empty() ? "전부" : requested_.c_str(), log_.dir().c_str());
      }
      log_.write("run_start", "\"instruction\":\"" + recycle_solo::json_escape(command_) + "\",\"classes\":\"" +
        (requested_.empty() ? std::string("all") : requested_) + "\",\"pick_method\":\"" + pick_method_ +
        "\",\"vlm_check\":" + (vlm_check_ ? "true" : "false"));
    }
    bool blind_tried = false;     // 쓰레기를 못 찾아 사각지대 한 곳에 가서 스캔했는지
    bool after_failure = false;   // 방금 집기에 실패했거나 쓰레기가 아니라서 건너뛰었는지
    int idle_scans = 0;           // 마지막으로 넣은 뒤 스캔한 횟수
    bool first_pass = true;       // 첫 바퀴는 늘 스캔
    bool just_dropped = false;    // 방금 수거함에 넣었는지 (그 뒤 기억한 대상이 없으면 끝)
    while (rclcpp::ok() && picked < max_items_ && !lost_) {
      {
        std::lock_guard<std::mutex> items_lock(items_mutex_);
        // 12-14 12:46: 밀린 캔의 옛 좌표가 시야 밖이라 '기억에 남김' → 스캔 없이 옛 좌표로 가서 "안 보임" → 밀린 좌표는 바로 지운다
        for (const auto & q : pushed_) {
          const auto near = [&](const Item & k) {return std::hypot(k.x - q.x, k.y - q.y) < 0.15;};
          std::erase_if(known_, near);
          for (size_t i = vlm_items_.size(); i-- > 0;) {
            if (near(vlm_items_[i])) {
              vlm_items_.erase(vlm_items_.begin() + i);
              if (i < vlm_classes_.size()) {vlm_classes_.erase(vlm_classes_.begin() + i);}
            }
          }
        }
        pushed_.clear();
        for (const auto & [p, cls] : deferred_) {
          if (std::none_of(vlm_items_.begin(), vlm_items_.end(),
            [&](const Item & v) {return std::hypot(v.x - p.x, v.y - p.y) < 0.15;}))
          {
            vlm_items_.push_back(p);
            vlm_classes_.push_back(cls);
          }
        }
        deferred_.clear();
      }
      if (!armAlive()) {
        ok = false;
        break;
      }
      // 12-13 사용자: 이미 확인한 쓰레기가 남았으면 전체 구역을 다시 스캔하지 말고 그중 다음 것을 고른다.
      // 스캔은 처음과, 기억한(집을 수 있는) 쓰레기가 하나도 없을 때만 (그때 넣은 뒤·실패 뒤 다시 찾음)
      // 12-13 사용자: 집기에 실패하면 다시 search 해서 (밀려 움직였을 수 있는) 그 쓰레기를 새 위치로 다시 잡는다
      const bool reuse = !first_pass && !after_failure && !memory_stale_ && haveKnownTarget();
      // 12-14 사용자: 확인한 쓰레기를 다 넣었으면 다시 찾지 말고 끝내고 바로 시작 자리로 (00:42 회차: 3 개 넣은 뒤 스캔·사각지대 스캔
      // 두 번에 약 100 s). 넣은 직후(실패 뒤 아님) 기억한 대상이 하나도 없을 때만
      // 12-14 12:13: 밀림으로 기억이 낡아 reuse 가 꺼진 것을 '남은 쓰레기 없음' 으로 읽어 1 개만 넣고 끝냄 → 낡았으면 끝내지 않고 스캔
      if (!first_pass && !after_failure && !reuse && just_dropped && !memory_stale_) {
        RCLCPP_INFO(logger(), "확인한 쓰레기를 모두 넣음 — 다시 찾지 않고 미션 끝 (%d 개 넣음)", picked);
        break;
      }
      just_dropped = false;
      first_pass = false;
      if (reuse) {
        RCLCPP_INFO(logger(), "===== 기억한 쓰레기가 남아 스캔 없이 다음 대상으로 (%d 개 넣음) =====", picked);
      } else {
      RCLCPP_INFO(logger(), "===== 스캔 (%d 개 넣음) =====", picked);
      memory_stale_ = false;  // 이번 스캔으로 기억을 새로 맞춘다
      skipped_last_ = false;
      if (after_failure) {
        after_failure = false;
        // 놓친 쓰레기는 바로 앞에 있는데 search 자세는 차체 앞 0.36 m 안을 못 본다 → 조금 물러나서 본다 (12-13)
        backUp(0.25);
        moveToCenterIfNearWall();
      }
      relocalize("스캔 전");
      bool scanned = true;
      // 첫 스캔 동안 팀 ACT 서버의 Lens-0 탐지를 모은다 (VLM 판단, vlm_source server)
      pid_t watch_pid = -1;
      if (instructed && vlm_check_ && !vlm_done && vlm_source_ == "server") {
        vlm_watch_out_ = (log_.dir().empty() ? data_ + "/debug" : log_.dir()) + "/vlm_watch.json";
        watch_pid = fork();
        if (watch_pid == 0) {
          setpgid(0, 0);
          execl(vlm_watch_script_.c_str(), vlm_watch_script_.c_str(), vlm_watch_out_.c_str(), static_cast<char *>(nullptr));
          std::_Exit(127);
        }
        std::this_thread::sleep_for(1500ms);  // 서버가 'Search 중' 을 받고 세 종류를 다 묻기 시작할 때까지
      }
      // 12-12 사용자: presearch(scan_high, 수거함 태그·먼 바닥)는 미션에 한 번만. 그 뒤 스캔(경유점·재스캔)은 search(scan_low)만
      scan_now_.clear();
      for (const auto & pose : arena_scan_poses_) {
        if (!(presearched_ && pose == "scan_high")) {scan_now_.push_back(pose);}
      }
      if (scan_now_.empty()) {scan_now_ = arena_scan_poses_;}  // scan_poses:=[scan_high] 하나면 매번 그것
      presearched_ = true;
      // 두 번째 자세는 첫 자세가 끝난 쪽부터 반대로 돌아 팔이 한 바퀴 되돌아가는 시간을 아낀다
      for (size_t i = 0; i < scan_now_.size() && scanned; ++i) {
        const auto & pose = scan_now_[i];
        scanned = runCommand(
          "ros2 run recycle_solo arena_scan_node --ros-args -p show:=false -p scan_pose:=" + pose +
          " -p objects_file:=" + objectsFile(pose) + " -p sweep_reverse:=" + (i % 2 ? "true" : "false") +
          " -p return_to_base:=false -p arm_speed:=" + std::to_string(scan_arm_speed_) +
          " -p sweep_step_deg:=" + std::to_string(scan_sweep_step_) +
          (instructed && vlm_check_ ? " -p dwell:=" + std::to_string(vlm_scan_dwell_) : std::string()) +
          // 낮은 자세에서 요청 종류가 사진 위쪽 끝에 잘려 보이면 그 각도만 높은 자세로 다시 본다 (12-12 먼 캔을 놓침)
          (instructed && vlm_check_ && !requested_.empty() ? " -p recheck_class:=" + requested_ : std::string()));
      }
      if (watch_pid > 0) {
        std::this_thread::sleep_for(2000ms);  // 마지막 각도의 탐지까지
        kill(watch_pid, SIGINT);
        waitpid(watch_pid, nullptr, 0);
      }
      if (!scanned) {
        RCLCPP_ERROR(logger(), "스캔 실패");
        ok = false;
        break;
      }
      updateKnown();
      if (const auto p = robotPose()) {scan_spots_.push_back({p->x, p->y, p->yaw});}
      // 첫 스캔 뒤 한 번: VLM(Lens-0) 으로 요청 종류가 보이는지 판단. 부재·모호면 보류 (이동·집기 안 함)
      if (instructed && vlm_check_ && !vlm_done) {
        vlm_done = true;
        const auto v = vlmGate();
        // 못 찾으면 사각지대 한 곳에 가서 다시 둘러본 뒤 판단, 그래도 없으면 부재 보류. 모호는 바로 보류
        if (v == recycle_solo::Verdict::ABSENT && !blind_tried) {
          blind_tried = true;
          if (goBlindSpot("VLM: 요청 대상이 안 보임")) {
            vlm_done = false;
            continue;
          }
        }
        if (v != recycle_solo::Verdict::GO) {
          outcome = "hold";
          outcome_reason = std::string("VLM 보류: ") + recycle_solo::to_string(v);
          RCLCPP_WARN(logger(), "%s — 이동·집기 하지 않고 끝 (새 지시를 기다림)", outcome_reason.c_str());
          break;
        }
      }
      if (++idle_scans > max_idle_scans_) {
        RCLCPP_WARN(logger(), "%d 번 스캔하는 동안 하나도 못 넣음 — 남은 건 못 집는 쓰레기로 보고 미션 끝 (%d 개 넣음)",
          max_idle_scans_, picked);
        break;
      }
      }
      // 종류를 정한 지시(VLM)는 VLM 이 그 종류로 고른 대상만 집는다. 종류 모르는 깊이 덩어리로 넘어가지 않는다
      // (12-13 01:54 "캔 버려줘": 캔 대상이 끝난 뒤 깊이 덩어리·수거함 앞 탐지를 집으러 감)
      const bool vlm_only = instructed && vlm_check_ && !requested_.empty();
      auto item = vlm_only ? std::optional<Item>() : nearestItem();
      // 12-11 Lens-0 우선: 지시가 있고 VLM 이 대상을 골랐으면 그 대상으로 간다 (발제: VLM 선택 → 3D 위치 → 이동·조작).
      // 깊이 스캔 덩어리가 vlm_snap_radius(0.6 m) 안에 있으면 그 위치로 가고, 없으면 Lens-0 위치 그대로
      if (const auto v = nextVlmItem()) {
        item = v;
      }
      if (!item && !blind_tried) {
        blind_tried = true;
        if (goBlindSpot("쓰레기가 안 보임")) {
          continue;
        }
      }
      if (!item) {
        RCLCPP_INFO(logger(), "남은 쓰레기 없음 — 미션 끝 (%d 개 넣음)", picked);
        break;
      }
      blind_tried = false;
      not_item_ = false;
      not_seen_ = false;
      wrong_class_ = false;
      no_spot_ = false;
      const double cycle_t0 = recycle_solo::wall_now();
      ++cycle;
      const auto log_cycle = [&](const std::string & result, const std::string & cls, const std::string & why) {
          if (instructed) {
            std::ostringstream f;
            f.precision(6);
            f << "\"cycle\":" << cycle << ",\"class\":\"" << cls << "\",\"result\":\"" << result << "\",\"reason\":\"" <<
              recycle_solo::json_escape(why) << "\",\"item\":[" << item->x << "," << item->y << "],\"cycle_time_s\":" <<
              recycle_solo::wall_now() - cycle_t0;
            log_.write("cycle", f.str());
          }
        };
      // Lens-0 위치 그대로인 대상은 깊이로 다시 재지 않는다 (pa3 는 손가락이 가까운 바닥을 가려 깊이 재측정이 실패했다, 12-11)
      // 12-12 사용자: 멀리서 잡은 위치(Lens-0 0.2~0.5 m 오차, 칸막이 밑 캔은 칸막이 너머로 잡힘)로 바로 가지 않고,
      // refine_standoff 앞 관측 자리에서 Lens-0 + 깊이로 다시 찾아 정확한 위치로 간다. 다시 봐도 없으면 그 대상은 버린다
      const auto result = refineItem(*item) ? pickAt(*item) : std::nullopt;
      if (!result) {
        if (!armAlive()) {  // 팔이 멈춰 집기에 실패했으면 이 자리를 실패로 세지 않고 미션을 멈춘다
          ok = false;
          break;
        }
        failures_.push_back(*item);
        log_cycle("fail", "", not_item_ ? "not_item" : not_seen_ ? "not_seen" : wrong_class_ ? "wrong_class" : "pick_failed");
        if (not_item_ || not_seen_ || wrong_class_) {  // 쓰레기가 아니거나 그 자리에 없으면 다시 가지 않게 실패 한도만큼 세고 기억에서 뺀다
          for (int i = 1; i < max_failures_; ++i) {
            failures_.push_back(*item);
          }
          forget(*item);
        }
        // 12-14 사용자: 가까운 것에 갔다가 설 자리·길이 막혀 못 집으면 다시 찾지 말고 집을 수 있는 다른 대상부터.
        // 막힌 대상은 실패 1 번으로 순서가 뒤로 가고(nextVlmItem), 다른 걸 집은 뒤(자리가 비었을 수 있음) 다시 해 본다
        if (no_spot_ && !memory_stale_ && !skipped_last_ && haveOtherTarget(*item)) {
          skipped_last_ = true;  // 다음 대상도 막히면 그땐 다시 스캔 (위치가 틀린 기억을 연달아 돌지 않게)
          RCLCPP_INFO(logger(), "  (%.2f, %.2f) 는 막혀서 뒤로 미룸 — 다시 찾지 않고 다른 대상부터", item->x, item->y);
          continue;
        }
        after_failure = true;
        vlm_done = false;  // 다시 search 할 때 Lens-0 탐지도 새로 모아 대상 위치를 갱신한다
        continue;
      }
      forget(*item);
      dropVlmItem(*item);  // 쥔 쓰레기의 Lens-0 대상도 지금 지운다 (넣기 끝까지 남아 장애물로 찍혔다)
      if (!dropWithRetry(*result)) {
        log_cycle("fail", *result, "drop_failed");
        ok = false;
        break;
      }
      ++picked;
      skipped_last_ = false;
      idle_scans = 0;
      just_dropped = true;
      log_cycle("success", *result, "");
      if (instructed && !requested_.empty()) {  // 종류를 정한 지시는 하나 넣으면 끝 (다음 지시를 기다림)
        RCLCPP_INFO(logger(), "요청한 %s 하나를 넣음 — 지시 끝", requested_.c_str());
        break;
      }
    }
    if (instructed) {
      if (outcome.empty()) {
        outcome = !ok ? "fail" : picked > 0 ? "success" : "no_target";
      }
      std::ostringstream f;
      f.precision(6);
      f << "\"outcome\":\"" << outcome << "\",\"reason\":\"" << recycle_solo::json_escape(outcome_reason) << "\",\"picked\":" <<
        picked << ",\"cycles\":" << cycle << ",\"run_time_s\":" << recycle_solo::wall_now() - run_t0;
      log_.write("run_end", f.str());
      RCLCPP_INFO(logger(), "회차 %s 끝: %s (%d 개 넣음)", log_.id().c_str(), outcome.c_str(), picked);
    }
    if (armAlive()) {
      moveArm(carry_pose_);
    }
    // 12-13 사용자: 미션이 끝나거나(성공·보류·실패) 중단되면 출발한 홈으로 돌아온다. Ctrl+C·드라이버 끊김·위치 잃음은
    // 그 자리에서 멈춤 그대로 (안전 정지) — 그때는 bash ~/lv3.sh stop 이 홈으로 보낸다
    if (return_home_ && !driverStopped() && !lost_) {
      RCLCPP_INFO(logger(), "홈으로 복귀: (%.2f, %.2f) %.0f°", home_x_, home_y_, home_yaw_ * 180.0 / M_PI);
      const bool home = navigate(home_x_, home_y_, home_yaw_);
      stopNow();
      RCLCPP_INFO(logger(), "홈 복귀 %s", home ? "도착" : "실패 (그 자리에서 멈춤)");
    }
    kill(depth_pid_, SIGINT);
    waitpid(depth_pid_, nullptr, 0);
    return ok;
  }

private:
  rclcpp::Logger logger() const {return robot_.get_logger();}

  // 팔 드라이버가 살아 있는가: /joint_states 가 1 초 안에 왔고 관절 값이 범위 안.
  // 12-08: 캔을 쥐고 운반 자세로 가다 OpenCR 이 관절 값을 0 (joint1 -π) 으로 내보내 Pi 가 팔·그리퍼 컨트롤러를 끄고
  // 토크를 내렸는데, 미션은 모르고 스캔·팔 명령을 계속 보냈다. 이때는 로봇 드라이버를 다시 켜야 한다
  bool armAlive()
  {
    if (driver_dead_) {
      return false;
    }
    const double age = arm_.jointStateAge();
    const auto joints = arm_.armPosition();
    const bool in_range = joints && std::abs((*joints)[0]) < 2.83;  // joint1 한계 ±2.83 rad
    if (age < 1.0 && in_range) {
      return true;
    }
    RCLCPP_ERROR(
      logger(), "팔 드라이버가 멈춤 (/joint_states %s, joint1 %s) — 미션 중단. 로봇 드라이버(robot_up.sh)를 다시 켜야 함",
      std::isfinite(age) ? (std::to_string(age).substr(0, 4) + " 초 전").c_str() : "못 받음",
      joints ? std::to_string((*joints)[0]).substr(0, 5).c_str() : "없음");
    return false;
  }

  // 미션 시작 때 그리퍼를 조금 닫았다 벌려 보고 실제로 따라오는지 본다.
  // 12-10 11 회차: 손으로 한계 밖까지 벌어진 채 드라이버를 켜서 그리퍼 제어만 꺼졌는데, 미션은 모르고 집으러 갔다
  bool gripperWorks()
  {
    for (int i = 0; i < 50 && rclcpp::ok() && !arm_.gripperPosition(); ++i) {  // 첫 /joint_states 를 5 초까지 기다린다
      std::this_thread::sleep_for(100ms);
    }
    for (const double target : {0.0, gripper_open_}) {
      arm_.moveGripper(target);
      std::this_thread::sleep_for(300ms);
      const auto now = arm_.gripperPosition();
      if (!now || std::abs(*now - target) > 0.005) {
        RCLCPP_ERROR(
          logger(), "그리퍼가 안 움직임 (지금 %.4f, 목표 %.4f) — 미션 시작 안 함. 로봇 드라이버를 끄고 팔 힘이 빠지면 "
          "그리퍼를 손으로 반쯤 오므린 뒤 드라이버(robot_up.sh)를 다시 켤 것", now.value_or(NAN), target);
        return false;
      }
    }
    RCLCPP_INFO(logger(), "그리퍼 확인됨");
    return true;
  }

  // 주행 중 로봇 드라이버가 죽었는지. 한 번 죽었다고 보면 드라이버를 다시 켜도 이 미션은 더 움직이지 않는다.
  // 12-10 10 회차: 드라이버가 죽은 뒤 149 초 동안 막힘·후진을 되풀이했다. 그 사이 드라이버를 켰으면 갑자기 움직였을 것이다
  bool driverStopped()
  {
    if (!driver_dead_ && arm_.jointStateAge() > kDriverTimeout) {
      driver_dead_ = true;
      RCLCPP_ERROR(
        logger(), "로봇 드라이버가 멈춤 (/joint_states %.0f 초 넘게 안 옴) — 미션 중단. 로봇 드라이버(robot_up.sh)를 다시 켜야 함",
        kDriverTimeout);
      stopNow();
    }
    // 12-12: Ctrl+C 뒤에도 관측 지점 재시도가 직접 주행(0.27 m)을 한 번 더 보냈다 → 정지 요청도 멈춤으로 본다
    return driver_dead_ || g_stop_requested;
  }

  // Nav2 동작 결과를 seconds 까지 기다린다. 결과가 왔으면 true, 시간이 다 됐거나 드라이버가 죽었으면 false
  template<typename FutureT>
  bool waitResult(const FutureT & future, double seconds)
  {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
    while (future.wait_for(200ms) != std::future_status::ready) {
      if (driverStopped() || std::chrono::steady_clock::now() > deadline) {
        return false;
      }
    }
    return true;
  }

  // 지도 위 로봇 위치: 마지막 AMCL 값 + 그 뒤 odom 변화
  std::optional<RobotPose> robotPose(const tf2::TimePoint & time = tf2::TimePointZero)
  {
    const auto pose = tracker_->poseAt(time);
    if (!pose) {
      return std::nullopt;
    }
    return RobotPose{pose->x, pose->y, pose->yaw};
  }

  // 기억한 쓰레기 중 로봇에서 가장 가까운 것 (여러 번 실패한 자리는 뺀다)
  // 스캔에서 본 쓰레기로 기억(known_)을 갱신한다. scan_high 카메라는 로봇 앞 약 0.5 m 안 바닥을 못 보고 먼 물체는
  // 놓치기도 해서 (12-07 미션: 0.4 m 앞 캔, 0.35 m 옆 물체를 못 봐 미션이 끝남), 이번에 못 봤어도 확실히 보였어야 할
  // 거리·방향(seen_min_range~seen_max_range, 뒤쪽 제외)이 아니면 기억에 남긴다
  void updateKnown()
  {
    // 자세마다 찾은 장애물. 낮은 자세(scan_low)는 상자 아랫부분만 보여 장애물을 쓰레기 크기로 잡는다
    // (12-08 미션: 종이 상자를 scan_high 는 27 × 13 cm·높이 23 cm 장애물, scan_low 는 24 × 9 cm·높이 7 cm 쓰레기로 봄)
    // → 어느 자세에서든 장애물로 본 덩어리 가운데에서 (짧은 변 / 2 + obstacle_item_margin) 안의 쓰레기는 뺀다
    std::vector<std::pair<Item, double>> obstacles;  // 가운데, 반경
    for (const auto & pose : scan_now_) {
      try {
        for (const auto & object : YAML::LoadFile(objectsFile(pose))) {
          // 낮은 장애물은 쓰레기를 가리지 않는다: scan_high 가 누운 캔을 두 각도에서 어긋나게 겹쳐 25 × 10 cm·높이 12 cm
          // 장애물로 봤고, scan_low 는 16 × 8 cm 쓰레기로 제대로 봤는데 이 규칙에 걸려 버려졌다 (12-10 미션)
          // 상자처럼 진짜 큰 장애물(12-08: 높이 23 cm)만 쓰레기를 뺀다
          const double height = object["height"] ? object["height"].as<double>() : 1.0;
          if (object["kind"].as<std::string>() == "obstacle" && height >= obstacle_min_height_) {
            obstacles.push_back(
              {Item{object["x"].as<double>(), object["y"].as<double>()},
                0.5 * object["width"].as<double>() + obstacle_item_margin_});
          }
        }
      } catch (const YAML::Exception &) {
      }
    }
    // 자세마다 찾은 쓰레기를 합친다 (0.15 m 안이면 같은 것)
    std::vector<Item> seen;
    for (const auto & pose : scan_now_) {
      try {
        for (const auto & object : YAML::LoadFile(objectsFile(pose))) {
          if (object["kind"].as<std::string>() != "item") {
            continue;
          }
          const Item item{object["x"].as<double>(), object["y"].as<double>()};
          const auto inside = std::find_if(obstacles.begin(), obstacles.end(), [&](const auto & o) {
              return std::hypot(o.first.x - item.x, o.first.y - item.y) < o.second;
            });
          if (inside != obstacles.end()) {
            RCLCPP_INFO(
              logger(), "  (%.2f, %.2f) 는 장애물 (%.2f, %.2f) 자리 → 쓰레기로 안 봄", item.x, item.y, inside->first.x,
              inside->first.y);
            continue;
          }
          if (std::none_of(seen.begin(), seen.end(), [&](const Item & s) {
              return std::hypot(s.x - item.x, s.y - item.y) < 0.15;
            }))
          {
            seen.push_back(item);
          }
        }
      } catch (const YAML::Exception & e) {
        RCLCPP_ERROR(logger(), "%s 을 못 읽음: %s", objectsFile(pose).c_str(), e.what());
      }
    }
    const auto robot = robotPose();
    std::vector<Item> known = seen;
    for (const auto & old : known_) {
      bool again = false;
      for (const auto & s : seen) {
        again = again || std::hypot(s.x - old.x, s.y - old.y) < 0.15;
      }
      if (again) {
        continue;
      }
      bool should_see = false;
      if (robot) {
        const double d = std::hypot(old.x - robot->x, old.y - robot->y);
        const double bearing = std::remainder(std::atan2(old.y - robot->y, old.x - robot->x) - robot->yaw, 2 * M_PI);
        should_see = d > seen_min_range_ && d < seen_max_range_ && std::abs(bearing) < 130.0 * M_PI / 180.0;
      }
      if (should_see) {
        RCLCPP_INFO(logger(), "  (%.2f, %.2f) 는 보였어야 할 자리인데 없음 → 기억에서 뺌", old.x, old.y);
      } else {
        RCLCPP_INFO(logger(), "  (%.2f, %.2f) 는 이번 스캔에서 안 보이는 자리 → 기억에 남김", old.x, old.y);
        known.push_back(old);
      }
    }
    {
      std::lock_guard<std::mutex> lock(items_mutex_);
      known_ = known;
      target_.reset();
    }
    clearItemsLayer();  // 이번 스캔에 없어진 자리를 지운다
    RCLCPP_INFO(logger(), "기억한 쓰레기 %zu 개 (이번 스캔 %zu 개)", known_.size(), seen.size());
  }

  std::string objectsFile(const std::string & scan_pose) const {return data_ + "/objects_" + scan_pose + ".yaml";}

  // 집어서 넣은 쓰레기는 기억에서 뺀다
  void forget(const Item & item)
  {
    {
      std::lock_guard<std::mutex> lock(items_mutex_);
      std::erase_if(known_, [&](const Item & k) {return std::hypot(k.x - item.x, k.y - item.y) < 0.15;});
      target_.reset();
    }
    clearItemsLayer();
  }

  // 장애물로 쓸 쓰레기 목록: 물체마다 위치 하나. 깊이로 잰 위치(known_)가 있으면 그것만, 그 0.3 m 안의 Lens-0 기록은 버림
  // (12-13 01:27: 같은 페트가 깊이 (-0.85, 0.48)·Lens (-0.76, 0.52) 두 점으로 들어가 Lens 쪽 복사본이 긴 축 접근 자리를
  // 0.29 m 로 막아 Nav2 가 못 감). items_mutex_ 를 잡은 채 부른다
  // 수거함 입구 가운데 (bins.yaml, 지도). 못 읽으면 빈 목록
  std::vector<Item> binFronts() const
  {
    std::vector<Item> out;
    try {
      for (const auto & kv : YAML::LoadFile(data_ + "/bins.yaml")) {
        out.push_back(Item{kv.second[0].as<double>(), kv.second[1].as<double>()});
      }
    } catch (const std::exception &) {
    }
    return out;
  }

  std::vector<Item> oneItemPerObject() const
  {
    return recycle_solo::target::oneItemPerObject(known_, seen_obstacles_, vlm_items_, vlm_dups_);
  }


  // 기억한 쓰레기(집으러 가는 대상 빼고)를 지도 좌표 점구름으로. 쓰레기마다 반지름 4 cm 원판
  void publishItems()
  {
    const auto robot = robotPose();
    std::vector<Item> items, known_items;
    size_t ignored = 0;  // 로봇 가까이 있어 뺀 쓰레기 수
    {
      std::lock_guard<std::mutex> lock(items_mutex_);
      // 12-12 사용자: 쓰레기를 자꾸 치고 감 → 깊이로 잰 쓰레기뿐 아니라 Lens-0 만 본 대상(깊이 덩어리 없음)도 장애물로
      const std::vector<Item> all = oneItemPerObject();
      known_items = all;
      // 12-12 23:33 pa3: 집으러 가는 대상을 costmap 에서 빼서 Nav2 가 반대편 접근 자리로 가는 길을 그 페트 위로 짜
      // 9 cm 옆을 지나며 들이받았다 → 대상도 장애물로 둔다. 접근 자리는 대상에서 approach_distance 떨어져 있어 갈 수 있고,
      // 마지막 맞춤(align_node)은 costmap 을 안 쓴다. 로봇 바로 옆(차체 안)만 빼서 출발이 막히지 않게 한다
      for (const auto & k : all) {
        if (robot && std::hypot(k.x - robot->x, k.y - robot->y) < items_ignore_radius_) {
          ++ignored;
          continue;
        }
        items.push_back(k);
      }
    }
    // 12-13 22:33 사용자: 페트 수거함을 밀치며 캔으로 감. 수거함(높이 15 cm)은 라이다(약 13~14.5 cm)에 거의 안 보여
    // costmap 에 없다 → 수거함 몸통도 같은 층에 장애물로 찍는다. 넣는 중이거나 로봇이 그 태그 0.45 m 안이면 뺀다 (넣기·출발이 막히지 않게)
    std::vector<std::pair<double, double>> bins;
    std::string bins_key;
    // 12-14 01:37: 넣는 동안 수거함 셋을 다 빼서 종이팩 넣을 자리가 페트·종이팩 수거함 사이(틈 0.28 m, 차체 0.32 m)로 잡히고
    // Nav2 도 옆 수거함을 몰라 그 사이에서 돌다 끼임 → 넣는 동안에는 지금 넣을 수거함만 뺀다
    {
      try {
        for (const auto & b : YAML::LoadFile(data_ + "/bins.yaml")) {
          const double tx = b.second[0].as<double>(), ty = b.second[1].as<double>();
          if (in_drop_ && std::hypot(tx - tag_x_, ty - tag_y_) < 0.05) {
            continue;
          }
          // (12-14 02:43: 로봇 0.45 m 안 수거함을 빼던 규칙 때문에 넣은 직후 바로 앞 수거함을 모르고 제자리 회전하다 침 → 뺌)
          bins.emplace_back(tx, ty);
          bins_key += b.first.as<std::string>();
        }
      } catch (const YAML::Exception &) {
      }
    }
    // scan_items_layer 는 지우지 않으므로, 뺀 쓰레기·수거함이 생기거나 달라지면 그 층을 비운다 (이 발행으로 남은 것만 다시 찍힘).
    // 타이머 안이라 응답을 기다리지 않는다
    // 동적 장애물: 차체 dynamic_range 안 라이다 점 중 지도 벽·수거함(태그 0.35 m)·기억한 쓰레기(0.30 m) 가 아닌 것.
    // 넣는 중에는 안 본다 (수거함 앞 접근은 그대로). 4 cm 칸으로 묶어 칸이 바뀔 때만 층을 비운다
    // 12-14 11:56: 페트를 들고 수거함으로 가다 종이팩을 밀었는데(쥔 동안 손목 탐지 꺼짐) 넣은 뒤 스캔 없이 종이팩 옛 자리로 가서
    // 빙빙 돎 → 차체가 기억한 쓰레기(집으러 가는 대상 빼고) 위를 지나가면 밀린 것으로 보고 다음 대상 전에 다시 스캔
    if (robot) {
      std::optional<Item> target;
      {
        std::lock_guard<std::mutex> lock(items_mutex_);
        target = target_;
      }
      const double c = std::cos(robot->yaw), s = std::sin(robot->yaw);
      for (const auto & k : known_items) {
        if (target && std::hypot(target->x - k.x, target->y - k.y) < 0.30) {
          continue;
        }
        const double dx = k.x - robot->x, dy = k.y - robot->y;
        if (rectDistance(c * dx + s * dy, -s * dx + c * dy) < 0.01) {
          {
            std::lock_guard<std::mutex> lock(items_mutex_);
            if (std::none_of(pushed_.begin(), pushed_.end(), [&](const Item & q) {return std::hypot(q.x - k.x, q.y - k.y) < 0.05;})) {
              pushed_.push_back(k);  // 메인 루프가 다음 대상 고르기 전에 이 옛 좌표를 기억에서 지움
              RCLCPP_WARN(logger(), "  기억한 쓰레기 (%.2f, %.2f) 위를 차체가 지나감 — 밀렸으니 옛 좌표는 지우고 다음 대상 전에 다시 스캔", k.x, k.y);
            }
          }
          memory_stale_ = true;
        }
      }
    }
    std::set<std::pair<int, int>> dynamic_cells;
    if (dynamic_margin_ > 0.0 && !in_drop_ && robot && matcher_.loaded()) {
      std::vector<std::pair<double, double>> base;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (std::chrono::steady_clock::now() - scan_time_ < 500ms) {
          base = scan_base_points_;
        }
      }
      const auto fronts = binFronts();
      const double c = std::cos(robot->yaw), s = std::sin(robot->yaw);
      for (const auto & [bx, by] : base) {
        const double body = rectDistance(bx, by);
        if (body <= kSelfMargin || body > dynamic_range_) {
          continue;
        }
        const Item p{robot->x + c * bx - s * by, robot->y + s * bx + c * by};
        if (matcher_.wallDistance(p.x, p.y) < dynamic_wall_gap_ || recycle_solo::target::nearBin(p, fronts) ||
          std::any_of(known_items.begin(), known_items.end(), [&](const Item & k) {
            return std::hypot(k.x - p.x, k.y - p.y) < 0.30;  // Lens 위치가 실제와 23 cm 어긋난 적 있음 (07:06 종이팩)
          }))
        {
          continue;
        }
        dynamic_cells.emplace(static_cast<int>(std::lround(p.x / 0.04)), static_cast<int>(std::lround(p.y / 0.04)));
      }
    }
    if (static_cast<int>(dynamic_cells.size()) < dynamic_min_cells_) {
      dynamic_cells.clear();  // 한두 칸은 지도와 어긋난 벽·잡음
    }
    std::string dynamic_key;
    for (const auto & [u, v] : dynamic_cells) {
      dynamic_key += std::to_string(u) + ',' + std::to_string(v) + ';';
    }
    if (!dynamic_cells.empty() && last_dynamic_key_.empty()) {
      RCLCPP_INFO(logger(), "  동적 장애물 %zu 칸 — 둘레 %.2f m 여유를 costmap 에 더함", dynamic_cells.size(), dynamic_margin_);
    }
    if (ignored != last_ignored_items_ || bins_key != last_bins_key_ || dynamic_key != last_dynamic_key_) {
      last_ignored_items_ = ignored;
      last_bins_key_ = bins_key;
      last_dynamic_key_ = dynamic_key;
      if (ignored > 0) {
        RCLCPP_INFO(logger(), "  로봇 %.2f m 안의 기억한 쓰레기 %zu 개는 costmap 에서 뺌", items_ignore_radius_, ignored);
      }
      for (const auto & client : {clear_global_, clear_local_}) {
        if (client->service_is_ready()) {
          auto request = std::make_shared<nav2_msgs::srv::ClearCostmapExceptRegion::Request>();
          request->reset_distance = 0.0;
          request->plugins = {"scan_items_layer"};
          client->async_send_request(request);
        }
      }
    }
    std::vector<std::pair<double, double>> points;
    // 12-11: 반경 0.045 → 0.08. 팽창을 0.32 로 줄인 뒤 재스캔 자리로 가다 누운 캔(길이 12 cm)을 차체 모서리로 쳤다
    for (const auto & item : items) {
      for (double dx = -0.08; dx <= 0.08 + 1e-9; dx += 0.02) {
        for (double dy = -0.08; dy <= 0.08 + 1e-9; dy += 0.02) {
          if (std::hypot(dx, dy) <= 0.085) {
            points.emplace_back(item.x + dx, item.y + dy);
          }
        }
      }
    }
    {
      const double ax = -std::cos(bin_approach_), ay = -std::sin(bin_approach_);  // 태그 → 경기장 쪽 (binClear 와 같게)
      for (const auto & [tx, ty] : bins) {
        for (double u = 0.0; u <= bin_depth_ + 1e-9; u += 0.04) {
          for (double v = -bin_half_width_; v <= bin_half_width_ + 1e-9; v += 0.04) {
            points.emplace_back(tx + u * ax - v * ay, ty + u * ay + v * ax);
          }
        }
      }
    }
    for (const auto & [u, v] : dynamic_cells) {
      const double cx = u * 0.04, cy = v * 0.04;
      for (double dx = -dynamic_margin_; dx <= dynamic_margin_ + 1e-9; dx += 0.02) {
        for (double dy = -dynamic_margin_; dy <= dynamic_margin_ + 1e-9; dy += 0.02) {
          if (std::hypot(dx, dy) <= dynamic_margin_ + 0.005) {
            points.emplace_back(cx + dx, cy + dy);
          }
        }
      }
    }
    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header.frame_id = "map";
    cloud.header.stamp = local_.now();
    sensor_msgs::PointCloud2Modifier modifier(cloud);
    modifier.setPointCloud2FieldsByString(1, "xyz");
    modifier.resize(points.size());
    sensor_msgs::PointCloud2Iterator<float> x(cloud, "x"), y(cloud, "y"), z(cloud, "z");
    for (const auto & [px, py] : points) {
      *x = static_cast<float>(px);
      *y = static_cast<float>(py);
      *z = 0.05f;
      ++x, ++y, ++z;
    }
    items_cloud_pub_->publish(cloud);
  }

  // scan_items_layer 는 지우지 않으므로 기억이 바뀌면 그 층만 비운다 (다음 1 초 발행으로 남은 쓰레기가 다시 찍힘)
  void clearItemsLayer()
  {
    clearLayers("scan_items_layer", "scan_items_layer");
  }

  // 라이다 장애물 층을 비운다 (층 이름이 global 은 obstacle_layer, local 은 voxel_layer). 지도 벽은 남는다
  void clearLidarLayers()
  {
    clearLayers("obstacle_layer", "voxel_layer");
  }

  // global·local costmap 에서 한 층씩 비운다
  void clearLayers(const std::string & global_layer, const std::string & local_layer)
  {
    for (const auto & [client, layer] : {std::pair(clear_global_, global_layer), std::pair(clear_local_, local_layer)}) {
      if (!client->wait_for_service(1s)) {
        RCLCPP_WARN(logger(), "  costmap 지우기 서비스 없음: %s", client->get_service_name());
        continue;
      }
      auto request = std::make_shared<nav2_msgs::srv::ClearCostmapExceptRegion::Request>();
      request->reset_distance = 0.0;
      request->plugins = {layer};
      client->async_send_request(request).wait_for(2s);
    }
  }

  // 실패 한도 안의 기억한 쓰레기(깊이)나 Lens-0 대상이 남았나 (스캔 없이 고를 수 있나)
  // 방금 실패한 자리(failure_radius 안) 말고 집을 수 있는 대상이 남았나
  bool haveOtherTarget(const Item & skip)
  {
    const auto other = [&](const Item & it) {
        if (std::hypot(it.x - skip.x, it.y - skip.y) < failure_radius_) {
          return false;
        }
        int failed = 0;
        for (const auto & f : failures_) {
          failed += std::hypot(f.x - it.x, f.y - it.y) < failure_radius_;
        }
        return failed < max_failures_;
      };
    std::lock_guard<std::mutex> lock(items_mutex_);
    const bool vlm_only = !command_.empty() && vlm_check_ && !requested_.empty();
    return std::any_of(vlm_items_.begin(), vlm_items_.end(), other) ||
           (!vlm_only && std::any_of(known_.begin(), known_.end(), other));
  }

  bool haveKnownTarget()
  {
    const auto usable = [&](const Item & it) {
        int failed = 0;
        for (const auto & f : failures_) {
          failed += std::hypot(f.x - it.x, f.y - it.y) < failure_radius_;
        }
        return failed < max_failures_;
      };
    std::lock_guard<std::mutex> lock(items_mutex_);
    const bool vlm_only = !command_.empty() && vlm_check_ && !requested_.empty();  // 종류를 정한 지시는 VLM 대상만
    return std::any_of(vlm_items_.begin(), vlm_items_.end(), usable) ||
           (!vlm_only && std::any_of(known_.begin(), known_.end(), usable));
  }

  std::optional<Item> nearestItem()
  {
    const auto robot = robotPose();
    if (!robot) {
      RCLCPP_ERROR(logger(), "/amcl_pose 없음");
      return std::nullopt;
    }
    std::optional<Item> best;
    double best_distance = 0.0;
    for (const auto & item : known_) {
      int failed = 0;
      for (const auto & f : failures_) {
        failed += std::hypot(f.x - item.x, f.y - item.y) < failure_radius_;
      }
      if (failed >= max_failures_) {
        RCLCPP_WARN(logger(), "(%.2f, %.2f) 는 %d 번 실패해서 건너뜀", item.x, item.y, failed);
        continue;
      }
      // 가까운 것부터 고르되, 둘레가 막힌 쓰레기(벽 옆·다른 물체와 붙음)는 뒤로 미룬다.
      // 트인 것을 먼저 집으면 붙어 있던 것도 떨어지고, 벽 옆 것은 마지막에 한 번만 시도한다 (12-11 사용자 요청)
      const auto spots = approachSpots(item, std::atan2(item.y - robot->y, item.x - robot->x));
      const double crowd = spots.empty() ? 100.0 : spots.front().score;
      // 한 번 실패한 쓰레기도 뒤로 미룬다: 같은 자리·방향으로 곧바로 다시 가서 같은 이유로 또 실패했다
      // (12-11 미션: 벽 옆 누운 쓰레기에 연달아 두 번, 1 분). 다른 걸 다 집은 뒤에 마지막으로 다시 해 본다
      const double distance = std::hypot(item.x - robot->x, item.y - robot->y) + crowded_penalty_ * crowd / 100.0 +
        failed_penalty_ * failed;
      if (!best || distance < best_distance) {
        best = item;
        best_distance = distance;
      }
    }
    return best;
  }

  // 물체 앞으로 가서 맞추고 집는다. 성공하면 종류 (can, pet, carton)
  // 멀리서 잰 쓰레기 위치는 수십 cm 틀릴 수 있다. 집으러 가는 쓰레기는 장애물에서 빼므로, 틀린 위치를 믿고 가다
  // 실제 캔을 치고 지나갔다 (12-08 미션: 1.9 m 밖 scan_high 로 잰 캔). 그래서 멀면 먼저 refine_standoff 앞까지
  // (쓰레기를 장애물로 둔 채) 가서 앞 ±30° 만 다시 스캔하고, refine_match 안의 가장 가까운 쓰레기로 위치를 바꾼다.
  // 다시 재 보니 없으면 false (이번 집기는 실패로 센다)
  bool refineItem(Item & item)
  {
    const auto robot = robotPose();
    if (!robot || std::hypot(item.x - robot->x, item.y - robot->y) < refine_distance_) {
      return true;
    }
    RCLCPP_INFO(logger(), "===== 쓰레기 (%.2f, %.2f) 가 멀어 %.2f m 앞에서 다시 잼 =====", item.x, item.y, refine_standoff_);
    if (!moveArm(carry_pose_)) {
      return false;
    }
    const double base = std::atan2(item.y - robot->y, item.x - robot->x);
    bool arrived = false;
    int tries = 0;
    for (const double offset_deg : {0.0, 30.0, -30.0, 60.0, -60.0}) {
      if (tries >= 2) {
        break;
      }
      const double heading = base + offset_deg * M_PI / 180.0;
      const double gx = item.x - refine_standoff_ * std::cos(heading);
      const double gy = item.y - refine_standoff_ * std::sin(heading);
      if (!footprintCost(gx, gy, heading) || spotBlocked(gx, gy, heading)) {
        continue;
      }
      ++tries;
      if (navigate(gx, gy, heading, 60.0)) {
        arrived = true;
        break;
      }
    }
    if (!arrived) {
      RCLCPP_WARN(logger(), "  다시 잴 자리로 못 감 — 스캔 위치 그대로 집으러 감");
      return true;
    }
    const std::string file = data_ + "/objects_refine.yaml";
    std::remove(file.c_str());
    // Lens-0 대상이면 다시 재는 동안 팀 ACT 서버의 Lens-0 탐지도 모은다 (가까이서 본 종류·위치)
    const bool lens_target = !lens_class_.empty() && vlm_source_ == "server";
    const std::string watch_out = (log_.dir().empty() ? data_ + "/debug" : log_.dir()) + "/vlm_watch_refine.json";
    pid_t watch_pid = -1;
    if (lens_target) {
      std::remove(watch_out.c_str());
      watch_pid = fork();
      if (watch_pid == 0) {
        setpgid(0, 0);
        execl(vlm_watch_script_.c_str(), vlm_watch_script_.c_str(), watch_out.c_str(), static_cast<char *>(nullptr));
        std::_Exit(127);
      }
      std::this_thread::sleep_for(1500ms);  // 서버가 'Search 중' 을 받을 때까지
    }
    const auto stop_watch = [&]() {
        if (watch_pid > 0) {
          std::this_thread::sleep_for(2000ms);  // 마지막 각도의 탐지까지
          kill(watch_pid, SIGINT);
          waitpid(watch_pid, nullptr, 0);
          watch_pid = -1;
        }
      };
    if (!runCommand(
        "ros2 run recycle_solo arena_scan_node --ros-args -p show:=false -p scan_pose:=" + refine_scan_pose_ +
        " -p objects_file:=" + file + " -p sweep_min_deg:=-30.0 -p sweep_max_deg:=30.0 -p return_to_base:=false" +
        " -p arm_speed:=" + std::to_string(scan_arm_speed_) +
        // 다시 볼 때도 요청 종류가 사진 위쪽 끝에 잘리면 그 각도를 높은 자세로 한 번 더
        (lens_target ? " -p recheck_class:=" + lens_class_ : std::string())))
    {
      stop_watch();
      RCLCPP_WARN(logger(), "  다시 재는 스캔 실패 — 스캔 위치 그대로 집으러 감");
      return true;
    }
    stop_watch();
    std::optional<Item> lens_hit;  // 가까이서 Lens-0 가 같은 종류로 본 자리 (지도)
    if (lens_target) {
      for (const auto & [p, cls] : readLensWatch(watch_out)) {
        const double d = std::hypot(p.x - item.x, p.y - item.y);
        if (cls == lens_class_ && d < 0.6 && (!lens_hit || d < std::hypot(lens_hit->x - item.x, lens_hit->y - item.y))) {
          lens_hit = p;
        }
      }
      if (lens_hit) {
        RCLCPP_INFO(logger(), "  가까이서 Lens-0 가 %s 를 다시 찾음: (%.2f, %.2f) → (%.2f, %.2f)", lens_class_.c_str(),
          item.x, item.y, lens_hit->x, lens_hit->y);
      } else {
        // 12-13 00:49: Lens-0 가 짧은 스캔(3 장) 동안 페트를 다시 못 봐 버렸는데 깊이 덩어리는 그 자리에 있었다 →
        // 깊이로 대상 근처(refine_match)에 있으면 진행, 둘 다 없을 때만 버린다 (아래 best 없음 → false)
        RCLCPP_INFO(logger(), "  가까이서 Lens-0 가 %s 를 다시 못 봄 — 깊이 덩어리로 확인", lens_class_.c_str());
      }
    }
    const Item anchor = lens_hit ? *lens_hit : item;  // 깊이 덩어리는 이 자리 근처에서 찾는다
    const double match = lens_hit ? 0.15 : refine_match_;
    std::optional<Item> best;
    try {
      for (const auto & object : YAML::LoadFile(file)) {
        if (object["kind"].as<std::string>() != "item") {
          continue;
        }
        const Item found{object["x"].as<double>(), object["y"].as<double>()};
        const double d = std::hypot(found.x - anchor.x, found.y - anchor.y);
        if (d < match && (!best || d < std::hypot(best->x - anchor.x, best->y - anchor.y))) {
          best = found;
        }
      }
    } catch (const YAML::Exception & e) {
      RCLCPP_ERROR(logger(), "%s 을 못 읽음: %s", file.c_str(), e.what());
      return true;
    }
    if (!best && lens_hit) {
      best = lens_hit;  // 깊이 덩어리가 없으면(투명 페트 등) 가까이서 본 Lens-0 위치
    }
    if (!best) {
      RCLCPP_WARN(logger(), "  다시 재 보니 %.2f m 안에 쓰레기 없음", refine_match_);
      return false;
    }
    RCLCPP_INFO(
      logger(), "  다시 잼: (%.2f, %.2f) → (%.2f, %.2f), %.0f cm 차이", item.x, item.y, best->x, best->y,
      100 * std::hypot(best->x - item.x, best->y - item.y));
    {
      std::lock_guard<std::mutex> lock(items_mutex_);
      for (auto & k : known_) {
        if (std::hypot(k.x - item.x, k.y - item.y) < 0.15) {
          k = *best;
        }
      }
    }
    if (lens_target) {  // 고른 Lens-0 대상 자리도 고친다 (실패·성공 기록이 같은 자리에 붙게)
      std::lock_guard<std::mutex> lock(items_mutex_);
      if (vlm_pick_index_ >= 0 && vlm_pick_index_ < static_cast<int>(vlm_items_.size())) {
        vlm_items_[vlm_pick_index_] = *best;
      }
    }
    item = *best;
    clearItemsLayer();
    return true;
  }

  std::optional<std::string> pickAt(const Item & item)
  {
    const auto robot = robotPose();
    if (!robot) {
      return std::nullopt;
    }
    RCLCPP_INFO(logger(), "===== 쓰레기 (%.2f, %.2f) 집으러 =====", item.x, item.y);
    {
      std::lock_guard<std::mutex> lock(items_mutex_);
      target_ = item;  // 집으러 가는 대상 (12-12: costmap 에는 장애물로 남김)
    }
    clearItemsLayer();
    if (!moveArm(carry_pose_)) {
      return std::nullopt;
    }
    // 물체가 앞 ±20°, approach_distance ±0.12 m 안이면 그 자리에서 멈춘다. 나머지는 align_node 가 맞춘다 (max_offset 0.25).
    // Nav2 는 목표 옆 10 cm 에서 옆으로 못 옮겨 100 초 넘게 멈춰 있었다 (12-08 미션)
    // 맞춤이 막혔던 자리들 (12-13 01:38: 다시 가기가 세 번 모두 같은 자리 (-1.45~-1.48, -0.07) 로 가 같은 곳에서 또 막혔고,
    // 같은 캔을 다시 집으러 가서도 같은 자리에서 세 번 더). 같은 물체(0.2 m 안)에 대해서는 다음 집기 시도까지 기억한다
    std::vector<Item> & tried_spots = [&]() -> std::vector<Item> & {
        if (!tried_for_ || std::hypot(tried_for_->x - item.x, tried_for_->y - item.y) >= 0.2) {
          tried_for_ = item;
          tried_spots_.clear();
        }
        return tried_spots_;
      }();
    const auto near_tried = [&](double x, double y) {
        return std::any_of(tried_spots.begin(), tried_spots.end(),
                 [&](const Item & t) {return std::hypot(t.x - x, t.y - y) < 0.15;});
      };
    const auto close_to_item = [&]() {
        const auto now = robotPose();
        if (!now || near_tried(now->x, now->y)) {
          return false;
        }
        const double d = std::hypot(item.x - now->x, item.y - now->y);
        const double bearing = std::remainder(std::atan2(item.y - now->y, item.x - now->x) - now->yaw, 2 * M_PI);
        // 12-12 22:50 pa3: 출발 구석에서 물체까지 0.30 m 라 바로 멈췄는데 벽 옆이라 맞춤이 못 돌아 첫 집기 실패
        // → 그 자리에서 ±grasp_turn 돌아도 차체가 grasp_room 안으로 안 닿을 때만 여기서 멈춘다. 아니면 계획한 접근 자리까지 간다
        return std::abs(d - approach_distance_) < 0.12 && std::abs(bearing) < 20.0 * M_PI / 180.0 &&
               roomToTurn(grasp_turn_, grasp_room_);
      };
    // 물체 앞 자리를 30° 씩 돌려 가며, 차체가 벽·장애물에 닿는 자리(Nav2 costmap·라이다)는 가 보지 않고 건너뛴다.
    // 12-08 미션: 벽에서 12 cm 인 물체의 벽 쪽 자리(지도 밖)로 60 초씩 세 번 가려다 실패했다
    // avoid: 이 자리에서 0.10 m 안은 고르지 않는다 (맞춤이 막혔던 자리로 되돌아가지 않게)
    const auto go_to_item = [&](const std::optional<RobotPose> & avoid) {
        const auto from = robotPose();
        if (!from) {
          return false;
        }
        // 물체 둘레 12 방향 자리 중 차체가 들어갈 수 있는 곳을 트인 순서(costmap 비용 낮은 순)로 시도한다.
        // 12-11 미션: 로봇 쪽 방향부터 고르니 벽 옆 물체에 벽과 나란히 다가가 차체 앞 모서리가 벽에 걸렸고,
        // 맞춤 회전이 막히거나 팔을 멀리 뻗다 물체를 놓쳤다. 비용이 비슷하면 지금 로봇 쪽 방향을 먼저 (덜 돌아감)
        const double base = std::atan2(item.y - from->y, item.x - from->x);
        int tries = 0;
        for (const auto & spot : approachSpots(item, base)) {
          if (tries >= 3) {
            break;
          }
          const double heading = spot.heading;
          const double gx = spot.x, gy = spot.y;
          if ((avoid && std::hypot(gx - avoid->x, gy - avoid->y) < 0.10) || near_tried(gx, gy)) {
            continue;
          }
          ++tries;
          if (navigate(gx, gy, heading, 60.0, close_to_item) || close_to_item() || turnToItem(item, close_to_item)) {
            return true;
          }
        }
        return false;
      };
    const bool arrived = go_to_item(std::nullopt);
    if (!arrived) {
      RCLCPP_WARN(logger(), "물체 앞으로 못 감");
      no_spot_ = true;
      return std::nullopt;
    }
    // 맞춤 + 종류 + 집기. 물체가 집기 자리에서 0.15 m 보다 멀 수 있어 한도를 넓힌다.
    // act 면 align_node 는 맞춤·종류까지만 하고, 집기는 Lens-0 + ACT 에 맡긴다.
    // act 여도 누운 물체의 긴 축은 꼭 맞춘다 (bearing_only 안 씀): 손목 회전이 없어 ACT 는 joint1 을 몇 도만 돌리므로
    // 가로로 누운 물체를 세로로 못 바꾼다. 그리퍼는 긴 축이 정면과 나란해야 짧은 폭을 쥔다 (12-10 사용자 지적)
    const bool use_act = pick_method_ == "act";
    // 종류를 정한 지시면 집기 전에 종류부터 본다 (맞춤만 → 종류가 맞으면 그때 집기). 지시가 없으면 예전 그대로
    const bool check_class = !command_.empty() && !requested_.empty();
    const std::string align_command =
      std::string("ros2 run recycle_solo align_node --ros-args -p pick:=") + (use_act || check_class ? "false" : "true") +
      " -p max_offset:=0.25" +

      // 종이팩은 모서리 쪽에서 집는다 (면이 정면이면 손가락 끝이 밀어냄, 12-13 사진 8 장)
      (lens_class_ == "carton" && corner_deg_ > 0.0 ? " -p corner_deg:=" + std::to_string(corner_deg_) : std::string()) +
      (align_yaw_tolerance_ > 0.0 ? " -p yaw_tolerance_deg:=" + std::to_string(align_yaw_tolerance_) : std::string());
    const auto load_material = [this]() {
        try {
          return YAML::LoadFile(data_ + "/last_pick.yaml")["material"].as<std::string>();
        } catch (const YAML::Exception &) {
          return std::string();
        }
      };
    std::remove((data_ + "/last_pick.yaml").c_str());
    const auto align_spot = robotPose();
    const auto pick_space = spaceNow();
    if (!lens_class_.empty() && use_act) {
      // Lens-0 이 고른 대상: 종류는 Lens-0 이 정했다. 12-12: 맞춤을 생략했더니 Lens 위치(멀리서 잰 값)가 틀려
      // 캔이 0.38 m·누운 채로 ACT 에 넘어가 "닿는 파지 자세 없음". 깊이 맞춤으로 거리·긴 축을 먼저 맞춘다
      // 12-12 사용자: 잡을 거리와 잡을 공간이 있을 때만 파지한다. 맞춤(align_node)이 끝나면 물체가 집는 자리
      // (세운 것 차체 앞 약 0.22 m, 누운 것 긴 축 정면)에 있고 돌 공간도 있었다는 뜻이다. 맞춤이 막히면 그 자리에서
      // ACT 를 하지 않고(22:50 0.261 m·22:31 0.38 m 옆에서 헛손질) 다른 접근 자리로 주행해서 다시 맞춘다
      approachAlongAxis(item);
      const auto align_here = [&]() {
          if (const auto at = robotPose()) {
            tried_spots.push_back(Item{at->x, at->y});  // 여기서 막히면 다음엔 이 자리 0.15 m 안은 안 고름
          }
          return runCommand(align_command);
        };
      bool aligned = align_here();
      // 12-14 01:58 사용자: 미션이 고른 페트를 집어야 함. 누운 투명 페트는 깊이에 거의 안 잡혀 깊이 맞춤이 0.17 m 옆 종이팩에 맞추고
      // ACT Lens 는 페트를 못 찾음 → 페트인데 깊이 맞춤이 실패했거나 페트가 아닌 물체에 맞췄으면, Lens 가 본 페트 쪽으로 돌아
      // pet_stand 까지 다가간 뒤 바로 ACT (멀면 actPick 이 여러 번 다가감). 세운 페트처럼 깊이 맞춤이 페트로 끝나면 예전 그대로
      const std::string first_class = load_material();
      // 12-14 07:38: Lens 가 종이팩을 pet 으로 봄 → 깊이 맞춤은 바로 그 종이팩(Lens 자리)에 잘 맞췄는데 이 규칙이 Lens 자리 쪽으로
      // 더 다가가 0.18 m (너무 가까움) → 물러남·다가감 반복하다 실패. 맞춰 선 물체(차체 앞 약 0.22 m)가 Lens 자리 0.15 m 안이면
      // 옆 물체가 아니라 같은 물체 → 그대로 ACT (종류가 다르면 아래에서 가까이 본 종류로 집음)
      // 기준: 07:38 같은 종이팩 0.150 m, 01:58 옆 종이팩 0.17 m → 사이 pet_same_spot (0.16 m)
      bool same_spot = false;
      if (const auto at = robotPose(); aligned && at && lens_class_ == "pet" && first_class != "pet") {
        const double gap = std::hypot(at->x + 0.22 * std::cos(at->yaw) - item.x, at->y + 0.22 * std::sin(at->yaw) - item.y);
        same_spot = gap < pet_same_spot_;
        RCLCPP_INFO(logger(), "  맞춰 선 %s 와 Lens pet 자리 %.3f m → %s", first_class.c_str(), gap,
          same_spot ? "같은 물체, 그 자리에서 집음" : "옆 물체, Lens 자리로 감");
      }
      const bool pet_by_lens = lens_class_ == "pet" &&
        (!aligned || (!first_class.empty() && first_class != "pet" && !same_spot));
      // 12-14 08:32: 같은 물체(캔)인데 스캔 Lens 의 'pet' 으로 ACT → "물체가 멂" 6 번(매번 3 cm 다가감) 뒤 can 으로 다시 하니
      // 너무 붙어 Gate 충돌 거부. 같은 물체면 처음부터 맞춤이 본 종류로 ACT (ACT 가 가까이 Lens 로 다시 확인함)
      if (same_spot && requested_.empty() && (first_class == "can" || first_class == "carton")) {  // 전부 수거일 때만
        RCLCPP_INFO(logger(), "  같은 물체를 가까이 보니 %s — 스캔의 pet 대신 %s 로 집음", first_class.c_str(), first_class.c_str());
        lens_class_ = first_class;
      }
      if (pet_by_lens) {
        RCLCPP_INFO(logger(), "Lens-0 대상 pet — 깊이 맞춤이 %s → Lens 위치 (%.2f, %.2f) 쪽으로 %.2f m 까지 다가감",
          aligned ? (first_class + " 에 맞춤").c_str() : "실패", item.x, item.y, pet_stand_);
        std::remove((data_ + "/last_pick.yaml").c_str());  // 옆 물체에 맞춘 종류를 남기지 않음
        if (const auto at = robotPose()) {
          const double turn = std::remainder(std::atan2(item.y - at->y, item.x - at->x) - at->yaw, 2 * M_PI);
          const double ahead = std::hypot(item.x - at->x, item.y - at->y) - pet_stand_;
          moveBody(turn, ahead > 0.01 ? ahead : 0.0, kDirectGoalFloor);
        }
      }
      aligned = aligned || pet_by_lens;
      for (int k = 0; !aligned && k < reapproach_tries_ && !driverStopped(); ++k) {
        RCLCPP_INFO(logger(), "  맞춤 실패 → 다른 접근 자리로 주행해서 다시 맞춤 (%d/%d)", k + 1, reapproach_tries_);
        if (!moveArm(carry_pose_) || !go_to_item(robotPose())) {
          RCLCPP_WARN(logger(), "  다른 접근 자리로 못 감 (막혔던 자리 %zu 곳 빼고)", tried_spots.size());
          break;
        }
        aligned = align_here();
      }
      if (!aligned) {
        RCLCPP_WARN(logger(), "  잡을 거리·공간이 나오는 자리를 못 찾음 — 파지 안 하고 실패로 둠");
        no_spot_ = true;
        logSpace("집기", pick_space, -1.0, "맞춤실패·ACT안함");
        return std::nullopt;
      }
      RCLCPP_INFO(logger(), "Lens-0 대상 %s — %s → ACT 로 집기", lens_class_.c_str(), pet_by_lens ? "Lens 위치로 다가감" : "깊이 맞춤 성공");
      // 12-13 사용자: 처음 정한 대상이 우선. 맞춰 선 물체가 다른 종류면(19:15 'pet' 대상 앞의 세운 종이팩) 지금 대상을
      // 끝낸 뒤 집도록 그 자리를 그 종류의 대상으로 넣어 둔다 (전부 수거일 때만)
      const std::string aligned_class = load_material();
      const auto here = robotPose();
      const std::string target_class = lens_class_;
      bool got = actPick(lens_class_);
      // 12-13 22:44: 스캔 Lens 가 종이팩을 pet 으로 봄 → 맞춤·ACT 가까이 본 Lens 둘 다 carton 인데 "종류 다름" 으로 안 집고 미룸.
      // 전부 수거에서 맞춰 선 물체가 대상 자리(0.15 m 안)면 같은 물체를 스캔이 잘못 본 것 → 가까이 본 종류로 바로 집는다
      // (대상과 다른 자리의 물체면 예전처럼 지금 대상을 끝낸 뒤 따로 집음, 19:15 페트 앞 종이팩)
      // 22:56: ACT Lens 가 'pet' 을 못 찾고 none 으로 끝나면 다른 종류를 알려 주지 않는다 → 맞춤(깊이 모양)이 본 종류로.
      // 다시 집을 때도 ACT 가 Lens 로 그 종류를 확인하므로 틀린 종류면 안 집는다
      const std::string close_class = !act_seen_class_.empty() ? act_seen_class_ :
        (aligned_class == "can" || aligned_class == "pet" || aligned_class == "carton" ? aligned_class : std::string());
      if (!got && requested_.empty() && !close_class.empty() && close_class != target_class && here) {
        const double fx = here->x + std::cos(here->yaw) * 0.22, fy = here->y + std::sin(here->yaw) * 0.22;
        // 12-14 07:55: 위에서 같은 물체로 본 것(same_spot, 0.156 m)을 여기 0.15 m 기준이 다시 다른 물체로 봐 안 집고 재탐색 → 같은 판단을 따름
        if (same_spot || std::hypot(item.x - fx, item.y - fy) < 0.15) {
          RCLCPP_INFO(logger(), "  대상 자리의 물체를 가까이 보니 %s (스캔은 %s) — 같은 물체라 %s 로 집음",
            close_class.c_str(), target_class.c_str(), close_class.c_str());
          std::string seen = close_class;
          got = actPick(seen);
          if (got) {
            lens_class_ = seen;  // 넣을 수거함도 가까이 본 종류로
          }
        }
      }
      std::string other = got ? std::string() : (aligned_class != target_class ? aligned_class : std::string());
      if (other.empty() && !act_seen_class_.empty() && act_seen_class_ != target_class) {
        other = act_seen_class_;
      }
      if (requested_.empty() && !other.empty() && here) {
        const Item spot{here->x + std::cos(here->yaw) * 0.22, here->y + std::sin(here->yaw) * 0.22};
        if (!(got && std::hypot(item.x - spot.x, item.y - spot.y) < 0.10)) {
          deferred_.emplace_back(spot, other);  // 지금 대상이 끝난 뒤(메인 루프 다음 바퀴) 대상 목록에 넣는다
          RCLCPP_INFO(logger(), "  앞에 맞춘 물체는 %s (대상은 %s) — 지금 대상을 끝낸 뒤 (%.2f, %.2f) 를 %s 로 집음",
            other.c_str(), target_class.c_str(), spot.x, spot.y, other.c_str());
        }
      }
      logSpace("집기", pick_space, -1.0, got ? "ACT성공" : "ACT실패");
      if (!got) {
        if (armAlive()) {arm_.moveGripper(gripper_open_);}
        if (!requested_.empty() && !act_seen_class_.empty() && act_seen_class_ != requested_) {
          // 12-12 23:13 pa3: 캔으로 알고 간 세운 페트에 두 번 찾아감 → 요청 종류가 아니면 이 자리를 그 종류로 기록하고
          // 다시 오지 않는다 (메인 루프가 wrong_class_ 로 실패 한도를 채우고 기억에서 뺌, Lens-0 대상에서도 뺌)
          RCLCPP_INFO(logger(), "  (%.2f, %.2f) 는 %s — 요청한 %s 가 아니라 다시 오지 않음", item.x, item.y,
            act_seen_class_.c_str(), requested_.c_str());
          log_.write("wrong_class", "\"at\":[" + std::to_string(item.x) + "," + std::to_string(item.y) +
            "],\"seen\":\"" + act_seen_class_ + "\"");
          wrong_class_ = true;
          std::lock_guard<std::mutex> items_lock(items_mutex_);
          if (vlm_pick_index_ >= 0 && vlm_pick_index_ < static_cast<int>(vlm_items_.size())) {
            vlm_items_.erase(vlm_items_.begin() + vlm_pick_index_);
            if (vlm_pick_index_ < static_cast<int>(vlm_classes_.size())) {
              vlm_classes_.erase(vlm_classes_.begin() + vlm_pick_index_);
            }
            vlm_pick_index_ = -1;
          }
        }
        return std::nullopt;
      }
      return lens_class_;
    }
    bool held = runCommand(align_command);
    std::string material = load_material();
    logSpace("집기", pick_space, -1.0,
      material == "not_seen" ? "안보임" : (held || !material.empty()) ? "맞춤성공" : "맞춤실패");
    // 물체 앞에 바로 섰는데 첫 측정부터 안 보이면 쓰레기가 그 자리에 없다 (밀려났거나 치워짐) → 기억에서 뺀다.
    // 벽에서 떼고 다시 맞출 때의 "안 보임"은 돌다가 화면 밖으로 나간 것일 수 있어 여기서만 본다
    not_seen_ = material == "not_seen";
    if (not_seen_) {
      RCLCPP_WARN(logger(), "물체 앞에 왔는데 안 보임 — 이 자리는 기억에서 뺌");
      return std::nullopt;
    }
    // 맞춤이 종류도 못 정하고 끝나면 (대개 "돌면 차체가 닿을 장애물" 로 회전 중단) 벽에서 떼고 한 번 더 맞춘다.
    // 12-09 미션: 벽·수거함 옆 4~5 cm 에서 시작한 맞춤이 7~11° 회전을 못 해 네 번 실패
    // 맞춤의 회전 검사는 차체 모서리(가운데에서 0.26 m) + 여유 4.5 cm 라 turn_clearance(0.30) 보다 넓게 본다.
    // 12-10 미션: 가운데에서 0.31 m 장애물에 회전이 막혔는데 0.30 기준으로는 "안 붙음" 이라 떼지 않고 그냥 실패,
    // 뒤 8 cm 장애물에 후진이 막힌 경우도 같았다 → 맞춤 실패 뒤에는 align_retry_clearance(0.38) 까지 뗀다
    if (!held && material.empty() && armAlive() && clearFromWalls("맞춤 실패", align_retry_clearance_)) {
      // 떼느라 100° 가까이 돌기도 해서 물체가 화면 밖에 있다 (12-10 미션: 바로 맞추다 "물체가 안 보임").
      // 그 자리에서 물체 쪽으로 돌거나, 안 되면 다른 자리로 다시 간다. 물체 앞이 아니면 엉뚱한 것을 집지 않게 포기한다
      if (moveArm(carry_pose_) &&
        (close_to_item() || turnToItem(item, close_to_item) || go_to_item(align_spot)) && close_to_item())
      {
        RCLCPP_INFO(logger(), "  벽에서 떼고 물체 앞에 다시 섬 → 맞춤 다시");
        std::remove((data_ + "/last_pick.yaml").c_str());
        held = runCommand(align_command);
        material = load_material();
        if (material == "not_seen") {  // 돌다가 화면 밖으로 나갔을 수 있어 기억에서 빼지 않고 실패로만 센다
          material.clear();
        }
      } else {
        RCLCPP_WARN(logger(), "  벽에서 뗀 뒤 물체 앞에 다시 못 섬 — 맞춤 포기");
      }
    }
    if (check_class && held && !material.empty() && material != "not_item" && material != requested_) {
      wrong_class_ = true;
      RCLCPP_WARN(logger(), "가까이 보니 %s — 요청한 %s 가 아님, 이 자리는 건너뜀", material.c_str(), requested_.c_str());
      return std::nullopt;
    }
    if (use_act && held && !material.empty() && material != "not_item") {
      held = actPick(material);
    } else if (check_class && held && !material.empty() && material != "not_item") {
      // 맞춤은 끝났다 → 저장한 자세로 집기 (맞춤을 한 번 더 하고 바로 집음)
      std::remove((data_ + "/last_pick.yaml").c_str());
      held = runCommand("ros2 run recycle_solo align_node --ros-args -p pick:=true -p max_offset:=0.25");
      const auto again = load_material();
      if (!again.empty()) {material = again;}
    }
    not_item_ = material == "not_item";
    if (not_item_) {
      RCLCPP_WARN(logger(), "가까이서 보니 쓰레기 크기가 아님 — 이 자리는 건너뜀");
      return std::nullopt;
    }
    if (!held || material.empty()) {
      RCLCPP_WARN(logger(), "집기 실패");
      if (armAlive()) {
        arm_.moveGripper(gripper_open_);  // 혹시 쥐고 있으면 놓는다
      }
      return std::nullopt;
    }
    RCLCPP_INFO(logger(), "집음: %s", material.c_str());
    return material;
  }

  // 12-11 VLM(Lens-0) 판단: 방금 스캔한 자세별 사진 (data/debug/objects_<자세>_<시각>.jpg, 각도별 사진을 묶은 것) 을
  // Lens-0 에 "요청 종류" 로 묻는다. 한 장이라도 찾으면 진행, 다 못 찾으면 부재, 종류 지정인데 2 개 이상이면 모호.
  // 원출력은 회차 기록 vlm_select 줄에 그대로 남긴다 (재계산용)
  recycle_solo::Verdict vlmGate()
  {
    if (vlm_source_ == "server") {
      return vlmGateServer();
    }
    bool found = false;
    int boxes = 0;
    const std::string sentence = recycle_solo::lens_command(requested_);
    for (const auto & pose : arena_scan_poses_) {
      std::filesystem::path newest;
      std::filesystem::file_time_type newest_t{};
      const std::string prefix = "objects_" + pose + "_";
      std::error_code ec;
      for (const auto & e : std::filesystem::directory_iterator(data_ + "/debug", ec)) {
        const auto name = e.path().filename().string();
        if (name.rfind(prefix, 0) == 0 && e.path().extension() == ".jpg" && e.last_write_time() > newest_t) {
          newest = e.path();
          newest_t = e.last_write_time();
        }
      }
      if (newest.empty()) {
        RCLCPP_WARN(logger(), "VLM: %s 스캔 사진 없음", pose.c_str());
        continue;
      }
      const std::string out = log_.dir().empty() ? data_ + "/debug/lens_" + pose + ".json" :
        log_.dir() + "/lens_" + pose + ".json";
      runCommand(lens_script_ + " '" + newest.string() + "' '" + sentence + "' '" + out + "'");
      std::string raw;
      {
        std::ifstream in(out);
        std::getline(in, raw);
      }
      bool f = false;
      int n = 0;
      try {
        const auto j = YAML::Load(raw);
        f = j["decision"] && j["decision"].as<std::string>() == "found";
        n = j["multi_boxes"] ? j["multi_boxes"].as<int>() : (f ? 1 : 0);
      } catch (const YAML::Exception &) {
        RCLCPP_WARN(logger(), "VLM: Lens-0 결과를 못 읽음 (%s)", out.c_str());
      }
      found = found || f;
      boxes = std::max(boxes, n);
      RCLCPP_INFO(logger(), "VLM: %s 사진 → %s (상자 %d)", pose.c_str(), f ? "찾음" : "없음", n);
      log_.write("vlm_select", "\"image\":\"" + recycle_solo::json_escape(newest.string()) + "\",\"prompt\":\"" +
        recycle_solo::json_escape(sentence) + "\",\"found\":" + (f ? "true" : "false") + ",\"boxes\":" + std::to_string(n) +
        ",\"raw\":" + (raw.empty() ? std::string("null") : raw));
    }
    const auto v = recycle_solo::judge(found, boxes, !requested_.empty(), vlm_hold_ambiguous_);
    log_.write("vlm_verdict", std::string("\"vlm_verdict\":\"") + recycle_solo::to_string(v) + "\"");
    return v;
  }

  // Lens-0 대상 v 의 갈 자리: vlm_snap_radius 안 가장 가까운 깊이 덩어리, 없으면 v 그대로
  // 12-12 23:14 pa3: can (-0.94, 0.43) 과 pet (-1.07, 0.10) 이 같은 깊이 덩어리 (-1.20, 0.21, 실제 세운 페트)에 붙어
  // 캔을 집으러 페트 앞에 섰다 (ACT "종류 다름") → 덩어리는 그 덩어리에서 가장 가까운 Lens-0 대상에만 붙인다
  std::optional<Item> snapToDepth(const Item & v) const
  {
    return recycle_solo::target::snapToDepth(v, known_, lens_all_, vlm_snap_radius_);
  }


  // Lens-0 대상 중 다음 것 (로봇에서 가까운 순, 실패 한도 넘은 것은 뺌). 종류는 Lens-0, 위치는 근처 깊이 덩어리.
  // 12-12 pa3: Lens-0 위치(멀리서 본 상자를 바닥에 투영)가 0.5 m 틀림 — 페트 (-1.31, 0.09), 깊이 덩어리 (-0.88, 0.34) 가 진짜.
  // 깊이 덩어리가 없을 때만 Lens-0 위치로 간다 (12-11: 깊이 0 개라 출발 못 하던 것). 옆 다른 물체에 붙으면 ACT 종류 재확인이 거름
  // 바깥벽 앞: 지도 벽 vlm_wall_min 안이고 경기장 밖(벽 너머)까지 vlm_outside_near 안. 안쪽 칸막이 옆(밖까지 0.49 m)은 아님.
  // 12-14 00:24·00:33: 북쪽·동쪽 바깥벽 앞 Lens-0 오탐 3 개 (벽 너머·벽 밑을 페트로 봄)
  bool atOuterWall(const Item & p) const
  {
    if (!matcher_.loaded()) {
      return false;
    }
    const double wall = matcher_.wallDistance(p.x, p.y), outside = matcher_.outsideDistance(p.x, p.y);
    return wall >= 0.0 && wall < vlm_wall_min_ && outside >= 0.0 && outside < vlm_outside_near_;
  }

  std::optional<Item> nextVlmItem()
  {
    const auto robot = robotPose();
    std::optional<Item> best;
    bool best_snapped = false, best_last = false;
    int best_failed = 0;
    std::string best_cls;
    lens_class_.clear();
    vlm_pick_index_ = -1;
    for (size_t i = 0; i < vlm_items_.size(); ++i) {
      const auto near = snapToDepth(vlm_items_[i]);
      const Item t = near ? *near : vlm_items_[i];
      int failed = 0;
      for (const auto & f : failures_) {  // 실패는 실제로 간 자리(t)에 기록된다
        failed += std::hypot(f.x - t.x, f.y - t.y) < failure_radius_;
      }
      if (failed >= max_failures_) {
        continue;
      }
      // 바깥벽 앞 탐지는 다른 대상이 다 끝난 뒤에만 (오탐이 많음, 12-14). 같은 쪽끼리는 가까운 것부터
      const bool last = atOuterWall(vlm_items_[i]);
      const bool closer = best && robot &&
        std::hypot(t.x - robot->x, t.y - robot->y) < std::hypot(best->x - robot->x, best->y - robot->y);
      // 12-14 사용자: 한 번 실패한(막혔던) 대상은 안 막힌 대상을 다 해 본 뒤에 (바깥벽 앞은 그보다도 뒤)
      if (!best || (best_last && !last) ||
        (best_last == last && (best_failed > failed || (best_failed == failed && closer))))
      {
        best_failed = failed;
        best_last = last;
        best = t;
        best_snapped = near.has_value();
        best_cls = i < vlm_classes_.size() ? vlm_classes_[i] : requested_;
        vlm_pick_index_ = static_cast<int>(i);
      }
    }
    if (!best) {
      return std::nullopt;
    }
    const auto & v = vlm_items_[vlm_pick_index_];
    RCLCPP_INFO(logger(), "Lens-0 대상 %s (%.2f, %.2f) → %s (%.2f, %.2f)", best_cls.c_str(), v.x, v.y,
      best_snapped ? "깊이 덩어리 위치" : "깊이 덩어리 없음, Lens-0 위치 그대로", best->x, best->y);
    // 보정해도 Lens-0 이 고른 대상이다 → 종류를 유지해 ACT 로 집는다 (지우면 align_node 집기로 빠져 VLA 를 안 씀)
    lens_class_ = best_cls;
    return best;
  }


  void dropVlmItem(const Item & done)
  {
    // 방금 고른 대상(vlm_pick_index_)은 위치를 깊이 덩어리로 옮겼어도 지운다 (Lens-0 위치는 0.5 m 넘게 떨어질 수 있음)
    std::lock_guard<std::mutex> items_lock(items_mutex_);
    for (size_t i = vlm_items_.size(); i-- > 0;) {
      if (static_cast<int>(i) == vlm_pick_index_ || std::hypot(vlm_items_[i].x - done.x, vlm_items_[i].y - done.y) < 0.4) {
        vlm_items_.erase(vlm_items_.begin() + i);
        if (i < vlm_classes_.size()) {vlm_classes_.erase(vlm_classes_.begin() + i);}
      }
    }
    vlm_pick_index_ = -1;
  }

  // vlm_watch.py 결과(odom)를 지도 좌표 (자리, 종류) 로. 스캔 동안 차체는 안 움직이므로 지금 두 좌표로 옮긴다
  std::vector<std::pair<Item, std::string>> readLensWatch(const std::string & file)
  {
    std::vector<std::pair<Item, std::string>> out;
    const auto m = robotPose();
    const auto o = odomPose();
    if (!m || !o) {
      return out;
    }
    try {
      const double dyaw = m->yaw - o->yaw;
      for (const auto & ob : YAML::LoadFile(file)["objects"]) {
        const double dx = ob["x"].as<double>() - o->x, dy = ob["y"].as<double>() - o->y;
        out.push_back({Item{m->x + std::cos(dyaw) * dx - std::sin(dyaw) * dy, m->y + std::sin(dyaw) * dx + std::cos(dyaw) * dy},
          ob["class"].as<std::string>()});
      }
    } catch (const std::exception & e) {
      RCLCPP_WARN(logger(), "Lens-0 탐지 결과를 못 읽음 (%s: %s)", file.c_str(), e.what());
    }
    return out;
  }

  // VLM 판단 (server): 스캔 동안 모은 Lens-0 탐지 (vlm_watch.json, odom) 에서 요청 종류 물체 수로 판단.
  // 0 개 = 부재, 종류 지정인데 2 개 이상 = 모호, 1 개 (또는 전부 수거) = 진행. 진행이면 그 물체를 지도 좌표로 vlm_target_
  recycle_solo::Verdict vlmGateServer()
  {
    std::vector<std::pair<double, double>> hits;
    std::vector<std::string> hit_classes;
    int frames = 0;
    std::string objects_json = "[]";
    try {
      const auto j = YAML::LoadFile(vlm_watch_out_);
      frames = j["frames"] ? j["frames"].as<int>() : 0;
      std::ostringstream o;
      o << "[";
      bool first = true;
      for (const auto & ob : j["objects"]) {
        const auto cls = ob["class"].as<std::string>();
        o << (first ? "" : ",") << "{\"class\":\"" << cls << "\",\"x\":" << ob["x"].as<double>() << ",\"y\":" <<
          ob["y"].as<double>() << ",\"seen\":" << ob["seen"].as<int>() << "}";
        first = false;
        if (requested_.empty() || cls == requested_) {
          hits.emplace_back(ob["x"].as<double>(), ob["y"].as<double>());
          hit_classes.push_back(cls);
        }
      }
      o << "]";
      objects_json = o.str();
    } catch (const std::exception & e) {
      RCLCPP_WARN(logger(), "VLM: Lens-0 탐지 결과를 못 읽음 (%s: %s) — 팀 ACT 서버가 떠 있나?", vlm_watch_out_.c_str(), e.what());
    }
    // odom → 지도로 옮기고 경기장 밖(지도에서 모르는 칸·지도 밖) 탐지는 뺀다 (12-11: 경기장 밖 페트를 Lens-0 이 봄)
    std::vector<Item> map_hits, dups;
    std::vector<std::string> map_classes;
    {
      const auto m = robotPose();
      const auto o = odomPose();
      if (m && o) {  // 스캔 동안 차체는 안 움직임 → 지금 두 좌표로 옮긴다
        const double dyaw = m->yaw - o->yaw;
        const auto bin_fronts = binFronts();
        std::lock_guard<std::mutex> lock(mutex_);
        for (size_t i = 0; i < hits.size(); ++i) {
          const double dx = hits[i].first - o->x, dy = hits[i].second - o->y;
          const Item p{m->x + std::cos(dyaw) * dx - std::sin(dyaw) * dy, m->y + std::sin(dyaw) * dx + std::cos(dyaw) * dy};
          bool inside = true;
          if (costmap_) {
            const auto & info = costmap_->info;
            const int u = static_cast<int>(std::floor((p.x - info.origin.position.x) / info.resolution));
            const int v = static_cast<int>(std::floor((p.y - info.origin.position.y) / info.resolution));
            inside = u >= 0 && v >= 0 && u < static_cast<int>(info.width) && v < static_cast<int>(info.height) &&
              costmap_->data[v * info.width + u] >= 0;
          }
          // 12-14 00:25: 북쪽 바깥벽 8 cm 앞 탐지를 'pet' 대상으로 골라 시작하자마자 벽을 보고 맞추다 헤맴 (벽 너머를 잘못 본 것).
          // 바깥벽 앞(atOuterWall) 탐지는 빼지 않고 맨 마지막 순서로 미룬다 (nextVlmItem). 깊이로는 못 가림: 바깥벽 앞에서
          // 손목 깊이가 벽 밑동·기둥 받침을 높이 3~25 cm 물체로 57 번 봄. 벽에 붙은 진짜 쓰레기는 마지막에 집으러 간다 (12-14 사용자)
          // 12-14 04:22: 다 넣은 뒤 Lens-0 가 수거함 안(태그 0.16~0.25 m)의 넣은 쓰레기 3 개를 대상으로 골라 끝내지 않고 다시 집으러 감
          // → 깊이 탐지(seen)와 같은 기준(nearBin, 태그 0.35 m 안)으로 뺀다
          if (inside && recycle_solo::target::nearBin(p, bin_fronts)) {
            RCLCPP_INFO(logger(), "VLM: %s (%.2f, %.2f) 수거함 안·앞 → 뺌", hit_classes[i].c_str(), p.x, p.y);
            continue;
          }
          if (inside && atOuterWall(p)) {
            RCLCPP_INFO(logger(), "VLM: %s (%.2f, %.2f) 바깥벽 앞 → 맨 마지막 순서", hit_classes[i].c_str(), p.x, p.y);
          } else {
            RCLCPP_INFO(logger(), "VLM: %s (%.2f, %.2f) 지도 %s", hit_classes[i].c_str(), p.x, p.y, inside ? "경기장 안" : "경기장 밖 → 뺌");
          }
          if (inside) {
            // 같은 종류가 0.3 m 안에 또 있으면 같은 물체 (12-12 22:30: 페트 하나를 0.16 m 떨어진 두 대상으로 셈 → 같은 병을 두 번 감)
            if (recycle_solo::target::sameObject(p, hit_classes[i], map_hits, map_classes)) {
              // 집을 대상으로는 하나로 세되, 다른 병일 수도 있어 costmap 장애물로는 남긴다 (12-12 23:33: 0.18 m 옆 페트가 빠짐)
              RCLCPP_INFO(logger(), "VLM: %s (%.2f, %.2f) 는 0.3 m 안 같은 종류와 같은 물체로 봄 (장애물로는 남김)",
                hit_classes[i].c_str(), p.x, p.y);
              dups.push_back(p);
              continue;
            }
            map_hits.push_back(p);
            map_classes.push_back(hit_classes[i]);
          }
        }
      } else {
        RCLCPP_WARN(logger(), "VLM: 지도 위치를 몰라 Lens-0 탐지를 못 씀");
      }
    }
    const auto v = recycle_solo::judge(!map_hits.empty(), static_cast<int>(map_hits.size()), !requested_.empty(),
      vlm_hold_ambiguous_);
    RCLCPP_INFO(logger(), "VLM: 탐지 메시지 %d 개, 요청 %s 물체 %zu 개 (경기장 안) → %s", frames,
      requested_.empty() ? "전부" : requested_.c_str(), map_hits.size(), recycle_solo::to_string(v));
    log_.write("vlm_select", "\"source\":\"act_pick_server /recycle/objects (Lens-0)\",\"file\":\"" +
      recycle_solo::json_escape(vlm_watch_out_) + "\",\"frames\":" + std::to_string(frames) + ",\"objects_odom\":" +
      objects_json + ",\"requested\":\"" + (requested_.empty() ? std::string("all") : requested_) + "\"");
    log_.write("vlm_verdict", std::string("\"vlm_verdict\":\"") + recycle_solo::to_string(v) + "\"");
    std::vector<Item> all_lens;  // 종류 상관없이 이번 스캔의 Lens-0 탐지 (지도) — 깊이 덩어리 짝짓기 경쟁용
    for (const auto & [p, cls] : readLensWatch(vlm_watch_out_)) {
      all_lens.push_back(p);
    }
    std::lock_guard<std::mutex> items_lock(items_mutex_);  // publishItems(타이머)도 vlm_items_ 를 읽는다
    lens_all_ = all_lens;
    vlm_items_.clear();
    vlm_classes_.clear();
    vlm_dups_ = dups;
    if (v == recycle_solo::Verdict::GO) {
      vlm_items_ = map_hits;
      vlm_classes_ = map_classes;
      RCLCPP_INFO(logger(), "VLM 대상 %zu 개 (지도 좌표) — 이 대상부터 집음", vlm_items_.size());
    }
    return v;
  }

  // Lens-0 + ACT 로 그 종류를 집는다 (scripts/act_pick.sh). 못 집으면 그리퍼를 열고,
  // act_fallback 이면 기존 집기(align_node pick:=true)로 한 번 더 해 본다
  // material: 집을 종류. "전부 수거" 에서 ACT 가 가까이 보니 다른 종류라고 하면 그 종류로 바꿔 다시 집는다 (넣을 수거함도 바뀜)
  bool actPick(std::string & material)
  {
    RCLCPP_INFO(logger(), "ACT 집기: %s", material.c_str());
    act_seen_class_.clear();
    int code = 0;
    bool got = runCommand(act_pick_script_ + " " + material, &code);
    // 12-12 pa3: 맞춤 뒤 누운 투명 페트병이 ACT 측정에서 깊이 점 119 개 "too close" (act_pick_action.py 종료 코드 3).
    // ACT 서버는 미션이 물러나 다시 하길 기대한다 → act_near_backoff 만큼 물러나 한 번 더
    if (!got && code == 3 && act_near_backoff_ > 0.0 && !driverStopped()) {
      RCLCPP_INFO(logger(), "ACT: 물체가 너무 가까움 → %.2f m 물러나 한 번 더", act_near_backoff_);
      if (backUp(act_near_backoff_)) {
        got = runCommand(act_pick_script_ + " " + material, &code);
      }
    }
    // 12-12 22:50 pa3: 세운 페트가 정면 0.261 m 로 깊이까지 잘 재졌는데 파지 범위(세운 것 0.15~0.25 m, tip_advance 0.03)를
    // 1 cm 넘어 "물체가 멂" (종료 코드 4) → act_far_step 만큼 장애물을 보며 다가가 한 번 더
    // 12-12 23:15 pa3 "전부 수거해줘": 캔으로 알고 맞춘 물체가 가까이 보니 페트 (ACT 종류 재확인) → 그대로 집지 않고 끝냈다.
    // 전부 수거면 무엇이든 집으면 되므로 그 종류로 한 번 더 (지시가 종류를 정했으면 지금처럼 안 집음)
    static const char * kClasses[] = {"can", "pet", "carton"};
    if (!got && code >= 10 && code <= 12) {
      act_seen_class_ = kClasses[code - 10];  // 종류를 정한 지시면 pickAt 이 이 자리를 다른 종류로 기록한다
    }
    // 12-13 사용자: ACT 가 본 종류로 대상을 바꾸지 않는다. 처음 정한 대상을 끝낸 뒤 그 물체를 따로 집는다 (pickAt 이 기록)
    // 페트는 깊이 맞춤 없이 Lens 위치(5~15 cm 짧게 잡힘)로 서므로 멀면 여러 번 다가간다
    for (int far = 0; !got && code == 4 && act_far_step_ > 0.0 && !driverStopped() && far < (material == "pet" ? pet_far_tries_ : 1); ++far) {
      RCLCPP_INFO(logger(), "ACT: 물체가 조금 멂 → %.2f m 다가가 한 번 더", act_far_step_);
      if (moveBody(0.0, act_far_step_, kDirectGoalFloor)) {
        got = runCommand(act_pick_script_ + " " + material, &code);
      } else {
        RCLCPP_WARN(logger(), "  앞이 막혀 못 다가감");
        break;
      }
    }
    // 12-14 12:46: 스캔 Lens 가 캔·종이팩을 'pet' 으로 봐 ACT 가 pet 을 찾다 "Lens-0: none" (종료 코드 5) 으로 끝남 (5 곳 중 4 곳).
    // 전부 수거면 같은 자리에서 다른 종류로 한 번씩 더 (ACT 가 가까이 Lens 로 그 종류를 확인하므로 엉뚱한 건 안 집음)
    if (!got && code == 5 && requested_.empty() && !driverStopped()) {
      for (const char * other : kClasses) {
        if (material == other) {
          continue;
        }
        RCLCPP_INFO(logger(), "ACT: %s 를 못 찾음 → 같은 자리에서 %s 로 한 번 더", material.c_str(), other);
        if (runCommand(act_pick_script_ + " " + other, &code)) {
          material = other;  // 넣을 수거함도 이 종류로
          got = true;
          break;
        }
        if (code != 5) {
          break;  // 그 종류는 보였는데 못 집음 (멂·가까움 등) → 더 바꾸지 않음
        }
      }
    }
    if (got) {
      // ACT 실행기는 쥔 뒤 팔을 앞쪽 낮은 자세에 두고 끝난다. 그대로면 라이다가 팔·물체를 5 cm 앞 장애물로 보고
      // Nav2 가 출발·후진을 못 한다 (12-09 미션 시험). 기존 집기처럼 운반 자세로 올린다
      if (!moveArm(carry_pose_)) {
        RCLCPP_WARN(logger(), "운반 자세(%s)로 못 올림", carry_pose_.c_str());
      }
      return true;
    }
    RCLCPP_WARN(logger(), "ACT 집기 실패");
    if (armAlive()) {
      arm_.moveGripper(gripper_open_);
    }
    if (!act_fallback_) {
      return false;
    }
    RCLCPP_INFO(logger(), "기존 집기로 다시 시도");
    return runCommand("ros2 run recycle_solo align_node --ros-args -p pick:=true -p max_offset:=0.25");
  }

  // 못 넣으면 쥔 채로 경기장 가운데로 물러나 라이다 장애물 층을 비우고 처음부터 다시 넣는다.
  // 12-10 미션: 캔을 쥐고 가다 경로가 17 초 막힌 뒤 넣을 자리가 하나도 안 나와, 쓰레기 2 개를 남기고 미션이 끝남
  bool dropWithRetry(const std::string & material)
  {
    // 12-13 16:58: 쥔 캔을 손목 카메라가 바닥 물체로 봐 지나온 길마다 장애물로 기억 → 로봇을 에워싸 수거함·가운데 모두
    // "no valid path". 쥐고 있는 동안은 주행 중 탐지를 장애물로 넣지 않는다
    holding_ = true;
    struct Release {std::atomic<bool> & f; ~Release() {f = false;}} release{holding_};
    {
      // 집는 동안(ACT 들어 올림) 쥔 물체를 본 것도 지운다: 16:58 에 로봇 0.1 m 앞 (-1.17, 0.47) 이 장애물로 남았다.
      // 주행 중 탐지는 덤 장애물이라 지워도 스캔으로 기억한 쓰레기는 그대로다
      std::lock_guard<std::mutex> lock(items_mutex_);
      seen_obstacles_.clear();
    }
    // 17:42: 목록만 비우면 scan_items_layer 에 이미 찍힌 점은 남는다 (그 층은 스스로 안 지움) → 수거함 쪽 26 cm 앞 장애물이
    // 그대로 남아 Nav2 가 '진행 못 함'. 층을 비우면 남은 쓰레기만 다음 발행(타이머)에 다시 찍힌다
    clearItemsLayer();
    // 12-13 18:37: 캔을 보던 방향(153°)으로 출발해 MPPI 가 경로(서쪽)보다 25 cm 위로 비스듬히 가다 칸막이 끝에 부딪힘
    // → 수거함 쪽으로 먼저 제자리에서 돈다 (35° 넘게 틀어졌을 때만)
    try {
      const auto bin = YAML::LoadFile(data_ + "/bins.yaml")[material];
      if (const auto robot = robotPose()) {
        const double turn = std::remainder(
          std::atan2(bin[1].as<double>() - robot->y, bin[0].as<double>() - robot->x) - robot->yaw, 2 * M_PI);
        if (std::abs(turn) > 35.0 * M_PI / 180.0) {
          spinBy(turn);
        }
      }
    } catch (const YAML::Exception &) {
    }
    for (int retry = 0;; ++retry) {
      if (dropInto(material)) {
        return true;
      }
      if (retry >= drop_retries_ || !rclcpp::ok() || !armAlive()) {
        return false;
      }
      RCLCPP_WARN(
        logger(), "못 넣음 → 경기장 가운데 (%.2f, %.2f) 로 물러나 다시 넣기 (%d/%d)", center_x_, center_y_, retry + 1,
        drop_retries_);
      if (!moveArm(carry_pose_)) {
        return false;
      }
      clearLidarLayers();
      const double yaw = std::atan2(tag_y_ - center_y_, tag_x_ - center_x_);  // 수거함 쪽을 본다
      if (!navigate(center_x_, center_y_, yaw, 60.0)) {
        RCLCPP_WARN(logger(), "  가운데로 못 감 → 지금 자리에서 다시 넣기");
      }
      relocalize("다시 넣기 전");
      clearLidarLayers();
      std::this_thread::sleep_for(2s);  // 지금 라이다로 장애물이 다시 찍히고 costmap 이 새로 올 때까지
    }
  }

  // 그 종류 수거함 근처로 가서 넣는다.
  // 수거함 앞에 장애물이 있을 수 있으므로 정면 한 자리만 고집하지 않는다 (12-07 사용자 요청):
  //   1) 수거함 둘레 후보 자리(접근 각도 0, ±30°, ±50° × 거리 0.35, 0.30, 0.40 m)를 정면부터 Nav2 로 시도
  //   2) 도착한 실제 위치(AMCL)에서 수거함 방향 θ·거리 r 을 다시 계산해, joint1 을 θ 만큼 돌리고
  //      r 에 맞는 넣기 자세(drop_near / drop_far, teach 로 joint1 = 0 으로 저장)를 고른다
  bool dropInto(const std::string & material)
  {
    double bx = 0.0, by = 0.0;
    try {
      const auto bin = YAML::LoadFile(data_ + "/bins.yaml")[material];
      bx = bin[0].as<double>();
      by = bin[1].as<double>();
    } catch (const YAML::Exception &) {
      RCLCPP_ERROR(logger(), "bins.yaml 에 %s 수거함이 없음", material.c_str());
      return false;
    }
    RCLCPP_INFO(logger(), "===== %s 수거함 (%.2f, %.2f) 으로 =====", material.c_str(), bx, by);
    // 12-13 21:17 bag: 캔을 쥐고 출발할 때 AMCL 이 8 cm 어긋나 있어(벽 맞춤 73), 칸막이 끝 옆을 지나는 Nav2 경로를
    // 따라가다 실제로는 칸막이 끝에 닿음. 수거함 쪽은 칸막이 사이로 가므로 출발 전에 위치부터 맞춘다
    // 12-13 21:37: 넣기는 원래 벽·수거함 가까이 들어가는 일이라 새로 넣은 직접 주행 8 cm 검사·5 초 막힘이 넣기를 막음
    // (세 번 다 수거함 앞 MPPI 5 초 멈춤으로 취소). 넣는 동안은 예전대로 (검사 없음, 막힘 15 초)
    // 12-14 사용자: 캔 수거함은 손끝이 입구 쪽에 치우쳐 캔이 튕겨 나옴 → 캔만 수거함 안쪽(벽 쪽)으로 더 넣는다
    drop_inset_ = material == "can" ? can_drop_inset_ : 0.0;
    tag_x_ = bx;  // publishItems 가 넣는 동안 이 수거함만 costmap 에서 뺀다 (옆 수거함은 남김)
    tag_y_ = by;
    in_drop_ = true;
    struct Reset {std::atomic<bool> & f; ~Reset() {f = false;}} reset_drop{in_drop_};
    relocalize("수거함으로 출발 전");
    // 12-13 사용자: 집은 자리에서 수거함 앞 자리로 바로 가면 Nav2 경로가 남은 쓰레기를 피해 칸막이 끝 옆을 비집고 지나간다
    // (18:34·21:17 두 번 칸막이 끝에 닿음). 먼저 수거함 구역 가운데(center, 트인 곳)로 갔다가 거기서 수거함으로 간다
    if (const auto r = robotPose(); r && std::hypot(r->x - drop_via_x_, r->y - drop_via_y_) > 0.30) {
      RCLCPP_INFO(logger(), "  먼저 수거함 앞 트인 곳 (%.2f, %.2f) 으로", drop_via_x_, drop_via_y_);
      no_direct_finish_ = true;
      if (!navigate(drop_via_x_, drop_via_y_, std::atan2(by - drop_via_y_, bx - drop_via_x_))) {
        RCLCPP_WARN(logger(), "  가운데로 못 감 — 여기서 바로 수거함 쪽으로");
      }
      no_direct_finish_ = false;
    }
    tag_x_ = bx;
    tag_y_ = by;
    // 아래에서 bx, by 는 태그가 아니라 수거함 입구 가운데
    // IK 넣기는 수거함 안쪽 가운데 (태그에서 bin_depth/2) 를 겨눈다
    const double center_offset = drop_ik_ ? 0.5 * bin_depth_ : bin_center_offset_;
    bx -= center_offset * std::cos(bin_approach_);
    by -= center_offset * std::sin(bin_approach_);
    // 수거함 정면에 똑바로 설 필요는 없다: 손끝(drop_near·drop_far)이 입구 가운데에 떨어지는 거리이고
    // joint1 로 돌릴 각도가 max_drop_turn 안이면 어디서든 넣는다. 정면 자리만 고집하면 수거함 몸통·장애물 옆에서
    // Nav2 가 진전 없이 45 초씩 헤맸다 (12-08 미션: carton 수거함 앞 19 cm 옆에서 세 자리 연속 실패)
    const auto reachable = [&]() {
        const auto robot = robotPose();
        return robot && canDropFrom(*robot, bx, by);
      };
    std::vector<DropSpot> tried;
    for (int attempt = 0; attempt < max_drop_tries_ && rclcpp::ok() && !driverStopped(); ++attempt) {
      if (reachable()) {
        RCLCPP_INFO(logger(), "  지금 자리에서 팔이 닿음");
        const auto drop_space = spaceNow();
        const auto drop_pose = robotPose();
        if (dropFromHere(bx, by)) {
          // 수거함 바로 옆이라 Nav2 가 돌아 나가지 못한 적이 있어 먼저 물러난다
          const bool backed = backUp(back_after_drop_);
          logSpace("넣기", drop_space, -1.0, backed ? "후진성공" : "후진실패");
          rememberBadDropSpot(drop_pose, drop_space, backed);
          return true;
        }
      }
      // 비용이 높은 자리(벽 모서리·기둥 바로 옆)는 넣고 나서 돌 공간이 없어 갇힌다 → 낮은 자리가 없을 때만 쓴다.
      // 12-11 6·8 회차: carton 넣을 자리 (-0.33, -0.25) 비용 79~84 에서 넣은 뒤 앞은 수거함, 뒤는 기둥에 막혀 4 분 갇힘
      auto spot = bestDropSpot(bx, by, tried, max_drop_cost_);
      if (!spot) {
        spot = bestDropSpot(bx, by, tried, 1e9);
        if (spot) {
          RCLCPP_WARN(logger(), "  비용 %.0f 이하 넣을 자리가 없어 비용 %.0f 자리를 씀", max_drop_cost_, spot->cost);
        }
      }
      // 12-14 04:01: 갇혔던 자리 목록이 회차마다 쌓여 종이팩 수거함 앞 자리를 다 덮어 집고도 못 넣음 → 그때는 목록을 무시
      if (!spot) {
        spot = bestDropSpot(bx, by, tried, 1e9, false);
        if (spot) {
          RCLCPP_WARN(logger(), "  갇혔던 자리 목록 때문에 넣을 자리가 없어 목록을 무시하고 씀");
        }
      }
      if (!spot) {
        break;
      }
      tried.push_back(*spot);
      RCLCPP_INFO(
        logger(), "  넣을 자리 %d: 수거함에서 %.2f m, 수거함 방향 %+.0f° (비용 %.0f)", attempt + 1,
        std::hypot(bx - spot->x, by - spot->y), spot->turn * 180 / M_PI, spot->cost);
      // 먼저 그 자리 뒤 staging_distance 에 같은 방향으로 선 뒤 앞으로 곧게 들어간다. 바로 가면 수거함 사이 비용 높은 곳에서
      // 옆으로 20 cm 를 못 옮겨 30 초씩 멈췄다 (12-08 넣기 시험: 페트·캔 수거함 사이). 정면일 필요는 없고 그 자리의 방향이면 된다
      // 12-13 18:11: 0.30 m 뒤 자리가 막혀 바로 가다가 수거함 벽을 따라 돌며 페트 수거함을 들이받음 → 0.50 m 뒤도 본다
      for (const double back : {staging_distance_, 0.50}) {
        const double sx = spot->x - back * std::cos(spot->yaw);
        const double sy = spot->y - back * std::sin(spot->yaw);
        // 12-13 23:04: 캔 수거함의 들어가기 전 자리 (-1.47, 0.51)·(-1.27, 0.72) 가 칸막이 끝 0.26 m 옆이라 거기서 돌다 부딪힘
        // → 둘레에 돌 공간(turn_room)이 없으면 쓰지 않고 트인 곳에서 넣을 자리로 바로 간다
        if (!reachable() && footprintCost(sx, sy, spot->yaw) && !spotBlocked(sx, sy, spot->yaw) && roomToTurnAt(sx, sy)) {
          RCLCPP_INFO(logger(), "  들어가기 전 자리 (%.2f m 뒤)", back);
          navigate(sx, sy, spot->yaw, drop_nav_timeout_, reachable);
          break;
        }
      }
      if (reachable() || navigate(spot->x, spot->y, spot->yaw, drop_nav_timeout_, reachable) || reachable()) {
        const auto drop_space = spaceNow();
        const auto drop_pose = robotPose();
        if (dropFromHere(bx, by)) {
          const bool backed = backUp(back_after_drop_);
          logSpace("넣기", drop_space, spot->cost, backed ? "후진성공" : "후진실패");
          rememberBadDropSpot(drop_pose, drop_space, backed);
          // 12-13 21:52 bag: 캔 수거함에서 바로 다음 쓰레기로 가는 Nav2 경로가 칸막이 끝 3 cm 옆을 지나 부딪힘 → 나올 때도 트인 곳을 거친다
          // 12-14 02:43 bag: 넣은 뒤 후진이 막혀(오른쪽 뒤 모서리 5 mm 에 물체) 수거함 바로 앞에서 98° 제자리 회전하다 그 수거함을 침
          // (넣는 동안 지금 수거함을 costmap 에서 빼 둠) → 나오기 전에 지금 수거함을 costmap 에 되돌린다
          in_drop_ = false;
          std::this_thread::sleep_for(2500ms);  // publishItems 타이머(1 s)가 수거함을 다시 찍고 costmap 이 갱신될 때까지
          // 12-14 사용자: 종이팩 수거함에서 트인 곳으로 나올 때 제자리 회전하다 수거함을 쳐 odom 이 튐.
          // 트인 곳이 뒤쪽(±35°)이면 돌지 않고 그대로 후진해서 수거함에서 먼저 떨어진다 (라이다로 뒤를 보며)
          if (const auto r = robotPose()) {
            const double vx = drop_via_x_ - r->x, vy = drop_via_y_ - r->y;
            const double off = std::remainder(std::atan2(vy, vx) - (r->yaw + M_PI), 2 * M_PI);
            if (std::hypot(vx, vy) > 0.05 && std::abs(off) < 35.0 * M_PI / 180.0) {
              RCLCPP_INFO(logger(), "  트인 곳이 뒤쪽(%+.0f°) — 돌지 않고 %.2f m 후진", off * 180 / M_PI, std::hypot(vx, vy));
              moveBody(0.0, -std::hypot(vx, vy), kDirectGoalFloor);
            }
          }
          RCLCPP_INFO(logger(), "  넣은 뒤 트인 곳 (%.2f, %.2f) 으로 나옴", drop_via_x_, drop_via_y_);
          no_direct_finish_ = true;
          if (!navigate(drop_via_x_, drop_via_y_, std::atan2(drop_via_y_ - by, drop_via_x_ - bx))) {
            RCLCPP_WARN(logger(), "  트인 곳으로 못 나옴 — 여기서 다음으로");
          }
          no_direct_finish_ = false;
          return true;
        }
      } else {
        // 비용 높은 곳에 끼어 있으면 다음 자리로도 못 간다 → 조금 물러난 뒤 다음 자리
        backUp(0.10);
      }
    }
    if (!driver_dead_) {
      RCLCPP_ERROR(logger(), "수거함 둘레 어느 자리에서도 넣지 못함");
    }
    return false;
  }

  struct DropSpot
  {
    double x, y, yaw;
    double turn;   // 로봇 정면에서 본 수거함 방향 (joint1 로 돌릴 각도)
    double cost;   // 차체 가운데 Nav2 비용 (0~98)
  };

  // 팔이 닿는 수거함 둘레 자리 중 비어 있고 (라이다·Nav2 비용) 가까운 곳. 이미 시도한 자리 근처는 뺀다
  // max_cost: costmap 비용이 이보다 큰 자리는 고르지 않는다
  std::optional<DropSpot> bestDropSpot(
    double bx, double by, const std::vector<DropSpot> & tried, double max_cost, bool skip_bad = true)
  {
    int n_tried = 0, n_bad = 0, n_blocked = 0, n_bin = 0, n_ik = 0, n_cost = 0;
    const auto robot = robotPose();
    if (!robot) {
      return std::nullopt;
    }
    std::optional<DropSpot> best;
    double best_score = 1e9;
    // 로봇에서 입구 가운데까지: drop_far·drop_near 손끝 거리와 그 사이 (멀수록 차체가 수거함에서 떨어져 Nav2 가 쉽다)
    const double near_tip = drop_ik_ ? ikTip() : nearTip(), far_tip = drop_ik_ ? ikTip() + 0.06 : farTip();
    for (const double r : {far_tip, 0.5 * (near_tip + far_tip), near_tip}) {
      for (int side_deg = -80; side_deg <= 80; side_deg += 10) {
        const double dir = bin_approach_ + side_deg * M_PI / 180.0;  // 로봇에서 수거함 쪽 방향
        const double gx = bx - r * std::cos(dir), gy = by - r * std::sin(dir);
        if (std::any_of(tried.begin(), tried.end(), [&](const DropSpot & t) {
            return std::hypot(t.x - gx, t.y - gy) < 0.08;
          }))
        {
          ++n_tried;
          continue;
        }
        // 넣은 뒤 갇혔던 자리 근처는 쓰지 않는다
        if (skip_bad && std::any_of(bad_drop_spots_.begin(), bad_drop_spots_.end(), [&](const std::pair<double, double> & b) {
            return std::hypot(b.first - gx, b.second - gy) < bad_drop_radius_;
          }))
        {
          ++n_bad;
          continue;
        }
        // 수거함을 정면·왼쪽·오른쪽에 두는 방향 중 차체가 들어가는 것
        for (const double turn_deg : {0.0, 40.0, -40.0}) {
          const double turn = turn_deg * M_PI / 180.0;
          const double yaw = dir - turn;
          if (spotBlocked(gx, gy, yaw)) {++n_blocked; continue;}
          if (!binClear(gx, gy, yaw)) {++n_bin; continue;}
          if (drop_ik_ && !planDrop(RobotPose{gx, gy, yaw})) {++n_ik; continue;}
          const auto cost = footprintCost(gx, gy, yaw);
          if (!cost || *cost > max_cost) {
            ++n_cost;
            continue;
          }
          // 가까울수록, 비용이 낮을수록, 팔을 덜 돌릴수록, 수거함에 가까이 서서 drop_near 로 넣을수록 좋다
          // (비용 50 ≈ 0.5 m 더 가는 것, drop_far 자리 ≈ 0.2 m 더 가는 것).
          // 12-08 미션: drop_far 로 0.34 m 밖에서 놓은 캔이 수거함 안에서 튕겨 밖으로 나왔다
          const double score = std::hypot(gx - robot->x, gy - robot->y) + 0.01 * *cost + 0.1 * std::abs(turn) +
            2.0 * (r - near_tip);
          if (score < best_score) {
            best_score = score;
            best = DropSpot{gx, gy, yaw, turn, *cost};
          }
        }
      }
    }
    if (!best) {
      RCLCPP_WARN(
        logger(), "  넣을 자리 없음 (비용 상한 %.0f): 이미 해 봄 %d, 갇혔던 자리 근처 %d, 라이다 막힘 %d, 수거함에 붙음 %d, "
        "IK 안 닿음 %d, costmap %d", max_cost, n_tried, n_bad, n_blocked, n_bin, n_ik, n_cost);
    }
    return best;
  }

  // 차체 가운데 칸의 Nav2 global costmap 비용 (0~98). 차체(+ spot_margin) 아래에 장애물 칸(100)·모르는 칸이 있거나
  // 가운데가 99(내접원 안: 어느 방향으로 돌아도 닿음) 이상이거나 지도 밖이면 없음.
  // 차체 가장자리 칸이 99 인 것은 괜찮다 (처음엔 그것까지 막아 carton 수거함 둘레 자리가 하나도 안 남았다)
  std::optional<double> footprintCost(double x, double y, double yaw, double margin = -1.0)
  {
    if (margin < 0.0) {margin = spot_margin_;}
    std::lock_guard<std::mutex> lock(mutex_);
    if (!costmap_) {
      return 0.0;  // costmap 을 못 받았으면 라이다(spotBlocked)로만 판단
    }
    const auto & info = costmap_->info;
    const double c = std::cos(yaw), s = std::sin(yaw);
    for (double fx = kBodyRear - margin; fx <= kBodyFront + margin + 1e-9; fx += 0.02) {
      for (double fy = -kBodyHalfWidth - margin; fy <= kBodyHalfWidth + margin + 1e-9; fy += 0.02) {
        const double px = x + c * fx - s * fy, py = y + s * fx + c * fy;
        const int u = static_cast<int>(std::floor((px - info.origin.position.x) / info.resolution));
        const int v = static_cast<int>(std::floor((py - info.origin.position.y) / info.resolution));
        if (u < 0 || v < 0 || u >= static_cast<int>(info.width) || v >= static_cast<int>(info.height)) {
          return std::nullopt;
        }
        const int cost = costmap_->data[v * info.width + u];
        if (cost < 0 || cost >= 100) {
          return std::nullopt;
        }
      }
    }
    const int u = static_cast<int>(std::floor((x - info.origin.position.x) / info.resolution));
    const int v = static_cast<int>(std::floor((y - info.origin.position.y) / info.resolution));
    const int center = costmap_->data[v * info.width + u];
    if (center < 0 || center >= 99) {
      return std::nullopt;
    }
    return static_cast<double>(center);
  }

  // (x, y) 에서 반지름 turn_room 원 둘레 16 점이 모두 costmap 내접 비용(99) 아래면 true (제자리로 돌 공간)
  bool roomToTurnAt(double x, double y)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!costmap_) {
      return true;
    }
    const auto & info = costmap_->info;
    for (int k = 0; k < 16; ++k) {
      const double a = k * M_PI / 8;
      const int u = static_cast<int>(std::floor((x + turn_room_ * std::cos(a) - info.origin.position.x) / info.resolution));
      const int v = static_cast<int>(std::floor((y + turn_room_ * std::sin(a) - info.origin.position.y) / info.resolution));
      if (u < 0 || v < 0 || u >= static_cast<int>(info.width) || v >= static_cast<int>(info.height)) {
        return false;
      }
      const int c = costmap_->data[v * info.width + u];
      if (c < 0 || c >= 99) {
        return false;
      }
    }
    return true;
  }

  // 쓰레기 앞 자리 (물체에서 approach_distance 뒤, 물체를 바라봄)
  struct ApproachSpot
  {
    double x, y, heading, score;
  };

  // 물체 둘레 30° 마다의 자리 중 차체가 들어갈 수 있는 곳(costmap·라이다)을 트인 순서로.
  // 점수 = costmap 비용 (0~98, 벽·장애물에 가까울수록 큼) + base 방향에서 돌아간 만큼 조금 (180° 에 약 31)
  std::vector<ApproachSpot> approachSpots(const Item & item, double base)
  {
    std::vector<ApproachSpot> spots;
    for (int i = 0; i < 12; ++i) {
      const double offset = (i - 6) * 30.0 * M_PI / 180.0;  // -180° ~ +150°
      const double heading = base + offset;
      const double x = item.x - approach_distance_ * std::cos(heading);
      const double y = item.y - approach_distance_ * std::sin(heading);
      const auto cost = footprintCost(x, y, heading);
      if (!cost || spotBlocked(x, y, heading)) {
        continue;
      }
      // 12-13 21:07: 캔과 동쪽 벽 사이 자리 (-0.39, -0.34) 를 골라 맞춤 회전이 옆 벽에 막혀 실패 (사용자: 가운데 빈 곳에서
      // 집어야 함). 자리에서 제자리로 돌 수 있게 turn_room 둘레에 벽·장애물(내접 비용 99 이상)이 있으면 맨 뒤로 미룬다
      const double tight = roomToTurnAt(x, y) ? 0.0 : 1000.0;
      spots.push_back({x, y, heading, *cost + 10.0 * std::abs(offset) + tight});
    }
    std::sort(spots.begin(), spots.end(), [](const ApproachSpot & a, const ApproachSpot & b) {return a.score < b.score;});
    return spots;
  }

  // 이 자리에서 팔이 수거함(bx, by)에 닿는가: 거리와 joint1 로 돌릴 각도
  // (bx, by) = 수거함 입구 가운데
  bool canDropFrom(const RobotPose & robot, double bx, double by) const
  {
    // 12-13 18:11: 페트 수거함에 부딪혀 위치가 틀어진 뒤 '충분히 가까워' 옆(joint1 -47°)으로 넣어 밖에 떨어뜨림.
    // 옆으로 넣으면 방향 오차가 그대로 커진다 → 수거함이 정면 25° 안일 때만 지금 자리에서 넣는다 (아니면 넣을 자리로 감)
    const double theta = std::remainder(std::atan2(by - robot.y, bx - robot.x) - robot.yaw, 2 * M_PI);
    if (std::abs(theta) > 25.0 * M_PI / 180.0) {
      return false;
    }
    return (drop_ik_ && planDrop(robot)) || canDropTeach(robot, bx, by);
  }
  // 저장 자세(drop_near·drop_far)로 닿는가
  bool canDropTeach(const RobotPose & robot, double bx, double by) const
  {
    const double r = std::hypot(bx - robot.x, by - robot.y);
    const double theta = std::remainder(std::atan2(by - robot.y, bx - robot.x) - robot.yaw, 2 * M_PI);
    return tipError(r) <= drop_tip_tolerance_ && std::abs(theta) <= max_drop_turn_;
  }
  double nearTip() const {return drop_near_reach_ - bin_center_offset_;}
  // IK 넣기에서 정면으로 설 때 로봇 중심 ~ 수거함 안 가운데 거리 (팔이 다 닿는 거리보다 1 cm 안)
  double ikTip() const {return drop_ik_reach_ + kArmAxisX - 0.01;}

  struct DropPlan
  {
    recycle_solo::ArmJoints joints;  // joint1 = theta
    double theta, pitch, land_x, land_y, land_err;  // land: 패드 가운데가 떨어질 지도 좌표, land_err: 안 가운데에서 거리
  };

  // 손목 아래 각도 후보 (0 = 수평이 가장 멀리 닿음)
  static constexpr double kDropPitchesDeg[] = {0.0, 5.0, -5.0, 10.0, 15.0, 20.0, 30.0, 40.0, -10.0};

  // 팔 평면 IK: joint1 축에서 수평 d, 높이 z 에 패드 가운데, 손목이 수평에서 pitch 만큼 아래. 관절 한계(clampArm) 안 해만
  static std::optional<std::array<double, 3>> armPlaneIk(double d, double z, double pitch)
  {
    const double la = std::hypot(kLink3X, kLink3Z), a0 = std::atan2(kLink3Z, kLink3X);
    const double lp = std::hypot(kPadX, kPadZ), ap = std::atan2(kPadZ, kPadX) - pitch;
    const double u = d - lp * std::cos(ap), w = z - kJoint2Z - lp * std::sin(ap);
    const double c = (u * u + w * w - la * la - kLink4 * kLink4) / (2 * la * kLink4);
    if (std::abs(c) > 1.0) {
      return std::nullopt;
    }
    for (const double dl : {std::acos(c), -std::acos(c)}) {
      const double a1 = std::atan2(w, u) - std::atan2(kLink4 * std::sin(dl), la + kLink4 * std::cos(dl));
      const double j2 = a0 - a1, j3 = -(a1 + dl) - j2, j4 = pitch - j2 - j3;
      const auto clamped = recycle_solo::clampArm({0.0, j2, j3, j4});
      if (std::abs(clamped[1] - j2) < 1e-9 && std::abs(clamped[2] - j3) < 1e-9 && std::abs(clamped[3] - j4) < 1e-9) {
        return std::array<double, 3>{j2, j3, j4};
      }
    }
    return std::nullopt;
  }

  // 지도 점이 수거함 안쪽 (태그 면 ~ bin_depth, ±bin_half_width) 에서 벽까지 margin 이상 떨어져 있는가
  bool insideBin(double x, double y, double margin) const
  {
    const double ax = -std::cos(bin_approach_), ay = -std::sin(bin_approach_);  // 태그 → 경기장 쪽
    const double px = x - tag_x_, py = y - tag_y_;
    const double u = px * ax + py * ay, v = -px * ay + py * ax;
    return u >= margin && u <= bin_depth_ - margin && std::abs(v) <= bin_half_width_ - margin;
  }

  // 이 자리에서 IK 넣기 자세: 패드 가운데를 수거함 안 가운데로, 안 닿으면 같은 방향으로 닿는 만큼 (수거함 안쪽인 동안)
  std::optional<DropPlan> planDrop(const RobotPose & robot) const
  {
    const double ax = -std::cos(bin_approach_), ay = -std::sin(bin_approach_);
    // drop_inset_: 수거함 안 가운데에서 벽 쪽(입구 반대)으로 더 넣는 거리 (캔 수거함만, dropInto 가 정함)
    const double cx = tag_x_ + (0.5 * bin_depth_ - drop_inset_) * ax, cy = tag_y_ + (0.5 * bin_depth_ - drop_inset_) * ay;
    const double jx = robot.x + kArmAxisX * std::cos(robot.yaw), jy = robot.y + kArmAxisX * std::sin(robot.yaw);
    const double theta = std::remainder(std::atan2(cy - jy, cx - jx) - robot.yaw, 2 * M_PI);
    if (std::abs(theta) > max_drop_turn_) {
      return std::nullopt;
    }
    const double dc = std::hypot(cx - jx, cy - jy);
    for (double off = 0.0; off <= 0.12 + 1e-9; off += 0.005) {
      for (const double d : {dc - off, dc + off}) {
        const double lx = jx + d * std::cos(robot.yaw + theta), ly = jy + d * std::sin(robot.yaw + theta);
        if (!insideBin(lx, ly, drop_margin_)) {
          continue;
        }
        for (const double pitch_deg : kDropPitchesDeg) {
          const double pitch = pitch_deg * M_PI / 180.0;
          if (const auto q = armPlaneIk(d, drop_height_, pitch)) {
            return DropPlan{{theta, (*q)[0], (*q)[1], (*q)[2]}, theta, pitch, lx, ly, std::hypot(lx - cx, ly - cy)};
          }
        }
      }
    }
    return std::nullopt;
  }
  double farTip() const {return drop_far_reach_ - bin_center_offset_;}
  // 입구 가운데까지 r 일 때 가까운 쪽 넣기 자세의 손끝이 가운데에서 벗어나는 거리
  double tipError(double r) const {return std::min(std::abs(r - nearTip()), std::abs(r - farTip()));}

  // drop_near 손끝이 입구 가운데(bx, by)에 오도록 지금 방향 그대로 앞뒤로 움직인다.
  // Nav2 는 자리에서 6 cm 안이면 도착으로 보고, 가는 도중 팔이 닿으면 멈추므로 drop_far 로 멀리서 놓게 되기 쉽다
  // (12-08 미션: 0.34 m 에서 drop_far, 손끝 5.8 cm 벗어나 캔이 튕겨 나옴).
  // 앞으로 d 가면 입구까지 거리는 sqrt(r² - 2·r·d·cosθ + d²) → nearTip 이 되는 d = r·cosθ - sqrt(nearTip² - (r·sinθ)²)
  void adjustForDrop(double bx, double by)
  {
    const auto robot = robotPose();
    if (!robot) {
      return;
    }
    const double r = std::hypot(bx - robot->x, by - robot->y);
    const double theta = std::remainder(std::atan2(by - robot->y, bx - robot->x) - robot->yaw, 2 * M_PI);
    const double side = r * std::sin(theta);
    const double tip = drop_ik_ ? ikTip() : nearTip();
    if (drop_ik_) {
      const auto plan = planDrop(*robot);
      if (plan && plan->land_err <= drop_tip_target_) {
        return;  // IK 로 이미 안 가운데에 닿는다
      }
    }
    if (std::abs(r - tip) <= drop_tip_target_ || std::abs(theta) > 50.0 * M_PI / 180.0 ||
      std::abs(side) >= tip)
    {
      return;
    }
    const double d = r * std::cos(theta) - std::sqrt(tip * tip - side * side);
    if (std::abs(d) > 0.20) {
      return;
    }
    RCLCPP_INFO(
      logger(), "  넣기 손끝을 맞추려 %+.2f m 움직임 (입구까지 %.2f m → %.2f m)", d, r, tip);
    double go = d;
    if (go > 0) {
      // 앞으로 가며 차체가 수거함 몸통에 bin_clearance 보다 붙으면 거기까지만 간다
      double ok_go = 0.0;
      for (double step = 0.01; step <= go + 1e-9; step += 0.01) {
        if (!binClear(robot->x + step * std::cos(robot->yaw), robot->y + step * std::sin(robot->yaw), robot->yaw)) {
          break;
        }
        ok_go = step;
      }
      if (ok_go < go) {
        RCLCPP_INFO(logger(), "  수거함 몸통 때문에 %+.2f m 만 움직임 (손끝은 입구 가운데보다 %.2f m 앞)", ok_go, go - ok_go);
        go = ok_go;
      }
      if (go < 0.01) {
        return;
      }
    }
    bool moved = go > 0 ? driveStraight(go) : backUp(-go);
    // Nav2 DriveOnHeading 은 수거함 자체를 앞 충돌로 보고 거부한다 (12-09 미션: 0.15 m 못 들어가 drop_far 로 0.33 m 에서
    // 놓아 손끝이 입구 끝에 걸침). 그때는 /cmd_vel 로 0.05 m/s 직진하며 라이다 점에서 차체가 2 cm 까지만 붙게 한다
    if (!moved && go > 0) {
      RCLCPP_INFO(logger(), "  Nav2 직진 거부 → 라이다 보며 직접 %+.2f m (차체-점 2 cm 까지)", go);
      moved = moveBody(0.0, go, kDropApproachFloor);
    }
    if (moved) {
      relocalize("넣기 전 (거리 맞춘 뒤)");
    }
  }

  // Nav2 DriveOnHeading 으로 distance 만큼 똑바로 앞으로 (앞 충돌 확인함)
  bool driveStraight(double distance)
  {
    if (driverStopped()) {
      return false;
    }
    if (!drive_->wait_for_action_server(2s)) {
      RCLCPP_WARN(logger(), "  Nav2 drive_on_heading 이 없음");
      return false;
    }
    DriveOnHeading::Goal goal;
    goal.target.x = distance;
    goal.speed = 0.05;
    goal.time_allowance.sec = 10;
    auto goal_future = drive_->async_send_goal(goal);
    if (goal_future.wait_for(5s) != std::future_status::ready || !goal_future.get()) {
      RCLCPP_WARN(logger(), "  직진 목표를 안 받음");
      return false;
    }
    auto result_future = drive_->async_get_result(goal_future.get());
    if (!waitResult(result_future, 15.0)) {
      drive_->async_cancel_goal(goal_future.get());
      return false;
    }
    const auto result = result_future.get();
    if (result.code != rclcpp_action::ResultCode::SUCCEEDED) {
      RCLCPP_WARN(logger(), "  직진 실패 (%s)", result.result ? result.result->error_msg.c_str() : "");
      return false;
    }
    return true;
  }

  // 지금 자리에서 팔을 수거함 쪽으로 돌려 놓는다
  bool dropFromHere(double bx, double by)
  {
    relocalize("넣기 전");  // 수거함 거리·방향을 정확히 재려고 (1 초 멈춘 뒤 맞춤)
    adjustForDrop(bx, by);
    const auto robot = robotPose();
    if (!robot) {
      return false;
    }
    const double dx = bx - robot->x, dy = by - robot->y;
    const double r = std::hypot(dx, dy);
    const double theta = std::remainder(std::atan2(dy, dx) - robot->yaw, 2 * M_PI);
    recycle_solo::PoseStore poses(data_ + "/poses.yaml");
    const auto carry = poses.pose(carry_pose_);
    if (drop_ik_ && carry) {
      if (const auto plan = planDrop(*robot)) {
        RCLCPP_INFO(
          logger(), "  IK 넣기: joint1 %+.0f°, joint2~4 [%.3f, %.3f, %.3f], 손목 아래 %.0f°, 패드 높이 %.2f m", plan->theta * 180 / M_PI,
          plan->joints[1], plan->joints[2], plan->joints[3], plan->pitch * 180 / M_PI, drop_height_);
        RCLCPP_INFO(
          logger(), "  로봇 (%.3f, %.3f) %.1f°, 수거함 안 가운데 (%.3f, %.3f), 패드 예상 (%.3f, %.3f) — 가운데에서 %.3f m", robot->x,
          robot->y, robot->yaw * 180 / M_PI, bx, by, plan->land_x, plan->land_y, plan->land_err);
        auto turned_carry = *carry;
        turned_carry[0] += plan->theta;
        const bool ok = moveArmTo(turned_carry) && moveArmTo(plan->joints);
        if (ok) {
          arm_.moveGripper(gripper_open_);
          std::this_thread::sleep_for(500ms);
        }
        moveArmTo(turned_carry);
        moveArmTo(*carry);
        RCLCPP_INFO(logger(), "  %s", ok ? "넣음 (IK)" : "팔 이동 실패");
        return ok;
      }
      RCLCPP_WARN(logger(), "  IK 넣기 자세 없음 (수거함 안에 닿지 않음) → 저장 자세로 시도");
    }
    if (!canDropTeach(*robot, bx, by)) {
      RCLCPP_WARN(
        logger(), "  수거함 입구가 거리 %.2f m, 방향 %+.0f° — 손끝이 %.2f m 벗어남 (손끝 %.2f / %.2f m ±%.2f, ±%.0f°)", r,
        theta * 180 / M_PI, tipError(r), nearTip(), farTip(), drop_tip_tolerance_, max_drop_turn_ * 180 / M_PI);
      return false;
    }
    const bool near = std::abs(r - nearTip()) < std::abs(r - farTip());
    const std::string drop_name = near ? drop_near_pose_ : "drop_far";
    RCLCPP_INFO(
      logger(), "  수거함 입구: 거리 %.2f m, 방향 %+.0f° → joint1 %+.0f°, %s (손끝이 %.2f m 벗어남)", r,
      theta * 180 / M_PI, theta * 180 / M_PI, drop_name.c_str(), tipError(r));
    // 넣기 위치를 나중에 따져 볼 수 있게 지도 좌표로 남긴다 (12-08: 캔이 수거함 벽 쪽에 떨어졌는데 원인을 못 가림)
    const double tip = near ? nearTip() : farTip();
    const double tip_dir = robot->yaw + theta;
    RCLCPP_INFO(
      logger(), "  로봇 (%.3f, %.3f) %.1f°, 입구 가운데 (%.3f, %.3f), 손끝 예상 (%.3f, %.3f)", robot->x, robot->y,
      robot->yaw * 180 / M_PI, bx, by, robot->x + tip * std::cos(tip_dir), robot->y + tip * std::sin(tip_dir));
    const auto drop = poses.pose(drop_name);
    if (!carry || !drop) {
      RCLCPP_ERROR(logger(), "자세 %s 또는 %s 가 없음 (teach 로 저장)", carry_pose_.c_str(), drop_name.c_str());
      return false;
    }
    auto turned = [theta](recycle_solo::ArmJoints joints) {
        joints[0] += theta;
        return joints;
      };
    // 든 채로 돌리고 → 내밀고 → 놓고 → 거두고 → 정면으로
    const bool ok = moveArmTo(turned(*carry)) && moveArmTo(turned(*drop));
    if (ok) {
      arm_.moveGripper(gripper_open_);
      std::this_thread::sleep_for(500ms);
    }
    moveArmTo(turned(*carry));
    moveArmTo(*carry);
    RCLCPP_INFO(logger(), "  %s", ok ? "넣음" : "팔 이동 실패");
    return ok;
  }

  bool moveArmTo(const recycle_solo::ArmJoints & joints)
  {
    return arm_.moveArm(joints) || (std::this_thread::sleep_for(1s), arm_.moveArm(joints));
  }

  bool moveArm(const std::string & name)
  {
    recycle_solo::PoseStore poses(data_ + "/poses.yaml");
    const auto pose = poses.pose(name);
    if (!pose) {
      RCLCPP_ERROR(logger(), "자세 %s 가 없음", name.c_str());
      return false;
    }
    for (int i = 0; i < 50 && !arm_.armPosition(); ++i) {
      std::this_thread::sleep_for(100ms);
    }
    return moveArmTo(*pose);
  }

  // Nav2 로 지도 (x, y, yaw) 까지. 도착하면 true
  // 라이다 점을 지도 좌표로 담아 둔다 (스캔 시각의 로봇 위치와 라이다 위치 TF 로)
  // 손목 깊이 탐지 한 건 (base_footprint, z = 높이). 쓰레기 높이·앞쪽 거리 안이고, 벽(costmap 치명 칸)·대상 자리가 아니며,
  // 바로 전 탐지와 0.20 m 안이면(두 번 연달아) 기억한 쓰레기로 넣는다
  void onDepthObject(const geometry_msgs::msg::PoseStamped & msg)
  {
    if (holding_) {
      return;
    }
    const double bx = msg.pose.position.x, by = msg.pose.position.y, h = msg.pose.position.z;
    if (bx >= 0.15 && bx <= 0.8 && h <= 0.30) {  // 누운 물체 긴 축 재접근용 (아래 필터와 따로)
      if (const auto r = robotPose(tf2_ros::fromMsg(msg.header.stamp))) {
        const auto & q = msg.pose.orientation;
        const double axis = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
        std::lock_guard<std::mutex> lock(mutex_);
        // 크기(/solo/object_size, 같은 stamp)가 뒤따라 와야 last_seen_object_ 가 된다 (병 전체가 보였는지 봄)
        pending_seen_ = SeenObject{
          std::chrono::steady_clock::now(),
          Item{r->x + std::cos(r->yaw) * bx - std::sin(r->yaw) * by, r->y + std::sin(r->yaw) * bx + std::cos(r->yaw) * by},
          r->yaw + axis, h, bx, rclcpp::Time(msg.header.stamp).seconds(), 0.0};
      }
    }
    // 12-14 09:34: 높이 0.03 m 바닥 잡음을 장애물로 영구 기억 → 누운 캔의 긴 축 끝 설 자리를 막아 못 집음.
    // 쓰레기 중 가장 낮은 누운 종이팩이 0.045 m → 0.04 m 미만은 기억 안 함 (집을 대상은 스캔·Lens 로 따로 찾음)
    if (h < 0.04 || h > 0.25 || bx < 0.15 || bx > 0.8 || std::abs(by) > 0.4) {
      return;
    }
    const auto robot = robotPose(tf2_ros::fromMsg(msg.header.stamp));
    if (!robot) {
      return;
    }
    const Item p{robot->x + std::cos(robot->yaw) * bx - std::sin(robot->yaw) * by,
      robot->y + std::sin(robot->yaw) * bx + std::cos(robot->yaw) * by};
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (costmap_) {  // 벽·기둥(치명 칸)에 붙은 것은 쓰레기가 아님
        const auto & info = costmap_->info;
        const int u = static_cast<int>(std::floor((p.x - info.origin.position.x) / info.resolution));
        const int v = static_cast<int>(std::floor((p.y - info.origin.position.y) / info.resolution));
        if (u < 0 || v < 0 || u >= static_cast<int>(info.width) || v >= static_cast<int>(info.height) ||
          costmap_->data[v * info.width + u] < 0 || costmap_->data[v * info.width + u] >= 100)
        {
          return;
        }
      }
    }
    // 주행 중이라 연달아 본 같은 병도 지도에서 0.16 m 까지 어긋났다 (12-12 23:33 로그 재계산) → 0.20 m 안이면 같은 것
    const bool again = last_depth_object_ && std::hypot(last_depth_object_->x - p.x, last_depth_object_->y - p.y) < 0.20;
    last_depth_object_ = p;
    if (!again) {
      return;
    }
    // 12-13 01:54: 수거함 상자 아래쪽을 쓰레기로 기억 → known_(집을 대상)에도 들어가 수거함 앞 (-1.95, -0.35) 을 집으러 가서
    // 수거함을 침. → 수거함 입구 앞 0.35 m 안은 버리고, 주행 중 본 것은 장애물 전용(seen_obstacles_)으로만 쓴다
    if (recycle_solo::target::nearBin(p, binFronts())) {
      return;
    }
    std::lock_guard<std::mutex> lock(items_mutex_);
    if (target_ && std::hypot(target_->x - p.x, target_->y - p.y) < 0.30) {
      return;  // 집으러 가는 대상 (이미 장애물·목표)
    }
    for (const auto * list : {&known_, &seen_obstacles_}) {
      for (const auto & k : *list) {
        if (std::hypot(k.x - p.x, k.y - p.y) < 0.15) {
          return;  // 이미 기억함
        }
      }
    }
    seen_obstacles_.push_back(p);
    RCLCPP_INFO(logger(), "  주행 중 손목 카메라로 물체 (%.2f, %.2f) 를 봄 (높이 %.2f m) → 장애물로만 기억", p.x, p.y, h);
  }

  void onScan(const sensor_msgs::msg::LaserScan & msg)
  {
    if (!scan_pose_) {
      try {
        const auto t = tf_buffer_->lookupTransform("base_footprint", msg.header.frame_id, tf2::TimePointZero).transform;
        const auto & q = t.rotation;
        scan_pose_ = RobotPose{t.translation.x, t.translation.y,
          std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))};
      } catch (const tf2::TransformException &) {
        return;
      }
    }
    const auto robot = robotPose(tf2_ros::fromMsg(msg.header.stamp));
    if (!robot) {
      return;
    }
    std::vector<std::pair<double, double>> points, base_points;
    for (size_t i = 0; i < msg.ranges.size(); ++i) {
      const double r = msg.ranges[i];
      if (!std::isfinite(r) || r < 0.12) {  // 0.12 m 안은 로봇 자기 부품
        continue;
      }
      const double a = scan_pose_->yaw + msg.angle_min + i * msg.angle_increment;
      const double bx = scan_pose_->x + r * std::cos(a), by = scan_pose_->y + r * std::sin(a);
      base_points.emplace_back(bx, by);
      points.emplace_back(
        robot->x + std::cos(robot->yaw) * bx - std::sin(robot->yaw) * by,
        robot->y + std::sin(robot->yaw) * bx + std::cos(robot->yaw) * by);
    }
    std::lock_guard<std::mutex> lock(mutex_);
    scan_points_ = std::move(points);
    scan_base_points_ = std::move(base_points);
    scan_time_ = std::chrono::steady_clock::now();
  }

  // 멈춰 있을 때 라이다를 지도 벽에 맞춰 보고, 확실히 더 잘 맞는 자리가 있으면 AMCL 에 /initialpose 로 알려 준다.
  // 지도에 맞는 점이 relocalize_min_gain 이상 늘 때만 고치므로 평소엔 아무것도 안 한다. 수거함 몸통처럼 지도에 없는 면은
  // 어느 후보에서나 똑같이 안 맞으므로 비교에 영향이 적다
  void relocalize(const char * when)
  {
    if (!matcher_.loaded() || driverStopped()) {  // 드라이버가 죽으면 odom 이 없어 위치가 엉뚱하게 나온다
      return;
    }
    // 멈춘 뒤 찍힌 스캔을 쓴다
    const auto stopped = std::chrono::steady_clock::now();
    std::this_thread::sleep_for(1s);
    const auto robot = robotPose();
    std::vector<std::pair<double, double>> points;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (scan_time_ > stopped) {
        points = scan_base_points_;
      }
    }
    if (!robot || points.size() < 100) {
      RCLCPP_WARN(logger(), "위치 확인 (%s): 새 라이다 스캔이 없음", when);
      return;
    }
    recycle_solo::Pose2D start{robot->x, robot->y, robot->yaw, 0.0};
    start.score = matcher_.score(points, start);
    // 지금 자리가 잘 안 맞으면 (relocalize_wide_below 미만) 넓게 찾는다
    const auto fit = matcher_.match(points, start, start.score < relocalize_wide_below_);
    const double shift = std::hypot(fit.x - start.x, fit.y - start.y);
    const double turn = std::remainder(fit.yaw - start.yaw, 2 * M_PI);
    RCLCPP_INFO(
      logger(), "위치 확인 (%s): 벽 맞춤 점수 %.0f → %.0f (x %+.3f y %+.3f m, 방향 %+.1f°)", when,
      start.score * 100, fit.score * 100, fit.x - start.x, fit.y - start.y, turn * 180 / M_PI);
    if (start.score < relocalize_min_score_ && fit.score < relocalize_min_score_) {
      RCLCPP_ERROR(
        logger(), "위치를 잃음: 지금 자리 %.0f 점, 가장 잘 맞는 자리 %.0f 점 (%.0f 점 미만) — 미션 멈춤. "
        "RViz 2D Pose Estimate 로 위치를 알려 주거나 시작 모서리에서 Nav2 를 다시 켤 것",
        start.score * 100, fit.score * 100, relocalize_min_score_ * 100);
      lost_ = true;
      return;
    }
    if (fit.score < relocalize_min_score_ || fit.score - start.score < relocalize_min_gain_ ||
      (shift < 0.02 && std::abs(turn) < 1.0 * M_PI / 180.0))
    {
      return;
    }
    geometry_msgs::msg::PoseWithCovarianceStamped msg;
    msg.header.frame_id = "map";
    msg.header.stamp = local_.now();
    msg.pose.pose.position.x = fit.x;
    msg.pose.pose.position.y = fit.y;
    msg.pose.pose.orientation.z = std::sin(fit.yaw / 2);
    msg.pose.pose.orientation.w = std::cos(fit.yaw / 2);
    msg.pose.covariance[0] = msg.pose.covariance[7] = 0.03 * 0.03;
    msg.pose.covariance[35] = std::pow(2.0 * M_PI / 180.0, 2);
    initial_pose_pub_->publish(msg);
    // AMCL 이 새 위치를 낼 때까지 (최대 3 초)
    for (int i = 0; i < 30; ++i) {
      std::this_thread::sleep_for(100ms);
      const auto now = robotPose();
      if (now && std::hypot(now->x - fit.x, now->y - fit.y) < 0.01) {
        break;
      }
    }
    RCLCPP_INFO(logger(), "  AMCL 위치를 (%.3f, %.3f) %.1f° 로 고침", fit.x, fit.y, fit.yaw * 180 / M_PI);
  }

  // (x, y) 에 yaw 로 섰을 때 차체(+ spot_margin) 안에 들어오는 라이다 점이 있으면 그 점
  std::optional<std::pair<double, double>> spotBlocked(double x, double y, double yaw)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    for (const auto & [px, py] : scan_points_) {
      const double dx = px - x, dy = py - y;
      const double fx = std::cos(yaw) * dx + std::sin(yaw) * dy;
      const double fy = -std::sin(yaw) * dx + std::cos(yaw) * dy;
      if (fx > kBodyRear - spot_margin_ && fx < kBodyFront + spot_margin_ &&
        std::abs(fy) < kBodyHalfWidth + spot_margin_)
      {
        return std::make_pair(px, py);
      }
    }
    return std::nullopt;
  }

  // 물체가 0.2~0.6 m 안인데 방향만 틀어져 있으면 제자리에서 돌아 물체를 본다.
  // 12-08 미션: 물체 0.41 m 앞 28° 에서 Nav2 가 뒤쪽 목표로 못 가 "진전 없음" 을 반복했다
  bool turnToItem(const Item & item, const std::function<bool()> & close_to_item)
  {
    const auto robot = robotPose();
    if (!robot) {
      return false;
    }
    const double d = std::hypot(item.x - robot->x, item.y - robot->y);
    if (d < 0.2 || d > 0.6) {
      return false;
    }
    const double bearing = std::remainder(std::atan2(item.y - robot->y, item.x - robot->x) - robot->yaw, 2 * M_PI);
    return spinBy(bearing) && close_to_item();
  }

  // Nav2 Spin (behavior_server, 충돌 확인함) 으로 angle 만큼 제자리 회전 (+ 왼쪽)
  bool spinBy(double angle)
  {
    if (driverStopped()) {
      return false;
    }
    if (!spin_->wait_for_action_server(2s)) {
      RCLCPP_WARN(logger(), "  Nav2 spin 이 없음");
      return false;
    }
    Spin::Goal goal;
    goal.target_yaw = angle;
    goal.time_allowance.sec = 10;
    RCLCPP_INFO(logger(), "  제자리 회전 %+.0f°", angle * 180 / M_PI);
    auto goal_future = spin_->async_send_goal(goal);
    if (goal_future.wait_for(5s) != std::future_status::ready || !goal_future.get()) {
      RCLCPP_WARN(logger(), "  회전 목표를 안 받음");
      return false;
    }
    auto result_future = spin_->async_get_result(goal_future.get());
    if (!waitResult(result_future, 15.0)) {
      spin_->async_cancel_goal(goal_future.get());
      return false;
    }
    const bool ok = result_future.get().code == rclcpp_action::ResultCode::SUCCEEDED;
    if (!ok) {
      RCLCPP_WARN(logger(), "  회전 실패 (옆이 막혔을 수 있음)");
    }
    return ok;
  }

  // Nav2 BackUp (behavior_server, 뒤 충돌 확인함) 으로 distance 만큼 똑바로 후진
  bool backUp(double distance)
  {
    if (driverStopped()) {
      return false;
    }
    if (!backup_->wait_for_action_server(2s)) {
      RCLCPP_WARN(logger(), "  Nav2 backup 이 없음");
      return false;
    }
    BackUp::Goal goal;
    goal.target.x = distance;
    goal.speed = 0.08;
    goal.time_allowance.sec = 10;
    RCLCPP_INFO(logger(), "  %.2f m 후진", distance);
    auto goal_future = backup_->async_send_goal(goal);
    if (goal_future.wait_for(5s) != std::future_status::ready || !goal_future.get()) {
      RCLCPP_WARN(logger(), "  후진 목표를 안 받음");
      return false;
    }
    auto result_future = backup_->async_get_result(goal_future.get());
    if (!waitResult(result_future, 15.0)) {
      backup_->async_cancel_goal(goal_future.get());
      return false;
    }
    bool ok = result_future.get().code == rclcpp_action::ResultCode::SUCCEEDED;
    if (!ok) {
      // Nav2 BackUp 은 수거함·벽에 붙어 있으면 출발 자리부터 충돌로 보고 거부한다 (12-09: 넣은 뒤 후진 매번 실패).
      // 라이다로 뒤를 보며 직접 후진한다
      RCLCPP_WARN(logger(), "  Nav2 후진 실패 → 라이다 보며 직접 %.2f m 후진", distance);
      ok = moveBody(0.0, -distance, kDirectGoalFloor);
      if (!ok) {
        RCLCPP_WARN(logger(), "  후진 실패 (뒤가 막혔을 수 있음)");
      }
    }
    return ok;
  }

  // good_enough 가 있으면 주행 중 0.5 s 마다 보고, 참이면 거기서 멈추고 도착으로 본다
  // Nav2 로 (x, y, yaw) 에 간다. 막히면(stuck_time 동안 거의 안 움직임) 또는 실패하면 escape_distance 만큼
  // 뒤로 빠진 뒤(뒤가 막혔으면 앞으로) 같은 목표로 다시 경로를 찾는다 (escape_tries 번까지, 전체 timeout 안에서).
  // 12-08 미션: 상자 사이에 차체가 끼어 Nav2 가 서 있는 자리부터 충돌로 보고("Path validation failed [0]")
  // 목표마다 60 초씩 기다리기만 했다
  // 이번 미션 스캔 자리들(scan_spots_)이 못 본 바닥 중 가장 큰 덩어리를 보는 자리로 간다 (blind_spot.hpp).
  // 벽·기억한 쓰레기는 global costmap 에서 시선을 가린다. 갈 곳이 없거나 못 가면 false
  bool goBlindSpot(const char * why)
  {
    const auto robot = robotPose();
    recycle_solo::blind::Grid g;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!costmap_ || !robot) {
        RCLCPP_WARN(logger(), "%s — costmap·위치가 없어 사각지대를 못 셈", why);
        return false;
      }
      const auto & info = costmap_->info;
      g.w = info.width; g.h = info.height; g.res = info.resolution;
      g.ox = info.origin.position.x; g.oy = info.origin.position.y;
      g.data = costmap_->data;
    }
    recycle_solo::blind::Params q;
    q.max_r = blind_max_range_;
    q.stand_clear = turn_room_;
    const auto r = recycle_solo::blind::find(g, scan_spots_, {robot->x, robot->y, robot->yaw}, q);
    if (!r) {
      RCLCPP_INFO(logger(), "%s — 스캔 %zu 곳에서 경기장을 다 봄 (사각지대 없음)", why, scan_spots_.size());
      return false;
    }
    RCLCPP_INFO(logger(), "%s → 못 본 바닥 (%.2f, %.2f) %.2f m² 를 보는 자리 (%.2f, %.2f) %.0f° 로 가서 스캔 (%d/%d 칸 보임)",
      why, r->cx, r->cy, r->cells * g.res * g.res, r->stand.x, r->stand.y, r->stand.yaw * 180.0 / M_PI, r->visible, r->cells);
    log_.write("blind_spot", "\"unseen\":[" + std::to_string(r->cx) + "," + std::to_string(r->cy) + "],\"to\":[" +
      std::to_string(r->stand.x) + "," + std::to_string(r->stand.y) + "," + std::to_string(r->stand.yaw) + "]");
    // 관측 자리는 Nav2 도착(0.15 m 안)이면 충분하다. 직접 마무리는 costmap 을 안 봐서 12-12 pa3 가 벽 2 cm 앞까지 갔다
    no_direct_finish_ = true;
    bool moved = moveArm(carry_pose_) && navigate(r->stand.x, r->stand.y, r->stand.yaw);
    no_direct_finish_ = false;
    if (!moved) {
      RCLCPP_WARN(logger(), "사각지대 보는 자리로 못 감");
      return false;
    }
    // 라이다보다 낮은 쓰레기는 Nav2 가 밀고 간다. 밀린 물체는 차체 앞 스캔 사각(0.36 m 안)에 남으므로 조금 물러나서 본다
    backUp(0.25);
    return true;
  }

  bool navigate(
    double x, double y, double yaw, double timeout = 120.0,
    const std::function<bool()> & good_enough = nullptr)
  {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(timeout);
    // 벽 옆(물체·수거함 앞)에서 바로 돌면 차체 뒤 모서리가 벽에 걸린다 (12-08: 벽에서 0.29 m 자리에서 돌다 붙음)
    clearFromWalls("출발 전");
    for (int attempt = 0;; ++attempt) {
      const double left = std::chrono::duration<double>(deadline - std::chrono::steady_clock::now()).count();
      const auto result = navigateOnce(x, y, yaw, left, good_enough);
      if (result != NavResult::kFailed) {
        return result == NavResult::kArrived;
      }
      if (driverStopped()) {
        return false;
      }
      // 막히거나 실패하는 건 위치가 틀려 Nav2 가 벽·상자를 엉뚱한 데서 보는 탓일 때가 많다 (12-08: 37 cm 어긋난 채
      // 뒤로 빠지기도 "Collision Ahead" 로 실패). 먼저 벽에 맞춰 위치를 고친 뒤 빠져나온다
      relocalize("막힘");
      if (lost_) {  // 12-11: 위치를 잃었는데 탈출 후진을 계속하다 다른 로봇을 쳤다 → 그 자리에서 멈춘다
        RCLCPP_ERROR(logger(), "  위치를 잃어 빠져나오기도 하지 않고 멈춤");
        stopNow();
        return false;
      }
      if (attempt >= escape_tries_ ||
        std::chrono::duration<double>(deadline - std::chrono::steady_clock::now()).count() < 10.0)
      {
        return false;
      }
      RCLCPP_INFO(logger(), "  빠져나와 다시 경로 찾기 (%d/%d)", attempt + 1, escape_tries_);
      // 벽·상자에 닿아 있으면 Nav2 후진·직진은 출발 자리부터 충돌로 보고 거부한다 → 직접 천천히 떼어 낸다
      if (!clearFromWalls("막힘") && !backUp(escape_distance_)) {
        driveStraight(escape_distance_ * 0.7);
      }
    }
  }

  // ---- 벽에서 떼기 (Nav2 를 거치지 않고 /cmd_vel 로 천천히) ----
  // 차체 (base_footprint 기준 사각형, 여유 없음). 라이다는 차체 둘레 자기 부품도 찍는다 (12-08 실측: 오른쪽 뒤
  // (-0.12, -0.17) 에 늘 점 → 벽으로 보고 출발 전마다 헛돌았다). scan_filter_node 와 같이 사각형 + 2 cm 안 점은 버린다
  static constexpr double kSelfMargin = 0.02;
  static constexpr double kRear = -0.205, kFront = 0.125, kHalfWidth = 0.16;

  // 몸 기준 점 (x, y) 에서 차체 사각형까지 거리 (안이면 음수)
  static double rectDistance(double x, double y)
  {
    const double dx = std::max({kRear - x, 0.0, x - kFront});
    const double dy = std::max(std::abs(y) - kHalfWidth, 0.0);
    if (dx > 0.0 || dy > 0.0) {
      return std::hypot(dx, dy);
    }
    return -std::min({x - kRear, kFront - x, kHalfWidth - std::abs(y)});
  }

  // 출발 자리 기준 몸 자세 (x, y, yaw) 에 섰을 때: 차체까지 가장 가까운 점 거리, 가운데까지 가장 가까운 점 거리
  static std::pair<double, double> clearanceAt(
    const std::vector<std::pair<double, double>> & points, double x, double y, double yaw)
  {
    double rect = 1e9, center = 1e9;
    const double c = std::cos(yaw), s = std::sin(yaw);
    for (const auto & [px, py] : points) {
      const double dx = px - x, dy = py - y;
      const double qx = c * dx + s * dy, qy = -s * dx + c * dy;
      rect = std::min(rect, rectDistance(qx, qy));
      center = std::min(center, std::hypot(qx, qy));
    }
    return {rect, center};
  }

  // 넣은 뒤 후진하지 못한 자리를 기억해 다음부터 쓰지 않는다.
  // data/bad_drop_spots.csv 에 남겨 다음 미션에도 쓴다. 지우려면 그 파일을 지운다.
  // 12-11 6·8·9 회차: carton 넣을 자리 (-0.33, -0.25) 에서 세 번 모두 넣은 뒤 차체→점 3 cm 로 갇혔다
  // 차체→점 거리로는 못 가린다: 3 cm 에서 갇혔지만 캔 수거함에서는 2.7 cm 에서도 후진했다 (12-11 10 회차)
  void rememberBadDropSpot(
    const std::optional<RobotPose> & pose, const std::pair<double, double> & space, bool backed)
  {
    if (!pose || backed) {
      return;
    }
    bad_drop_spots_.emplace_back(pose->x, pose->y);
    std::ofstream(data_ + "/bad_drop_spots.csv", std::ios::app) << pose->x << ',' << pose->y << '\n';
    RCLCPP_WARN(
      logger(), "  넣을 자리 (%.2f, %.2f) 는 넣은 뒤 갇힘 (차체→점 %.3f m) — 다음부터 쓰지 않음", pose->x, pose->y,
      space.second);
  }

  void loadBadDropSpots()
  {
    std::ifstream in(data_ + "/bad_drop_spots.csv");
    double x = 0.0, y = 0.0;
    char comma = 0;
    while (in >> x >> comma >> y) {
      bad_drop_spots_.emplace_back(x, y);
    }
    if (!bad_drop_spots_.empty()) {
      RCLCPP_INFO(logger(), "넣은 뒤 갇혔던 자리 %zu 곳은 넣을 자리로 쓰지 않음 (data/bad_drop_spots.csv)", bad_drop_spots_.size());
    }
  }

  // 지금 자리의 여유 공간: {가운데에서 가장 가까운 라이다 점, 차체 사각형에서 가장 가까운 점} (m). 라이다가 없으면 NaN
  std::pair<double, double> spaceNow()
  {
    const auto points = freshBodyPoints();
    if (points.empty()) {
      return {std::nan(""), std::nan("")};
    }
    const auto [rect, center] = clearanceAt(points, 0.0, 0.0, 0.0);
    return {center, rect};
  }

  // 도착한 자리의 여유 공간과 그 자리에서 한 다음 동작의 결과를 data/debug/space_log.csv 에 한 줄씩 남긴다.
  // 몇 cm 이하면 갇히는지 숫자로 정하려는 기록 (12-11 사용자 요청: "빠져나갈 수 있는 자리" 근거 모으기)
  // cost: 그 자리의 costmap 비용 (모르면 -1)
  void logSpace(const std::string & place, const std::pair<double, double> & space, double cost, const std::string & result)
  {
    const auto robot = robotPose();
    RCLCPP_INFO(
      logger(), "  [공간] %s: 가운데→점 %.3f m, 차체→점 %.3f m → %s", place.c_str(), space.first, space.second,
      result.c_str());
    const std::string file = data_ + "/debug/space_log.csv";
    const bool is_new = !std::ifstream(file).good();
    std::ofstream out(file, std::ios::app);
    if (is_new) {
      out << "time,place,x,y,yaw_deg,center_m,rect_m,cost,result\n";
    }
    out << std::fixed << std::setprecision(3) << robot_.now().seconds() << ',' << place << ',' << (robot ? robot->x : NAN) <<
      ',' << (robot ? robot->y : NAN) << ',' << (robot ? robot->yaw * 180 / M_PI : NAN) << ',' << space.first << ',' <<
      space.second << ',' << cost << ',' << result << '\n';
  }

  std::optional<RobotPose> odomPose()
  {
    try {
      const auto t = tf_buffer_->lookupTransform("odom", "base_footprint", tf2::TimePointZero).transform;
      const auto & q = t.rotation;
      return RobotPose{t.translation.x, t.translation.y,
        std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))};
    } catch (const tf2::TransformException &) {
      return std::nullopt;
    }
  }

  // 멈춘 뒤 새로 찍힌 라이다 점 (몸 기준, 차체 안 자기 부품은 뺌). 1 초 안에 안 오면 빈 목록
  std::vector<std::pair<double, double>> freshBodyPoints()
  {
    const auto asked = std::chrono::steady_clock::now();
    for (int i = 0; i < 20; ++i) {
      std::this_thread::sleep_for(50ms);
      std::lock_guard<std::mutex> lock(mutex_);
      if (scan_time_ > asked) {
        std::vector<std::pair<double, double>> points;
        for (const auto & [x, y] : scan_base_points_) {
          if (rectDistance(x, y) > kSelfMargin) {
            points.emplace_back(x, y);
          }
        }
        return points;
      }
    }
    return {};
  }

  // 가운데에서 turn_clearance 안에 라이다 점이 있으면 (돌면 모서리가 닿을 수 있으면) 조금씩 떼어 낸다.
  // 후보 = 제자리 회전 a 뒤 직진 d. 움직이는 내내 차체가 지금보다 점에 더 가까워지지 않는 것 중 가운데가 가장
  // 멀어지는 것을 고른다. 옆이 벽이면 차체가 비대칭(앞 0.125, 뒤 0.205)이라 한 번에 안 되므로 4 번까지 되풀이.
  // 움직였으면 true
  // 집기 실패 뒤 벽 앞이면 경기장 가운데로 가서 스캔한다. 벽 앞에서는 카메라가 벽만 보고 경기장 안쪽을 못 본다
  // (12-10 미션: 벽에서 10 cm 의 가짜 물체를 집으러 갔다가 그 자리에서 벽을 보고 스캔 → 스캔 실패로 미션 끝,
  //  진짜 쓰레기는 벽에서 30 cm 에 남음). 가운데에서는 방금 있던 쪽 반대(경기장 안쪽)를 본다
  void moveToCenterIfNearWall()
  {
    const auto points = freshBodyPoints();
    if (points.size() < 50) {
      return;
    }
    const double center_gap = clearanceAt(points, 0, 0, 0).second;
    if (center_gap >= scan_wall_clearance_) {
      return;
    }
    const auto robot = robotPose();
    const double yaw = robot ? std::atan2(center_y_ - robot->y, center_x_ - robot->x) : 0.0;
    RCLCPP_INFO(
      logger(), "벽 앞 (가운데→가장 가까운 점 %.2f m) → 경기장 가운데 (%.2f, %.2f) 로 가서 스캔", center_gap, center_x_,
      center_y_);
    if (moveArm(carry_pose_) && navigate(center_x_, center_y_, yaw)) {
      backUp(0.25);  // 가운데로 밀고 간 물체가 카메라 사각(차체 앞)에 남지 않게
    } else {
      RCLCPP_WARN(logger(), "가운데로 못 감 → 지금 자리에서 스캔");
    }
  }

  // 기억한 쓰레기 자리 (몸 기준). 라이다보다 낮아 라이다 점에는 없다
  std::vector<std::pair<double, double>> itemBodyPoints()
  {
    const auto robot = robotPose();
    std::vector<std::pair<double, double>> points;
    if (!robot) {
      return points;
    }
    const double c = std::cos(robot->yaw), s = std::sin(robot->yaw);
    std::lock_guard<std::mutex> lock(items_mutex_);
    for (const auto & item : known_) {
      const double dx = item.x - robot->x, dy = item.y - robot->y;
      points.emplace_back(c * dx + s * dy, -s * dx + c * dy);
    }
    return points;
  }

  // clearance: 가운데에서 이 거리 안에 점이 없어질 때까지 뗀다 (기본 turn_clearance)
  bool clearFromWalls(const char * when, double clearance = -1.0)
  {
    if (clearance < 0.0) {
      clearance = turn_clearance_;
    }
    bool moved = false;
    for (int round = 0; round < 4; ++round) {
      const auto points = freshBodyPoints();
      if (points.size() < 50) {
        return moved;
      }
      const auto [rect0, center0] = clearanceAt(points, 0, 0, 0);
      if (center0 >= clearance) {
        if (moved) {
          RCLCPP_INFO(logger(), "  벽에서 뗌 (가운데→가장 가까운 점 %.2f m)", center0);
        }
        return moved;
      }
      const double floor = std::min(rect0, 0.02) - 0.005;  // 지금보다 더 붙지 않게
      // 쓰레기를 밀지 않게 차체가 쓰레기 가운데에서 kItemClearance 안으로 들어가는 움직임도 뺀다. 이미 그 안이면
      // 지금보다 더 붙지만 않으면 된다 (12-10 미션: 떼려고 앞으로 15 cm 가다 집으려던 물체를 밀어 80° 돌아감)
      const auto items = itemBodyPoints();
      const double item_floor = std::min(clearanceAt(items, 0, 0, 0).first, kItemClearance) - 0.005;
      double best_center = center0 + 0.01, best_a = 0, best_d = 0;
      for (double a_deg : {0.0, 10.0, -10.0, 20.0, -20.0, 35.0, -35.0, 60.0, -60.0, 90.0, -90.0}) {
        for (double d : {0.0, 0.05, -0.05, 0.10, -0.10, 0.15, -0.15}) {
          if (a_deg == 0.0 && d == 0.0) {
            continue;
          }
          const double a = a_deg * M_PI / 180.0;
          bool ok = true;
          for (int k = 1; k <= 8 && ok; ++k) {  // 돌기
            ok = clearanceAt(points, 0, 0, a * k / 8).first >= floor &&
              clearanceAt(items, 0, 0, a * k / 8).first >= item_floor;
          }
          for (int k = 1; k <= 8 && ok; ++k) {  // 곧게
            const double x = d * k / 8 * std::cos(a), y = d * k / 8 * std::sin(a);
            ok = clearanceAt(points, x, y, a).first >= floor && clearanceAt(items, x, y, a).first >= item_floor;
          }
          if (!ok) {
            continue;
          }
          const double center = clearanceAt(points, d * std::cos(a), d * std::sin(a), a).second;
          if (center > best_center + 1e-3) {
            best_center = center, best_a = a, best_d = d;
          }
        }
      }
      if (best_center <= center0 + 0.01) {
        RCLCPP_WARN(logger(), "  %s: 벽·장애물에 붙어 있는데 (가운데→점 %.2f m) 뗄 방향이 없음", when, center0);
        return moved;
      }
      RCLCPP_INFO(
        logger(), "  %s: 벽·장애물이 가까움 (가운데→점 %.2f m) → %+.0f° 돌고 %+.2f m (→ %.2f m)", when, center0,
        best_a * 180 / M_PI, best_d, best_center);
      if (!moveBody(best_a, best_d, floor)) {
        return moved;
      }
      moved = true;
    }
    return moved;
  }

  // 12-13 기록 분석: 누운 물체 맞춤 25 건 중 성공 2 건, 19 건은 첫 측정부터 크게 틀어짐(회전 20° 넘음·옆 0.15 m 넘음).
  // 접근 자리를 긴 축과 상관없이 골라 맞춤(align_node)이 후진·60~120° 회전·0.3~0.5 m 직진으로 돌아 들어가다 좁은 곳에서
  // 막히거나 라이다가 못 보는 쓰레기를 밟았다. → 맞춤 전에 손목 깊이 탐지로 긴 축을 보고, 크게 틀어졌으면 긴 축 방향
  // 접근 자리(둘 중 차체가 들어가는 쪽)로 Nav2 로 다시 간다 (costmap 으로 쓰레기·벽을 피함). 맞춤은 작은 보정만.
  // 같은 날 녹화로 계산: 누운 물체 시도 7 건 모두 긴 축 방향 자리 중 하나 이상이 지도상 비어 있었다
  void approachAlongAxis(const Item & item)
  {
    std::optional<SeenObject> seen;
    // 12-13 01:39: 마지막 회전 중에 찍힌 병 일부(길이 0.106 m, 점 3 개) 탐지로 긴 축을 69° 로 잘못 보고 재접근 → 도착해 보니
    // 여전히 59° 틀어짐. → 멈춘 뒤(지금 + 0.2 s) 찍힌, 병 전체(긴 변 0.12 m 이상)가 보인 탐지만 쓴다.
    // 같은 날 기록에 적용: 그런 탐지가 있던 14 건 중 10 건이 맞춤 첫 측정과 긴 축 10° 안 (나머지 17° 안)
    const double still_since = robot_.now().seconds() + 0.2;
    for (int i = 0; i < 25 && rclcpp::ok(); ++i) {  // 2.5 초까지: 대상 0.3 m 안의 새 탐지 (Lens 위치 오차 감안)
      {
        std::lock_guard<std::mutex> lock(mutex_);
        // 0.45 m 넘게 먼 탐지는 건너뛰고 더 기다린다 (12-13 01:37: 도착 직후 0.534 m 탐지로 바로 포기, 0.5 s 뒤 0.413 m 가 옴)
        if (last_seen_object_ && std::chrono::steady_clock::now() - last_seen_object_->when < 1s &&
          std::hypot(last_seen_object_->at.x - item.x, last_seen_object_->at.y - item.y) < 0.3 &&
          last_seen_object_->range <= 0.45 && last_seen_object_->stamp >= still_since && last_seen_object_->length >= 0.12)
        {
          seen = last_seen_object_;
        }
      }
      if (seen) {
        break;
      }
      std::this_thread::sleep_for(100ms);
    }
    const auto robot = robotPose();
    if (!seen || !robot || seen->height >= axis_lying_height_) {
      return;  // 0.45 m 안에서 안 보이거나 서 있음 → 맞춤이 그대로 맞춘다
    }
    const double off = std::remainder(seen->axis_map - robot->yaw, M_PI);  // 긴 축과 정면 차이 (-90°~90°)
    if (std::abs(off) <= axis_turn_limit_) {
      return;
    }
    // 긴 축 두 방향 중 지금 정면에 가까운 쪽부터
    std::vector<double> headings{seen->axis_map, seen->axis_map + M_PI};
    std::sort(headings.begin(), headings.end(), [&](double a, double b) {
        return std::abs(std::remainder(a - robot->yaw, 2 * M_PI)) < std::abs(std::remainder(b - robot->yaw, 2 * M_PI));
      });
    for (const double h : headings) {
      const double gx = seen->at.x - approach_distance_ * std::cos(h), gy = seen->at.y - approach_distance_ * std::sin(h);
      const bool cost_ok = footprintCost(gx, gy, h).has_value();
      if (!cost_ok || spotBlocked(gx, gy, h)) {
        RCLCPP_INFO(logger(), "  긴 축 방향 자리 (%.2f, %.2f) %.0f° 못 씀: %s", gx, gy, h * 180 / M_PI,
          cost_ok ? "라이다 점·기억한 쓰레기와 겹침 (spotBlocked)" : "costmap 에서 차체가 장애물에 걸림");
        continue;
      }
      RCLCPP_INFO(logger(), "  누운 물체 긴 축이 정면과 %.0f° 틀어짐 → 긴 축 방향 자리 (%.2f, %.2f) %.0f° 로 다시 감",
        off * 180 / M_PI, gx, gy, h * 180 / M_PI);
      if (moveArm(carry_pose_) && navigate(gx, gy, h, 60.0)) {
        return;
      }
    }
    RCLCPP_WARN(logger(), "  긴 축 방향 자리로 못 감 — 이 자리에서 맞춤");
  }

  // 그 자리에서 ±turn 제자리 회전해도 차체가 라이다 점에 margin 안으로 다가가지 않나 (맞춤이 도는 공간).
  // 12-12 22:50: 출발 구석은 차체 둘레 빈 공간 11 cm 로 성공한 자리(10~15 cm)와 거리만으로는 같았는데,
  // +18° 돌면 뒤 모서리가 벽 5 cm 안에 들어가 맞춤이 멈췄다 → 실제로 돌려 본다 (align_node blocked() 와 같은 식)
  bool roomToTurn(double turn, double margin)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    for (const auto & [x, y] : scan_base_points_) {
      if (rectDistance(x, y) <= kSelfMargin) {
        continue;  // 자기 부품
      }
      for (double a = -turn; a <= turn + 1e-9; a += 3.0 * M_PI / 180.0) {
        const double bx = std::cos(a) * x + std::sin(a) * y, by = -std::sin(a) * x + std::cos(a) * y;
        if (rectDistance(bx, by) < margin && !(bx > kFront && std::abs(by) < 0.10)) {  // 앞 물체 자리는 뺌
          return false;
        }
      }
    }
    return true;
  }

  // odom 을 보며 제자리 회전 a(rad) 뒤 직진 d(m). 움직이는 중 차체에서 점까지가 floor - 1 cm 보다 줄면 멈춘다
  bool moveBody(double a, double d, double floor)
  {
    if (driverStopped()) {
      return false;
    }
    const auto start = odomPose();
    if (!start) {
      RCLCPP_WARN(logger(), "  odom 을 못 읽어 안 움직임");
      return false;
    }
    auto send = [this](double v, double w) {
        geometry_msgs::msg::TwistStamped cmd;
        cmd.header.stamp = robot_.now();
        cmd.header.frame_id = "base_link";
        cmd.twist.linear.x = v;
        cmd.twist.angular.z = w;
        cmd_pub_->publish(cmd);
      };
    bool ok = true;
    for (int phase = 0; phase < 2 && ok; ++phase) {
      const auto begin = std::chrono::steady_clock::now();
      while (rclcpp::ok()) {
        const auto now = odomPose();
        if (!now || driverStopped()) {
          ok = false;
          break;
        }
        const double turned = std::remainder(now->yaw - start->yaw, 2 * M_PI);
        const double driven = std::hypot(now->x - start->x, now->y - start->y);
        const double left = phase == 0 ? a - turned : std::abs(d) - driven;
        if ((phase == 0 && std::abs(left) < 2.0 * M_PI / 180.0) || (phase == 1 && left < 0.005)) {
          break;
        }
        // 직진은 kDirectSpeed 라 거리에 맞춰 늘린다 (직접 주행, 12-09)
        // 회전은 0.3 rad/s 라 130° 면 7.6 s: 각도에 맞춰 늘린다 (12-10 미션: 큰 회전이 8 s 제한에 두 번 걸림)
        const double phase_seconds = phase == 0 ? std::abs(a) / 0.3 + 4.0 : std::abs(d) / kDirectSpeed + 3.0;
        const auto limit = std::chrono::duration<double>(std::max(8.0, phase_seconds));
        if (std::chrono::steady_clock::now() - begin > limit) {
          RCLCPP_WARN(logger(), "  떼기: 시간 초과");
          ok = false;
          break;
        }
        {
          std::lock_guard<std::mutex> lock(mutex_);
          double rect = 1e9;
          for (const auto & [x, y] : scan_base_points_) {
            // 12-14 05:01: 넣은 자리에서 앞 수거함이 이미 3.3 cm 라 후진 시작과 동시에 멈춤 → Nav2 가 그 자리에서 돌다 수거함을 침.
            // 직진할 때는 가는 쪽(후진이면 차체 가운데 뒤) 점만 본다. 멀어지는 쪽 점은 부딪힐 일이 없다
            if (phase == 1 && (d < 0.0 ? x > 0.0 : x < 0.0)) {
              continue;
            }
            const double r = rectDistance(x, y);
            if (r > kSelfMargin) {
              rect = std::min(rect, r);
            }
          }
          if (rect < floor - 0.01) {
            RCLCPP_WARN(logger(), "  떼기: 차체가 점에 %.3f m 까지 가까워져 멈춤", rect);
            ok = false;
            break;
          }
        }
        if (phase == 0) {
          send(0.0, std::copysign(0.3, left));
        } else {
          send(std::copysign(kDirectSpeed, d), 0.0);
        }
        std::this_thread::sleep_for(50ms);
      }
      send(0.0, 0.0);
      if (phase == 0 && d == 0.0) {
        break;
      }
    }
    for (int i = 0; i < 3; ++i) {  // 확실히 멈춤
      send(0.0, 0.0);
      std::this_thread::sleep_for(50ms);
    }
    return ok;
  }

  // 로봇이 (x, y, yaw) 에 설 때 차체 사각형이 지금 수거함(tag_x_, tag_y_) 몸통에서 bin_clearance 넘게 떨어져 있으면 true.
  // 몸통 = 태그 면에서 경기장 쪽(bin_approach_ 반대)으로 bin_depth, 옆으로 ±bin_half_width 인 사각형의 둘레 점
  bool binClear(double x, double y, double yaw) const
  {
    const double ax = -std::cos(bin_approach_), ay = -std::sin(bin_approach_);  // 태그 → 경기장 쪽
    const double sx = -ay, sy = ax;  // 옆 방향
    for (double u = 0.0; u <= bin_depth_ + 1e-9; u += 0.02) {
      for (double v = -bin_half_width_; v <= bin_half_width_ + 1e-9; v += 0.02) {
        const bool edge = u < 1e-9 || u > bin_depth_ - 0.02 + 1e-9 ||
          std::abs(v) > bin_half_width_ - 0.02 + 1e-9;
        if (!edge) {
          continue;
        }
        const double px = tag_x_ + u * ax + v * sx - x, py = tag_y_ + u * ay + v * sy - y;
        const double bx = std::cos(yaw) * px + std::sin(yaw) * py;
        const double by = -std::sin(yaw) * px + std::cos(yaw) * py;
        if (rectDistance(bx, by) < bin_clearance_) {
          return false;
        }
      }
    }
    return true;
  }

  // 제자리 회전 → 라이다 보며 직진(뒤면 후진) → 목표 방향으로 회전. 다 되면 true
  // 지금 자리 → (x, y) 직선을 차체가 지날 때 닿는 기억한 쓰레기. 차체 반폭 0.16 + 쓰레기 반지름 0.08
  std::optional<Item> itemOnPath(const RobotPose & from, double x, double y)
  {
    std::lock_guard<std::mutex> lock(items_mutex_);
    // 집으러 가는 대상도 포함 (접근 자리는 대상에서 approach_distance 밖이라 직선이 대상을 안 지남). 물체마다 위치 하나
    const std::vector<Item> all = oneItemPerObject();
    const double sx = x - from.x, sy = y - from.y, len2 = sx * sx + sy * sy;
    for (const auto & k : all) {
      const double t = len2 > 1e-9 ? std::clamp(((k.x - from.x) * sx + (k.y - from.y) * sy) / len2, 0.0, 1.0) : 0.0;
      if (std::hypot(from.x + t * sx - k.x, from.y + t * sy - k.y) < 0.24) {
        return k;
      }
    }
    return std::nullopt;
  }

  bool driveDirect(double x, double y, double yaw)
  {
    const auto robot = robotPose();
    if (!robot) {
      return false;
    }
    const double dx = x - robot->x, dy = y - robot->y;
    const double dist = std::hypot(dx, dy);
    double turn = std::remainder(std::atan2(dy, dx) - robot->yaw, 2 * M_PI);
    double d = dist;
    if (std::abs(turn) > M_PI / 2) {  // 뒤쪽이면 돌지 않고 후진
      turn = std::remainder(turn - M_PI, 2 * M_PI);
      d = -dist;
    }
    if (const auto hit = itemOnPath(*robot, x, y)) {
      // 직접 주행은 costmap 을 안 보고 라이다는 낮은 쓰레기를 못 본다 → 기억한 쓰레기가 차체 폭 안이면 Nav2 에 맡긴다
      RCLCPP_INFO(logger(), "  직접 주행 길에 기억한 쓰레기 (%.2f, %.2f) — 직접 안 감", hit->x, hit->y);
      return false;
    }
    if (dist < 0.03) {
      turn = 0.0;
      d = 0.0;
    }
    // 12-13 20:45: 캔을 쥐고 넣기 앞 자리로 직접 직진하다 칸막이 끝(-1.50, 0.77)을 정면으로 보고 가서, 마지막 회전 중
    // 차체가 3.5 cm 앞까지 감 (직접 주행은 경로 계산 없이 라이다로 4 cm 앞에서만 섬). 가는 길·마지막 회전 자리에서
    // 차체(+spot_margin)가 costmap 벽·장애물에 닿으면 직접 가지 않고 Nav2 (경로 계산) 에 맡긴다
    const double line_yaw = robot->yaw + turn;
    // 넣는 중에는 여유 3 cm (8 cm 는 수거함 앞 진입을 막았음, 21:37). 넣는 동안에도 옆 수거함은 costmap 에 있어 스치지 않게 본다
    // (12-14: 정면 넣을 자리는 회전 여유 7.9 cm 이상, 비스듬한 자리 몇 곳은 회전 중 옆 수거함·칸막이 0~3.9 cm)
    const double margin = in_drop_ ? spot_margin_ : direct_margin_;
    for (double s = 0.05; s < std::abs(d) + 1e-9; s += 0.05) {
      const double k = s / dist;
      if (!footprintCost(robot->x + k * dx, robot->y + k * dy, line_yaw, margin)) {
        RCLCPP_INFO(logger(), "  직접 주행 길 %.2f m 지점이 벽·장애물에 가까움 — 직접 안 감", s);
        return false;
      }
    }
    const double end_turn = std::remainder(yaw - line_yaw, 2 * M_PI);
    for (int i = 1; i <= 6; ++i) {
      if (!footprintCost(x, y, line_yaw + end_turn * i / 6, margin)) {
        RCLCPP_INFO(logger(), "  도착 자리에서 %.0f° 돌면 벽·장애물에 닿음 — 직접 안 감", end_turn * i / 6 * 180 / M_PI);
        return false;
      }
    }
    if (!moveBody(turn, d, kDirectGoalFloor)) {
      return false;
    }
    const auto now = robotPose();
    return now && moveBody(std::remainder(yaw - now->yaw, 2 * M_PI), 0.0, kDirectGoalFloor);
  }

  enum class NavResult { kArrived, kGaveUp, kFailed };

  // Nav2 목표 하나. kArrived 도착(또는 good_enough), kGaveUp 시간 다 씀, kFailed Nav2 실패·막힘
  NavResult navigateOnce(
    double x, double y, double yaw, double timeout, const std::function<bool()> & good_enough)
  {
    if (lost_ || driverStopped()) {  // 위치를 잃었거나 드라이버가 죽었으면 움직이지 않는다
      return NavResult::kFailed;
    }
    // 가까운 목표는 Nav2 대신 직접: 제자리 회전 → 라이다 보며 직진(뒤면 후진) → 목표 방향으로 회전.
    // 후진 금지 MPPI 는 40 cm 안 목표가 옆·뒤에 있으면 0.01 m/s 로 비비다 15 초 막힘을 되풀이했다
    // (12-09 미션: 12 cm 앞 다시 잴 자리에서 3 번, 다른 자리에서 또 3 번)
    if (const auto robot = robotPose()) {
      const double dx = x - robot->x, dy = y - robot->y;
      const double dist = std::hypot(dx, dy);
      // 넣는 중에는 트인 곳(drop_via)에서 수거함 앞 자리(0.62 m)까지도 직접 간다. Nav2 는 수거함 앞에서 15 초씩 두 번 섰다 (21:50)
      if (dist < (in_drop_ ? 0.80 : kDirectGoalRange)) {
        RCLCPP_INFO(logger(), "주행(직접): (%.2f, %.2f) 방향 %.0f°, %.2f m", x, y, yaw * 180 / M_PI, dist);
        if (driveDirect(x, y, yaw)) {
          RCLCPP_INFO(logger(), "  도착 (직접)");
          return NavResult::kArrived;
        }
        if (driverStopped()) {
          return NavResult::kFailed;
        }
        RCLCPP_WARN(logger(), "  직접 주행 실패 → Nav2 로");
      }
    }
    NavigateToPose::Goal goal;
    goal.pose.header.frame_id = "map";
    goal.pose.header.stamp = local_.now();
    goal.pose.pose.position.x = x;
    goal.pose.pose.position.y = y;
    goal.pose.pose.orientation.z = std::sin(yaw / 2);
    goal.pose.pose.orientation.w = std::cos(yaw / 2);
    RCLCPP_INFO(logger(), "주행: (%.2f, %.2f) 방향 %.0f°", x, y, yaw * 180 / M_PI);
    auto goal_future = nav_->async_send_goal(goal);
    if (goal_future.wait_for(10s) != std::future_status::ready || !goal_future.get()) {
      RCLCPP_WARN(logger(), "  Nav2 가 목표를 안 받음");
      return NavResult::kGaveUp;
    }
    const auto handle = goal_future.get();
    auto result_future = nav_->async_get_result(handle);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(timeout);
    // 목표에 이미 섰는데 Nav2 가 도착이라 하지 않고 "진전 없음" 만 되풀이하며 수십 초 서 있던 적이 있다
    // (12-08 미션: 가운데 자리 0.5 cm·2° 안에서 약 40 초). 그 정도면 도착으로 본다
    const auto at_goal = [&]() {
        const auto now = robotPose();
        return now && std::hypot(now->x - x, now->y - y) < 0.06 &&
               std::abs(std::remainder(now->yaw - yaw, 2 * M_PI)) < 0.15;
      };
    int at_goal_count = 0;
    // 막힘 판단: 마지막으로 움직인(5 cm·10° 넘게) 뒤 stuck_time 이 지나면
    auto moved_from = robotPose();
    auto moved_at = std::chrono::steady_clock::now();
    while (result_future.wait_for(500ms) != std::future_status::ready) {
      if (driverStopped()) {  // 목표는 driverStopped 가 취소했다
        return NavResult::kFailed;
      }
      at_goal_count = at_goal() ? at_goal_count + 1 : 0;
      if (at_goal_count >= 4) {  // 2 초 동안 계속 목표 안
        RCLCPP_INFO(logger(), "  목표 자리에 섰음 (Nav2 도착 알림 없이)");
        nav_->async_cancel_goal(handle);
        result_future.wait_for(5s);
        return NavResult::kArrived;
      }
      const auto now = robotPose();
      if (now && (!moved_from || std::hypot(now->x - moved_from->x, now->y - moved_from->y) > 0.05 ||
        std::abs(std::remainder(now->yaw - moved_from->yaw, 2 * M_PI)) > 10.0 * M_PI / 180.0))
      {
        moved_from = now;
        moved_at = std::chrono::steady_clock::now();
      }
      const double stuck = in_drop_ ? 15.0 : stuck_time_;
      if (std::chrono::duration<double>(std::chrono::steady_clock::now() - moved_at).count() > stuck &&
        !(good_enough && good_enough()))
      {
        RCLCPP_WARN(logger(), "  %.0f 초 동안 거의 안 움직임 — 막힘, 취소", stuck);
        nav_->async_cancel_goal(handle);
        result_future.wait_for(5s);
        return NavResult::kFailed;
      }
      const bool enough = good_enough && good_enough();
      if (enough || std::chrono::steady_clock::now() > deadline) {
        if (enough) {
          RCLCPP_INFO(logger(), "  충분히 가까워 여기서 멈춤");
        } else {
          RCLCPP_WARN(logger(), "  %.0f 초 안에 도착 못 함 — 취소", timeout);
        }
        // 취소가 끝날 때까지 기다린다. 바로 다음 목표를 보내면 Nav2 가 "다른 주행 중" 오류를 냈다 (12-08)
        nav_->async_cancel_goal(handle);
        result_future.wait_for(5s);
        return enough ? NavResult::kArrived : NavResult::kGaveUp;
      }
    }
    const bool arrived = result_future.get().code == rclcpp_action::ResultCode::SUCCEEDED;
    RCLCPP_INFO(logger(), "  %s", arrived ? "도착" : "실패");
    // Nav2 는 목표 근처(xy 0.15 m·방향 0.5 rad)까지만 데려온다. 마지막 몇 cm 를 MPPI 로 맞추면 0.00x m/s 로
    // 기어가다 15 초 막힘으로 취소됐다 (12-10 미션 3 번) → 남은 거리·방향은 직접 주행으로 맞춘다
    if (arrived && !no_direct_finish_) {
      const auto now = robotPose();
      if (now && (std::hypot(now->x - x, now->y - y) > 0.03 ||
        std::abs(std::remainder(now->yaw - yaw, 2 * M_PI)) > 0.05))
      {
        RCLCPP_INFO(logger(), "  마무리(직접): %.2f m 남음", std::hypot(now->x - x, now->y - y));
        if (!driveDirect(x, y, yaw)) {
          RCLCPP_WARN(logger(), "  직접 마무리 실패 — Nav2 가 선 자리에서 계속");
        }
      }
    }
    return arrived ? NavResult::kArrived : NavResult::kFailed;
  }


  rclcpp::Node & robot_;
  rclcpp::Node & local_;
  recycle_solo::ArmClient arm_;
  std::string data_, carry_pose_, drop_near_pose_;
  double refine_distance_, refine_standoff_, refine_match_;
  std::string refine_scan_pose_;
  double approach_distance_, gripper_open_, drop_near_reach_, drop_far_reach_, max_drop_turn_;
  double bin_center_offset_, drop_tip_tolerance_, drop_tip_target_;
  bool drop_ik_;
  double drop_height_, drop_margin_, drop_ik_reach_;  // drop_ik_reach_: joint1 축에서 패드 가운데까지 최대 수평 거리
  double center_x_, center_y_, seen_min_range_, seen_max_range_;
  double direct_margin_, corner_deg_, drop_via_x_, drop_via_y_, vlm_wall_min_, vlm_outside_near_;
  double can_drop_inset_, drop_inset_ = 0.0, pet_stand_;
  int pet_far_tries_;
  std::atomic<bool> memory_stale_{false};  // 차체가 기억한 쓰레기 위를 지나감(밀었을 수 있음) → 다음엔 스캔부터
  bool skipped_last_ = false;
  std::vector<Item> pushed_;               // 차체가 지나간(밀린) 쓰레기 옛 좌표 (items_mutex_)             // 바로 전 대상을 '막혀서 미룸'으로 건너뜀 (연달아 건너뛰지 않음)
  std::atomic<bool> in_drop_{false};  // 수거함에 넣는 중 (dropInto). publishItems 타이머도 읽음
  std::string last_bins_key_ = "-";  // costmap 에 찍은 수거함 (바뀌면 층을 비움)
  double blind_max_range_;
  std::vector<recycle_solo::blind::Pose> scan_spots_;  // 이번 미션에서 스캔한 자리 (사각지대 계산)
  bool no_direct_finish_ = false;  // true 면 Nav2 도착 뒤 직접 마무리 안 함 (관측 지점)
  int max_items_, max_failures_;
  double failure_radius_;
  double items_ignore_radius_;
  double crowded_penalty_, failed_penalty_, max_drop_cost_, bad_drop_radius_;
  double dynamic_margin_ = 0.04, dynamic_range_ = 1.0, dynamic_wall_gap_ = 0.10;
  int dynamic_min_cells_ = 3;
  double pet_same_spot_ = 0.16;
  std::string last_dynamic_key_;
  std::vector<std::pair<double, double>> bad_drop_spots_;  // 넣은 뒤 갇혔던 자리 (지도 좌표)
  int max_idle_scans_;
  double scan_arm_speed_, vlm_scan_dwell_, scan_sweep_step_;
  size_t last_ignored_items_ = 0;  // publishItems 타이머에서만 씀
  double obstacle_item_margin_;
  double obstacle_min_height_;
  double align_retry_clearance_;
  pid_t depth_pid_ = -1;
  bool driver_dead_ = false;  // 로봇 드라이버가 죽음 (driverStopped) → 더 움직이지 않고 미션을 끝낸다
  bool lost_ = false;  // 위치를 잃음 (relocalize) → 더 움직이지 않고 미션을 끝낸다
  double bin_depth_ = 0.20, bin_half_width_ = 0.10, bin_clearance_ = 0.03;
  double tag_x_ = 0.0, tag_y_ = 0.0;
  double scan_wall_clearance_ = 0.40;
  std::vector<Item> failures_;
  std::vector<Item> known_;  // items_mutex_ 로 보호 (1 초 발행 타이머가 읽음)
  std::optional<Item> target_;
  bool not_item_ = false;  // 마지막 pickAt 에서 align_node 가 쓰레기 크기가 아니라고 함
  bool not_seen_ = false;  // 마지막 pickAt 에서 물체 앞에 섰는데 첫 측정부터 물체가 안 보임
  bool no_spot_ = false;   // 마지막 pickAt 에서 설 자리·길이 막혀 집지 못함 (다른 대상 먼저, 이건 뒤로)
  std::mutex items_mutex_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr items_cloud_pub_;
  rclcpp::Client<nav2_msgs::srv::ClearCostmapExceptRegion>::SharedPtr clear_global_, clear_local_;
  rclcpp::TimerBase::SharedPtr items_timer_;
  std::vector<std::string> arena_scan_poses_;  // 미션 스캔 자세 이름들
  std::vector<std::string> scan_now_;          // 이번 스캔에서 실제로 돈 자세 (presearch 뒤엔 scan_high 뺌)
  bool presearched_ = false;                    // 이 미션에서 scan_high(presearch) 를 이미 했는지
  int max_drop_tries_;
  int drop_retries_;
  int escape_tries_;
  double stuck_time_, escape_distance_;
  double staging_distance_;
  std::string drop_test_;
  bool go_home_ = false;
  double home_x_ = 0.0, home_y_ = 0.0, home_yaw_ = 0.0;
  std::string pick_method_, act_pick_script_;  // 집기 방법 (align | act), ACT 집기 스크립트
  bool act_fallback_ = true;
  std::string command_, requested_, lens_script_, runs_dir_;  // 지시문, 요청 종류 ("" = 전부)
  std::string vlm_source_, vlm_watch_script_, vlm_watch_out_;
  std::vector<Item> vlm_items_;  // Lens-0(VLM) 이 고른 대상 (지도). 지시가 있으면 이 목록이 우선 (깊이 덩어리는 위치 보정용)
  std::vector<std::string> vlm_classes_;  // vlm_items_ 와 같은 순서의 종류
  std::vector<std::pair<Item, std::string>> deferred_;  // 대상과 충돌해 미뤄 둔 물체 (지금 대상이 끝나면 vlm_items_ 로)
  std::vector<Item> vlm_dups_;
  std::vector<Item> lens_all_;
  std::vector<Item> seen_obstacles_;  // 주행 중 손목 깊이 탐지 — 장애물로만 (집을 대상 아님, items_mutex_)  // 모든 종류 Lens-0 탐지 (지도) — snapToDepth 의 덩어리 주인 비교용  // 같은 물체로 합친 Lens-0 탐지 (대상 아님, costmap 장애물로만)
  double vlm_snap_radius_ = 0.0;
  int vlm_pick_index_ = -1;  // nextVlmItem 이 고른 vlm_items_ 번호 (dropVlmItem 이 지움)
  double act_near_backoff_ = 0.05, align_yaw_tolerance_ = 8.0;
  double act_far_step_ = 0.025, grasp_room_ = 0.08, grasp_turn_ = 25.0 * M_PI / 180.0;
  bool return_home_ = true;
  std::atomic<bool> holding_{false};  // 쥔 물체를 넣으러 가는 중 (주행 중 탐지를 장애물로 안 넣음)
  int reapproach_tries_ = 2;
  std::optional<Item> tried_for_;      // tried_spots_ 가 어느 물체의 것인지
  std::vector<Item> tried_spots_;      // 그 물체에서 맞춤이 막혔던 자리들
  double axis_lying_height_ = 0.09, axis_turn_limit_ = 20.0 * M_PI / 180.0;
  std::string lens_class_;  // 이번 대상이 Lens-0 대상이면 그 종류 (재측정 없이 ACT 로 집는다), 아니면 ""
  bool vlm_check_ = false, vlm_hold_ambiguous_ = true;
  bool wrong_class_ = false;  // 마지막 pickAt 에서 가까이 보니 요청한 종류가 아님
  std::string act_seen_class_;  // 마지막 actPick 에서 ACT 가 가까이 보니 다르다고 한 종류 (없으면 "")
  recycle_solo::RunLog log_;
  double spot_margin_, drop_nav_timeout_, back_after_drop_, bin_approach_;
  rclcpp_action::Client<BackUp>::SharedPtr backup_;
  rclcpp_action::Client<Spin>::SharedPtr spin_;
  rclcpp_action::Client<DriveOnHeading>::SharedPtr drive_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr object_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Vector3Stamped>::SharedPtr object_size_sub_;
  std::optional<Item> last_depth_object_;  // 바로 전 손목 깊이 탐지 (지도)
  struct SeenObject
  {
    std::chrono::steady_clock::time_point when;
    Item at;          // 지도
    double axis_map;  // 긴 축 방향 (지도, rad, 앞뒤 구분 없음)
    double height;
    double range;     // 차체 앞 거리 (m) — 0.45 m 넘으면 세운 페트도 '누워 있음' 으로 나온 적 있음 (12-12 4 건)
    double stamp;     // 사진 찍힌 시각 (ROS, s)
    double length;    // 긴 변 (m, /solo/object_size)
  };
  std::optional<SeenObject> pending_seen_;  // 크기를 기다리는 탐지 (mutex_)
  std::optional<SeenObject> last_seen_object_;  // 손목 깊이 탐지 최근 것 (mutex_)
  std::optional<RobotPose> scan_pose_;           // base_footprint 에서 본 라이다
  std::vector<std::pair<double, double>> scan_points_;  // 최근 라이다 점 (지도 좌표)
  std::vector<std::pair<double, double>> scan_base_points_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_pub_;
  double turn_clearance_, turn_room_;  // 같은 점 (base_footprint 좌표)
  std::chrono::steady_clock::time_point scan_time_{};
  recycle_solo::ScanMatcher matcher_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_pose_pub_;
  double relocalize_min_score_, relocalize_min_gain_, relocalize_wide_below_;
  std::mutex mutex_;
  std::unique_ptr<recycle_solo::AmclTracker> tracker_;
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr costmap_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr costmap_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_sub_;
  rclcpp_action::Client<NavigateToPose>::SharedPtr nav_;
};

int main(int argc, char ** argv)
{
  // 로봇 도메인 (ROS_DOMAIN_ID, env.bash) 과 Nav2 가 있는 노트북 도메인 (local_domain) 에 노드를 하나씩
  const size_t local_domain = std::getenv("SOLO_LOCAL_DOMAIN") ? std::stoul(std::getenv("SOLO_LOCAL_DOMAIN")) : 56;
  // Ctrl+C 는 직접 받는다 (아래 감시 스레드): rclcpp 기본 처리는 곧바로 ROS 를 꺼서 바퀴 정지·Nav2 취소를 못 보낸다
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, [](int) {g_stop_requested = 1;});
  std::signal(SIGTERM, [](int) {g_stop_requested = 1;});
  auto local_context = std::make_shared<rclcpp::Context>();
  rclcpp::InitOptions local_init;
  local_init.set_domain_id(local_domain);
  local_context->init(argc, argv, local_init);
  auto robot_node = std::make_shared<rclcpp::Node>("mission_node");
  auto local_node = std::make_shared<rclcpp::Node>("mission_nav", rclcpp::NodeOptions().context(local_context));

  Mission mission(*robot_node, *local_node);

  rclcpp::executors::SingleThreadedExecutor robot_executor;
  robot_executor.add_node(robot_node);
  rclcpp::ExecutorOptions local_options;
  local_options.context = local_context;
  rclcpp::executors::SingleThreadedExecutor local_executor(local_options);
  local_executor.add_node(local_node);
  std::thread robot_thread([&]() {robot_executor.spin();});
  std::thread local_thread([&]() {local_executor.spin();});

  // Ctrl+C 감시: 정지 명령을 보내고 1.5 초 뒤 프로세스를 끝낸다 (자식은 터미널에서 같은 Ctrl+C 를 받는다)
  std::thread stop_watch([&]() {
      while (!g_stop_requested) {
        std::this_thread::sleep_for(100ms);
      }
      fprintf(stderr, "\n[mission_node] Ctrl+C: 바퀴 정지·Nav2 취소 후 끝냄\n");
      mission.stopNow();
      std::this_thread::sleep_for(1500ms);
      std::_Exit(130);
    });
  stop_watch.detach();

  const bool ok = mission.run();

  // 12-13: 끝난 뒤 executor·context 정리에서 멈춰(futex) 프로세스가 남았다 → lv3.sh 가 "이미 다른 미션이 돌고 있음"
  // 으로 다음 명령을 막음 (홈 복귀 mission_node 가 stop 할 때마다 하나씩 쌓임). 바퀴 정지만 보내고 바로 끝낸다
  mission.stopNow();
  std::this_thread::sleep_for(300ms);
  fflush(nullptr);
  std::_Exit(ok ? 0 : 1);
}

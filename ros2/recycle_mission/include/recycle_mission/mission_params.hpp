// mission_manager 파라미터 선언·검사. 노드와 gtest(config/mission.yaml 검사)가 같이 쓴다.
#pragma once

#include <string>
#include <vector>

#include <rclcpp/node.hpp>

#include "recycle_mission/class_params.hpp"
#include "recycle_mission/mission_logic.hpp"
#include "recycle_mission/run_record.hpp"

namespace recycle_mission
{

// stations 모드: 지도에 고정된 받침대 (발제 경기장 공간 1·2·3)
struct StationParams
{
  std::string name;                  // region_item_detector 의 영역 이름과 같아야 함 (예: Space1)
  std::vector<double> observe_pose;  // [x, y, yaw] (map) 받침대를 보는 자세
  std::vector<double> stand;         // [cx, cy, grasp_heading_rad] (map) 받침대 중심과 기본 파지 방향
  std::vector<double> headings;      // 파지 때 쓸 수 있는 로봇 방향들 (벽에 막히지 않는 면). 비면 stand[2] 하나
};

struct MissionParams
{
  // search = 방 안을 돌며 찾기, stations = 지도에 고정된 받침대를 차례로 방문 (발제 경기장)
  std::string mode = "search";
  std::string map_frame = "map";
  std::vector<StationParams> stations;
  double stand_half_m = 0.1025;
  double wheel_clear_m = 0.183;      // 받침대 가까운 면이 base_footprint y 로 이만큼 이상 (바퀴 0.153 + 여유)
  double grasp_y_min_m = 0.26;       // 물체를 둘 y (팔 쪽) 최소
  double grasp_reach_y_m = 0.345;    // end_effector_link 가 갈 수 있는 y 최대 (파지 깊이 포함)
  double grasp_x_m = 0.0;
  // 주기·출력
  double control_rate_hz = 20.0;
  bool publish_heartbeat = true;
  double heartbeat_rate_hz = 10.0;
  int stop_repeat = 5;
  std::string odom_frame = "odom";
  std::string base_frame = "base_footprint";

  // 이동
  GoToParams go;
  double odom_timeout_s = 0.5;
  double segment_timeout_s = 60.0;
  bool require_scan = true;
  double scan_timeout_s = 0.5;
  double scan_yaw_offset_rad = 0.0;
  double stop_distance_m = 0.25;
  double front_half_angle_deg = 30.0;
  double final_front_half_angle_deg = 15.0;
  double reverse_half_angle_deg = 15.0;  // 후진(받침대에서 물러나기) 때 뒤쪽 섹터 반각
  double obstacle_wait_s = 5.0;

  // 탐색
  double search_step_deg = 30.0;
  double search_max_deg = 360.0;
  double search_dwell_s = 1.5;
  double observe_settle_s = 0.3;
  double merge_radius_m = 0.10;
  SelectParams select;

  // 접근·재관측
  double standoff_m = 0.55;
  int reobserve_frames = 10;
  double reobserve_match_radius_m = 0.15;
  double max_position_std_m = 0.02;
  double reobserve_timeout_s = 5.0;
  double final_pre_m = 0.40;
  // 물품을 든 동안 속도 비율 (odom 이동 max_linear·max_angular, Nav2 /speed_limit). 감속·회전 때 물품이 빠지지 않게
  double carry_speed_scale = 0.5;
  // 든 동안 각가속 [rad/s²]: 미션 odom 회전 명령 변화율 + Nav2 MPPI (nav_controller_node 의 nav_az_param). 0 = 끔
  double carry_angular_accel_rps2 = 0.0;
  double nav_angular_accel_rps2 = 0.0;  // 빈손일 때 되돌릴 Nav2 az_max (0 = 건드리지 않음)
  std::string nav_controller_node = "/controller_server";
  std::string nav_az_param = "FollowPath.az_max";
  // 든 동안 직진 가속 [m/s²]: 미션 odom 직진 명령 증가율 + Nav2 MPPI (nav_ax_param, nav_ax_min_param = −값). 0 = 끔
  double carry_linear_accel_mps2 = 0.0;
  double nav_linear_accel_mps2 = 0.0;  // 빈손일 때 되돌릴 Nav2 ax_max (controller_server 에서 못 읽을 때만 씀)
  std::string nav_ax_param = "FollowPath.ax_max";
  std::string nav_ax_min_param = "FollowPath.ax_min";
  // 운반 중 떨어뜨림: arm_task_server 의 holding 이 false 가 되면 멈추고, stations 모드에서는 손끝이 있던 곳 주변
  // 바닥을 region_item_detector 의 임시 floor 영역으로 찾아 위에서 다시 집는다
  bool drop_recover = true;
  std::string holding_topic = "/manipulation/holding";
  std::string ee_frame = "end_effector_link";
  std::string floor_region_topic = "/recycle/floor_regions";
  double drop_search_half_m = 0.7;       // 손끝 위치 중심 탐색 영역 반폭 [m] (map)
  double drop_observe_dist_m = 1.25;      // 탐색 영역 중심을 이 거리에서 바라봄 (D435 는 0.40 m 부터)
  int drop_observe_poses = 8;            // 둘레 후보 자리 수 (가까운 순, Nav2 로 갈 수 있는 곳)
  int drop_observe_tries = 3;            // 한 번 찾기에서 관측해 볼 자리 수
  int drop_max_attempts = 2;             // 찾기·집기 시도. 넘으면 정지하고 다시 지시를 기다림
  double drop_dwell_s = 2.0;             // 각 자리에서 관측 시간
  double drop_upright_min_height_m = 0.085;  // 이보다 높으면 서 있는 것으로 보고 윗부분을 위에서 집음
  double drop_upright_top_m = 0.025;     // 서 있을 때 파지 높이 = 보이는 높이 − 이 값
  double drop_size_tol_m = 0.025;        // 바닥 후보 높이 vs 클래스 누운 폭·선 높이 허용 차
  double drop_axis_min_consistency = 0.8;  // 누운 물체 축 방향 일관성 하한 (axis_consistency)
  double drop_length_tol_m = 0.03;       // 누운 물체 보이는 길이 vs floor_length_m 허용 차
  double drop_timeout_s = 300.0;         // 떨어뜨린 뒤 다시 집기까지 전체 시간 상한 (넘으면 정지)
  double drop_nav_timeout_s = 90.0;      // 관측 자리 하나로 가는 Nav2 시간 상한
  std::string speed_limit_topic = "/speed_limit";  // 빈 문자열 = Nav2 에 보내지 않음
  double pick_backout_m = 0.40;  // stations: PICK 뒤 회전 없이 후진하는 거리 (받침대에서 떨어지기). 0 = 안 함
  double final_tolerance_m = 0.03;

  // 팔·수거함
  double arm_task_timeout_s = 60.0;
  double arm_server_wait_s = 2.0;
  std::string bin_frame = "odom";
  bool use_nav2 = false;
  std::string nav2_action = "navigate_to_pose";
  double nav2_timeout_s = 180.0;
  // 멈춘 상태에서 AMCL 강제 갱신 (받침대 관측·수거함 접근·확인 전). AMCL 은 움직여야 갱신되어
  // 바퀴가 헛돈 뒤 23 cm 어긋난 채 멈춰 있었다 (Isaac). 0 = 끔. 서비스가 없으면 건너뜀
  // Nav2 costmap footprint 를 들고 있는지에 따라 바꿔 보낸다 (geometry_msgs/Polygon, base_link 기준 [x0,y0,x1,y1,...]).
  // 늘 넓은(옆 운반) footprint 를 쓰면 빈손일 때도 출입구 모서리에서 현재 위치가 충돌로 판정돼 Nav2 가 출발하지 못했다.
  // footprint_topics 가 비면 끔 (navigation.launch.py 의 기본 footprint 그대로)
  std::vector<std::string> footprint_topics;
  std::vector<double> footprint_empty{-0.205, -0.16, 0.125, -0.16, 0.125, 0.16, -0.205, 0.16};
  std::vector<double> footprint_carry{-0.205, -0.16, 0.125, -0.16, 0.125, 0.22, -0.205, 0.22};
  double relocalize_s = 2.0;
  // 직진 중 stall_s 동안 stall_move_m 도 못 가면 멈춘 것: 목표까지 stall_accept_m 이내면 그 구간 도착으로,
  // 아니면 실패. 받침대 옆 마지막 몇 cm 에서 느린 속도로 멈춰 60 s 시간 초과까지 기다렸다 (Isaac)
  double stall_s = 5.0;
  double stall_move_m = 0.005;
  double stall_accept_m = 0.06;
  double rank_timeout_s = 10.0;  // stations: 받침대 순서를 정할 Nav2 경로 계획 응답 대기 (차례로, 넘으면 직선거리)
  std::string relocalize_service = "/request_nomotion_update";

  // 확인
  int verify_frames = 10;
  int verify_min_hits = 2;  // 이만큼 이상 보이면 "아직 있음"
  double verify_radius_m = 0.12;
  double verify_min_distance_m = 0.5;
  double verify_max_distance_m = 2.0;
  double verify_timeout_s = 5.0;

  // 재시도·기록
  double retry_match_radius_m = 0.15;
  int max_cycles = 0;  // 0 = 무제한
  // 회차 기록 뿌리 폴더 (<log_dir>/<run_id>/mission.jsonl). "" = $LV3_RUN_DIR, 없으면 ~/lv3_runs
  std::string log_dir = "";
  // 성공으로 인정하는 실패 사이클 수 (미션 명세서의 허용 재시도). 0 = 실패가 한 번이라도 있으면 성공 아님
  int success_allowed_retries = 0;

  // VLM 작업 대상 판단 (REOBSERVE 끝에서 1회, recycle_perception_py/vlm_verifier)
  bool use_vlm = false;
  std::string vlm_service = "/recycle/vlm_check";
  double vlm_timeout_s = 60.0;

  // 시작 시 grasp_cell IK 검사
  bool check_grasp_ik = true;
  double keepout_margin_m = 0.02;
  double floor_clearance_m = 0.01;
  double tip_floor_clearance_m = 0.02;      // 아래 넷은 safety_gate.yaml arm.* 과 같게
  double finger_floor_clearance_m = 0.005;
  double finger_keepout_margin_m = 0.01;
  double wrist_floor_clearance_m = 0.01;
  double wrist_keepout_margin_m = 0.01;
  double segment_step_m = 0.01;
  double ik_limit_margin_rad = 0.02;
  double grasp_check_tolerance_m = 0.01;

  std::vector<ClassParams> classes;
  const ClassParams * find(const std::string & cls) const;
};

// 회차 조건 파라미터 (run_kind, test_type, env, mission_version, input_source) 의 현재 값.
// declare_and_load 가 선언한 뒤, 회차를 시작할 때마다 다시 읽는다 (회차 사이에 ros2 param set 으로 바꿀 수 있음).
// env 가 "" 면 use_sim_time 으로 sim/real, input_source 가 "" 면 env 로 sim_camera/recorded/live_camera.
RunMeta read_run_meta(rclcpp::Node & node);

// 이 노드가 받은 --params-file 경로 (전역 인자 + 노드 인자, 받은 순서). 못 구하면 빈 목록.
std::vector<std::string> param_files(rclcpp::Node & node);
// 지금 노드 파라미터 전체 ("이름=값" 을 이름순으로 이은 것) 의 SHA-256. 실패하면 "unknown".
std::string effective_params_sha256(rclcpp::Node & node);

// 모든 파라미터를 선언하고 읽는다. 값이 잘못되면 std::invalid_argument (사유 포함).
MissionParams declare_and_load(rclcpp::Node & node);

}  // namespace recycle_mission

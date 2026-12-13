// mission_master · perception_master · control_master 파라미터 선언·검사. 노드와 gtest(config/mission.yaml 검사)가 같이 쓴다.
// config/mission.yaml 은 노드 이름별 구역 (mission_master: · perception_master: · control_master:). 키 이름은 나누기 전과 같다.
#pragma once

#include <string>
#include <vector>

#include <rclcpp/node.hpp>

#include "recycle_mission_core/params/class_params.hpp"
#include "recycle_mission_core/logic/mission_logic.hpp"
#include "recycle_mission_core/logic/object_map.hpp"
#include "recycle_mission_core/record/run_record.hpp"

namespace recycle_mission
{

// bin_path_method: around — 수거함 둘레 여러 방향에서 접근 + 선 자리에서 joint1 을 수거함 쪽으로 돌려 놓기 (12-07).
// 수거함 앞이 막혀도 비스듬히 넣는다. 수거함 가운데·정면 = bin_pose (live 관측이면 매번 갱신, bin_center 는 yaml 모드 선택).
// 자리마다 nav2_approach 와 같은 거리: Nav2 로 bin_standoff_m → AMCL 재보정 → odom 직선 bin_front_m (수거함 가운데를 봄).
// 이웃 수거함에 걸리는 방향은 빼고 (지금 위치 → 자리) + angle_cost 가 작은 자리부터, 막히거나 팔이 못 닿으면 다음 자리.
struct BinAroundParams
{
  std::vector<double> angles_deg{0.0, 30.0, -30.0, 50.0, -50.0};  // 정면 방향에서 돌린 접근 각도 후보
  double angle_cost_m_per_deg = 0.01;  // 정면에서 벗어난 1° 를 이만큼 더 먼 길로 침 (30° = 0.3 m)
  double neighbor_clearance_m = 0.35;  // 이웃 수거함 가운데가 마지막 접근 선분에서 이보다 가까우면 그 방향 뺌
  double reach_margin_m = 0.06;        // 선 자리에서 수거함 가운데 거리가 bin_front_m ± 이것 밖이면 못 닿음
  double max_turn_deg = 60.0;          // joint1 을 이보다 많이 돌려야 하면 못 닿음
  double straight_deg = 6.0;           // 이 안 (그리고 거리 오차 straight_m 안) 이면 기존 정면 넣기 place_pose 그대로
  double straight_m = 0.03;
  double drop_z_m = 0.26;              // 정면이 아니면 수거함 가운데 위 이 높이 점 (manipulation place.front 와 같은 z)
  double drop_pitch_deg = 0.0;         // 그때 손 기울기 (place.front 와 같음: 정면은 수평만 닿음)
  double settle_s = 1.0;               // 도착 뒤 AMCL 갱신 기다림
};

struct MissionParams
{
  std::string map_frame = "map";
  std::string odom_frame = "odom";
  std::string base_frame = "base_footprint";

  // 탐색 (방향 바꾸기 = control_master Drive(HEADING), 방향마다 관측 시간 = perception_master SearchObject OBSERVE)
  double search_step_deg = 30.0;
  double search_max_deg = 300.0;  // 팔 joint1 을 앞쪽 중심 ±절반으로 (차체는 돌지 않음)
  double search_dwell_s = 1.5;
  bool search_require_plan = false;  // 계획이 없을 때 고정 각도 대신 탐색 중단
  // 전체 스캔 끝에 팔을 원래 자세로 돌린 뒤 한 번 더 관측 (가까운 바닥). 원래 자세 카메라가 차체만 보면 끈다
  bool search_rest_observe = true;
  // 전체 스캔 각도는 perception_master (SearchObject PLAN, 경기장 모양) 가 계산. 못 하면 위 고정 간격 (search_max·step)
  // search_reuse: 전체 스캔 결과를 회차 안에서 기억해 다음 사이클은 스캔 없이 고른다 (다 쓰면 그 자리에서 다시 스캔)
  bool search_reuse = true;
  bool search_arm_only = false;  // 탐색 중에는 현재 위치에서 팔만 사용
  // 근처 다시 보기: 고른 대상을 [local_view_min_m, local_view_max_m] 거리에서 바라보고, 팔 자세는 그대로 joint1 만
  // ±local_look_deg (0 이면 정면만) 로 관측 → 기억 위치 local_match_radius_m 안의 같은 종류로 위치를 고친다
  bool local_search = true;
  double local_look_deg = 25.0;
  // true 면 팔을 둘러보기 자세(arm_look_q234, 멀리 보기)로 바꿔서 본다. 운반 자세 카메라가 차체만 보는 로봇용 (12-07 papimon)
  bool local_look_far = false;
  // 집기 직전 재관측 (Pick/CONFIRM_TARGET). false 면 건너뛰고 근처 다시 보기 위치로 바로 집는다:
  // 운반 자세 카메라가 차체만 보는 로봇은 여기서 늘 0/3 (12-07 papimon), 집기(ACT)가 Lens 로 다시 찾는다
  bool pick_confirm_target = true;
  bool pick_retry_via_search = true;  // pick_confirm_target false 일 때만: 집기 실패 재시도를 Search(근처 다시 보기) 로 (12-10)
  double local_view_min_m = 0.45;
  double local_view_max_m = 0.65;
  double local_match_radius_m = 0.25;
  // 다음 대상 쪽 보기 (look_next): 기억에서 고른 대상(앞 사이클 기억 재사용)으로 가기 전에, 선 자리(보통 수거함 앞)에서
  // 차체는 그대로 팔 joint1 만 그쪽으로 돌려 둘러보기 자세로 look_next_observe_s 관측 → 기억 위치 look_next_match_radius_m
  // 안의 같은 종류로 위치를 고침 (없으면 그 기억을 빼고 다시 고름). joint1 축에서 거리 [min, max] · |joint1| ≤ max_joint1_deg
  // 일 때만 (밖이면 예전처럼 근처 다시 보기 또는 기억 위치로 바로). 하면 근처 다시 보기는 건너뜀
  bool look_next = false;
  double look_next_max_joint1_deg = 150.0;  // URDF joint1 ±162° 안
  double look_next_min_m = 0.45;            // 둘러보기 자세는 이보다 가까운 바닥이 안 보임
  double look_next_max_m = 2.5;             // 이보다 멀면 탐지가 잘 안 됨 (안 보여도 있는 물체를 뺄 위험)
  double look_next_observe_s = 0.0;         // 관측 시간 [s]. 0 = search_dwell_s
  double look_next_match_radius_m = 0.30;   // 멀리서 본 위치라 근처 다시 보기보다 넓게
  // classes (이번 회차 고를 수 있는 종류) · max_retries (RetryBook 제외 기준) 만 쓴다.
  // min_score · min_observations · max_target_distance_m 은 perception_master (PerceptionParams)
  SelectParams select;

  // 접근: Drive(OBJECT) standoff_m · Recover 물러나기 거리, Pick ALIGN_BASE 와 Drive(BIN) nav2_approach 의 직진 진입 거리
  double standoff_m = 0.55;
  double final_pre_m = 0.40;

  // 수거함 (bin_locations 는 mission). Drive(BIN) 목표 = 클래스 bin_pose (bin_frame)
  std::string bin_frame = "odom";
  // Drive(BIN) 경로 방식. direct = control 이 use_nav2 이고 서버가 있으면 Nav2 로 bin_pose, 아니면 odom 직선 (기본).
  // nav2_approach = Nav2 로 수거함 앞(클래스 bin_approach_pose, 없으면 bin_pose 뒤 final_pre_m) → AMCL 재보정 →
  // 마지막은 odom 직선으로 bin_pose (둘 다 bin_frame). mission 이 Drive goal 의 final_pose 를 채워 고른다
  // around = 수거함 둘레 여러 방향 중 유리한 자리부터 nav2_approach 처럼 접근 → 선 자리에서 joint1 을 수거함 쪽으로 (BinAroundParams)
  std::string bin_path_method = "direct";
  BinAroundParams bin_around;
  // 수거함 위치 출처. yaml = 클래스 bin_pose·bin_approach_pose 그대로 (미리 잰 값).
  // live = 수거함 AprilTag 관측 (recycle_perception_py bin_tags → /recycle/bins). 회차 시작 때 bin_live_max_age_s 안에
  // 관측된 수거함만 쓰고, 회차 중 관측이 들어오면 바로 갱신한다. 관측이 없는 종류는 bin_yaml_fallback 이면 yaml 값을
  // (경고와 함께) 쓰고, 아니면 비워서 그 종류의 Drive(BIN) 가 "수거함 미관측" 으로 실패한다.
  // (12-07: 13:27 스캔 yaml 을 오후 내내 써서 옮겨진 수거함 대신 빈 벽으로 감)
  std::string bin_source = "yaml";
  bool bin_yaml_fallback = true;
  double bin_live_max_age_s = 600.0;
  // live 관측(수거함 가운데·입구 방향) → bin_pose = 가운데 + bin_front_m (manipulation place.front x),
  // bin_approach_pose = 가운데 + bin_standoff_m (Nav2 목표). 둘 다 수거함을 바라보는 yaw
  double bin_front_m = 0.22;
  double bin_standoff_m = 0.45;
  // 수거함 찾으러 가기 (bin_source live): 고른 대상의 수거함을 아직 못 봤으면, 이미 본 수거함 앞 bin_locate_back_m
  // 더 물러난 자리로 (Nav2) 가서 팔 둘러보기 자세로 bin_locate_angles_deg 를 bin_locate_dwell_s 씩 본다 (bin_tags 가
  // 태그를 계속 찾는다). 시작 자리에서는 2 m 넘는 태그가 작아 하나만 보이는 일이 많다 (12-07: 페트만 보임)
  double bin_locate_back_m = 0.8;
  std::vector<double> bin_locate_angles_deg{-60.0, -30.0, 0.0, 30.0, 60.0};
  double bin_locate_dwell_s = 2.0;

  // 확인 (Place/CONFIRM_IN_BIN). spot_empty = 놓은 뒤 원위치를 다시 봐서 물체가 없어졌는지 (기본),
  // bin_region = 클래스 bin_verify_pose (map) 로 가서 /recycle/bin_objects 의 수거함 영역(bin_region) 안에 보이는지
  // 보는 자세로 가기는 control_master Drive(VIEW) (verify_min/max_distance_m, 클래스 bin_verify_pose), 관측 판정 verify_frames·
  // verify_min_hits·verify_radius_m·verify_timeout_s 는 perception_master (ObserveCheck SPOT_EMPTY · IN_BIN)
  std::string verify_method = "spot_empty";
  double verify_min_distance_m = 0.5;
  double verify_max_distance_m = 2.0;

  // 재시도·기록
  double retry_match_radius_m = 0.15;
  // 원인별 재시도 (retry_policy, 팀 설계 문서 4.7): Fail 이 실패 Task·Action·FailureCode 로 다시 할 Task 를 고른다
  // (빈손 집기 → PICK, 놓기 팔 실패 → PLACE 한 번, 안전 정지·lease·설정 오류 → ERROR, 그 밖 → SEARCH).
  // false 면 예전처럼 항상 SEARCH
  bool retry_policy_enabled = true;
  // 12-09: 수거 성공 없이 실패가 이만큼 이어지면 ERROR (멈추고 사유 보고). 물체별 한도 (max_retries) 만으로는 밀린 물체가
  // 새 물체로 다시 잡히면 끝없이 돈다. 0 = 끔
  int max_fails_in_row = 4;
  int max_cycles = 0;  // 0 = 무제한
  // 12-09 pa3: 종류를 정한 지시 (/mission/collect pet 등) 는 한 개를 수거함에 넣으면 끝 (COMPLETE success → 새 지시 대기).
  // 전부 수거 (종류 비움) 는 그대로 남은 대상이 없을 때까지
  bool one_cycle_per_command = false;
  // 12-09 pa3: 다음 지시에서도 앞 회차의 전체 스캔 기억·관측 자리 방문을 그대로 쓴다 (다시 둘러보지 않고 기억에서 고름)
  bool keep_memory_across_commands = false;
  // presearch (시작 자리 팔 둘러보기) 뒤 대상이 보였든 아니든 중앙 관측 자리로 한 번 옮겨 거기서 팔로 다시 둘러보고 고른다
  // (12-10 사용자 흐름). 회차(기억)마다 한 번 — keep_memory_across_commands 면 다음 지시는 다시 안 감.
  // 자리 = center_view_pose [x, y, yaw] (map). 비우면 perception 이 계산한 관측 자리
  bool center_view_once = false;
  std::vector<double> center_view_pose;
  // 회차 기록 뿌리 폴더 (<log_dir>/<run_id>/mission.jsonl). "" = $LV3_RUN_DIR, 없으면 ~/lv3_runs
  std::string log_dir = "";
  // 성공으로 인정하는 실패 사이클 수 (미션 명세서의 허용 재시도). 0 = 실패가 한 번이라도 있으면 성공 아님
  int success_allowed_retries = 0;

  // perception_master · control_master action 클라이언트
  std::string perception_node = "perception_master";   // vlm_select.* 설정을 읽어 올 노드 (회차 시작 검사·설정 지문)
  double master_lease_s = 3.0;            // goal lease: 서버는 /mission/status (1 Hz) 가 이만큼 없으면 abort
  double perception_goal_timeout_s = 150.0;  // 결과가 이만큼 안 오면 취소하고 실패 (서버가 죽은 경우. VLM 60 s + 여유)
  double control_goal_timeout_s = 400.0;  // control_master goal 결과 대기 상한 (Nav2 180 s·VLA 창 2회·팔 60 s + 여유)
  // 하위 Master 생존: 상태 토픽 (/control/status · /perception/status, 4 Hz) 이 이만큼 없으면 그 Master 가 죽은 것으로 보고
  // 진행 중 goal 을 MASTER_LOST 로 끝낸다 (회차 시작 검사도 같은 기준)
  double master_status_timeout_s = 2.0;
  // 설정 지문용 파라미터 파일 경로. --params-file 로 받으면 그것을 쓰고 (실행 파일), 컴포넌트 (launch masters:=container) 는
  // --params-file 을 받지 못하므로 launch 가 이 값으로 넣는다
  std::vector<std::string> params_files;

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

// control_master 파라미터 (config/mission.yaml control_master: 구역, 키 이름은 나누기 전 mission_manager 와 같음).
// VLA 접근 (use_vla_approach · vla_fallback_in_practice · vla_approach.*) 은 declare_vla_approach 가 따로 선언한다.
struct ControlParams
{
  std::string odom_frame = "odom";
  std::string base_frame = "base_footprint";
  std::string map_frame = "map";
  // 주기·출력
  double control_rate_hz = 20.0;
  bool publish_heartbeat = true;
  double heartbeat_rate_hz = 10.0;
  int stop_repeat = 5;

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
  double pick_target_ignore_m = 0.10;  // Pick/ALIGN_BASE: 집을 물체 중심에서 이 반경 안 라이다 점은 장애물 아님
  double obstacle_wait_s = 5.0;
  // 직진 중 stall_s 동안 stall_move_m 도 못 가면 멈춘 것: 목표까지 stall_accept_m 이내면 그 구간 도착으로,
  // 아니면 실패. 받침대 옆 마지막 몇 cm 에서 느린 속도로 멈춰 60 s 시간 초과까지 기다렸다 (Isaac)
  double stall_s = 5.0;
  double stall_move_m = 0.005;
  double stall_accept_m = 0.06;
  double final_tolerance_m = 0.03;  // Pick/ALIGN_BASE 도착 후 물체의 base 좌표와 grasp_cell 차이 허용

  // 물품을 든 동안 속도 비율 (odom 이동 max_linear·max_angular, Nav2 /speed_limit). 감속·회전 때 물품이 빠지지 않게
  double carry_speed_scale = 0.5;
  // 든 동안 각가속 [rad/s²]: odom 회전 명령 변화율 + Nav2 MPPI (nav_controller_node 의 nav_az_param). 0 = 끔
  double carry_angular_accel_rps2 = 0.0;
  double nav_angular_accel_rps2 = 0.0;  // 빈손일 때 되돌릴 Nav2 az_max (0 = 건드리지 않음)
  std::string nav_controller_node = "/controller_server";
  std::string nav_az_param = "FollowPath.az_max";
  // 든 동안 직진 가속 [m/s²]: odom 직진 명령 증가율 + Nav2 MPPI (nav_ax_param, nav_ax_min_param = −값). 0 = 끔
  double carry_linear_accel_mps2 = 0.0;
  double nav_linear_accel_mps2 = 0.0;  // 빈손일 때 되돌릴 Nav2 ax_max (controller_server 에서 못 읽을 때만 씀)
  std::string nav_ax_param = "FollowPath.ax_max";
  std::string nav_ax_min_param = "FollowPath.ax_min";
  // 운반 중 떨어뜨림: arm_task_server 의 holding 이 false 가 되면 Drive 실패 (DROPPED) → mission Fail → Retry
  bool drop_recover = true;
  std::string holding_topic = "/manipulation/holding";  // R9 carrying 대조에도 쓴다
  std::string ee_frame = "end_effector_link";  // 떨어뜨린 위치 (손끝, map) 를 사유에 남김
  std::string speed_limit_topic = "/speed_limit";  // 빈 문자열 = Nav2 에 보내지 않음
  // Nav2 costmap footprint 를 들고 있는지에 따라 바꿔 보낸다 (geometry_msgs/Polygon, base_link 기준 [x0,y0,x1,y1,...]).
  // footprint_topics 가 비면 끔 (navigation.launch.py 의 기본 footprint 그대로)
  std::vector<std::string> footprint_topics;
  std::vector<double> footprint_empty{-0.205, -0.16, 0.125, -0.16, 0.125, 0.16, -0.205, 0.16};
  std::vector<double> footprint_carry{-0.205, -0.16, 0.125, -0.16, 0.125, 0.22, -0.205, 0.22};

  // 팔·Nav2
  double arm_task_timeout_s = 60.0;
  double arm_server_wait_s = 2.0;
  bool use_nav2 = false;
  std::string nav2_action = "navigate_to_pose";
  double nav2_timeout_s = 180.0;
  // 멈춘 상태에서 AMCL 강제 갱신 (Drive(BIN) nav2_approach·Drive(VIEW) 자세 모드에서 수거함 접근·확인 전). 0 = 끔
  double relocalize_s = 2.0;
  std::string relocalize_service = "/request_nomotion_update";

  // 안전 (R3·R5·R6)
  double mission_lease_s = 3.0;          // /mission/status 가 이만큼 없으면 모든 goal abort + 정지 + heartbeat 중단
  double interlock_still_s = 0.5;        // 팔 goal 은 바퀴 명령 0 · odom 정지가 이만큼 이어진 뒤에만
  double interlock_linear_mps = 0.01;    // odom 정지 판단 |v| 상한
  double interlock_angular_rps = 0.02;   // odom 정지 판단 |w| 상한
  double interlock_wait_s = 10.0;        // 정지를 이만큼 기다려도 안 되면 goal 실패 (INTERLOCK)
};

// control_master 파라미터 선언·검사. 값이 잘못되면 std::invalid_argument.
ControlParams declare_control_params(rclcpp::Node & node);

// control_master action 이름 (서버·클라이언트 공용)
constexpr const char * kDriveAction = "/control/drive";
constexpr const char * kPickAction = "/control/pick";
constexpr const char * kPlaceAction = "/control/place";
constexpr const char * kRecoverAction = "/control/recover";
constexpr const char * kControlStatusTopic = "/control/status";
// perception_master 상태 (4 Hz, recycle_interfaces/PerceptionStatus) — mission 이 생존 확인에 쓴다
constexpr const char * kPerceptionStatusTopic = "/perception/status";
// control 이 만든 회차 기록 줄 (VLA 접근 결과 vla_approach · 창 뒤 멈춤 확인 vla_settle) 을 만들자마자 내는 토픽.
// mission 이 goal 결과로 받아 mission.jsonl 에 남기지만, goal 이 취소·abort 되거나 mission 이 죽어도 bag 에 남도록
constexpr const char * kControlRunLogTopic = "/control/run_log";

// perception_master action 이름 (서버·클라이언트 공용. 바꾸려면 ROS remap)
constexpr const char * kSearchObjectAction = "/perception/search_object";
constexpr const char * kObserveCheckAction = "/perception/observe_check";

// perception_master 파라미터 (config/mission.yaml perception_master: 구역, 키 이름은 나누기 전 mission_manager 와 같음).
// vlm_select.* 는 TargetSelectStep 이 따로 선언한다.
struct PerceptionParams
{
  std::string odom_frame = "odom";
  std::string base_frame = "base_footprint";
  std::string map_frame = "map";
  // Search 관측 (SearchObject)
  double observe_settle_s = 0.3;     // goal 을 받은 뒤 이 시간이 지난 프레임부터 쓴다 (회전 직후 흔들림)
  double merge_radius_m = 0.10;
  SelectParams select;               // min_score · min_observations · max_distance (classes 는 goal, 재시도 제외는 goal)
  // 전체 스캔 각도 (SearchObject PLAN, sweep_angles). 경기장 다각형은 vlm_select.arena.polygon
  double scan_hfov_deg = 55.0;       // 손목 카메라 수평 시야 (640×480 은 약 55°)
  double scan_overlap = 0.15;        // 옆 장과 겹치는 비율
  double scan_min_dist_m = 0.45;     // 이보다 가까운 바닥은 둘러보기 자세로 안 보임 (스캔 뒤 원래 자세로 한 번 더 봄)
  double scan_max_dist_m = 0.0;      // 이보다 먼 바닥은 스캔 범위에서 제외 (0 = 무제한)
  double scan_joint1_limit_rad = 2.677;  // URDF ±0.9π 에서 0.15 여유
  double scan_min_share = 0.03;      // 전체 점의 이 비율도 못 덮는 장은 찍지 않음
  double scan_pivot_x_m = 0.0;       // base_frame 기준 카메라 회전축(joint1) x
  double scan_pivot_y_m = 0.0;       // base_frame 기준 카메라 회전축(joint1) y
  // Pick 첫 단계 재관측 (ObserveCheck TARGET)
  int reobserve_frames = 10;
  double reobserve_match_radius_m = 0.15;
  double max_position_std_m = 0.02;
  double reobserve_timeout_s = 5.0;
  // VLM 작업 대상 판단 (재관측 끝에서 1회, recycle_perception_py/vlm_verifier)
  bool use_vlm = false;
  std::string vlm_service = "/recycle/vlm_check";
  double vlm_timeout_s = 60.0;
  // 수거 확인 관측 (ObserveCheck SPOT_EMPTY · IN_BIN)
  int verify_frames = 10;
  int verify_min_hits = 2;  // spot_empty: 이만큼 이상 보이면 "아직 있음". bin_region: 이만큼 이상 + 과반이면 "들어감"
  double verify_radius_m = 0.12;
  double verify_timeout_s = 5.0;
  // 물체 지도 (ObjectMap, 2026-12-07): 관측을 map 좌표계에 회차 내내 기억. 확정 항목만 규칙 선택·known_items·Nav2 장애물에
  bool object_map_enabled = true;
  std::string object_map_frame = "map";          // TF 가 없으면 그 프레임은 지도에 안 넣는다 (경고)
  std::string camera_frame = "camera_color_optical_frame";  // 관측 거리 무게용. TF 가 없으면 base_frame 위치로
  bool select_from_object_map = true;            // 규칙 선택(SELECT, VLM 아님) 후보를 지도 확정 항목으로
  bool object_map_clear_on_scan = false;         // true 면 전체 스캔 첫 방향(reset)마다 지도를 비움 (예전 방식)
  bool object_map_beep = true;                   // 새로 확정될 때 /recycle/buzzer 로 종류별 횟수
  // 수거함 (/recycle/bins 가운데) 에서 이 반경 안의 탐지는 물체로 안 본다. 0 = 끔.
  // 흰 수거함 상자를 carton 으로 잡아 수거함을 집으러 갔다 (12-07 실물 papimon)
  double bin_exclude_radius_m = 0.25;
  ObjectMapParams object_map;
};

// perception_master 파라미터 선언·검사. 값이 잘못되면 std::invalid_argument.
PerceptionParams declare_perception_params(rclcpp::Node & node);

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

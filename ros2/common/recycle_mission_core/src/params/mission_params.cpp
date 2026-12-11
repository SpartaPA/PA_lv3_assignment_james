#include "recycle_mission_core/params/mission_params.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>
#include <stdexcept>

#include <rcl/arguments.h>
#include <rcl/error_handling.h>

namespace recycle_mission
{

namespace
{
// 이 노드가 허용하는 최대값. Safety Gate 가 최종 제한을 하지만 미션 쪽에서도 막는다.
// 하드웨어 상한 (TurtleBot3 Waffle diff_drive). 실제 속도는 recycle_bringup/config/drive_speed.yaml
constexpr double kHardMaxLinear = 0.26;   // [m/s]
constexpr double kHardMaxAngular = 1.82;  // [rad/s]

constexpr double kDeg = M_PI / 180.0;

void require(bool ok, const std::string & what)
{
  if (!ok) {
    throw std::invalid_argument(what);
  }
}
}  // namespace

const ClassParams * MissionParams::find(const std::string & cls) const
{
  for (const auto & c : classes) {
    if (c.name == cls) {
      return &c;
    }
  }
  return nullptr;
}

std::vector<std::string> param_files(rclcpp::Node & n)
{
  std::vector<std::string> out;
  const auto collect = [&out](const rcl_arguments_t * args) {
      if (args == nullptr || args->impl == nullptr) {
        return;
      }
      const int count = rcl_arguments_get_param_files_count(args);
      if (count <= 0) {
        return;
      }
      rcl_allocator_t alloc = rcl_get_default_allocator();
      char ** files = nullptr;
      if (rcl_arguments_get_param_files(args, alloc, &files) != RCL_RET_OK || files == nullptr) {
        rcl_reset_error();
        return;
      }
      for (int i = 0; i < count; ++i) {
        out.emplace_back(files[i]);
        alloc.deallocate(files[i], alloc.state);
      }
      alloc.deallocate(files, alloc.state);
    };
  try {
    const auto ctx = n.get_node_base_interface()->get_context();
    if (ctx && ctx->get_rcl_context()) {
      collect(&ctx->get_rcl_context()->global_arguments);
    }
    const rcl_node_options_t * opts = n.get_node_options().get_rcl_node_options();
    if (opts != nullptr) {
      collect(&opts->arguments);
    }
  } catch (...) {
    // 지문은 기록용. 못 구해도 노드는 그대로 돈다
  }
  return out;
}

std::string effective_params_sha256(rclcpp::Node & n)
{
  try {
    auto names = n.list_parameters({}, 0).names;
    std::sort(names.begin(), names.end());
    std::string all;
    for (const auto & p : n.get_parameters(names)) {
      all += p.get_name() + "=" + p.value_to_string() + "\n";
    }
    return sha256_hex(all);
  } catch (...) {
    return "unknown";
  }
}

RunMeta read_run_meta(rclcpp::Node & n)
{
  RunMeta m;
  m.run_kind = n.get_parameter("run_kind").as_string();
  m.test_type = n.get_parameter("test_type").as_string();
  m.env = n.get_parameter("env").as_string();
  if (m.env.empty()) {
    m.env = n.get_parameter("use_sim_time").as_bool() ? "sim" : "real";
  }
  m.mission_version = n.get_parameter("mission_version").as_string();
  m.input_source = n.get_parameter("input_source").as_string();
  if (m.input_source.empty()) {
    m.input_source = m.env == "sim" ? "sim_camera" : m.env == "offline" ? "recorded" : "live_camera";
  }
  return m;
}

MissionParams declare_and_load(rclcpp::Node & n)
{
  MissionParams p;
  auto d = [&n](const std::string & name, auto def) {return n.declare_parameter(name, def);};

  p.odom_frame = d("odom_frame", p.odom_frame);
  p.base_frame = d("base_frame", p.base_frame);

  p.search_step_deg = d("search_step_deg", p.search_step_deg);
  p.search_max_deg = d("search_max_deg", p.search_max_deg);
  p.search_dwell_s = d("search_dwell_s", p.search_dwell_s);
  p.search_require_plan = d("search_require_plan", p.search_require_plan);
  p.search_rest_observe = d("search_rest_observe", p.search_rest_observe);
  p.search_reuse = d("search_reuse", p.search_reuse);
  p.search_arm_only = d("search_arm_only", p.search_arm_only);
  p.local_search = d("local_search.enabled", p.local_search);
  p.local_look_deg = d("local_search.look_deg", p.local_look_deg);
  p.local_look_far = d("local_search.look_far", p.local_look_far);
  p.pick_confirm_target = d("pick_confirm_target", p.pick_confirm_target);
  p.pick_retry_via_search = d("pick_retry_via_search", p.pick_retry_via_search);
  p.local_view_min_m = d("local_search.view_min_m", p.local_view_min_m);
  p.local_view_max_m = d("local_search.view_max_m", p.local_view_max_m);
  p.local_match_radius_m = d("local_search.match_radius_m", p.local_match_radius_m);
  p.look_next = d("look_next.enabled", p.look_next);
  p.look_next_max_joint1_deg = d("look_next.max_joint1_deg", p.look_next_max_joint1_deg);
  p.look_next_min_m = d("look_next.min_dist_m", p.look_next_min_m);
  p.look_next_max_m = d("look_next.max_dist_m", p.look_next_max_m);
  p.look_next_observe_s = d("look_next.observe_s", p.look_next_observe_s);
  p.look_next_match_radius_m = d("look_next.match_radius_m", p.look_next_match_radius_m);
  p.select.max_retries = static_cast<int>(d("max_retries", static_cast<int64_t>(p.select.max_retries)));

  p.standoff_m = d("standoff_m", p.standoff_m);
  p.final_pre_m = d("final_pre_m", p.final_pre_m);
  p.bin_frame = d("bin_frame", p.bin_frame);
  p.bin_path_method = d("bin_path_method", p.bin_path_method);
  auto & ba = p.bin_around;
  ba.angles_deg = d("bin_around.angles_deg", ba.angles_deg);
  ba.angle_cost_m_per_deg = d("bin_around.angle_cost_m_per_deg", ba.angle_cost_m_per_deg);
  ba.neighbor_clearance_m = d("bin_around.neighbor_clearance_m", ba.neighbor_clearance_m);
  ba.reach_margin_m = d("bin_around.reach_margin_m", ba.reach_margin_m);
  ba.max_turn_deg = d("bin_around.max_turn_deg", ba.max_turn_deg);
  ba.straight_deg = d("bin_around.straight_deg", ba.straight_deg);
  ba.straight_m = d("bin_around.straight_m", ba.straight_m);
  ba.drop_z_m = d("bin_around.drop_z_m", ba.drop_z_m);
  ba.drop_pitch_deg = d("bin_around.drop_pitch_deg", ba.drop_pitch_deg);
  ba.settle_s = d("bin_around.settle_s", ba.settle_s);
  p.bin_source = d("bin_source", p.bin_source);
  p.bin_yaml_fallback = d("bin_yaml_fallback", p.bin_yaml_fallback);
  p.bin_live_max_age_s = d("bin_live_max_age_s", p.bin_live_max_age_s);
  p.bin_front_m = d("bin_front_m", p.bin_front_m);
  p.bin_standoff_m = d("bin_standoff_m", p.bin_standoff_m);
  p.bin_locate_back_m = d("bin_locate.back_m", p.bin_locate_back_m);
  p.bin_locate_angles_deg = d("bin_locate.angles_deg", p.bin_locate_angles_deg);
  p.bin_locate_dwell_s = d("bin_locate.dwell_s", p.bin_locate_dwell_s);

  p.verify_method = d("verify_method", p.verify_method);
  p.verify_min_distance_m = d("verify_min_distance_m", p.verify_min_distance_m);
  p.verify_max_distance_m = d("verify_max_distance_m", p.verify_max_distance_m);

  p.retry_match_radius_m = d("retry_match_radius_m", p.retry_match_radius_m);
  p.retry_policy_enabled = d("retry_policy.enabled", p.retry_policy_enabled);
  p.max_fails_in_row = d("retry_policy.max_fails_in_row", p.max_fails_in_row);
  p.max_cycles = static_cast<int>(d("max_cycles", static_cast<int64_t>(p.max_cycles)));
  p.one_cycle_per_command = d("one_cycle_per_command", p.one_cycle_per_command);
  p.keep_memory_across_commands = d("keep_memory_across_commands", p.keep_memory_across_commands);
  p.center_view_once = d("center_view_once", p.center_view_once);
  p.center_view_pose = d("center_view_pose", p.center_view_pose);
  p.log_dir = d("log_dir", p.log_dir);
  p.success_allowed_retries = static_cast<int>(d("success_allowed_retries", static_cast<int64_t>(p.success_allowed_retries)));
  // 회차 조건 (기본은 연습·전체 공정. 평가 회차는 시작 전에 run_kind:=eval 로 정한다)
  const RunMeta rm;
  d("run_kind", rm.run_kind);
  d("test_type", rm.test_type);
  d("env", std::string());           // "" = use_sim_time 으로 정함
  d("mission_version", rm.mission_version);
  d("input_source", std::string());  // "" = env 로 정함
  p.perception_node = d("perception_node", p.perception_node);
  p.master_lease_s = d("master_lease_s", p.master_lease_s);
  p.perception_goal_timeout_s = d("perception_goal_timeout_s", p.perception_goal_timeout_s);
  p.control_goal_timeout_s = d("control_goal_timeout_s", p.control_goal_timeout_s);
  p.master_status_timeout_s = d("master_status_timeout_s", p.master_status_timeout_s);
  p.params_files = d("params_files", p.params_files);

  p.check_grasp_ik = d("check_grasp_ik", p.check_grasp_ik);
  p.keepout_margin_m = d("keepout_margin_m", p.keepout_margin_m);
  p.floor_clearance_m = d("floor_clearance_m", p.floor_clearance_m);
  p.tip_floor_clearance_m = d("tip_floor_clearance_m", p.tip_floor_clearance_m);
  p.finger_floor_clearance_m = d("finger_floor_clearance_m", p.finger_floor_clearance_m);
  p.finger_keepout_margin_m = d("finger_keepout_margin_m", p.finger_keepout_margin_m);
  p.wrist_floor_clearance_m = d("wrist_floor_clearance_m", p.wrist_floor_clearance_m);
  p.wrist_keepout_margin_m = d("wrist_keepout_margin_m", p.wrist_keepout_margin_m);
  p.segment_step_m = d("segment_step_m", p.segment_step_m);
  p.ik_limit_margin_rad = d("ik_limit_margin_rad", p.ik_limit_margin_rad);
  p.grasp_check_tolerance_m = d("grasp_check_tolerance_m", p.grasp_check_tolerance_m);

  p.map_frame = d("map_frame", p.map_frame);

  const auto names = d("classes", std::vector<std::string>{"can", "pet", "carton"});
  for (const auto & name : names) {
    ClassParams c;
    c.name = name;
    const auto cell = d(name + ".grasp_cell", std::vector<double>{});
    c.approach_pitch_deg = d(name + ".approach_pitch_deg", c.approach_pitch_deg);
    c.grasp_height_m = d(name + ".grasp_height_m", -1.0);
    c.grasp_width_m = d(name + ".grasp_width_m", c.grasp_width_m);
    c.grasp_inward_m = d(name + ".grasp_inward_m", c.grasp_inward_m);
    c.object_length_m = d(name + ".object_length_m", c.object_length_m);
    c.bin_pose = d(name + ".bin_pose", std::vector<double>{});
    c.place_pose = d(name + ".place_pose", c.place_pose);
    c.bin_region = d(name + ".bin_region", c.bin_region);
    c.bin_verify_pose = d(name + ".bin_verify_pose", std::vector<double>{});
    c.bin_approach_pose = d(name + ".bin_approach_pose", std::vector<double>{});
    c.bin_center = d(name + ".bin_center", std::vector<double>{});
    c.scan_items = d(name + ".scan_items", std::vector<double>{});

    require(cell.size() == 2, name + ".grasp_cell 은 [x, y] (base_footprint, m) 이어야 함");
    c.grasp_cell = {cell[0], cell[1]};
    require(c.grasp_height_m > 0.0 && c.grasp_height_m < 0.3, name + ".grasp_height_m 은 (0, 0.3) m");
    require(c.approach_pitch_deg >= 0.0 && c.approach_pitch_deg <= 90.0, name + ".approach_pitch_deg 은 [0, 90]");
    require(c.grasp_width_m > 0.0 && c.grasp_width_m < 0.2, name + ".grasp_width_m 은 (0, 0.2) m");
    require(c.grasp_inward_m >= 0.0 && c.grasp_inward_m < 0.15, name + ".grasp_inward_m 은 [0, 0.15) m");
    require(c.object_length_m >= 0.0 && c.object_length_m < 0.4, name + ".object_length_m 은 [0, 0.4) m");
    require(c.bin_pose.empty() || c.bin_pose.size() == 3, name + ".bin_pose 는 비우거나 [x, y, yaw]");
    require(c.bin_approach_pose.empty() || c.bin_approach_pose.size() == 3, name + ".bin_approach_pose 는 비우거나 [x, y, yaw]");
    require(c.bin_verify_pose.empty() || c.bin_verify_pose.size() == 3, name + ".bin_verify_pose 는 비우거나 [x, y, yaw]");
    require(c.bin_center.empty() || c.bin_center.size() == 3, name + ".bin_center 는 비우거나 [x, y, yaw]");
    require(!c.place_pose.empty(), name + ".place_pose 가 비어 있음");
    require(c.scan_items.size() % 2 == 0, name + ".scan_items 는 [x1, y1, x2, y2, ...]");
    p.classes.push_back(c);
  }
  p.select.classes = names;

  // 값 범위
  require(!p.classes.empty(), "classes 가 비어 있음");
  require(p.search_step_deg > 0.0 && p.search_step_deg <= 90.0, "search_step_deg 는 (0, 90]");
  require(p.search_max_deg >= 0.0 && p.search_max_deg <= 360.0, "search_max_deg 는 [0, 360]");
  require(p.search_dwell_s > 0.0, "search_dwell_s > 0");
  require(p.local_look_deg >= 0.0 && p.local_look_deg <= 90.0, "local_search.look_deg 는 [0, 90]");
  require(p.local_view_min_m > 0.0 && p.local_view_max_m > p.local_view_min_m,
    "local_search.view_max_m > view_min_m > 0");
  require(p.local_match_radius_m > 0.0, "local_search.match_radius_m > 0");
  require(p.look_next_max_joint1_deg > 0.0 && p.look_next_max_joint1_deg <= 162.0,
    "look_next.max_joint1_deg 는 (0, 162] (URDF joint1 한도)");
  require(p.look_next_min_m >= 0.0 && p.look_next_max_m > p.look_next_min_m, "look_next.max_dist_m > min_dist_m >= 0");
  require(p.look_next_observe_s >= 0.0, "look_next.observe_s >= 0 (0 = search_dwell_s)");
  require(p.look_next_match_radius_m > 0.0, "look_next.match_radius_m > 0");
  // 접근 뒤 재관측 (pick_confirm_target) 을 할 때만: 카메라가 x >= 0.40 m 부터 본다. 끄면 집기 모듈이 가까이서 확인 (12-09)
  require(!p.pick_confirm_target || p.standoff_m >= 0.40, "pick_confirm_target 이면 standoff_m >= 0.40 (D435 는 x >= 0.40 m 부터 봄)");
  require(p.standoff_m >= 0.25, "standoff_m >= 0.25 (물체 0.04 + 로봇 inflation 0.16 + 여유: Nav2 가 갈 수 있는 거리)");
  require(p.verify_min_distance_m >= 0.40, "verify_min_distance_m >= 0.40");
  require(p.verify_max_distance_m > p.verify_min_distance_m, "verify_max_distance_m > verify_min_distance_m");
  require(p.final_pre_m >= 0.0, "final_pre_m >= 0");
  require(p.verify_method == "spot_empty" || p.verify_method == "bin_region", "verify_method 는 spot_empty 또는 bin_region");
  require(p.bin_path_method == "direct" || p.bin_path_method == "nav2_approach" || p.bin_path_method == "around",
    "bin_path_method 는 direct, nav2_approach, around 중 하나");
  require(!ba.angles_deg.empty(), "bin_around.angles_deg 가 비어 있음");
  require(ba.angle_cost_m_per_deg >= 0.0 && ba.neighbor_clearance_m >= 0.0, "bin_around.angle_cost_m_per_deg · neighbor_clearance_m >= 0");
  require(ba.reach_margin_m >= 0.0 && ba.settle_s >= 0.0 && ba.straight_m >= 0.0 && ba.straight_deg >= 0.0,
    "bin_around.reach_margin_m · settle_s · straight_m · straight_deg >= 0");
  require(ba.max_turn_deg > 0.0 && ba.max_turn_deg <= 180.0, "bin_around.max_turn_deg 는 (0, 180]");
  require(ba.drop_z_m > 0.0, "bin_around.drop_z_m > 0");
  require(p.bin_source == "yaml" || p.bin_source == "live", "bin_source 는 yaml 또는 live");
  require(p.bin_live_max_age_s > 0.0, "bin_live_max_age_s 는 0 보다 커야 함");
  require(!p.bin_locate_angles_deg.empty() && p.bin_locate_dwell_s >= 0.0, "bin_locate.angles_deg 는 비울 수 없고 dwell_s >= 0");
  require(p.bin_front_m > 0.0 && p.bin_standoff_m > p.bin_front_m, "bin_standoff_m > bin_front_m > 0 이어야 함");
  if (p.verify_method == "bin_region") {
    for (const auto & c : p.classes) {
      require(!c.bin_region.empty() && c.bin_verify_pose.size() == 3,
        "verify_method=bin_region 이면 " + c.name + ".bin_region 과 .bin_verify_pose [x, y, yaw] (map) 가 필요");
    }
  }
  require(p.select.max_retries >= 0 && p.max_cycles >= 0, "max_retries, max_cycles >= 0");
  require(p.success_allowed_retries >= 0, "success_allowed_retries >= 0");
  require(p.master_lease_s > 1.0, "master_lease_s > 1 (mission 이 /mission/status 를 1 Hz 로 낸다)");
  require(p.master_status_timeout_s >= 1.0, "master_status_timeout_s ≥ 1 (상태 토픽은 4 Hz)");
  require(p.perception_goal_timeout_s > 0.0 && p.control_goal_timeout_s > 0.0,
    "perception_goal_timeout_s, control_goal_timeout_s > 0");
  const std::string run_err = check_run_meta(read_run_meta(n));
  require(run_err.empty(), run_err);
  return p;
}

ControlParams declare_control_params(rclcpp::Node & n)
{
  ControlParams p;
  auto d = [&n](const std::string & name, auto def) {return n.declare_parameter(name, def);};

  p.odom_frame = d("odom_frame", p.odom_frame);
  p.base_frame = d("base_frame", p.base_frame);
  p.map_frame = d("map_frame", p.map_frame);
  p.control_rate_hz = d("control_rate_hz", p.control_rate_hz);
  p.publish_heartbeat = d("publish_heartbeat", p.publish_heartbeat);
  p.heartbeat_rate_hz = d("heartbeat_rate_hz", p.heartbeat_rate_hz);
  p.stop_repeat = static_cast<int>(d("stop_repeat", static_cast<int64_t>(p.stop_repeat)));

  auto & g = p.go;
  g.max_linear = d("max_linear_mps", g.max_linear);
  g.max_angular = d("max_angular_rps", g.max_angular);
  g.min_linear = d("min_linear_mps", g.min_linear);
  g.min_angular = d("min_angular_rps", g.min_angular);
  g.k_linear = d("k_linear", g.k_linear);
  g.k_angular = d("k_angular", g.k_angular);
  g.position_tolerance = d("position_tolerance_m", g.position_tolerance);
  g.yaw_tolerance = d("yaw_tolerance_rad", g.yaw_tolerance);
  g.heading_tolerance = d("heading_tolerance_rad", g.heading_tolerance);
  g.near_goal_drive = d("near_goal_drive_m", g.near_goal_drive);
  g.steer_off_distance = d("steer_off_distance_m", g.steer_off_distance);
  p.odom_timeout_s = d("odom_timeout_s", p.odom_timeout_s);
  p.segment_timeout_s = d("segment_timeout_s", p.segment_timeout_s);
  p.require_scan = d("require_scan", p.require_scan);
  p.scan_timeout_s = d("scan_timeout_s", p.scan_timeout_s);
  p.scan_yaw_offset_rad = d("scan_yaw_offset_rad", p.scan_yaw_offset_rad);
  p.stop_distance_m = d("stop_distance_m", p.stop_distance_m);
  p.front_half_angle_deg = d("front_half_angle_deg", p.front_half_angle_deg);
  p.final_front_half_angle_deg = d("final_front_half_angle_deg", p.final_front_half_angle_deg);
  p.pick_target_ignore_m = d("pick_target_ignore_m", p.pick_target_ignore_m);
  p.obstacle_wait_s = d("obstacle_wait_s", p.obstacle_wait_s);
  p.stall_s = d("stall_s", p.stall_s);
  p.stall_move_m = d("stall_move_m", p.stall_move_m);
  p.stall_accept_m = d("stall_accept_m", p.stall_accept_m);
  p.final_tolerance_m = d("final_tolerance_m", p.final_tolerance_m);

  p.carry_speed_scale = d("carry_speed_scale", p.carry_speed_scale);
  p.carry_angular_accel_rps2 = d("carry_angular_accel_rps2", p.carry_angular_accel_rps2);
  p.nav_angular_accel_rps2 = d("nav_angular_accel_rps2", p.nav_angular_accel_rps2);
  p.nav_controller_node = d("nav_controller_node", p.nav_controller_node);
  p.nav_az_param = d("nav_az_param", p.nav_az_param);
  p.carry_linear_accel_mps2 = d("carry_linear_accel_mps2", p.carry_linear_accel_mps2);
  p.nav_linear_accel_mps2 = d("nav_linear_accel_mps2", p.nav_linear_accel_mps2);
  p.nav_ax_param = d("nav_ax_param", p.nav_ax_param);
  p.nav_ax_min_param = d("nav_ax_min_param", p.nav_ax_min_param);
  p.drop_recover = d("drop_recover", p.drop_recover);
  p.holding_topic = d("holding_topic", p.holding_topic);
  p.ee_frame = d("ee_frame", p.ee_frame);
  p.speed_limit_topic = d("speed_limit_topic", p.speed_limit_topic);
  p.footprint_topics = d("footprint_topics", p.footprint_topics);
  p.footprint_empty = d("footprint_empty", p.footprint_empty);
  p.footprint_carry = d("footprint_carry", p.footprint_carry);

  p.arm_task_timeout_s = d("arm_task_timeout_s", p.arm_task_timeout_s);
  p.arm_server_wait_s = d("arm_server_wait_s", p.arm_server_wait_s);
  p.use_nav2 = d("use_nav2", p.use_nav2);
  p.nav2_action = d("nav2_action", p.nav2_action);
  p.nav2_timeout_s = d("nav2_timeout_s", p.nav2_timeout_s);
  p.relocalize_s = d("relocalize_s", p.relocalize_s);
  p.relocalize_service = d("relocalize_service", p.relocalize_service);

  p.mission_lease_s = d("mission_lease_s", p.mission_lease_s);
  p.interlock_still_s = d("interlock_still_s", p.interlock_still_s);
  p.interlock_linear_mps = d("interlock_linear_mps", p.interlock_linear_mps);
  p.interlock_angular_rps = d("interlock_angular_rps", p.interlock_angular_rps);
  p.interlock_wait_s = d("interlock_wait_s", p.interlock_wait_s);

  require(p.control_rate_hz >= 1.0 && p.control_rate_hz <= 50.0, "control_rate_hz 는 [1, 50]");
  require(p.heartbeat_rate_hz > 0.0 && p.heartbeat_rate_hz <= 50.0, "heartbeat_rate_hz 는 (0, 50]");
  require(p.stop_repeat >= 1, "stop_repeat >= 1");
  std::ostringstream lin, ang;
  lin << "max_linear_mps 는 (0, " << kHardMaxLinear << "]";
  ang << "max_angular_rps 는 (0, " << kHardMaxAngular << "]";
  require(g.max_linear > 0.0 && g.max_linear <= kHardMaxLinear, lin.str());
  require(g.max_angular > 0.0 && g.max_angular <= kHardMaxAngular, ang.str());
  require(g.min_linear >= 0.0 && g.min_linear <= g.max_linear, "min_linear_mps 는 [0, max_linear_mps]");
  require(g.min_angular >= 0.0 && g.min_angular <= g.max_angular, "min_angular_rps 는 [0, max_angular_rps]");
  require(g.position_tolerance > 0.0 && g.yaw_tolerance > 0.0, "허용오차는 양수");
  require(g.heading_tolerance > g.yaw_tolerance, "heading_tolerance_rad > yaw_tolerance_rad");
  require(g.near_goal_drive >= 0.0 && g.steer_off_distance >= 0.0, "near_goal_drive_m, steer_off_distance_m >= 0");
  require(p.stop_distance_m > 0.0, "stop_distance_m > 0");
  require(p.front_half_angle_deg > 0.0 && p.final_front_half_angle_deg > 0.0, "전방 섹터 각도 > 0");
  require(p.pick_target_ignore_m >= 0.0 && p.pick_target_ignore_m < p.stop_distance_m, "0 <= pick_target_ignore_m < stop_distance_m");
  require(p.carry_speed_scale > 0.0 && p.carry_speed_scale <= 1.0, "carry_speed_scale 는 (0, 1]");
  require(p.carry_angular_accel_rps2 >= 0.0 && p.nav_angular_accel_rps2 >= 0.0, "carry/nav_angular_accel_rps2 >= 0");
  require(p.carry_linear_accel_mps2 >= 0.0 && p.nav_linear_accel_mps2 >= 0.0, "carry/nav_linear_accel_mps2 >= 0");
  for (const auto * f : {&p.footprint_empty, &p.footprint_carry}) {
    require(f->size() >= 6 && f->size() % 2 == 0, "footprint_empty/carry 는 [x0, y0, x1, y1, ...] 점 3 개 이상");
  }
  require(p.arm_task_timeout_s > 0.0 && p.nav2_timeout_s > 0.0, "arm_task_timeout_s, nav2_timeout_s > 0");
  require(p.mission_lease_s > 1.0, "mission_lease_s > 1 (mission 이 /mission/status 를 1 Hz 로 낸다)");
  require(p.interlock_still_s >= 0.0 && p.interlock_wait_s > p.interlock_still_s,
    "interlock_still_s >= 0, interlock_wait_s > interlock_still_s");
  require(p.interlock_linear_mps > 0.0 && p.interlock_angular_rps > 0.0, "interlock_linear_mps, interlock_angular_rps > 0");
  return p;
}

PerceptionParams declare_perception_params(rclcpp::Node & n)
{
  PerceptionParams p;
  auto d = [&n](const std::string & name, auto def) {return n.declare_parameter(name, def);};
  p.odom_frame = d("odom_frame", p.odom_frame);
  p.base_frame = d("base_frame", p.base_frame);
  p.map_frame = d("map_frame", p.map_frame);
  p.observe_settle_s = d("observe_settle_s", p.observe_settle_s);
  p.merge_radius_m = d("merge_radius_m", p.merge_radius_m);
  p.select.min_score = d("min_score", p.select.min_score);
  p.select.min_observations = static_cast<std::size_t>(
    d("min_observations", static_cast<int64_t>(p.select.min_observations)));
  p.select.max_distance = d("max_target_distance_m", p.select.max_distance);
  p.scan_hfov_deg = d("scan.hfov_deg", p.scan_hfov_deg);
  p.scan_overlap = d("scan.overlap", p.scan_overlap);
  p.scan_min_dist_m = d("scan.min_dist_m", p.scan_min_dist_m);
  p.scan_max_dist_m = d("scan.max_dist_m", p.scan_max_dist_m);
  p.scan_joint1_limit_rad = d("scan.joint1_limit_rad", p.scan_joint1_limit_rad);
  p.scan_min_share = d("scan.min_share", p.scan_min_share);
  p.scan_pivot_x_m = d("scan.pivot_x_m", p.scan_pivot_x_m);
  p.scan_pivot_y_m = d("scan.pivot_y_m", p.scan_pivot_y_m);
  p.reobserve_frames = static_cast<int>(d("reobserve_frames", static_cast<int64_t>(p.reobserve_frames)));
  p.reobserve_match_radius_m = d("reobserve_match_radius_m", p.reobserve_match_radius_m);
  p.max_position_std_m = d("max_position_std_m", p.max_position_std_m);
  p.reobserve_timeout_s = d("reobserve_timeout_s", p.reobserve_timeout_s);
  p.use_vlm = d("use_vlm", p.use_vlm);
  p.vlm_service = d("vlm_service", p.vlm_service);
  p.vlm_timeout_s = d("vlm_timeout_s", p.vlm_timeout_s);
  p.verify_frames = static_cast<int>(d("verify_frames", static_cast<int64_t>(p.verify_frames)));
  p.verify_min_hits = static_cast<int>(d("verify_min_hits", static_cast<int64_t>(p.verify_min_hits)));
  p.verify_radius_m = d("verify_radius_m", p.verify_radius_m);
  p.verify_timeout_s = d("verify_timeout_s", p.verify_timeout_s);
  p.object_map_enabled = d("object_map.enabled", p.object_map_enabled);
  p.object_map_frame = d("object_map.frame", p.object_map_frame);
  p.camera_frame = d("object_map.camera_frame", p.camera_frame);
  p.select_from_object_map = d("object_map.use_for_select", p.select_from_object_map);
  p.object_map_clear_on_scan = d("object_map.clear_on_scan", p.object_map_clear_on_scan);
  p.object_map_beep = d("object_map.beep", p.object_map_beep);
  p.bin_exclude_radius_m = d("object_map.bin_exclude_radius_m", p.bin_exclude_radius_m);
  auto & om = p.object_map;
  om.gate_m = d("object_map.gate_m", om.gate_m);
  om.confirm_observations = static_cast<int>(d("object_map.confirm_observations",
    static_cast<int64_t>(om.confirm_observations)));
  om.confirm_std_m = d("object_map.confirm_std_m", om.confirm_std_m);
  om.max_range_m = d("object_map.max_range_m", om.max_range_m);
  om.full_weight_range_m = d("object_map.full_weight_range_m", om.full_weight_range_m);
  om.tentative_timeout_s = d("object_map.tentative_timeout_s", om.tentative_timeout_s);
  om.remove_radius_m = d("object_map.remove_radius_m", om.remove_radius_m);
  om.forget_misses = static_cast<int>(d("object_map.forget_misses", static_cast<int64_t>(om.forget_misses)));  // 0 = 끔
  om.forget_after_s = d("object_map.forget_after_s", om.forget_after_s);
  om.forget_max_range_m = d("object_map.forget_max_range_m", om.forget_max_range_m);
  om.arena_margin_m = d("object_map.arena_margin_m", om.arena_margin_m);  // 음수 = 경기장 밖 거르기 끔

  require(p.observe_settle_s >= 0.0, "observe_settle_s >= 0");
  require(p.merge_radius_m > 0.0, "merge_radius_m > 0");
  require(p.scan_hfov_deg > 0.0 && p.scan_hfov_deg < 180.0, "scan.hfov_deg 는 (0, 180)");
  require(p.scan_overlap >= 0.0 && p.scan_overlap < 1.0, "scan.overlap 는 [0, 1)");
  require(p.scan_max_dist_m == 0.0 || p.scan_max_dist_m > p.scan_min_dist_m,
    "scan.max_dist_m 는 0 또는 min_dist_m 보다 큼");
  require(p.scan_joint1_limit_rad > 0.0 && p.scan_joint1_limit_rad <= M_PI, "scan.joint1_limit_rad 는 (0, π]");
  require(std::isfinite(p.scan_pivot_x_m) && std::isfinite(p.scan_pivot_y_m), "scan.pivot_x_m/y_m 는 유한수");
  require(p.reobserve_frames >= 1 && p.verify_frames >= 1, "프레임 수 >= 1");
  require(p.verify_min_hits >= 1 && p.verify_min_hits <= p.verify_frames, "verify_min_hits 는 [1, verify_frames]");
  require(p.reobserve_timeout_s > 0.0 && p.verify_timeout_s > 0.0 && p.vlm_timeout_s > 0.0, "시간 제한 > 0");
  require(om.gate_m > 0.0 && om.remove_radius_m > 0.0, "object_map.gate_m, remove_radius_m > 0");
  require(om.confirm_observations >= 1 && om.confirm_std_m > 0.0, "object_map.confirm_observations ≥ 1, confirm_std_m > 0");
  require(om.full_weight_range_m > 0.0 && om.max_range_m >= om.full_weight_range_m,
    "object_map: 0 < full_weight_range_m ≤ max_range_m");
  require(om.tentative_timeout_s > 0.0, "object_map.tentative_timeout_s > 0");
  return p;
}

}  // namespace recycle_mission

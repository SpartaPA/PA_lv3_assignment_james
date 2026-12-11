// config/mission.yaml 을 노드와 같은 방식으로 읽고, 각 클래스 grasp_cell 이 고정 커밋 URDF 에서
// IK 가능 + KeepOut 밖인지 검사한다 (노드 시작 시 검사와 같은 조건).
#include <gtest/gtest.h>

#include <cmath>

#include <rclcpp/rclcpp.hpp>

#include "recycle_mission_core/logic/grasp_check.hpp"
#include "recycle_mission_core/params/mission_params.hpp"
#include "recycle_mission_core/select/target_select_step.hpp"

using namespace recycle_mission;
namespace rk = recycle_kinematics;

class Config : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  static MissionParams load(const std::vector<std::string> & extra = {})
  {
    std::vector<std::string> args{"--ros-args", "--params-file", MISSION_YAML};
    for (const auto & a : extra) {
      args.push_back(a);
    }
    rclcpp::Node node("mission_master", rclcpp::NodeOptions().arguments(args));
    return declare_and_load(node);
  }
  static ControlParams load_control(const std::vector<std::string> & extra = {})
  {
    std::vector<std::string> args{"--ros-args", "--params-file", MISSION_YAML};
    for (const auto & a : extra) {
      args.push_back(a);
    }
    rclcpp::Node node("control_master", rclcpp::NodeOptions().arguments(args));
    return declare_control_params(node);
  }
};

TEST_F(Config, YamlLoadsWithConservativeSpeeds)
{
  const MissionParams p = load();
  ASSERT_EQ(p.classes.size(), 3u);
  // 주행 키는 control_master 구역 (바퀴를 움직이는 노드). 속도는 launch 가 drive_speed.yaml 로 넣는다 (여기는 노드 기본값)
  const ControlParams c = load_control();
  EXPECT_LE(c.go.max_linear, 0.10);
  EXPECT_LE(c.go.max_angular, 0.5);
  EXPECT_LE(c.control_rate_hz, 50.0);
  EXPECT_TRUE(c.publish_heartbeat);
  EXPECT_NEAR(c.mission_lease_s, 3.0, 1e-9);
  EXPECT_NEAR(c.interlock_still_s, 0.5, 1e-9);
  EXPECT_EQ(c.footprint_topics.size(), 2u);
  EXPECT_NEAR(p.standoff_m, 0.55, 1e-9);
  for (const auto & c : p.classes) {
    EXPECT_TRUE(c.bin_pose.empty()) << c.name << ": bin_pose 는 측정 전이라 비워 둔다";
    EXPECT_EQ(c.place_pose, "drop");
  }
}

// perception_master 구역: 관측·재관측·확인·VLM 키가 mission_manager (지금 mission_master) 에서 옮겨 와 같은 이름으로 읽힌다
TEST_F(Config, PerceptionSectionLoads)
{
  rclcpp::Node node("perception_master",
    rclcpp::NodeOptions().arguments({"--ros-args", "--params-file", MISSION_YAML}));
  const PerceptionParams p = declare_perception_params(node);
  EXPECT_NEAR(p.merge_radius_m, 0.10, 1e-9);
  EXPECT_NEAR(p.observe_settle_s, 0.3, 1e-9);
  EXPECT_EQ(p.select.min_observations, 3u);
  EXPECT_EQ(p.reobserve_frames, 10);
  EXPECT_EQ(p.verify_frames, 10);
  EXPECT_EQ(p.verify_min_hits, 2);
  EXPECT_FALSE(p.use_vlm);
  tf2_ros::Buffer tf(node.get_clock());
  const TargetSelectStep step(node, tf, p.odom_frame, p.map_frame, p.base_frame);
  EXPECT_TRUE(step.enabled_param());
  EXPECT_TRUE(step.arena_enabled());  // 다각형이 perception_master 구역에 있다
  EXPECT_TRUE(step.detector_guard());
  EXPECT_EQ(step.polygon_sha256(),
    arena_polygon_sha256(node.get_parameter("vlm_select.arena.polygon").as_double_array()));
  // mission_master 구역에는 옮긴 키가 남지 않는다 (같은 키가 두 구역에 있으면 어느 값을 쓰는지 헷갈림)
  rclcpp::Node mission("mission_master", rclcpp::NodeOptions()
    .arguments({"--ros-args", "--params-file", MISSION_YAML}).allow_undeclared_parameters(true)
    .automatically_declare_parameters_from_overrides(true));
  for (const char * k : {"merge_radius_m", "observe_settle_s", "min_score", "reobserve_frames", "verify_frames",
      "use_vlm", "vlm_select.enabled", "vlm_select.arena.polygon"})
  {
    EXPECT_FALSE(mission.has_parameter(k)) << k;
  }
  EXPECT_TRUE(mission.has_parameter("search_dwell_s"));
  // control_master 로 옮긴 키 (주행·팔·Nav2·heartbeat·VLA) 도 mission_master 구역에 없다
  for (const char * k : {"control_rate_hz", "publish_heartbeat", "stop_repeat", "min_linear_mps", "require_scan",
      "stop_distance_m", "footprint_topics", "use_nav2", "arm_task_timeout_s", "drop_recover", "use_vla_approach",
      "vla_approach.timeout_s", "final_tolerance_m"})
  {
    EXPECT_FALSE(mission.has_parameter(k)) << k;
  }
  rclcpp::Node control("control_master", rclcpp::NodeOptions()
    .arguments({"--ros-args", "--params-file", MISSION_YAML}).allow_undeclared_parameters(true)
    .automatically_declare_parameters_from_overrides(true));
  for (const char * k : {"control_rate_hz", "publish_heartbeat", "require_scan", "footprint_topics", "use_vla_approach",
      "vla_approach.timeout_s", "mission_lease_s", "interlock_still_s"})
  {
    EXPECT_TRUE(control.has_parameter(k)) << k;
  }
  for (const char * k : {"search_dwell_s", "standoff_m", "bin_frame", "can.grasp_cell", "merge_radius_m", "log_dir"}) {
    EXPECT_FALSE(control.has_parameter(k)) << k;
  }
  EXPECT_THROW({
    rclcpp::Node bad("perception_master", rclcpp::NodeOptions().arguments(
      {"--ros-args", "--params-file", MISSION_YAML, "-p", "verify_min_hits:=20"}));
    declare_perception_params(bad);
  }, std::invalid_argument);
}

TEST_F(Config, GraspCellsReachable)
{
  const MissionParams p = load();
  const auto model = rk::RobotModel::from_urdf_file(TEST_URDF);
  const rk::ArmKinematics arm(model);
  const rk::KeepOut keep(model, {"base_link"}, p.keepout_margin_m);
  GraspCheckParams gp;
  gp.floor_clearance = p.floor_clearance_m;
  gp.tip_floor_clearance = p.tip_floor_clearance_m;
  gp.finger_floor_clearance = p.finger_floor_clearance_m;
  gp.finger_keepout_margin = p.finger_keepout_margin_m;
  gp.wrist_floor_clearance = p.wrist_floor_clearance_m;
  gp.wrist_keepout_margin = p.wrist_keepout_margin_m;
  gp.segment_step = p.segment_step_m;
  gp.limit_margin = p.ik_limit_margin_rad;
  gp.tolerance = p.grasp_check_tolerance_m;
  const double j1x = model.fk("base_footprint", "link2").translation().x();
  for (const auto & c : p.classes) {
    EXPECT_EQ(check_class_grasp(arm, keep, c, j1x, gp), "") << c.name;
  }
}

TEST_F(Config, GraspCheckRejectsBadCells)
{
  const auto model = rk::RobotModel::from_urdf_file(TEST_URDF);
  const rk::ArmKinematics arm(model);
  const rk::KeepOut keep(model, {"base_link"}, 0.02);
  GraspCheckParams gp;
  // 차체 안
  EXPECT_NE(check_grasp_cell(arm, keep, {-0.05, 0.0, 0.033}, M_PI / 2, 0.066, gp).find("base_link"), std::string::npos);
  // 너무 멂
  EXPECT_NE(check_grasp_cell(arm, keep, {0.6, 0.0, 0.033}, M_PI / 2, 0.066, gp), "");
  // 영역 경계 밖 (y 0.30 은 위 파지로 못 닿음)
  EXPECT_NE(check_grasp_cell(arm, keep, {-0.06, 0.30, 0.033}, M_PI / 2, 0.066, gp), "");
}

TEST_F(Config, ObjectEndMustClearBody)
{
  // 시뮬레이션에서 확인된 문제: 중심을 y=0.215 에 두면 페트(0.205 m) 로봇 쪽 끝이 차체·바퀴와 겹친다
  const auto model = rk::RobotModel::from_urdf_file(TEST_URDF);
  const rk::ArmKinematics arm(model);
  const rk::KeepOut keep(model, {"base_link"}, 0.025);
  GraspCheckParams gp;
  ClassParams pet;
  pet.grasp_cell = {-0.06, 0.215};
  pet.grasp_height_m = 0.033;
  pet.grasp_width_m = 0.065;
  pet.object_length_m = 0.205;
  EXPECT_NE(check_class_grasp(arm, keep, pet, -0.08, gp).find("끝"), std::string::npos);
  pet.grasp_cell = {-0.06, 0.27};
  pet.grasp_inward_m = 0.04;
  EXPECT_EQ(check_class_grasp(arm, keep, pet, -0.08, gp), "");
  const Vec2 g = grasp_point(pet, {-0.08, 0.0}, pet.grasp_cell);
  EXPECT_NEAR(std::hypot(g.x - pet.grasp_cell.x, g.y - pet.grasp_cell.y), 0.04, 1e-9);
  EXPECT_LT(g.y, pet.grasp_cell.y);
}

TEST_F(Config, BadParamsThrow)
{
  EXPECT_THROW(load_control({"-p", "max_linear_mps:=0.5"}), std::invalid_argument);
  EXPECT_THROW(load({"-p", "can.grasp_cell:=[0.1]"}), std::invalid_argument);
  EXPECT_THROW(load_control({"-p", "control_rate_hz:=100.0"}), std::invalid_argument);
  EXPECT_THROW(load_control({"-p", "mission_lease_s:=0.5"}), std::invalid_argument);
  EXPECT_THROW(load_control({"-p", "interlock_wait_s:=0.1"}), std::invalid_argument);
  EXPECT_NO_THROW(load({"-p", "can.bin_pose:=[1.0, -0.5, 0.0]"}));
}

// 다음 대상 쪽 보기: 기본 꺼짐, papimon 덧씌움에서 켜짐. joint1 한도는 URDF ±162° 안
TEST_F(Config, LookNextParams)
{
  const MissionParams p = load();
  EXPECT_FALSE(p.look_next);
  EXPECT_LE(p.look_next_max_joint1_deg, 162.0);
  const std::string yaml = MISSION_YAML;
  const std::string papimon = yaml.substr(0, yaml.rfind('/')) + "/mission_papimon.yaml";  // 12-11: papimon 완성본 하나로 통합
  const MissionParams q = load({"--params-file", papimon});
  EXPECT_TRUE(q.look_next);
  EXPECT_LE(q.look_next_max_joint1_deg, 162.0);
  EXPECT_GT(q.look_next_max_m, q.look_next_min_m);
  EXPECT_THROW(load({"-p", "look_next.max_joint1_deg:=170.0"}), std::invalid_argument);
  EXPECT_THROW(load({"-p", "look_next.min_dist_m:=3.0"}), std::invalid_argument);
}

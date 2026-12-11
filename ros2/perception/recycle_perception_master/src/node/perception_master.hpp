// perception_master: 물체 관측을 맡는 Master 노드 (팀 설계 문서 5.2절). 바퀴·팔 명령 없음 (/cmd_vel 발행자 없음, R1).
//   SearchObject  (SearchServer)       Search 관측 병합 · 대상 선택 (규칙 또는 VLM 대상 선택·보류)
//   ObserveCheck  (ObserveCheckServer) TARGET 재관측 + VLM 종류 확인 · SPOT_EMPTY 원위치 비었나 · IN_BIN 수거함 영역
// 입력: /recycle/objects · /recycle/bin_objects (하위 노드 region_item_detector·object_localizer 그대로),
//       /recycle/vlm_select · /recycle/vlm_check (vlm_verifier 그대로), TF (odom → base_footprint = 차체 위치).
// lease (R6): goal 의 lease_s 넘게 /mission/status 가 안 오면 진행 중 goal 을 abort (LEASE_EXPIRED).
// 생존 신호: /perception/status (PerceptionStatus, 4 Hz) — mission 이 회차 시작 검사·진행 중 goal 동안 신선도로 본다.
// 물체 지도 (2026-12-07): 관측 중인 프레임을 ObjectMap (object_map.frame, 보통 map) 에 넣는다. 확정 항목은
//   /perception/object_map (DetectedObjectArray, 확정만) · /perception/object_map/markers (RViz) 로 내고,
//   새로 확정되면 /recycle/buzzer 로 1×1 을 울린다.
// 한 노드의 기본 callback group (상호 배제) 안에서만 돈다 → 멀티스레드 executor 여도 콜백이 겹치지 않는다.
#pragma once

#include <memory>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include <geometry_msgs/msg/pose_array.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/u_int8.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "recycle_interfaces/msg/detected_object_array.hpp"
#include "recycle_interfaces/msg/failure_code.hpp"
#include "recycle_interfaces/msg/mission_status.hpp"
#include "recycle_interfaces/msg/object_target.hpp"
#include "recycle_interfaces/msg/perception_status.hpp"
#include "recycle_interfaces/msg/step_trace.hpp"
#include "recycle_mission_core/logic/beep_pacer.hpp"
#include "recycle_mission_core/logic/mission_logic.hpp"
#include "recycle_mission_core/logic/object_map.hpp"
#include "recycle_mission_core/params/mission_params.hpp"
#include "recycle_mission_core/select/target_select_step.hpp"

namespace recycle_mission
{

class SearchServer;
class ObserveCheckServer;

using FailureCode = recycle_interfaces::msg::FailureCode;

class PerceptionMaster : public rclcpp::Node
{
public:
  explicit PerceptionMaster(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~PerceptionMaster() override;

  // ---- 서버들이 쓰는 공용 ----
  const PerceptionParams & params() const { return p_; }
  TargetSelectStep & select_step() { return *select_step_; }
  // 차체 pose (frame 이 비면 odom, TF 최신). 못 구하면 nullopt 와 why
  std::optional<Pose2d> robot_pose(std::string & why, const std::string & frame = "") const;
  // target ← source 2D 변환 (stamp 시각, 안 되면 최신). 못 구하면 nullopt 와 why
  std::optional<Pose2d> lookup2d(const std::string & target, const std::string & source, const rclcpp::Time & stamp,
    std::string & why) const;
  // frame 의 점들을 odom 으로 (TF 최신). 못 구하면 nullopt 와 why
  std::optional<std::vector<Vec2>> to_odom(const std::string & frame, const std::vector<Vec2> & pts,
    std::string & why) const;
  // lease (R6): accepted 이후 마지막 /mission/status 가 lease_s 보다 오래됐나. 만료면 사유
  std::optional<std::string> lease_expired(const rclcpp::Time & accepted_steady, double lease_s) const;
  rclcpp::Time steady_now() const { return steady_.now(); }
  // 탐색에서 찾은 바닥 물체 (odom) 를 /perception/known_items 로 낸다 (control 이 이동 때 피함, 마지막 값 유지)
  void publish_known_items(const std::vector<Cluster> & clusters);
  // ---- 물체 지도 ----
  // 확정 항목을 odom 묶음으로 (TF 최신). 지도 꺼짐·TF 없음이면 nullopt 와 why
  std::optional<std::vector<Cluster>> object_map_clusters(std::string & why) const;
  void object_map_clear(const std::string & why);
  // 전체 스캔 물품 (frame 좌표) 으로 지도를 새로 채움 (확정으로). 실패하면 false 와 why
  bool object_map_seed(const std::vector<std::string> & classes, const std::vector<Vec2> & pts,
    const std::string & frame, std::string & why);
  // odom 위치 근처 같은 종류 항목 지우기 (집어 감 · 가까이서 안 보임)
  void object_map_remove(const std::string & cls, const Vec2 & odom_xy, const std::string & why);
  // 확인(TARGET) 이 끝난 대상 자리 (odom). 미션이 집기를 끝내고 수거함으로 떠나면 그 자리를 종류 상관없이 지운다
  void note_target(const Vec2 & odom_xy) {picked_spot_ = odom_xy;}
  // 단계 기록 하나
  recycle_interfaces::msg::StepTrace trace(const std::string & name, const rclcpp::Time & start,
    const std::string & outcome, const std::string & note) const;

private:
  void on_objects(const recycle_interfaces::msg::DetectedObjectArray & m);
  void tick();
  void publish_status();
  // target ← source 2D 변환 (stamp 시각, 안 되면 최신). 못 구하면 nullopt 와 why
  // allow_forget: 이 프레임으로 비어 있는 자리를 지워도 되나 (깊이 없는 탐지가 있으면 아니오)
  void feed_object_map(const rclcpp::Time & stamp, const std::vector<Observation> & frame_odom, bool allow_forget);
  void announce_confirmed(uint32_t id);
  void publish_object_map();
  void play_beeps();

  PerceptionParams p_;
  rclcpp::Clock steady_{RCL_STEADY_TIME};
  rclcpp::Time status_rx_{0, 0, RCL_STEADY_TIME};
  std::optional<Vec2> picked_spot_;  // note_target
  uint32_t bin_cleared_cycle_ = 0;  // 이 사이클에서 집은 자리를 이미 지움
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  std::unique_ptr<TargetSelectStep> select_step_;
  std::unique_ptr<SearchServer> search_;
  std::unique_ptr<ObserveCheckServer> check_;
  rclcpp::Subscription<recycle_interfaces::msg::DetectedObjectArray>::SharedPtr objects_sub_, bin_sub_, bins_sub_;
  std::map<std::string, std::pair<std::string, Vec2>> bins_;  // 종류 → (프레임, 수거함 가운데) /recycle/bins
  rclcpp::Subscription<recycle_interfaces::msg::MissionStatus>::SharedPtr status_sub_;
  rclcpp::TimerBase::SharedPtr timer_, status_timer_;
  rclcpp::Publisher<recycle_interfaces::msg::PerceptionStatus>::SharedPtr status_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr known_pub_;
  // 물체 지도
  ObjectMap object_map_;
  bool map_dirty_ = true;
  BeepPacer beeps_;  // (소리, 횟수) 묶음. 묶음 사이를 띄워 횟수를 셀 수 있게
  rclcpp::Publisher<recycle_interfaces::msg::DetectedObjectArray>::SharedPtr object_map_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr markers_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr buzzer_pub_;
};

// ObservationMerger 묶음 → ObjectTarget (odom, stamp = 지금)
recycle_interfaces::msg::ObjectTarget to_object_target(const Cluster & c, const std::string & frame,
  const rclcpp::Time & stamp);

}  // namespace recycle_mission

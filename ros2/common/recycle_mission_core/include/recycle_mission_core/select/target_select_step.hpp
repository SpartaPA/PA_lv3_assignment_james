// VLM 대상 선택 단계 (ROS 쪽). perception_master SearchServer 는 이 클래스에 관측 묶음을 넘기고 poll() 결과대로
// 진행(GO) · 보류(HOLD) · 끝(DONE) 만 한다. 판단 규칙은 target_select.hpp (순수 로직).
//
// 파라미터 (mission.yaml, 접두사 vlm_select.):
//   enabled, service, timeout_s, detector_guard, box_match_radius_m, no_depth_hold_frames, tf_fail_hold_frames,
//   arena.enabled, arena.polygon [x0,y0,x1,y1,...] (map, [임시값]), arena.margin_m, arena.conflict_band_m,
//   floor_check.enabled, floor_check.min_z_m, floor_check.max_z_m
// 서비스 없음 · 시간 초과 · 응답 오류 · 촬영 시각 TF 없음 · 로봇이 경기장 밖 → 모두 HOLD (이동으로 대신하지 않는다).
#pragma once

#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.hpp>

#include "recycle_interfaces/srv/select_target.hpp"
#include "recycle_mission_core/logic/mission_logic.hpp"
#include "recycle_mission_core/select/target_select.hpp"

namespace recycle_mission
{

class TargetSelectStep
{
public:
  using SelectTarget = recycle_interfaces::srv::SelectTarget;

  // 탐지 상자 하나 (odom 위치와 함께). 후보에 영상 상자를 붙이는 데 쓴다.
  struct Box
  {
    std::string cls;
    double x = 0.0, y = 0.0;
    int u_min = -1, v_min = -1, u_max = -1, v_max = -1;
  };

  struct Request
  {
    std::string run_id;
    std::string instruction;
    std::string run_kind;                // eval 이면 표시 영상 기록 실패도 보류
    std::string test_type;
    std::vector<std::string> requested;  // 비면 전부 수거
    SelectContext ctx;                   // detector_guard · filter_conflict 는 이 클래스가 채운다
    SelectParams quality;                // min_observations · min_score · max_retries (classes 는 쓰지 않음)
  };

  struct Result
  {
    SelectDecision decision;
    std::string log_json;  // {"type":"vlm_select",...} — mission 기록에 그대로
  };

  // node 에 vlm_select.* 파라미터를 선언한다. 값이 잘못되면 std::invalid_argument.
  TargetSelectStep(rclcpp::Node & node, tf2_ros::Buffer & tf, std::string odom_frame, std::string map_frame,
    std::string base_frame);

  bool enabled_param() const { return enabled_; }
  bool arena_enabled() const { return arena_.enabled; }
  bool detector_guard() const { return detector_guard_; }
  const std::string & polygon_sha256() const { return polygon_sha256_; }
  const std::vector<Vec2> & arena_polygon() const { return arena_.polygon; }  // 경기장 경계 (map)
  bool busy() const { return pending_.has_value() || ready_.has_value(); }

  // 선택 시작. clusters 는 odom 좌표 (ObservationMerger). 응답을 기다리는 동안 clusters 를 바꾸지 말 것
  // (mission 은 관측을 멈춘 뒤 부른다). 곧바로 판단이 나면 (서비스 없음·TF 없음) 다음 poll() 이 돌려준다.
  // 기다리던 앞 요청이 있으면 버린다 (늦게 온 앞 응답은 쓰지 않는다).
  void start(const std::vector<Cluster> & clusters, const RetryBook & retries, const Request & req);
  // 결과가 나왔으면 돌려주고 비운다. 기다리는 중이면 nullopt. 시간 초과면 HOLD(vlm_error).
  std::optional<Result> poll();
  // 기다리는 요청과 이번 관측 기록을 버린다 (정지·상태 변경)
  void cancel();

  // 관측 한 프레임 (Search 관측 중에만 부른다). boxes 가 비면 앞 프레임 상자를 그대로 둔다.
  // no_depth_classes = 이 프레임에서 3D 위치가 없던 탐지의 종류 (중복 가능)
  void note_frame(const rclcpp::Time & stamp, std::vector<Box> boxes, const std::vector<std::string> & no_depth_classes);
  // 촬영 시각 TF 를 못 구해 버린 프레임
  void note_tf_fail() { ++tf_fail_; }

private:
  void hold_now(const std::string & reason, const std::string & detail);
  Result make_result(const SelectTarget::Response * res, SelectDecision d) const;
  void reset_observation();

  rclcpp::Node & node_;
  tf2_ros::Buffer & tf_;
  std::string odom_frame_, map_frame_, base_frame_;
  bool enabled_ = false;
  std::string service_;
  double timeout_s_ = 60.0;
  bool detector_guard_ = true;
  double box_radius_ = 0.10;
  int no_depth_hold_frames_ = 3;
  int tf_fail_hold_frames_ = 1;
  ArenaFilterParams arena_;
  std::string polygon_sha256_;
  rclcpp::Client<SelectTarget>::SharedPtr client_;

  std::optional<rclcpp::Client<SelectTarget>::SharedFuture> pending_;
  int64_t request_id_ = 0;
  rclcpp::Clock steady_{RCL_STEADY_TIME};
  rclcpp::Time since_{0, 0, RCL_STEADY_TIME};
  std::optional<Result> ready_;

  // 관측 기록 (cancel·start 가 비운다)
  std::vector<Box> boxes_;
  rclcpp::Time boxes_stamp_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_stamp_{0, 0, RCL_ROS_TIME};
  std::map<std::string, unsigned> no_depth_frames_;
  unsigned tf_fail_ = 0;

  // 지금 요청의 입력 (응답 판단·기록용)
  Request req_;
  std::string frame_;
  rclcpp::Time capture_{0, 0, RCL_ROS_TIME};
  FilterResult filtered_;
  std::map<std::string, unsigned> no_depth_req_;
  bool robot_in_arena_ = true;
  double robot_x_ = kNoEdge, robot_y_ = kNoEdge;
  double robot_edge_ = kNoEdge;
};

}  // namespace recycle_mission

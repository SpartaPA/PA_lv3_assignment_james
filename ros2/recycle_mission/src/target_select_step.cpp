#include "recycle_mission/target_select_step.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <sstream>
#include <stdexcept>
#include <utility>

#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include "recycle_mission/run_record.hpp"  // sha256_hex

namespace recycle_mission
{

TargetSelectStep::TargetSelectStep(rclcpp::Node & node, tf2_ros::Buffer & tf, std::string odom_frame,
  std::string map_frame, std::string base_frame)
: node_(node), tf_(tf), odom_frame_(std::move(odom_frame)), map_frame_(std::move(map_frame)),
  base_frame_(std::move(base_frame))
{
  auto d = [&](const std::string & name, auto def) {
      return node_.declare_parameter("vlm_select." + name, def);
    };
  enabled_ = d("enabled", false);
  service_ = d("service", std::string("/recycle/vlm_select"));
  timeout_s_ = d("timeout_s", 60.0);
  detector_guard_ = d("detector_guard", true);
  box_radius_ = d("box_match_radius_m", 0.10);
  no_depth_hold_frames_ = static_cast<int>(d("no_depth_hold_frames", 3));
  tf_fail_hold_frames_ = static_cast<int>(d("tf_fail_hold_frames", 1));
  // 코드 기본은 끔 (다각형이 없으므로). config/mission.yaml 이 [임시값] 다각형과 함께 켠다.
  arena_.enabled = d("arena.enabled", false);
  const auto flat = d("arena.polygon", std::vector<double>{});
  arena_.margin_m = d("arena.margin_m", 0.05);
  arena_.conflict_band_m = d("arena.conflict_band_m", 0.15);
  arena_.floor_check = d("floor_check.enabled", false);
  arena_.min_z_m = d("floor_check.min_z_m", -0.05);
  arena_.max_z_m = d("floor_check.max_z_m", 0.20);
  if (!(timeout_s_ > 0.0)) {
    throw std::invalid_argument("vlm_select.timeout_s 는 0 보다 커야 함");
  }
  if (!(box_radius_ > 0.0)) {
    throw std::invalid_argument("vlm_select.box_match_radius_m 는 0 보다 커야 함");
  }
  if (no_depth_hold_frames_ < 1 || tf_fail_hold_frames_ < 1) {
    throw std::invalid_argument("vlm_select.no_depth_hold_frames · tf_fail_hold_frames 는 1 이상");
  }
  if (!(arena_.margin_m >= 0.0) || !(arena_.conflict_band_m >= arena_.margin_m)) {
    throw std::invalid_argument("vlm_select.arena: 0 ≤ margin_m ≤ conflict_band_m 이어야 함");
  }
  if (arena_.floor_check && !(arena_.min_z_m < arena_.max_z_m)) {
    throw std::invalid_argument("vlm_select.floor_check.min_z_m < max_z_m 이어야 함");
  }
  std::ostringstream poly;
  poly.precision(17);
  for (const double v : flat) {
    poly << v << ",";
  }
  polygon_sha256_ = sha256_hex(poly.str());  // run_start 설정 지문·vlm_select 기록에 남긴다
  if (arena_.enabled) {
    std::string why;
    arena_.polygon = polygon_from_flat(flat, &why);
    if (arena_.polygon.empty()) {
      throw std::invalid_argument("vlm_select.arena.polygon: " + why +
              " (반사 필터를 끄려면 vlm_select.arena.enabled: false)");
    }
  } else {
    RCLCPP_WARN(node_.get_logger(), "vlm_select.arena.enabled=false: 아크릴 벽 반사 필터 없이 VLM 에 후보를 보낸다 "
      "(평가 회차는 시작 거부)");
  }
  client_ = node_.create_client<SelectTarget>(service_);
}

void TargetSelectStep::reset_observation()
{
  boxes_.clear();
  boxes_stamp_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
  last_stamp_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
  no_depth_frames_.clear();
  tf_fail_ = 0;
}

void TargetSelectStep::cancel()
{
  if (pending_) {
    client_->remove_pending_request(request_id_);  // 늦게 오는 응답은 버려진다
  }
  pending_.reset();
  ready_.reset();
  reset_observation();
}

void TargetSelectStep::note_frame(const rclcpp::Time & stamp, std::vector<Box> boxes,
  const std::vector<std::string> & no_depth_classes)
{
  last_stamp_ = stamp;
  if (!boxes.empty()) {  // 상자 없는 프레임이면 앞 상자·시각을 그대로 (같은 촬영의 상자와 영상을 쓰게)
    boxes_ = std::move(boxes);
    boxes_stamp_ = stamp;
  }
  std::vector<std::string> seen = no_depth_classes;
  std::sort(seen.begin(), seen.end());
  seen.erase(std::unique(seen.begin(), seen.end()), seen.end());
  for (const auto & c : seen) {
    ++no_depth_frames_[c];
  }
}

void TargetSelectStep::hold_now(const std::string & reason, const std::string & detail)
{
  SelectDecision d;
  d.action = SelectAction::HOLD;
  d.hold_reason = reason;
  d.detail = detail;
  ready_ = make_result(nullptr, d);
}

void TargetSelectStep::start(const std::vector<Cluster> & clusters, const RetryBook & retries, const Request & req)
{
  if (pending_) {
    client_->remove_pending_request(request_id_);
  }
  pending_.reset();
  ready_.reset();
  req_ = req;
  req_.ctx.detector_guard = detector_guard_;
  req_.ctx.filter_conflict.clear();
  filtered_ = FilterResult{};
  no_depth_req_ = no_depth_frames_;
  robot_in_arena_ = true;
  robot_edge_ = kNoEdge;
  frame_ = odom_frame_;
  // 촬영 시각: 상자를 쓴 프레임, 상자가 한 번도 없었으면 마지막 프레임
  capture_ = boxes_.empty() ? last_stamp_ : boxes_stamp_;
  const unsigned tf_fail = tf_fail_;
  const auto boxes = boxes_;
  reset_observation();  // 다음 관측은 처음부터 (stations 는 받침대마다)

  if (capture_.nanoseconds() == 0) {
    hold_now("vlm_error", "관측 프레임 없음 (/recycle/objects 를 받지 못함) — 촬영 시각을 모름");
    return;
  }
  if (tf_fail >= static_cast<unsigned>(tf_fail_hold_frames_)) {
    hold_now("vlm_error", "촬영 시각 TF 를 못 구해 버린 프레임 " + std::to_string(tf_fail) + " 개 (관측 신뢰 불가)");
    return;
  }

  // 반사 필터는 map 기준 경기장 → 촬영 시각의 odom → map 변환 (끄면 odom 그대로)
  std::optional<geometry_msgs::msg::TransformStamped> to_map;
  if (arena_.enabled) {
    try {
      to_map = tf_.lookupTransform(map_frame_, odom_frame_, capture_);
      const auto robot = tf_.lookupTransform(map_frame_, base_frame_, capture_);
      robot_edge_ = signed_edge_distance(arena_.polygon,
          {robot.transform.translation.x, robot.transform.translation.y});
      robot_in_arena_ = robot_edge_ >= 0.0;
      frame_ = map_frame_;
    } catch (const tf2::TransformException & e) {
      hold_now("vlm_error", std::string("반사 필터용 촬영 시각 TF 없음 (") + map_frame_ + "): " + e.what());
      return;
    }
    if (!robot_in_arena_) {
      char buf[200];
      std::snprintf(buf, sizeof(buf), "로봇 %s 위치가 경기장 다각형 밖 (경계 밖 %.3f m) — vlm_select.arena.polygon 좌표계가 "
        "SLAM 지도 원점과 맞지 않을 수 있음", base_frame_.c_str(), -robot_edge_);
      RCLCPP_ERROR(node_.get_logger(), "반사 필터: %s", buf);
      hold_now("arena_map_mismatch", buf);
      return;
    }
  }

  std::vector<SelectCandidate> cands;
  unsigned low_quality = 0;
  for (std::size_t i = 0; i < clusters.size(); ++i) {
    const Cluster & c = clusters[i];
    if (c.n < req.quality.min_observations || c.mean_score() < req.quality.min_score) {
      ++low_quality;  // 잡음 묶음 (select_target 과 같은 기준) — 후보로 그리지 않는다
      continue;
    }
    if (retries.failures(c.cls, c.mean()) > req.quality.max_retries) {
      continue;  // 이번 회차에서 이미 제외 (재시도 초과·VLM 확인 거부)
    }
    SelectCandidate s;
    s.id = static_cast<uint32_t>(cands.size() + 1);
    s.cls = c.cls;
    s.score = c.mean_score();
    s.observations = c.n;
    s.cluster = i;
    geometry_msgs::msg::Point p;
    p.x = c.mean().x;
    p.y = c.mean().y;
    p.z = c.mean_z();
    // 촬영 프레임에서 같은 종류·가까운 탐지의 영상 상자
    double best = box_radius_;
    for (const auto & b : boxes) {
      const double dd = std::hypot(b.x - p.x, b.y - p.y);
      if (b.cls == c.cls && dd <= best) {
        best = dd;
        s.u_min = b.u_min;
        s.v_min = b.v_min;
        s.u_max = b.u_max;
        s.v_max = b.v_max;
      }
    }
    if (to_map) {
      geometry_msgs::msg::Point out;
      tf2::doTransform(p, out, *to_map);
      p = out;
    }
    s.x = p.x;
    s.y = p.y;
    s.z = p.z;
    cands.push_back(s);
  }
  filtered_ = filter_candidates(cands, arena_);
  for (const auto & [c, why] : filtered_.dropped) {
    RCLCPP_WARN(node_.get_logger(), "반사 필터: 후보 %u %s (%.3f, %.3f, %.3f) %s 제외 — %s (경계 %.3f m)", c.id,
      c.cls.c_str(), c.x, c.y, c.z, frame_.c_str(), to_string(why), c.edge_dist_m);
  }
  // 보류 쪽 검사: 요청 종류가 벽 띠에서 빠졌거나, 깊이 없는 요청 종류 탐지가 여러 프레임 (투명 페트 등)
  std::string conflict = filter_conflict(filtered_, req_.requested, arena_);
  for (const auto & [cls, frames] : no_depth_req_) {
    RCLCPP_WARN(node_.get_logger(), "반사 필터: %s 3D 위치 없는 탐지 %u 프레임 — no_depth", cls.c_str(), frames);
    const bool requested = req_.requested.empty() ||
      std::find(req_.requested.begin(), req_.requested.end(), cls) != req_.requested.end();
    if (conflict.empty() && requested && frames >= static_cast<unsigned>(no_depth_hold_frames_)) {
      conflict = "요청 종류 " + cls + " 가 3D 위치 없이 " + std::to_string(frames) + " 프레임 탐지됨 (no_depth ≥ " +
        std::to_string(no_depth_hold_frames_) + ")";
    }
  }
  req_.ctx.filter_conflict = conflict;
  if (!conflict.empty()) {
    RCLCPP_WARN(node_.get_logger(), "반사 필터 충돌 → VLM 답과 관계없이 보류: %s", conflict.c_str());
  }
  RCLCPP_INFO(node_.get_logger(), "VLM 대상 선택: 후보 %zu (필터 제외 %zu, 잡음 %u), 탐지기 기준 %s", filtered_.kept.size(),
    filtered_.dropped.size(), low_quality, to_string(count_verdict(filtered_.kept, req_.requested)));

  if (!client_->service_is_ready()) {
    hold_now("vlm_error", "VLM 선택 서비스 없음 (" + service_ + ")");
    return;
  }
  auto q = std::make_shared<SelectTarget::Request>();
  q->run_id = req_.run_id;
  q->instruction = req_.instruction;
  q->requested_classes = req_.requested;
  q->frame_id = frame_;
  q->capture_stamp = capture_;
  q->require_image_record = req_.run_kind == "eval";
  q->candidates_in = static_cast<uint32_t>(filtered_.kept.size() + filtered_.dropped.size());
  for (const auto & [c, why] : filtered_.dropped) {
    q->dropped_ids.push_back(c.id);
    q->dropped_reasons.push_back(to_string(why));
  }
  for (const auto & c : filtered_.kept) {
    recycle_interfaces::msg::TargetCandidate m;
    m.id = c.id;
    m.class_name = c.cls;
    m.score = static_cast<float>(c.score);
    m.observations = static_cast<uint32_t>(c.observations);
    m.position.x = c.x;
    m.position.y = c.y;
    m.position.z = c.z;
    m.u_min = c.u_min;
    m.v_min = c.v_min;
    m.u_max = c.u_max;
    m.v_max = c.v_max;
    q->candidates.push_back(m);
  }
  auto sent = client_->async_send_request(q);
  request_id_ = sent.request_id;
  pending_ = sent.future.share();
  since_ = steady_.now();
}

std::optional<TargetSelectStep::Result> TargetSelectStep::poll()
{
  if (ready_) {
    auto r = std::move(ready_);
    ready_.reset();
    return r;
  }
  if (!pending_) {
    return std::nullopt;
  }
  if (pending_->wait_for(std::chrono::seconds(0)) != std::future_status::ready) {
    if ((steady_.now() - since_).seconds() > timeout_s_) {
      client_->remove_pending_request(request_id_);
      pending_.reset();
      SelectDecision d;
      d.hold_reason = "vlm_error";
      d.detail = "VLM 선택 응답 시간 초과 (" + std::to_string(timeout_s_) + " s)";
      return make_result(nullptr, d);
    }
    return std::nullopt;
  }
  const auto res = pending_->get();
  pending_.reset();
  SelectDecision d = decide_select(res->verdict, res->selected_id, filtered_.kept, req_.requested, req_.ctx);
  if (d.action == SelectAction::GO &&
    std::find(res->marked_ids.begin(), res->marked_ids.end(), static_cast<uint32_t>(d.id)) == res->marked_ids.end())
  {
    // 영상에 그리지 못한 번호를 골랐다 = 모델이 본 적 없는 후보 → 보류
    d = SelectDecision{};
    d.hold_reason = "invalid_id";
    d.detail = "VLM 이 고른 " + std::to_string(res->selected_id) + "번은 영상에 그리지 않은 후보";
  }
  if (res->verdict == "error" && !res->reason.empty()) {
    d.detail += ": " + res->reason;
  }
  return make_result(res.get(), d);
}

TargetSelectStep::Result TargetSelectStep::make_result(const SelectTarget::Response * res, SelectDecision d) const
{
  SelectRecord r;
  r.run_id = req_.run_id;
  r.test_type = req_.test_type;
  r.t = node_.now().seconds();
  r.capture_stamp = capture_.seconds();
  r.frame = frame_;
  r.requested = req_.requested;
  r.instruction = req_.instruction;
  r.kept = filtered_.kept;
  r.dropped = filtered_.dropped;
  r.no_depth_frames.assign(no_depth_req_.begin(), no_depth_req_.end());
  r.count = count_verdict(filtered_.kept, req_.requested);
  r.margin_m = arena_.margin_m;
  r.conflict_band_m = arena_.conflict_band_m;
  r.polygon_sha256 = arena_.enabled ? polygon_sha256_ : "";
  r.robot_in_arena = robot_in_arena_;
  r.robot_edge_dist_m = robot_edge_;
  r.ctx = req_.ctx;
  if (res != nullptr) {
    r.vlm_verdict = res->verdict;
    r.vlm_id = res->selected_id;
    r.vlm_reason = res->reason;
    r.raw_output = res->raw_output;
    r.model = res->model;
    r.model_digest = res->model_digest;
    r.prompt_sha256 = res->prompt_sha256;
    r.image_sha256 = res->image_sha256;
    r.request_options = res->request_options;
    r.latency_s = res->latency_s;
    r.marked_ids = res->marked_ids;
    r.not_in_view_ids = res->not_in_view_ids;
    r.image_path = res->image_path;
  } else {
    r.vlm_verdict = "none";  // VLM 에 묻지 못함 (서비스 없음·시간 초과·TF) — VLM 정확도에서는 오답
    r.vlm_reason = d.detail;
  }
  r.decision = d;
  return Result{d, to_json(r)};
}

}  // namespace recycle_mission

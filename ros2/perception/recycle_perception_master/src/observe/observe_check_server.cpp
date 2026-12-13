#include "observe/observe_check_server.hpp"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <utility>

#include "node/perception_master.hpp"

namespace recycle_mission
{

ObserveCheckServer::ObserveCheckServer(PerceptionMaster & m, const std::string & action_name)
: m_(m)
{
  vlm_client_ = m_.create_client<CheckObject>(m_.params().vlm_service);
  server_ = rclcpp_action::create_server<Action>(&m_, action_name,
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const Action::Goal> g) {return on_goal(*g);},
      [](const std::shared_ptr<GoalHandle>) {return rclcpp_action::CancelResponse::ACCEPT;},  // tick 에서 끝냄
      [this](const std::shared_ptr<GoalHandle> gh) {on_accepted(gh);});
}

rclcpp_action::GoalResponse ObserveCheckServer::on_goal(const Action::Goal & g)
{
  const bool mode_ok = g.mode == Action::Goal::TARGET || g.mode == Action::Goal::SPOT_EMPTY ||
    g.mode == Action::Goal::IN_BIN;
  const bool target_ok = g.mode == Action::Goal::IN_BIN || !g.target.class_name.empty();
  const bool bin_ok = g.mode != Action::Goal::IN_BIN || !g.bin_region.empty();
  if (!mode_ok || !target_ok || !bin_ok || !(g.lease_s > 0.0)) {
    RCLCPP_WARN(m_.get_logger(), "ObserveCheck goal 거부 (INVALID_GOAL): mode %u, 종류 '%s', bin_region '%s', lease_s %.2f",
      g.mode, g.target.class_name.c_str(), g.bin_region.c_str(), g.lease_s);
    return rclcpp_action::GoalResponse::REJECT;
  }
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

void ObserveCheckServer::on_accepted(const std::shared_ptr<GoalHandle> & gh)
{
  if (active_) {
    finish(false, FailureCode::CANCELED, "새 ObserveCheck goal 로 대체");
  }
  active_ = gh;
  goal_ = gh->get_goal();
  result_ = std::make_shared<Action::Result>();
  accepted_steady_ = m_.steady_now();
  since_ = m_.now();
  frames_ = hits_ = 0;
  reobs_.clear();
  position_note_.clear();
  if (vlm_pending_) {
    vlm_client_->remove_pending_request(vlm_request_id_);
    vlm_pending_.reset();
  }
  target_p_ = {goal_->target.pose.pose.position.x, goal_->target.pose.pose.position.y};
  switch (goal_->mode) {
    case Action::Goal::TARGET: feedback("REOBSERVE", "재관측 중"); break;
    default: feedback("OBSERVE", "확인 관측 중"); break;
  }
}

void ObserveCheckServer::feedback(const std::string & step, const std::string & detail)
{
  step_ = step;
  auto fb = std::make_shared<Action::Feedback>();
  fb->step = step;
  fb->detail = detail;
  active_->publish_feedback(fb);
}

bool ObserveCheckServer::settled() const
{
  return (m_.now() - since_).seconds() >= m_.params().observe_settle_s;
}

void ObserveCheckServer::on_frame(const std::vector<Observation> & frame)
{
  if (!active_ || step_ == "VLM_CHECK" || goal_->mode == Action::Goal::IN_BIN || !settled()) {
    return;
  }
  const auto & p = m_.params();
  const auto & cls = goal_->target.class_name;
  ++frames_;
  if (goal_->mode == Action::Goal::TARGET) {
    if (auto hit = nearest_match(frame, cls, target_p_, p.reobserve_match_radius_m)) {
      reobs_.push_back(*hit);
    }
  } else if (nearest_match(frame, cls, target_p_, p.verify_radius_m)) {  // SPOT_EMPTY
    ++hits_;
  }
}

// IN_BIN: 관측 중 수거함 영역 이름 (goal bin_region = 탐지 source_label) 이 나온 프레임 수
void ObserveCheckServer::on_bin_frame(const recycle_interfaces::msg::DetectedObjectArray & m)
{
  if (!active_ || goal_->mode != Action::Goal::IN_BIN || !settled()) {
    return;
  }
  ++frames_;
  for (const auto & o : m.objects) {
    if (o.source_label == goal_->bin_region) {
      ++hits_;
      break;
    }
  }
}

void ObserveCheckServer::tick()
{
  if (!active_) {
    return;
  }
  if (active_->is_canceling()) {
    finish(false, FailureCode::CANCELED, "취소");
    return;
  }
  if (const auto why = m_.lease_expired(accepted_steady_, goal_->lease_s)) {
    RCLCPP_WARN(m_.get_logger(), "ObserveCheck abort: %s", why->c_str());
    finish(false, FailureCode::LEASE_EXPIRED, *why);
    return;
  }
  switch (goal_->mode) {
    case Action::Goal::TARGET: step_ == "VLM_CHECK" ? tick_vlm() : tick_target(); break;
    case Action::Goal::SPOT_EMPTY: tick_spot_empty(); break;
    case Action::Goal::IN_BIN: tick_in_bin(); break;
    default: break;
  }
}

// ---------------- TARGET (재관측 + VLM) ----------------
void ObserveCheckServer::tick_target()
{
  const auto & p = m_.params();
  if (static_cast<int>(reobs_.size()) >= p.reobserve_frames) {
    const auto ms = mean_std(reobs_);
    char buf[160];
    std::snprintf(buf, sizeof(buf), "평균 (%.3f, %.3f) std %.3f m (%d/%d 프레임)", ms->mean.x, ms->mean.y, ms->std,
      static_cast<int>(reobs_.size()), frames_);
    result_->frames = static_cast<uint32_t>(frames_);
    result_->hits = static_cast<uint32_t>(reobs_.size());
    if (ms->std > p.max_position_std_m) {
      finish(false, FailureCode::TARGET_MOVED, std::string("위치 흔들림 큼: ") + buf);
      return;
    }
    auto & r = result_->refined;
    r = goal_->target;
    r.pose.header.stamp = m_.now();
    r.pose.pose.position.x = ms->mean.x;
    r.pose.pose.position.y = ms->mean.y;
    r.pose.pose.position.z = ms->z;
    r.observations = static_cast<uint32_t>(reobs_.size());
    r.position_std_m = ms->std;
    if (r.axis_length_m <= 0.0) {
      const auto axis = std::find_if(reobs_.begin(), reobs_.end(), [](const Observation & o) {return o.length > 0.0;});
      if (axis != reobs_.end()) {
        r.axis_yaw_rad = axis->axis_yaw;
        r.axis_length_m = axis->length;
      }
    }
    result_->refined_valid = true;
    target_p_ = ms->mean;
    if (!p.use_vlm) {
      finish(true, FailureCode::NONE, buf);
      return;
    }
    position_note_ = buf;
    feedback("VLM_CHECK", "VLM 판단 중");
    tick_vlm();
    return;
  }
  if ((m_.now() - since_).seconds() > p.reobserve_timeout_s) {
    result_->frames = static_cast<uint32_t>(frames_);
    result_->hits = static_cast<uint32_t>(reobs_.size());
    finish(false, FailureCode::UNOBSERVED, "재관측 프레임 부족 " + std::to_string(reobs_.size()) + "/" +
      std::to_string(p.reobserve_frames) + " (받은 메시지 " + std::to_string(frames_) + ")");
  }
}

// VLM 작업 대상 판단: 재관측으로 위치가 확정된 뒤 1회. 거부(VLM_REJECTED) 면 mission 이 이번 회차에서 제외한다
void ObserveCheckServer::tick_vlm()
{
  const auto & p = m_.params();
  const auto & cls = goal_->target.class_name;
  if (!vlm_pending_) {
    if (!vlm_client_->service_is_ready()) {
      finish(false, FailureCode::VLM_ERROR, "VLM 서비스 없음 (" + p.vlm_service + ")");
      return;
    }
    auto req = std::make_shared<CheckObject::Request>();
    req->class_name = cls;
    req->position.header.frame_id = p.odom_frame;
    req->position.point.x = target_p_.x;
    req->position.point.y = target_p_.y;
    req->position.point.z = result_->refined.pose.pose.position.z;
    auto sent = vlm_client_->async_send_request(req);
    vlm_request_id_ = sent.request_id;
    vlm_pending_ = sent.future.share();
    vlm_since_ = m_.steady_now();
    return;
  }
  if (vlm_pending_->wait_for(std::chrono::seconds(0)) != std::future_status::ready) {
    if ((m_.steady_now() - vlm_since_).seconds() > p.vlm_timeout_s) {
      vlm_client_->remove_pending_request(vlm_request_id_);
      vlm_pending_.reset();
      finish(false, FailureCode::VLM_ERROR, "VLM 응답 시간 초과");
    }
    return;
  }
  const auto res = vlm_pending_->get();
  vlm_pending_.reset();
  result_->vlm_answer = res->answer;
  result_->vlm_latency_s = res->latency_s;
  char note[160];
  std::snprintf(note, sizeof(note), " / VLM: %s (%.1f s)", res->answer.c_str(), res->latency_s);
  // 대상 지정 수거에서는 VLM 답이 요청 종류와 같아야 집는다 (vlm_verifier enforce 설정과 무관)
  const bool allowed = vlm_allows(res->accepted, res->answer, cls, goal_->requested);
  RCLCPP_INFO(m_.get_logger(), "VLM 확인 %s: 요청 %s, 답 %s, 원출력 %s", allowed ? "통과" : "거부", cls.c_str(),
    res->answer.c_str(), res->raw_output.c_str());
  if (allowed) {
    finish(true, FailureCode::NONE, position_note_ + note);
  } else if (res->answer == "error") {  // 판단을 못 함 (영상·TF·Ollama 문제) → 일반 실패, 재시도 가능
    finish(false, FailureCode::VLM_ERROR, "VLM 판단 불가: " + res->message);
  } else {
    finish(false, FailureCode::VLM_REJECTED, "VLM 판단 거부 (" + res->message + ")" + note);
  }
}

// ---------------- SPOT_EMPTY · IN_BIN ----------------
void ObserveCheckServer::tick_spot_empty()
{
  const auto & p = m_.params();
  result_->frames = static_cast<uint32_t>(frames_);
  result_->hits = static_cast<uint32_t>(hits_);
  if (frames_ >= p.verify_frames) {
    const std::string r = std::to_string(hits_) + "/" + std::to_string(frames_) + " 프레임에서 원위치에 보임";
    if (hits_ >= p.verify_min_hits) {
      finish(false, FailureCode::NOT_IN_BIN, "물체가 아직 원위치에 있음 (" + r + ")");
    } else {
      finish(true, FailureCode::NONE, r);
    }
    return;
  }
  if ((m_.now() - since_).seconds() > p.verify_timeout_s) {
    finish(false, FailureCode::UNOBSERVED, "확인 프레임 부족 " + std::to_string(frames_) + "/" +
      std::to_string(p.verify_frames));
  }
}

void ObserveCheckServer::tick_in_bin()
{
  const auto & p = m_.params();
  result_->frames = static_cast<uint32_t>(frames_);
  result_->hits = static_cast<uint32_t>(hits_);
  if (frames_ >= p.verify_frames) {
    const std::string r = std::to_string(hits_) + "/" + std::to_string(frames_) + " 프레임에서 수거함 안에 보임";
    // 잡음으로 통과하지 않게 과반 프레임에서 보여야 성공
    if (hits_ >= p.verify_min_hits && 2 * hits_ > frames_) {
      finish(true, FailureCode::NONE, r);
    } else {
      finish(false, FailureCode::NOT_IN_BIN, "수거함 안에 물체가 안 보임 (" + r + ")");
    }
  } else if ((m_.now() - since_).seconds() > p.verify_timeout_s) {
    finish(false, FailureCode::UNOBSERVED, "수거함 확인 프레임 부족 " + std::to_string(frames_) + "/" +
      std::to_string(p.verify_frames));
  }
}

bool ObserveCheckServer::observing_target() const
{
  return active_ && step_ != "VLM_CHECK" && goal_->mode == Action::Goal::TARGET && settled();
}

void ObserveCheckServer::finish(bool ok, uint16_t code, const std::string & reason)
{
  if (!active_) {
    return;
  }
  // 물체 지도: 집어 간 자리 · 가까이서 프레임은 충분히 왔는데 한 번도 안 보인 물체를 지운다
  const auto & cls = goal_->target.class_name;
  if (goal_->mode == Action::Goal::TARGET && ok) {
    m_.note_target(target_p_);
  }
  if (goal_->mode == Action::Goal::SPOT_EMPTY && ok) {
    m_.object_map_remove("", target_p_, "집어 감 (원위치 비었음, 모든 종류)");
  } else if (goal_->mode == Action::Goal::TARGET && code == FailureCode::UNOBSERVED && reobs_.empty() &&
    frames_ >= m_.params().reobserve_frames)
  {
    m_.object_map_remove(cls, target_p_, "가까이서 " + std::to_string(frames_) + " 프레임 동안 안 보임");
  }
  if (vlm_pending_) {
    vlm_client_->remove_pending_request(vlm_request_id_);
    vlm_pending_.reset();
  }
  auto r = std::move(result_);
  r->success = ok;
  r->code = code;
  r->reason = reason;
  r->failed_step = ok ? "" : step_;
  const char * outcome = ok ? "ok" : code == FailureCode::CANCELED ? "cancel" : "fail";
  r->steps.push_back(m_.trace(step_, since_, outcome, reason));
  auto gh = std::move(active_);
  active_.reset();
  step_.clear();
  if (code == FailureCode::CANCELED && gh->is_canceling()) {
    gh->canceled(r);
  } else if (ok) {
    gh->succeed(r);
  } else {
    gh->abort(r);
  }
}

}  // namespace recycle_mission

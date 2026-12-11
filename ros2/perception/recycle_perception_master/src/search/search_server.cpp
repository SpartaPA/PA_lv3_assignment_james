#include "search/search_server.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <optional>
#include <utility>

#include "node/perception_master.hpp"

namespace recycle_mission
{

SearchServer::SearchServer(PerceptionMaster & m, const std::string & action_name)
: m_(m), merger_(m.params().merge_radius_m), local_merger_(m.params().merge_radius_m)
{
  const auto frames = m_.declare_parameter("scan.completed_frames", 0);
  completed_frames_ = frames > 0 ? static_cast<unsigned>(frames) : 0U;
  server_ = rclcpp_action::create_server<Action>(&m_, action_name,
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const Action::Goal> g) {return on_goal(*g);},
      [](const std::shared_ptr<GoalHandle>) {return rclcpp_action::CancelResponse::ACCEPT;},  // tick 에서 끝냄
      [this](const std::shared_ptr<GoalHandle> gh) {on_accepted(gh);});
}

rclcpp_action::GoalResponse SearchServer::on_goal(const Action::Goal & g)
{
  const bool arrays_ok = g.retry_classes.size() == g.retry_positions.size() &&
    g.retry_classes.size() == g.retry_excluded.size();
  const bool local_ok = !(g.mode == Action::Goal::SELECT && g.local) || g.near_radius_m > 0.0;
  if (g.mode > Action::Goal::VIEWPOINT || g.seed_classes.size() != g.seed_points.size() || !(g.lease_s > 0.0) || !arrays_ok || !local_ok ||
    (g.mode == Action::Goal::OBSERVE && !(g.observe_s >= 0.0)))
  {
    RCLCPP_WARN(m_.get_logger(), "SearchObject goal 거부 (INVALID_GOAL): mode %u, lease_s %.2f, retry 배열 %s", g.mode,
      g.lease_s, arrays_ok ? "ok" : "길이 다름");
    return rclcpp_action::GoalResponse::REJECT;
  }
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

// 새 goal 은 앞 goal 을 대체한다 (관측만 하므로 안전). 앞 goal 은 CANCELED 로 끝낸다
void SearchServer::on_accepted(const std::shared_ptr<GoalHandle> & gh)
{
  if (active_) {
    if (selecting_) {
      m_.select_step().cancel();
    }
    finish(std::make_shared<Action::Result>(), false, FailureCode::CANCELED, "새 SearchObject goal 로 대체");
  }
  active_ = gh;
  goal_ = gh->get_goal();
  accepted_steady_ = m_.steady_now();
  since_ = m_.now();
  selecting_ = false;
  auto fb = std::make_shared<Action::Feedback>();
  if (goal_->mode == Action::Goal::OBSERVE) {
    observe_frames_ = 0;
    seen_noted_ = false;
    if (goal_->reset && goal_->local) {  // 근처 다시 보기 첫 방향: 근처 묶음만 비운다
      local_merger_.clear();
    } else if (goal_->reset) {  // 전체 스캔 첫 방향: 앞 관측 묶음·VLM 선택 관측 기록을 비운다
      merger_.clear();
      m_.select_step().cancel();
      if (m_.params().object_map_clear_on_scan) {
        m_.object_map_clear("전체 스캔 시작 (object_map.clear_on_scan)");
      }
    }
    fb->step = "OBSERVE";
    fb->detail = "관측 중 (" + std::to_string(merger().clusters().size()) + " 묶음" + (goal_->local ? ", 근처" : "") +
      ")";
    gh->publish_feedback(fb);
    return;
  }
  if (goal_->mode == Action::Goal::PLAN) {
    plan_scan();
    return;
  }
  if (goal_->mode == Action::Goal::VIEWPOINT) {
    plan_view();
    return;
  }
  if (goal_->mode == Action::Goal::SEED) {
    seed_memory();
    return;
  }
  if (goal_->local) {
    start_local_select();
    return;
  }
  fb->step = "SELECT";
  fb->detail = goal_->use_vlm_select ? "VLM 대상 선택 중" : "대상 선택";
  gh->publish_feedback(fb);
  start_select();
}

bool SearchServer::observing() const
{
  return active_ && goal_->mode == Action::Goal::OBSERVE &&
         (m_.now() - since_).seconds() >= m_.params().observe_settle_s;
}

void SearchServer::on_frame(const rclcpp::Time & stamp, const std::vector<Observation> & frame,
  std::vector<TargetSelectStep::Box> boxes, const std::vector<std::string> & no_depth)
{
  if (!observing()) {
    return;
  }
  ++observe_frames_;
  note_seen(stamp);
  if (!goal_->local) {
    m_.select_step().note_frame(stamp, std::move(boxes), no_depth);  // VLM 대상 선택용 관측 프레임
  }
  for (const auto & o : frame) {
    merger().add(o);
  }
}

void SearchServer::on_tf_fail()
{
  if (observing() && !goal_->local) {
    m_.select_step().note_tf_fail();  // VLM 선택은 이 관측을 믿지 않는다 (보류)
  }
}

// 대상 선택. 재시도 기록은 mission 이 goal 로 준다 (RetryBook 순서 그대로, 제외 항목은 kExcluded 회)
void SearchServer::start_select()
{
  const auto & g = *goal_;
  RetryBook retries(g.retry_match_radius_m > 0.0 ? g.retry_match_radius_m : 0.15);
  for (std::size_t i = 0; i < g.retry_classes.size(); ++i) {
    retries.append(g.retry_classes[i], {g.retry_positions[i].x, g.retry_positions[i].y},
      g.retry_excluded[i] ? RetryBook::kExcluded : 0);
  }
  SelectParams q = m_.params().select;
  q.classes = g.classes;
  q.max_retries = 0;  // 제외 판단은 mission 이 retry_excluded 로 이미 했다 (0 회 = 통과, kExcluded = 제외)
  if (g.use_vlm_select) {
    TargetSelectStep::Request req;
    req.run_id = g.run_id;
    req.instruction = g.instruction;
    req.requested = g.requested;
    req.run_kind = g.run_kind;
    req.test_type = g.test_type;
    req.ctx.first_selection = g.first_selection;
    req.quality = q;
    m_.publish_known_items(merger_.clusters());
    selecting_ = true;
    m_.select_step().start(merger_.clusters(), retries, req);  // 결과는 tick (poll)
    return;
  }
  auto r = std::make_shared<Action::Result>();
  // 후보: 물체 지도 확정 항목 (odom 으로). 지도를 못 쓰면 이번 관측 묶음
  std::vector<Cluster> cs = merger_.clusters();
  const char * source = "관측 묶음";
  if (m_.params().select_from_object_map) {
    std::string map_why;
    if (auto mc = m_.object_map_clusters(map_why)) {
      cs = std::move(*mc);
      source = "물체 지도 확정";
    } else {
      RCLCPP_WARN(m_.get_logger(), "대상 선택: 물체 지도 못 씀 (%s) → 관측 묶음으로", map_why.c_str());
    }
  }
  r->clusters = static_cast<uint32_t>(cs.size());
  RCLCPP_INFO(m_.get_logger(), "대상 선택 후보: %s %zu 개 (관측 묶음 %zu)", source, cs.size(), merger_.clusters().size());
  std::string why;
  const auto pose = m_.robot_pose(why);
  if (!pose) {
    finish(r, false, FailureCode::TF_FAIL, "대상 선택: 차체 위치를 모름 (" + why + ")");
    return;
  }
  m_.publish_known_items(cs);
  const auto idx = select_target(cs, *pose, q, retries);
  // 후보마다 선택 조건 결과 (12-05 실물: "조건 통과 없음" 만 남아 어느 조건인지 몰랐음)
  for (std::size_t i = 0; i < cs.size(); ++i) {
    const auto & c = cs[i];
    const double d = distance(position(*pose), c.mean());
    std::string fail;
    if (!q.classes.empty() && std::find(q.classes.begin(), q.classes.end(), c.cls) == q.classes.end()) {
      fail += " 종류 아님";
    }
    if (c.n < q.min_observations) {
      fail += " 관측 " + std::to_string(c.n) + " < " + std::to_string(q.min_observations);
    }
    if (c.mean_score() < q.min_score) {
      fail += " 점수 부족";
    }
    if (retries.failures(c.cls, c.mean()) > q.max_retries) {
      fail += " 재시도 초과";
    }
    if (d > q.max_distance) {
      fail += " 너무 멂";
    }
    RCLCPP_INFO(m_.get_logger(), "후보 %zu: %s (%.2f, %.2f) n=%zu score=%.2f 거리 %.2f m std %.3f →%s", i, c.cls.c_str(),
      c.mean().x, c.mean().y, c.n, c.mean_score(), d, c.std_xy(), fail.empty() ? " 통과" : fail.c_str());
  }
  if (!idx) {
    finish(r, true, FailureCode::NO_TARGET, std::string(source) + " 후보 " + std::to_string(cs.size()) +
      " 개, 조건 통과 없음");
    return;
  }
  r->found = true;
  r->target = to_object_target(cs[*idx], m_.params().odom_frame, m_.now());
  finish(r, true, FailureCode::NONE, std::string("규칙 선택 (") + source + ", 가장 가까운 조건 통과)");
}

// 근처 다시 보기 선택: 기억 위치(near) 에서 near_radius_m 안의 같은 종류 묶음 중 가장 가까운 것 (점수·관측 수 조건은 같게)
void SearchServer::start_local_select()
{
  const auto & g = *goal_;
  auto r = std::make_shared<Action::Result>();
  const auto & cs = local_merger_.clusters();
  r->clusters = static_cast<uint32_t>(cs.size());
  const Vec2 near{g.near.x, g.near.y};
  const auto & q = m_.params().select;
  std::optional<std::size_t> best;
  double best_d = g.near_radius_m;
  for (std::size_t i = 0; i < cs.size(); ++i) {
    const auto & c = cs[i];
    const double d = distance(near, c.mean());
    const bool pass = c.cls == g.near_class && c.n >= q.min_observations && c.mean_score() >= q.min_score &&
      d <= g.near_radius_m;
    RCLCPP_INFO(m_.get_logger(), "근처 후보 %zu: %s (%.2f, %.2f) n=%zu score=%.2f 기억 위치에서 %.2f m →%s", i,
      c.cls.c_str(), c.mean().x, c.mean().y, c.n, c.mean_score(), d, pass ? " 통과" : " 탈락");
    if (pass && d <= best_d) {
      best = i;
      best_d = d;
    }
  }
  if (!best) {
    char buf[160];
    std::snprintf(buf, sizeof(buf), "근처 다시 보기: 기억 위치 (%.2f, %.2f) %.2f m 안에 %s 없음 (근처 묶음 %zu)", near.x,
      near.y, g.near_radius_m, g.near_class.c_str(), cs.size());
    finish(r, true, FailureCode::NO_TARGET, buf);
    return;
  }
  r->found = true;
  r->target = to_object_target(cs[*best], m_.params().odom_frame, m_.now());
  char buf[160];
  std::snprintf(buf, sizeof(buf), "근처 다시 보기: 기억 위치에서 %.2f m 떨어진 %s 로 위치 고침", best_d, g.near_class.c_str());
  finish(r, true, FailureCode::NONE, buf);
}

// 전체 스캔 기억을 도구 전체 스캔 물품으로 채운다. 물품마다 점수 1 관측을 min_observations 번 (선택 조건 통과)
void SearchServer::seed_memory()
{
  const auto & g = *goal_;
  auto r = std::make_shared<Action::Result>();
  std::vector<Vec2> pts;
  pts.reserve(g.seed_points.size());
  for (const auto & q : g.seed_points) {
    pts.push_back({q.x, q.y});
  }
  // 좌표계를 안 적었으면 map 으로 본다
  const std::string frame = g.seed_frame.empty() ? m_.params().map_frame : g.seed_frame;
  std::string why;
  const auto odom = m_.to_odom(frame, pts, why);
  if (!odom) {
    finish(r, false, FailureCode::TF_FAIL, "스캔 물품으로 기억 채우기: " + why);
    return;
  }
  merger_.clear();
  m_.select_step().cancel();
  const std::size_t n = std::max<std::size_t>(1, m_.params().select.min_observations);
  for (std::size_t i = 0; i < odom->size(); ++i) {
    Observation o;
    o.cls = g.seed_classes[i];
    o.x = (*odom)[i].x;
    o.y = (*odom)[i].y;
    o.score = 1.0;
    for (std::size_t k = 0; k < n; ++k) {
      merger_.add(o);
    }
    RCLCPP_INFO(m_.get_logger(), "스캔 물품 %zu: %s map (%.2f, %.2f) → odom (%.2f, %.2f)", i, o.cls.c_str(), pts[i].x,
      pts[i].y, o.x, o.y);
  }
  if (!m_.object_map_seed(g.seed_classes, pts, frame, why)) {
    RCLCPP_WARN(m_.get_logger(), "스캔 물품으로 물체 지도 채우기 실패: %s (관측 묶음은 채움)", why.c_str());
  }
  r->clusters = static_cast<uint32_t>(merger_.clusters().size());
  finish(r, true, FailureCode::NONE, "스캔 물품 " + std::to_string(odom->size()) + " 개로 기억 채움");
}

// 전체 스캔 각도 (차체 map 위치 · 경기장 다각형). 다각형·TF 가 없으면 실패 → mission 이 고정 간격으로
void SearchServer::plan_scan()
{
  auto r = std::make_shared<Action::Result>();
  const auto & p = m_.params();
  const auto & poly = m_.select_step().arena_polygon();
  if (poly.size() < 3) {
    finish(r, false, FailureCode::INVALID_GOAL, "전체 스캔 각도: vlm_select.arena.polygon 없음");
    return;
  }
  std::string why;
  const auto pose = m_.robot_pose(why, p.map_frame);
  if (!pose) {
    finish(r, false, FailureCode::TF_FAIL, "전체 스캔 각도: 차체 지도 위치를 모름 (" + why + ")");
    return;
  }
  const Vec2 pivot_xy = to_world(*pose, {p.scan_pivot_x_m, p.scan_pivot_y_m});
  const Pose2d pivot{pivot_xy.x, pivot_xy.y, pose->yaw};
  std::optional<Vec2> focus_target;
  if (goal_->focus_center_path) {
    double x0 = poly.front().x, x1 = x0, y0 = poly.front().y, y1 = y0;
    for (const auto & v : poly) {
      x0 = std::min(x0, v.x); x1 = std::max(x1, v.x);
      y0 = std::min(y0, v.y); y1 = std::max(y1, v.y);
    }
    focus_target = Vec2{0.5 * (x0 + x1), 0.5 * (y0 + y1)};
  }
  r->look_angles = sweep_angles(pivot, poly, p.scan_hfov_deg * M_PI / 180.0, p.scan_overlap, p.scan_min_dist_m,
    p.scan_joint1_limit_rad, p.scan_min_share, p.scan_max_dist_m, focus_target);
  if (r->look_angles.empty()) {
    finish(r, false, FailureCode::NO_TARGET,
      "전체 스캔 각도: joint1 가동 범위에서 보이는 경기장 내부 바닥 없음");
    return;
  }
  std::string list;
  for (const double a : r->look_angles) {
    list += " " + std::to_string(static_cast<int>(std::lround(a * 180.0 / M_PI)));
  }
  RCLCPP_INFO(m_.get_logger(), "전체 스캔 각도 (차체 %.2f, %.2f, %.0f° %s):%s°", pose->x, pose->y, pose->yaw * 180.0 / M_PI,
    p.map_frame.c_str(), list.c_str());
  finish(r, true, FailureCode::NONE, "전체 스캔 " + std::to_string(r->look_angles.size()) + " 각도");
}

// 관측한 카메라 시야를 한 OBSERVE 에 한 번 기록 (camera_link 의 map 위치·방향)
void SearchServer::note_seen(const rclcpp::Time & stamp)
{
  if (seen_noted_) {
    return;
  }
  if (goal_->run_id != seen_run_) {  // 새 회차
    seen_.clear();
    seen_run_ = goal_->run_id;
  }
  std::string why;
  const auto cam = m_.lookup2d(m_.params().map_frame, "camera_link", stamp, why);
  if (!cam) {
    return;
  }
  seen_.push_back({{cam->x, cam->y}, cam->yaw});
  seen_noted_ = true;
}

// VIEWPOINT: 안 본 바닥·못 본 수거함이 가장 많이 보이는 관측 자리 (map) 와 그 자리에서 볼 joint1 각도
void SearchServer::plan_view()
{
  auto r = std::make_shared<Action::Result>();
  const auto & p = m_.params();
  const auto & poly = m_.select_step().arena_polygon();
  std::string why;
  const auto pose = m_.robot_pose(why, p.map_frame);
  if (poly.size() < 3 || !pose) {
    finish(r, false, poly.size() < 3 ? FailureCode::INVALID_GOAL : FailureCode::TF_FAIL,
      poly.size() < 3 ? "관측 자리: 경기장 다각형 없음" : "관측 자리: 차체 지도 위치 모름 (" + why + ")");
    return;
  }
  std::vector<Vec2> objects;  // 아는 물체 (odom → map)
  if (const auto mo = m_.lookup2d(p.map_frame, p.odom_frame, m_.now(), why)) {
    for (const auto & c : merger_.clusters()) {
      objects.push_back(to_world(*mo, c.mean()));
    }
  }
  std::vector<Vec2> bins;
  for (const auto & b : goal_->bin_points) {
    bins.push_back({b.x, b.y});
  }
  // 12-09: 요청한 종류가 다 보였고 못 본 수거함도 없으면 옮기지 않는다 (빈 바닥을 다 확인하려 돌던 낭비)
  if (bins.empty() && !goal_->requested.empty()) {
    std::string cm_why;
    const auto cs = m_.params().select_from_object_map ? m_.object_map_clusters(cm_why) : std::nullopt;
    const auto & have = cs ? *cs : merger_.clusters();
    const bool all = std::all_of(goal_->requested.begin(), goal_->requested.end(), [&](const std::string & c) {
        return std::any_of(have.begin(), have.end(), [&](const Cluster & k) {return k.cls == c;});});
    if (all) {
      r->move = false;
      finish(r, true, FailureCode::NONE, "요청한 종류를 다 봤고 수거함도 다 봄 → 관측 자리 건너뜀");
      return;
    }
  }
  ViewpointParams q;
  q.hfov = p.scan_hfov_deg * M_PI / 180.0;
  q.overlap = p.scan_overlap;
  q.min_dist = std::max(p.scan_min_dist_m, 0.45);
  if (p.scan_max_dist_m > 0.0) {
    q.max_dist = p.scan_max_dist_m;
  }
  q.limit = p.scan_joint1_limit_rad;
  const auto v = plan_viewpoint(*pose, poly, seen_, objects, bins, q);
  r->move = v.move;
  r->view_x = v.pose.x;
  r->view_y = v.pose.y;
  r->view_yaw = v.pose.yaw;
  r->look_angles = v.angles;
  r->clusters = static_cast<uint32_t>(merger_.clusters().size());
  RCLCPP_INFO(m_.get_logger(), "관측 자리 (본 시야 %zu 개, 물체 %zu, 못 본 수거함 %zu): %s", seen_.size(), objects.size(), bins.size(),
    v.why.c_str());
  finish(r, true, FailureCode::NONE, v.why);
}

void SearchServer::tick()
{
  if (!active_) {
    return;
  }
  if (active_->is_canceling()) {
    if (selecting_) {
      m_.select_step().cancel();
    }
    finish(std::make_shared<Action::Result>(), false, FailureCode::CANCELED, "취소");
    return;
  }
  if (const auto why = m_.lease_expired(accepted_steady_, goal_->lease_s)) {
    if (selecting_) {
      m_.select_step().cancel();
    }
    RCLCPP_WARN(m_.get_logger(), "SearchObject abort: %s", why->c_str());
    finish(std::make_shared<Action::Result>(), false, FailureCode::LEASE_EXPIRED, *why);
    return;
  }
  if (goal_->mode == Action::Goal::OBSERVE) {
    const bool covered = completed_frames_ > 0 && observe_frames_ >= completed_frames_;
    if (covered || (m_.now() - since_).seconds() >= goal_->observe_s) {
      auto r = std::make_shared<Action::Result>();
      r->clusters = static_cast<uint32_t>(merger().clusters().size());
      std::string reason = "관측 " + std::to_string(r->clusters) + " 묶음";
      if (completed_frames_ > 0) {
        reason += ", 완료 프레임 " + std::to_string(observe_frames_) + "/" + std::to_string(completed_frames_);
        if (!covered) {
          RCLCPP_WARN(m_.get_logger(), "방향별 관측 시간 초과: %s", reason.c_str());
          finish(r, false, FailureCode::TIMEOUT, "방향별 관측 시간 초과: " + reason);
          return;
        }
      }
      finish(r, true, FailureCode::NONE, reason);
    }
    return;
  }
  if (!selecting_) {
    return;
  }
  const auto res = m_.select_step().poll();
  if (!res) {
    return;
  }
  selecting_ = false;
  const SelectDecision & d = res->decision;
  RCLCPP_INFO(m_.get_logger(), "SearchObject SELECT (VLM): %s — %s", to_string(d.action), d.detail.c_str());
  auto r = std::make_shared<Action::Result>();
  const auto & cs = merger_.clusters();
  r->clusters = static_cast<uint32_t>(cs.size());
  r->select_record = res->log_json;
  switch (d.action) {
    case SelectAction::GO:
      r->found = true;
      r->target = to_object_target(cs.at(d.cluster), m_.params().odom_frame, m_.now());
      finish(r, true, FailureCode::NONE, d.detail);
      break;
    case SelectAction::HOLD:
      r->hold_reason = d.hold_reason;
      finish(r, false, FailureCode::HOLD, d.detail);
      break;
    case SelectAction::DONE:
      finish(r, true, FailureCode::NO_TARGET, d.detail);
      break;
  }
}

void SearchServer::finish(const std::shared_ptr<Action::Result> & r, bool ok, uint16_t code, const std::string & reason)
{
  if (!active_) {
    return;
  }
  std::string step = "SELECT";
  if (goal_->mode == Action::Goal::OBSERVE) {
    step = "OBSERVE";
  } else if (goal_->mode == Action::Goal::PLAN) {
    step = "PLAN";
  } else if (goal_->mode == Action::Goal::SEED) {
    step = "SEED";
  } else if (goal_->mode == Action::Goal::VIEWPOINT) {
    step = "VIEWPOINT";
  }
  r->success = ok;
  r->code = code;
  r->reason = reason;
  r->failed_step = ok ? "" : step;
  const char * outcome = ok ? "ok" : code == FailureCode::CANCELED ? "cancel" : "fail";
  r->steps.push_back(m_.trace(step, since_, outcome, reason));
  auto gh = std::move(active_);
  active_.reset();
  selecting_ = false;
  if (code == FailureCode::CANCELED && gh->is_canceling()) {
    gh->canceled(r);
  } else if (ok) {
    gh->succeed(r);
  } else {
    gh->abort(r);
  }
}

}  // namespace recycle_mission

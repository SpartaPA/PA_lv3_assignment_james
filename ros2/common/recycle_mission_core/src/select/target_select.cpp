#include "recycle_mission_core/select/target_select.hpp"

#include <algorithm>
#include <cstdio>
#include <limits>
#include <cmath>
#include <iomanip>
#include <sstream>

#include "recycle_mission_core/record/cycle_log.hpp"
#include "recycle_mission_core/record/run_record.hpp"  // sha256_hex

namespace recycle_mission
{

const char * to_string(DropReason r)
{
  switch (r) {
    case DropReason::NONE: return "";
    case DropReason::NO_DEPTH: return "no_depth";
    case DropReason::OUTSIDE_ARENA: return "outside_arena";
    case DropReason::NOT_ON_FLOOR: return "not_on_floor";
  }
  return "?";
}

namespace
{
// 점 p 에서 선분 ab 까지 거리
double seg_distance(const Vec2 & p, const Vec2 & a, const Vec2 & b)
{
  const double dx = b.x - a.x, dy = b.y - a.y;
  const double len2 = dx * dx + dy * dy;
  double t = len2 > 0.0 ? ((p.x - a.x) * dx + (p.y - a.y) * dy) / len2 : 0.0;
  t = std::clamp(t, 0.0, 1.0);
  return std::hypot(p.x - (a.x + t * dx), p.y - (a.y + t * dy));
}

// 짝수-홀수 규칙 (볼록이 아니어도 됨)
bool inside_polygon(const std::vector<Vec2> & poly, const Vec2 & p)
{
  bool in = false;
  for (std::size_t i = 0, j = poly.size() - 1; i < poly.size(); j = i++) {
    const Vec2 & a = poly[i];
    const Vec2 & b = poly[j];
    if ((a.y > p.y) != (b.y > p.y) && p.x < (b.x - a.x) * (p.y - a.y) / (b.y - a.y) + a.x) {
      in = !in;
    }
  }
  return in;
}
}  // namespace

double signed_edge_distance(const std::vector<Vec2> & polygon, const Vec2 & p)
{
  if (polygon.size() < 3 || !std::isfinite(p.x) || !std::isfinite(p.y)) {
    return kNoEdge;
  }
  double d = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < polygon.size(); ++i) {
    d = std::min(d, seg_distance(p, polygon[i], polygon[(i + 1) % polygon.size()]));
  }
  return inside_polygon(polygon, p) ? d : -d;
}

DropReason reflection_check(SelectCandidate & c, const ArenaFilterParams & p)
{
  c.edge_dist_m = kNoEdge;
  if (!std::isfinite(c.x) || !std::isfinite(c.y) || !std::isfinite(c.z)) {
    return DropReason::NO_DEPTH;
  }
  if (p.enabled) {
    c.edge_dist_m = signed_edge_distance(p.polygon, {c.x, c.y});
    // 여유는 바깥쪽: 경계 밖으로 margin 보다 멀 때만 뺀다 (NaN = 다각형 잘못 → 뺀다)
    if (!(c.edge_dist_m >= -p.margin_m)) {
      return DropReason::OUTSIDE_ARENA;
    }
  }
  if (p.floor_check && (c.z < p.min_z_m || c.z > p.max_z_m)) {
    return DropReason::NOT_ON_FLOOR;
  }
  return DropReason::NONE;
}

FilterResult filter_candidates(const std::vector<SelectCandidate> & in, const ArenaFilterParams & p)
{
  FilterResult r;
  for (SelectCandidate c : in) {
    const DropReason why = reflection_check(c, p);
    if (why == DropReason::NONE) {
      r.kept.push_back(c);
    } else {
      r.dropped.emplace_back(c, why);
    }
  }
  return r;
}

std::string arena_polygon_sha256(const std::vector<double> & flat)
{
  std::ostringstream poly;
  poly.precision(17);
  for (const double v : flat) {
    poly << v << ",";
  }
  return sha256_hex(poly.str());
}

std::vector<Vec2> polygon_from_flat(const std::vector<double> & flat, std::string * why)
{
  auto fail = [&](const std::string & w) {
      if (why) {*why = w;}
      return std::vector<Vec2>{};
    };
  if (flat.size() % 2 != 0) {
    return fail("값 개수가 홀수 (x, y 쌍이어야 함)");
  }
  if (flat.size() < 6) {
    return fail("꼭짓점이 3개 미만");
  }
  std::vector<Vec2> out;
  for (std::size_t i = 0; i < flat.size(); i += 2) {
    if (!std::isfinite(flat[i]) || !std::isfinite(flat[i + 1])) {
      return fail("유한하지 않은 값");
    }
    out.push_back({flat[i], flat[i + 1]});
  }
  if (why) {why->clear();}
  return out;
}

const char * to_string(Verdict v)
{
  switch (v) {
    case Verdict::SELECT: return "select";
    case Verdict::AMBIGUOUS: return "ambiguous";
    case Verdict::ABSENT: return "absent";
    case Verdict::UNMARKED: return "unmarked";
    case Verdict::ERROR: return "error";
  }
  return "error";
}

Verdict parse_verdict(const std::string & s)
{
  if (s == "select") {return Verdict::SELECT;}
  if (s == "ambiguous") {return Verdict::AMBIGUOUS;}
  if (s == "absent") {return Verdict::ABSENT;}
  if (s == "unmarked") {return Verdict::UNMARKED;}
  return Verdict::ERROR;
}

namespace
{
bool requested_has(const std::vector<std::string> & requested, const std::string & cls)
{
  return requested.empty() || std::find(requested.begin(), requested.end(), cls) != requested.end();
}
}  // namespace

std::string filter_conflict(const FilterResult & f, const std::vector<std::string> & requested,
  const ArenaFilterParams & p)
{
  for (const auto & [c, why] : f.dropped) {
    if (why == DropReason::OUTSIDE_ARENA && requested_has(requested, c.cls) && std::isfinite(c.edge_dist_m) &&
      c.edge_dist_m >= -p.conflict_band_m)
    {
      char buf[160];
      std::snprintf(buf, sizeof(buf), "요청 종류 %s 후보 %u 가 벽 띠에서 반사로 빠짐 (경계 밖 %.3f m ≤ %.3f m)", c.cls.c_str(),
        c.id, -c.edge_dist_m, p.conflict_band_m);
      return buf;
    }
  }
  return "";
}

std::string no_depth_conflict(const std::vector<std::pair<std::string, unsigned>> & frames,
  const std::vector<std::string> & requested, unsigned hold_frames)
{
  for (const auto & [cls, n] : frames) {
    if (requested_has(requested, cls) && n >= hold_frames) {
      return "요청 종류 " + cls + " 가 3D 위치 없이 " + std::to_string(n) + " 프레임 탐지됨 (no_depth ≥ " +
             std::to_string(hold_frames) + ")";
    }
  }
  return "";
}

std::string select_conflict(const FilterResult & f, const std::vector<std::pair<std::string, unsigned>> & no_depth,
  const std::vector<std::string> & requested, const ArenaFilterParams & p, unsigned hold_frames)
{
  const std::string c = filter_conflict(f, requested, p);
  return c.empty() ? no_depth_conflict(no_depth, requested, hold_frames) : c;
}

bool robot_inside_arena(const ArenaFilterParams & p, const Vec2 & robot, double * edge)
{
  const double e = signed_edge_distance(p.polygon, robot);
  if (edge) {*edge = e;}
  return e >= 0.0;
}

std::size_t count_requested(const std::vector<SelectCandidate> & kept, const std::vector<std::string> & requested)
{
  return static_cast<std::size_t>(std::count_if(kept.begin(), kept.end(),
         [&](const SelectCandidate & c) {return requested_has(requested, c.cls);}));
}

Verdict count_verdict(const std::vector<SelectCandidate> & kept, const std::vector<std::string> & requested)
{
  const std::size_t n = count_requested(kept, requested);
  if (n == 0) {
    return Verdict::ABSENT;
  }
  if (n == 1 || requested.empty()) {
    return Verdict::SELECT;
  }
  return Verdict::AMBIGUOUS;
}

const char * to_string(SelectAction a)
{
  switch (a) {
    case SelectAction::GO: return "go";
    case SelectAction::HOLD: return "hold";
    case SelectAction::DONE: return "done";
  }
  return "hold";
}

SelectDecision decide_select(const std::string & vlm_verdict, int selected_id,
  const std::vector<SelectCandidate> & kept, const std::vector<std::string> & requested, const SelectContext & ctx)
{
  SelectDecision d;
  auto hold = [&](const std::string & reason, const std::string & detail) {
      d.action = SelectAction::HOLD;
      d.id = -1;
      d.hold_reason = reason;
      d.detail = detail;
      return d;
    };
  if (!ctx.filter_conflict.empty()) {
    return hold("filter_conflict", ctx.filter_conflict + " (VLM 답 " + vlm_verdict + " 무시)");
  }
  switch (parse_verdict(vlm_verdict)) {
    case Verdict::SELECT: {
        const auto it = std::find_if(kept.begin(), kept.end(), [&](const SelectCandidate & c) {
              return selected_id > 0 && c.id == static_cast<uint32_t>(selected_id);
            });
        if (it == kept.end()) {
          return hold("invalid_id", "VLM 이 고른 번호 " + std::to_string(selected_id) + " 가 후보에 없음");
        }
        if (!requested_has(requested, it->cls)) {
          return hold("class_mismatch", "VLM 이 고른 " + std::to_string(selected_id) + "번은 탐지기 기준 " + it->cls +
                   " (요청 종류 아님)");
        }
        const std::size_t n = count_requested(kept, requested);
        if (ctx.detector_guard && !requested.empty() && n != 1) {
          return hold("detector_disagree", "VLM 은 select 인데 탐지기 기준 요청 종류 후보가 " + std::to_string(n) + "개");
        }
        d.action = SelectAction::GO;
        d.id = selected_id;
        d.cluster = it->cluster;
        d.detail = "VLM 선택 " + std::to_string(selected_id) + "번 (" + it->cls + ")";
        return d;
      }
    case Verdict::AMBIGUOUS:
      return hold("ambiguous", "VLM 판단 모호 (지시에 맞는 후보 2개 이상)");
    case Verdict::UNMARKED:
      return hold("filter_conflict", "VLM: 지시에 맞는 물품이 보이지만 번호 상자가 없음 (탐지·필터가 놓침)");
    case Verdict::ABSENT:
      if (ctx.first_selection) {
        return hold("absent", "VLM 판단 부재 (지시에 맞는 물품 없음)");
      }
      d.action = SelectAction::DONE;
      d.detail = "VLM 판단 부재 (남은 대상 없음)";
      return d;
    case Verdict::ERROR:
      break;
  }
  return hold("vlm_error", "VLM 답을 쓸 수 없음 (verdict=" + vlm_verdict + ")");
}

SelectDecision require_marked(const SelectDecision & d, int selected_id, const std::vector<uint32_t> & marked_ids)
{
  if (d.action != SelectAction::GO ||
    std::find(marked_ids.begin(), marked_ids.end(), static_cast<uint32_t>(d.id)) != marked_ids.end())
  {
    return d;
  }
  SelectDecision h;  // 기본 = HOLD
  h.hold_reason = "invalid_id";
  h.detail = "VLM 이 고른 " + std::to_string(selected_id) + "번은 영상에 그리지 않은 후보";
  return h;
}

std::string eval_heartbeat_violation(const std::string & run_kind, bool sim, bool gate_status, bool heartbeat_required,
  bool heartbeat_active)
{
  if (run_kind != "eval" || sim) {
    return "";
  }
  if (!gate_status) {
    return "실물 평가 회차인데 Safety Gate 상태(/safety/status) 를 받지 못함";
  }
  if (!heartbeat_required) {
    return "실물 평가 회차는 Safety Gate require_heartbeat:=true 로 띄워야 함 (robot.launch.py require_heartbeat:=true)";
  }
  if (!heartbeat_active) {
    return "실물 평가 회차인데 control_master 가 /safety/heartbeat 를 내지 않음 (publish_heartbeat=false 또는 "
           "mission 생존 신호 끊김) — Gate 가 바로 멈춤";
  }
  return "";
}

bool vlm_select_required(bool enabled_param, const std::string & run_kind)
{
  return enabled_param || run_kind == "eval";
}

std::string eval_select_violation(const std::string & run_kind, bool arena_enabled, bool detector_guard)
{
  if (run_kind != "eval") {
    return "";
  }
  if (!arena_enabled) {
    return "평가 회차(run_kind=eval)는 vlm_select.arena.enabled=false 로 시작할 수 없음 (반사 필터 필수)";
  }
  if (!detector_guard) {
    return "평가 회차(run_kind=eval)는 vlm_select.detector_guard=false 로 시작할 수 없음";
  }
  return "";
}

bool is_vlm_unit_test(const std::string & test_type)
{
  return test_type == "unit_vlm" || test_type.rfind("unit_vlm_", 0) == 0;
}

namespace
{
std::string q(const std::string & s) { return "\"" + json_escape(s) + "\""; }

std::string num(double v)
{
  if (!std::isfinite(v)) {
    return "null";
  }
  std::ostringstream o;
  o << std::fixed << std::setprecision(4) << v;
  return o.str();
}

std::string cand_json(const SelectCandidate & c, DropReason why)
{
  std::ostringstream o;
  o << "{\"id\":" << c.id << ",\"class\":" << q(c.cls) << ",\"score\":" << num(c.score) << ",\"n\":"
    << c.observations << ",\"edge_dist_m\":" << num(c.edge_dist_m) << ",\"x\":" << num(c.x) << ",\"y\":" << num(c.y) << ",\"z\":" << num(c.z) << ",\"box\":["
    << c.u_min << "," << c.v_min << "," << c.u_max << "," << c.v_max << "]";
  if (why != DropReason::NONE) {
    o << ",\"reason\":" << q(to_string(why));
  }
  o << "}";
  return o.str();
}

template<class T, class F>
std::string arr(const std::vector<T> & v, F f)
{
  std::string s = "[";
  for (std::size_t i = 0; i < v.size(); ++i) {
    s += (i ? "," : "") + f(v[i]);
  }
  return s + "]";
}
}  // namespace

std::string to_json(const SelectRecord & r)
{
  std::ostringstream o;
  o << "{\"type\":\"vlm_select\",\"run_id\":" << q(r.run_id) << ",\"test_type\":" << q(r.test_type)
    << ",\"t\":" << std::fixed << std::setprecision(3) << r.t << ",\"capture_stamp\":" << num(r.capture_stamp)
    << ",\"frame\":" << q(r.frame) << ",\"instruction\":" << q(r.instruction)
    << ",\"requested\":" << arr(r.requested, [](const std::string & s) {return q(s);})
    << ",\"candidates_in\":" << (r.kept.size() + r.dropped.size()) << ",\"candidates_kept\":" << r.kept.size()
    << ",\"candidates\":" << arr(r.kept, [](const SelectCandidate & c) {return cand_json(c, DropReason::NONE);})
    << ",\"dropped\":" << arr(r.dropped, [](const std::pair<SelectCandidate, DropReason> & d) {
         return cand_json(d.first, d.second);
       })
    << ",\"no_depth_frames\":{";
  for (std::size_t i = 0; i < r.no_depth_frames.size(); ++i) {
    o << (i ? "," : "") << q(r.no_depth_frames[i].first) << ":" << r.no_depth_frames[i].second;
  }
  // 다각형은 파라미터 그대로 (17 자리, polygon_sha256 과 같은 문자열로 다시 만들 수 있게)
  std::ostringstream poly;
  poly.precision(17);
  for (std::size_t i = 0; i < r.arena.polygon.size(); ++i) {
    poly << (i ? "," : "") << r.arena.polygon[i].x << "," << r.arena.polygon[i].y;
  }
  o << "},\"no_depth_hold_frames\":" << r.no_depth_hold_frames
    << ",\"arena\":{\"enabled\":" << (r.arena.enabled ? "true" : "false") << ",\"polygon\":[" << poly.str() << "]"
    << ",\"margin_m\":" << num(r.arena.margin_m) << ",\"conflict_band_m\":" << num(r.arena.conflict_band_m)
    << ",\"floor_check\":" << (r.arena.floor_check ? "true" : "false") << ",\"min_z_m\":" << num(r.arena.min_z_m)
    << ",\"max_z_m\":" << num(r.arena.max_z_m)
    << ",\"polygon_sha256\":" << q(r.polygon_sha256) << ",\"robot_in_arena\":" << (r.robot_in_arena ? "true" : "false")
    << ",\"robot_xy\":[" << num(r.robot_x) << "," << num(r.robot_y) << "]"
    << ",\"robot_edge_dist_m\":" << num(r.robot_edge_dist_m) << "}"
    << ",\"detector_count_verdict\":" << q(to_string(r.count))
    << ",\"vlm_verdict\":" << q(r.vlm_verdict) << ",\"vlm_id\":" << r.vlm_id << ",\"vlm_reason\":" << q(r.vlm_reason)
    << ",\"raw_output\":" << q(r.raw_output) << ",\"model\":" << q(r.model)
    << ",\"model_digest\":" << (r.model_digest.empty() ? std::string("null") : q(r.model_digest))
    << ",\"prompt_sha256\":" << q(r.prompt_sha256) << ",\"image_sha256\":" << q(r.image_sha256)
    << ",\"request_options\":" << q(r.request_options) << ",\"latency_s\":" << num(r.latency_s)
    << ",\"marked_ids\":" << arr(r.marked_ids, [](uint32_t i) {return std::to_string(i);})
    << ",\"not_in_view_ids\":" << arr(r.not_in_view_ids, [](uint32_t i) {return std::to_string(i);})
    << ",\"image_path\":" << q(r.image_path)
    << ",\"final_action\":" << q(to_string(r.decision.action)) << ",\"selected_id\":" << r.decision.id
    << ",\"hold_reason\":" << q(r.decision.hold_reason) << ",\"detail\":" << q(r.decision.detail)
    << ",\"first_selection\":" << (r.ctx.first_selection ? "true" : "false")
    << ",\"detector_guard\":" << (r.ctx.detector_guard ? "true" : "false")
    << ",\"filter_conflict\":" << q(r.ctx.filter_conflict) << "}";
  return o.str();
}

}  // namespace recycle_mission

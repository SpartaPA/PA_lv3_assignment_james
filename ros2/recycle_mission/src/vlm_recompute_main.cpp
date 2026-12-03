// vlm_recompute: mission run_log 의 vlm_select 기록을 mission 과 같은 판단 함수로 다시 계산한다 (ROS 없음).
//
//   ros2 run recycle_mission vlm_recompute [입력.jsonl | -]      # 없으면 stdin
//
// 입력 한 줄 = {"record": <vlm_select 기록>, "vlm": {"verdict": ..., "id": ...} | null}
//   vlm = 원출력(raw_output) 을 vlm_verifier 와 같은 vlm_core.parse_select 로 다시 읽은 값 (tools/metrics/recompute_vlm.py
//   가 채운다). null 이면 VLM 에 묻지 못한 기록 (vlm_verdict "none").
// 출력 한 줄 (입력과 같은 순서) = 재계산값 {"ok", "status", "notes", "kept", "dropped", "filter_conflict",
//   "robot_in_arena", "robot_edge_dist_m", "final_action", "selected_id", "hold_reason", "detail"}. 대조는 recompute_vlm.py 가 한다.
// 쓰는 함수 (mission_manager 의 TargetSelectStep 과 같은 것): reflection_check (filter_candidates) · select_conflict
//   (filter_conflict + no_depth_conflict) · robot_inside_arena · decide_select · require_marked.
// status: full = 기록값만으로 전부 재계산 / partial = 반사 필터 설정이 기록에 없어 기록된 제외 목록을 그대로 씀.
// 종료 코드: 0 정상 (줄마다 ok 를 볼 것) · 2 입력을 열 수 없음
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iostream>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include <nlohmann/json.hpp>

#include "recycle_mission/target_select.hpp"

using nlohmann::json;
using namespace recycle_mission;

namespace
{
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

double dnum(const json & o, const char * key, double def = kNaN)
{
  const auto it = o.find(key);
  return it != o.end() && it->is_number() ? it->get<double>() : def;  // null (NaN 기록) → def
}

DropReason parse_drop(const std::string & s)
{
  if (s == "no_depth") {return DropReason::NO_DEPTH;}
  if (s == "outside_arena") {return DropReason::OUTSIDE_ARENA;}
  if (s == "not_on_floor") {return DropReason::NOT_ON_FLOOR;}
  return DropReason::NONE;
}

SelectCandidate cand(const json & c)
{
  SelectCandidate s;
  s.id = c.value("id", 0u);
  s.cls = c.value("class", std::string());
  s.score = dnum(c, "score", 0.0);
  s.observations = c.value("n", static_cast<std::size_t>(0));
  s.x = dnum(c, "x");
  s.y = dnum(c, "y");
  s.z = dnum(c, "z");
  s.edge_dist_m = dnum(c, "edge_dist_m");
  const auto b = c.value("box", std::vector<int>{-1, -1, -1, -1});
  if (b.size() == 4) {
    s.u_min = b[0];
    s.v_min = b[1];
    s.u_max = b[2];
    s.v_max = b[3];
  }
  return s;
}

json cand_out(const SelectCandidate & c, DropReason why)
{
  json o = {{"id", c.id}, {"class", c.cls}, {"reason", to_string(why)}};
  o["edge_dist_m"] = std::isfinite(c.edge_dist_m) ? json(c.edge_dist_m) : json(nullptr);
  return o;
}

json recompute(const json & in)
{
  const json & r = in.at("record");
  const json arena = r.value("arena", json::object());
  json notes = json::array();
  bool full = true;

  // 반사 필터 설정 (기록값 = 실행 당시 값)
  ArenaFilterParams p;
  p.margin_m = dnum(arena, "margin_m", p.margin_m);
  p.conflict_band_m = dnum(arena, "conflict_band_m", p.conflict_band_m);
  // enabled 가 없는 옛 기록: polygon_sha256 은 켰을 때만 남는다
  p.enabled = arena.contains("enabled") ? arena.at("enabled").get<bool>() :
    !arena.value("polygon_sha256", std::string()).empty();
  bool have_filter = arena.contains("floor_check");
  p.floor_check = arena.value("floor_check", false);
  p.min_z_m = dnum(arena, "min_z_m", p.min_z_m);
  p.max_z_m = dnum(arena, "max_z_m", p.max_z_m);
  if (p.enabled) {
    std::string why;
    p.polygon = polygon_from_flat(arena.value("polygon", std::vector<double>{}), &why);
    if (p.polygon.empty()) {
      have_filter = false;
      notes.push_back("경기장 다각형이 기록에 없음 (" + why + ")");
    }
  }
  const std::vector<std::string> requested = r.value("requested", std::vector<std::string>{});

  // 후보: 기록의 통과·제외 후보를 id 순으로 다시 모아 같은 필터에 넣는다 (mission 은 id 1.. 순서로 만들어 넣음)
  std::vector<SelectCandidate> all;
  FilterResult recorded;
  const json kept = r.value("candidates", json::array()), dropped = r.value("dropped", json::array());
  for (const auto & c : kept) {
    all.push_back(cand(c));
    recorded.kept.push_back(all.back());
  }
  for (const auto & c : dropped) {
    all.push_back(cand(c));
    recorded.dropped.emplace_back(all.back(), parse_drop(c.value("reason", std::string())));
  }
  std::sort(all.begin(), all.end(), [](const SelectCandidate & a, const SelectCandidate & b) {return a.id < b.id;});
  FilterResult f;
  if (have_filter) {
    f = filter_candidates(all, p);  // reflection_check: edge_dist_m 도 새로 계산
  } else {
    full = false;
    f = recorded;
    notes.push_back("반사 필터 설정이 기록에 없어 기록된 통과·제외 목록과 edge_dist_m 을 그대로 씀");
  }

  std::vector<std::pair<std::string, unsigned>> no_depth;
  const json nd = r.value("no_depth_frames", json::object());  // items() 는 임시 객체를 붙잡지 않으므로 먼저 받아 둔다
  for (const auto & [cls, n] : nd.items()) {
    no_depth.emplace_back(cls, n.get<unsigned>());
  }
  std::sort(no_depth.begin(), no_depth.end());  // mission 은 std::map (종류 이름순)
  unsigned hold_frames = r.value("no_depth_hold_frames", 0u);
  if (hold_frames == 0) {
    full = false;
    hold_frames = std::numeric_limits<unsigned>::max();  // 모르면 깊이 없음 충돌은 재계산하지 않음
    notes.push_back("no_depth_hold_frames 가 기록에 없어 깊이 없음 충돌은 재계산하지 않음");
  }
  const std::string conflict = select_conflict(f, no_depth, requested, p, hold_frames);

  // 로봇이 경기장 밖이면 VLM 에 묻기 전에 보류 (TargetSelectStep::start 와 같은 순서)
  json robot_in = nullptr;
  double robot_edge = kNaN;
  if (p.enabled) {
    const auto xy = arena.value("robot_xy", json::array());
    if (xy.size() == 2 && xy[0].is_number() && xy[1].is_number() && !p.polygon.empty()) {
      robot_in = robot_inside_arena(p, {xy[0].get<double>(), xy[1].get<double>()}, &robot_edge);
    } else if (arena.contains("robot_edge_dist_m") && arena.at("robot_edge_dist_m").is_number()) {
      robot_edge = arena.at("robot_edge_dist_m").get<double>();
      robot_in = robot_edge >= 0.0;
      full = false;
      notes.push_back("robot_xy 가 기록에 없어 기록된 robot_edge_dist_m 으로 경기장 밖 여부를 봄");
    }
    // 둘 다 null = TF 를 구하기 전에 보류한 기록 (관측 없음·TF 실패) → 로봇 검사 없음
  }

  SelectDecision d;  // 기본 HOLD
  const json & vlm = in.contains("vlm") ? in.at("vlm") : json(nullptr);
  if (robot_in.is_boolean() && !robot_in.get<bool>()) {
    d.hold_reason = "arena_map_mismatch";
    d.detail = "로봇 위치가 경기장 다각형 밖";
  } else if (vlm.is_object()) {
    SelectContext ctx;
    ctx.first_selection = r.value("first_selection", true);
    ctx.more_places = r.value("more_places", false);
    ctx.allow_next_place = r.value("allow_next_place", false);
    ctx.detector_guard = r.value("detector_guard", true);
    ctx.filter_conflict = conflict;
    const int id = vlm.value("id", -1);
    d = require_marked(decide_select(vlm.value("verdict", std::string("error")), id, f.kept, requested, ctx), id,
        r.value("marked_ids", std::vector<uint32_t>{}));
  } else {
    // VLM 에 묻지 못함 (관측 없음·TF 없음·서비스 없음·시간 초과): 원인은 다시 계산할 수 없고 보류 사유만 정해져 있다
    d.hold_reason = "vlm_error";
    d.detail = "VLM 답 없음 (vlm_verdict none)";
    notes.push_back("VLM 답 없는 기록: 보류 원인(TF·서비스·시간 초과)은 재계산 대상 아님, 사유가 vlm_error 인지만 봄");
  }

  json out = {{"ok", true}, {"status", full ? "full" : "partial"}, {"notes", notes},
    {"filter_conflict", conflict}, {"robot_in_arena", robot_in},
    {"final_action", to_string(d.action)}, {"selected_id", d.action == SelectAction::GO ? d.id : -1},
    {"hold_reason", d.hold_reason}, {"detail", d.detail}};
  out["robot_edge_dist_m"] = std::isfinite(robot_edge) ? json(robot_edge) : json(nullptr);
  out["kept"] = json::array();
  for (const auto & c : f.kept) {
    out["kept"].push_back(cand_out(c, DropReason::NONE));
  }
  out["dropped"] = json::array();
  for (const auto & [c, why] : f.dropped) {
    out["dropped"].push_back(cand_out(c, why));
  }
  return out;
}
}  // namespace

int main(int argc, char ** argv)
{
  std::string path = argc > 1 ? argv[1] : "-";
  if (path == "-h" || path == "--help") {
    std::cerr << "사용: vlm_recompute [입력.jsonl | -]   (한 줄 = {\"record\": vlm_select 기록, \"vlm\": parse_select 결과})\n";
    return 0;
  }
  std::ifstream file;
  if (path != "-") {
    file.open(path);
    if (!file) {
      std::cerr << "입력을 열 수 없음: " << path << "\n";
      return 2;
    }
  }
  std::istream & is = path == "-" ? std::cin : file;
  std::string line;
  while (std::getline(is, line)) {
    if (line.find_first_not_of(" \t\r") == std::string::npos) {
      continue;
    }
    json out;
    try {
      out = recompute(json::parse(line));
    } catch (const std::exception & e) {  // 한 줄이 깨져도 다음 줄은 계속 (줄 순서 유지)
      out = {{"ok", false}, {"error", e.what()}};
    }
    std::cout << out.dump() << "\n";
  }
  return 0;
}

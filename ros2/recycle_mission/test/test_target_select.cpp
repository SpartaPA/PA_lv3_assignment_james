// VLM 대상 선택 순수 로직: 아크릴 벽 반사 필터 · 탐지기 기준 판정 수 세기 · VLM 답 → 행동 (ROS 없음).
#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include "recycle_mission/target_select.hpp"

using namespace recycle_mission;

namespace
{
// [임시값] mission.yaml 과 같은 4.434 × 6.334 m 경기장
const std::vector<Vec2> kArena{{0.0, 0.0}, {4.434, 0.0}, {4.434, 6.334}, {0.0, 6.334}};

SelectCandidate cand(uint32_t id, const std::string & cls, double x, double y, double z = 0.07)
{
  SelectCandidate c;
  c.id = id;
  c.cls = cls;
  c.x = x;
  c.y = y;
  c.z = z;
  c.cluster = id - 1;
  return c;
}

ArenaFilterParams arena(double margin = 0.05)
{
  ArenaFilterParams p;
  p.polygon = kArena;
  p.margin_m = margin;
  return p;
}

bool has(const std::string & s, const std::string & part) { return s.find(part) != std::string::npos; }
DropReason check(SelectCandidate c, const ArenaFilterParams & p) { return reflection_check(c, p); }
}  // namespace

// ---------- 반사 필터 ----------
TEST(ReflectionFilter, SignedEdgeDistance)
{
  EXPECT_NEAR(signed_edge_distance(kArena, {2.0, 3.0}), 2.0, 1e-9);
  EXPECT_NEAR(signed_edge_distance(kArena, {0.03, 3.0}), 0.03, 1e-9);   // 벽 안쪽 3 cm
  EXPECT_NEAR(signed_edge_distance(kArena, {-0.30, 3.0}), -0.30, 1e-9);  // 벽 너머 30 cm (반사 상)
  EXPECT_NEAR(signed_edge_distance(kArena, {4.534, 3.0}), -0.10, 1e-9);
  EXPECT_LT(signed_edge_distance(kArena, {5.0, 7.0}), 0.0);
  EXPECT_TRUE(std::isnan(signed_edge_distance({{0, 0}, {1, 0}}, {0.5, 0.0})));  // 꼭짓점 3개 미만
  EXPECT_TRUE(std::isnan(signed_edge_distance(kArena, {std::nan(""), 1.0})));
}

TEST(ReflectionFilter, ConcavePolygon)
{
  // ㄱ 자 (오목): 오른쪽 위 1×1 이 빠짐
  const std::vector<Vec2> l{{0, 0}, {2, 0}, {2, 1}, {1, 1}, {1, 2}, {0, 2}};
  EXPECT_GT(signed_edge_distance(l, {0.5, 1.5}), 0.0);
  EXPECT_NEAR(signed_edge_distance(l, {1.5, 1.5}), -0.5, 1e-9);   // 빠진 칸 가운데
  EXPECT_NEAR(signed_edge_distance(l, {0.97, 1.5}), 0.03, 1e-9);  // 안쪽 변 (1,1)-(1,2) 에서 3 cm 안
}

// 벽 안쪽 3 cm 의 진짜 캔은 남는다 (여유는 바깥쪽)
TEST(ReflectionFilter, RealCanNearWallKept)
{
  SelectCandidate c = cand(1, "can", 0.03, 3.0);
  EXPECT_EQ(reflection_check(c, arena()), DropReason::NONE);
  EXPECT_NEAR(c.edge_dist_m, 0.03, 1e-9);
  // 경계 밖 4 cm (여유 5 cm 안) 도 남김, 6 cm 는 뺌
  EXPECT_EQ(check(cand(2, "can", -0.04, 3.0), arena()), DropReason::NONE);
  EXPECT_EQ(check(cand(3, "can", -0.06, 3.0), arena()), DropReason::OUTSIDE_ARENA);
}

TEST(ReflectionFilter, ReasonsInOrder)
{
  const auto p = arena();
  EXPECT_EQ(check(cand(1, "can", 1.0, 1.0), p), DropReason::NONE);
  EXPECT_EQ(check(cand(1, "can", -0.4, 1.0), p), DropReason::OUTSIDE_ARENA);
  EXPECT_EQ(check(cand(1, "can", 0.02, 1.0), p), DropReason::NONE);  // 벽 안쪽 2 cm 는 진짜 물품
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  EXPECT_EQ(check(cand(1, "can", nan, 1.0), p), DropReason::NO_DEPTH);
  EXPECT_EQ(check(cand(1, "can", 1.0, 1.0, inf), p), DropReason::NO_DEPTH);
  // 깊이가 먼저: 경기장 밖이어도 깊이가 없으면 no_depth
  EXPECT_EQ(check(cand(1, "can", -5.0, 1.0, nan), p), DropReason::NO_DEPTH);
}

TEST(ReflectionFilter, FloorCheckOptional)
{
  auto p = arena();
  const auto high = cand(1, "can", 1.0, 1.0, 0.60);
  EXPECT_EQ(check(high, p), DropReason::NONE);  // 기본은 끔 (받침대 위 물품)
  p.floor_check = true;
  EXPECT_EQ(check(high, p), DropReason::NOT_ON_FLOOR);
  EXPECT_EQ(check(cand(1, "can", 1.0, 1.0, 0.067), p), DropReason::NONE);
  EXPECT_EQ(check(cand(1, "can", 1.0, 1.0, -0.20), p), DropReason::NOT_ON_FLOOR);
  // 경기장 검사가 먼저
  EXPECT_EQ(check(cand(1, "can", -1.0, 1.0, 0.60), p), DropReason::OUTSIDE_ARENA);
}

TEST(ReflectionFilter, DisabledArenaKeepsOutsideButNotNoDepth)
{
  ArenaFilterParams p;
  p.enabled = false;
  EXPECT_EQ(check(cand(1, "can", -3.0, 9.0), p), DropReason::NONE);
  EXPECT_EQ(check(cand(1, "can", std::nan(""), 0.0), p), DropReason::NO_DEPTH);
}

TEST(ReflectionFilter, FilterSplitsKeptAndDropped)
{
  const std::vector<SelectCandidate> in{cand(1, "can", 1.0, 1.0), cand(2, "can", -0.5, 1.0),
    cand(3, "pet", 2.0, 2.0), cand(4, "can", std::nan(""), 1.0)};
  const auto r = filter_candidates(in, arena());
  ASSERT_EQ(r.kept.size(), 2u);
  EXPECT_EQ(r.kept[0].id, 1u);
  EXPECT_EQ(r.kept[1].id, 3u);
  ASSERT_EQ(r.dropped.size(), 2u);
  EXPECT_EQ(r.dropped[0].first.id, 2u);
  EXPECT_STREQ(to_string(r.dropped[0].second), "outside_arena");
  EXPECT_EQ(r.dropped[1].first.id, 4u);
  EXPECT_STREQ(to_string(r.dropped[1].second), "no_depth");
}

TEST(ReflectionFilter, PolygonFromFlat)
{
  std::string why;
  EXPECT_EQ(polygon_from_flat({0, 0, 1, 0, 1, 1}, &why).size(), 3u);
  EXPECT_TRUE(why.empty());
  EXPECT_TRUE(polygon_from_flat({0, 0, 1, 0, 1}, &why).empty());
  EXPECT_TRUE(has(why, "홀수"));
  EXPECT_TRUE(polygon_from_flat({0, 0, 1, 0}, &why).empty());
  EXPECT_TRUE(has(why, "3개"));
  EXPECT_TRUE(polygon_from_flat({}, &why).empty());
  EXPECT_TRUE(polygon_from_flat({0, 0, 1, 0, std::nan(""), 1}, &why).empty());
}

// ---------- 판정 수 세기 (필터를 통과한 후보로) ----------
TEST(CountVerdict, NormalAmbiguousAbsent)
{
  const std::vector<std::string> can{"can"};
  EXPECT_EQ(count_verdict({}, can), Verdict::ABSENT);
  EXPECT_EQ(count_verdict({cand(1, "pet", 1, 1)}, can), Verdict::ABSENT);
  EXPECT_EQ(count_verdict({cand(1, "can", 1, 1), cand(2, "pet", 2, 2)}, can), Verdict::SELECT);
  EXPECT_EQ(count_verdict({cand(1, "can", 1, 1), cand(2, "can", 2, 2)}, can), Verdict::AMBIGUOUS);
  // 전부 수거: 여러 개여도 모호 아님
  EXPECT_EQ(count_verdict({cand(1, "can", 1, 1), cand(2, "pet", 2, 2)}, {}), Verdict::SELECT);
  EXPECT_EQ(count_verdict({}, {}), Verdict::ABSENT);
}

// 반사 장면: 아크릴 벽 앞 캔 1개 + 벽에 비친 상 1개 → 필터 뒤 정상 (반사 때문에 모호로 보류하지 않음)
TEST(CountVerdict, ReflectionSceneStaysNormal)
{
  const std::vector<SelectCandidate> seen{cand(1, "can", 0.20, 3.0), cand(2, "can", -0.20, 3.0)};
  EXPECT_EQ(count_verdict(seen, {"can"}), Verdict::AMBIGUOUS);  // 필터 없이 세면 모호
  const auto r = filter_candidates(seen, arena());
  EXPECT_EQ(count_verdict(r.kept, {"can"}), Verdict::SELECT);
  EXPECT_TRUE(filter_conflict(r, {"can"}, arena()).empty());  // 경계 밖 20 cm 반사는 벽 띠(15 cm) 밖 → 충돌 아님
  ASSERT_EQ(r.dropped.size(), 1u);
  EXPECT_EQ(r.dropped[0].second, DropReason::OUTSIDE_ARENA);
  // VLM 이 남은 1번을 고르면 진행
  const auto d = decide_select("select", 1, r.kept, {"can"}, SelectContext{});
  EXPECT_EQ(d.action, SelectAction::GO);
}

TEST(CountVerdict, ParseVerdict)
{
  EXPECT_EQ(parse_verdict("select"), Verdict::SELECT);
  EXPECT_EQ(parse_verdict("ambiguous"), Verdict::AMBIGUOUS);
  EXPECT_EQ(parse_verdict("absent"), Verdict::ABSENT);
  EXPECT_EQ(parse_verdict("error"), Verdict::ERROR);
  EXPECT_EQ(parse_verdict("SELECT"), Verdict::ERROR);  // vlm_verifier 가 소문자로 정규화해 보낸다
  EXPECT_EQ(parse_verdict(""), Verdict::ERROR);
}

// ---------- VLM 답 → 행동 ----------
TEST(DecideSelect, SelectGoesWithCluster)
{
  const std::vector<SelectCandidate> kept{cand(1, "pet", 1, 1), cand(2, "can", 2, 2)};
  const auto d = decide_select("select", 2, kept, {"can"}, SelectContext{});
  EXPECT_EQ(d.action, SelectAction::GO);
  EXPECT_EQ(d.id, 2);
  EXPECT_EQ(d.cluster, 1u);
  EXPECT_TRUE(d.hold_reason.empty());
}

TEST(DecideSelect, HoldNeverCarriesTarget)
{
  const std::vector<SelectCandidate> kept{cand(1, "can", 1, 1), cand(2, "can", 2, 2)};
  for (const char * v : {"ambiguous", "error", "garbage", ""}) {
    const auto d = decide_select(v, 1, kept, {"can"}, SelectContext{});
    EXPECT_EQ(d.action, SelectAction::HOLD) << v;
    EXPECT_EQ(d.id, -1) << v;
  }
  EXPECT_EQ(decide_select("ambiguous", -1, kept, {"can"}, {}).hold_reason, "ambiguous");
  EXPECT_EQ(decide_select("error", -1, kept, {"can"}, {}).hold_reason, "vlm_error");
  EXPECT_EQ(decide_select("maybe", -1, kept, {"can"}, {}).hold_reason, "vlm_error");
}

TEST(DecideSelect, InvalidIdAndClassMismatchHold)
{
  const std::vector<SelectCandidate> kept{cand(1, "can", 1, 1), cand(2, "pet", 2, 2)};
  EXPECT_EQ(decide_select("select", 3, kept, {"can"}, {}).hold_reason, "invalid_id");
  EXPECT_EQ(decide_select("select", 0, kept, {"can"}, {}).hold_reason, "invalid_id");
  EXPECT_EQ(decide_select("select", -1, kept, {"can"}, {}).hold_reason, "invalid_id");
  EXPECT_EQ(decide_select("select", 1, {}, {"can"}, {}).hold_reason, "invalid_id");  // 후보 없음
  const auto m = decide_select("select", 2, kept, {"can"}, {});
  EXPECT_EQ(m.action, SelectAction::HOLD);
  EXPECT_EQ(m.hold_reason, "class_mismatch");
}

TEST(DecideSelect, DetectorGuard)
{
  const std::vector<SelectCandidate> two{cand(1, "can", 1, 1), cand(2, "can", 2, 2)};
  SelectContext ctx;
  ctx.detector_guard = true;
  EXPECT_EQ(decide_select("select", 1, two, {"can"}, ctx).hold_reason, "detector_disagree");
  ctx.detector_guard = false;  // 끄면 VLM 답대로 (지시가 "왼쪽 캔" 처럼 구분할 때)
  EXPECT_EQ(decide_select("select", 1, two, {"can"}, ctx).action, SelectAction::GO);
  ctx.detector_guard = true;  // 전부 수거는 모호 개념 없음
  EXPECT_EQ(decide_select("select", 2, two, {}, ctx).action, SelectAction::GO);
}

TEST(DecideSelect, AbsentHoldsByDefault)
{
  const std::vector<SelectCandidate> none;
  SelectContext ctx;  // 기본: 최초 판단, 다른 곳으로 가기 허용 안 됨 (test_type 없음·모름과 같음)
  ctx.more_places = true;
  const auto d = decide_select("absent", -1, none, {"can"}, ctx);
  EXPECT_EQ(d.action, SelectAction::HOLD);
  EXPECT_EQ(d.hold_reason, "absent");
  ctx.allow_next_place = true;  // test_type=full + stations 일 때만
  EXPECT_EQ(decide_select("absent", -1, none, {"can"}, ctx).action, SelectAction::NEXT_PLACE);
  ctx.more_places = false;  // 남은 받침대 없음 → 최초 판단이면 보류
  EXPECT_EQ(decide_select("absent", -1, none, {"can"}, ctx).hold_reason, "absent");
  ctx = SelectContext{};
  ctx.first_selection = false;  // 이미 하나를 수거한 뒤의 부재 = 남은 대상 없음
  EXPECT_EQ(decide_select("absent", -1, none, {"can"}, ctx).action, SelectAction::DONE);
}

TEST(DecideSelect, UnmarkedHoldsFilterConflict)
{
  const std::vector<SelectCandidate> kept{cand(1, "can", 1, 1)};
  const auto d = decide_select("unmarked", -1, kept, {"can"}, {});
  EXPECT_EQ(d.action, SelectAction::HOLD);
  EXPECT_EQ(d.hold_reason, "filter_conflict");
  EXPECT_EQ(parse_verdict("unmarked"), Verdict::UNMARKED);
}

// 요청 종류 후보가 벽 띠에서 빠졌는데 VLM 이 남은 후보를 select → 그래도 보류
TEST(DecideSelect, FilterConflictOverridesSelect)
{
  const auto p = arena();  // margin 0.05, band 0.15
  const std::vector<SelectCandidate> seen{cand(1, "can", 1.0, 3.0), cand(2, "can", -0.10, 3.0)};
  const auto f = filter_candidates(seen, p);
  ASSERT_EQ(f.dropped.size(), 1u);
  const std::string why = filter_conflict(f, {"can"}, p);
  EXPECT_FALSE(why.empty());
  SelectContext ctx;
  ctx.filter_conflict = why;
  const auto d = decide_select("select", 1, f.kept, {"can"}, ctx);
  EXPECT_EQ(d.action, SelectAction::HOLD);
  EXPECT_EQ(d.hold_reason, "filter_conflict");
  // 띠 밖 (−0.30 m) 반사는 충돌 아님, 다른 종류도 충돌 아님
  EXPECT_TRUE(filter_conflict(filter_candidates({cand(1, "can", -0.30, 3.0)}, p), {"can"}, p).empty());
  EXPECT_TRUE(filter_conflict(filter_candidates({cand(1, "pet", -0.10, 3.0)}, p), {"can"}, p).empty());
  EXPECT_FALSE(filter_conflict(filter_candidates({cand(1, "pet", -0.10, 3.0)}, p), {}, p).empty());  // 전부 수거
}

TEST(DecideSelect, EvalCannotWeakenFilter)
{
  EXPECT_TRUE(eval_select_violation("practice", false, false).empty());
  EXPECT_TRUE(eval_select_violation("eval", true, true).empty());
  EXPECT_TRUE(has(eval_select_violation("eval", false, true), "arena.enabled"));
  EXPECT_TRUE(has(eval_select_violation("eval", true, false), "detector_guard"));
}

TEST(DecideSelect, VlmUnitTestTypes)
{
  EXPECT_TRUE(is_vlm_unit_test("unit_vlm"));
  EXPECT_TRUE(is_vlm_unit_test("unit_vlm_absent"));
  EXPECT_FALSE(is_vlm_unit_test("unit_vla"));
  EXPECT_FALSE(is_vlm_unit_test("full"));
  EXPECT_FALSE(is_vlm_unit_test(""));
}

TEST(DecideSelect, EvalForcesSelection)
{
  EXPECT_TRUE(vlm_select_required(false, "eval"));
  EXPECT_TRUE(vlm_select_required(true, "eval"));
  EXPECT_TRUE(vlm_select_required(true, "practice"));
  EXPECT_FALSE(vlm_select_required(false, "practice"));
}

TEST(SelectRecordJson, HasDecisionAndDrops)
{
  SelectRecord r;
  r.run_id = "20261202-141503-eval-1";
  r.frame = "map";
  r.requested = {"can"};
  r.instruction = "캔 \"하나\" 수거";
  r.kept = {cand(1, "can", 1, 1)};
  r.dropped = {{cand(2, "can", -0.4, 1), DropReason::OUTSIDE_ARENA}, {cand(3, "pet", std::nan(""), 0), DropReason::NO_DEPTH}};
  r.count = Verdict::SELECT;
  r.vlm_verdict = "ambiguous";
  r.raw_output = "{\"verdict\":\"ambiguous\"}";
  r.decision = decide_select("ambiguous", -1, r.kept, r.requested, {});
  const std::string j = to_json(r);
  EXPECT_TRUE(has(j, "\"type\":\"vlm_select\""));
  EXPECT_TRUE(has(j, "\"final_action\":\"hold\""));
  EXPECT_FALSE(has(j, "\"verdict\":"));  // 뜻이 둘인 verdict 는 없다 (vlm_verdict · final_action)
  EXPECT_TRUE(has(j, "\"vlm_verdict\":\"ambiguous\""));
  EXPECT_TRUE(has(j, "\"hold_reason\":\"ambiguous\""));
  EXPECT_TRUE(has(j, "\"reason\":\"outside_arena\""));
  EXPECT_TRUE(has(j, "\"reason\":\"no_depth\""));
  EXPECT_TRUE(has(j, "\"x\":null"));  // NaN 은 JSON null
  EXPECT_TRUE(has(j, "\\\"하나\\\""));
  EXPECT_TRUE(has(j, "\"raw_output\":\"{\\\"verdict\\\":\\\"ambiguous\\\"}\""));
  EXPECT_TRUE(has(j, "\"detector_count_verdict\":\"select\""));
  // tools/metrics 필드
  EXPECT_TRUE(has(j, "\"candidates_in\":3"));
  EXPECT_TRUE(has(j, "\"candidates_kept\":1"));
}

// ---------- 재계산 도구(vlm_recompute)와 mission 이 같이 쓰는 함수 ----------
TEST(SelectConflict, NoDepthNeedsRequestedAndFrames)
{
  const std::vector<std::pair<std::string, unsigned>> nd{{"can", 2}, {"pet", 3}};
  EXPECT_EQ(no_depth_conflict(nd, {"can"}, 3), "");              // 2 프레임 < 3
  EXPECT_TRUE(has(no_depth_conflict(nd, {"pet"}, 3), "pet"));
  EXPECT_TRUE(has(no_depth_conflict(nd, {}, 3), "pet"));          // 전부 수거
  EXPECT_TRUE(has(no_depth_conflict(nd, {"can"}, 2), "can"));
  // 벽 띠 충돌이 먼저
  FilterResult f;
  SelectCandidate c = cand(2, "can", -0.10, 3.0);
  c.edge_dist_m = -0.10;
  f.dropped.emplace_back(c, DropReason::OUTSIDE_ARENA);
  EXPECT_TRUE(has(select_conflict(f, nd, {"can", "pet"}, arena(), 3), "벽 띠"));
  EXPECT_TRUE(has(select_conflict(FilterResult{}, nd, {"can", "pet"}, arena(), 3), "3D 위치 없이"));
}

TEST(SelectConflict, RobotInsideArena)
{
  double e = 0.0;
  EXPECT_TRUE(robot_inside_arena(arena(), {2.0, 3.0}, &e));
  EXPECT_NEAR(e, 2.0, 1e-9);
  EXPECT_FALSE(robot_inside_arena(arena(), {-0.2, 3.0}, &e));
  EXPECT_FALSE(robot_inside_arena(ArenaFilterParams{}, {2.0, 3.0}));  // 다각형 없음 (NaN) → 밖으로 본다
}

TEST(DecideSelect, RequireMarked)
{
  const std::vector<SelectCandidate> kept{cand(1, "can", 1, 1)};
  const auto go = decide_select("select", 1, kept, {"can"}, {});
  ASSERT_EQ(go.action, SelectAction::GO);
  EXPECT_EQ(require_marked(go, 1, {1}).action, SelectAction::GO);
  const auto h = require_marked(go, 1, {2});
  EXPECT_EQ(h.action, SelectAction::HOLD);
  EXPECT_EQ(h.hold_reason, "invalid_id");
  EXPECT_EQ(h.id, -1);
  const auto amb = decide_select("ambiguous", -1, kept, {"can"}, {});
  EXPECT_EQ(require_marked(amb, -1, {}).hold_reason, "ambiguous");  // GO 가 아니면 그대로
}

TEST(SelectRecordJson, HasRecomputeInputs)
{
  SelectRecord r;
  r.arena = arena();
  r.arena.polygon = {{0.0, 0.0}, {4.434, 0.0}, {4.434, 6.334}};
  r.no_depth_hold_frames = 3;
  r.robot_x = 1.5;
  r.robot_y = 2.0;
  const std::string j = to_json(r);
  EXPECT_TRUE(has(j, "\"no_depth_hold_frames\":3"));
  EXPECT_TRUE(has(j, "\"enabled\":true"));
  EXPECT_TRUE(has(j, "\"polygon\":[0,0,4.4340000000000002,0,4.4340000000000002,6.3339999999999996]"));
  EXPECT_TRUE(has(j, "\"floor_check\":false"));
  EXPECT_TRUE(has(j, "\"robot_xy\":[1.5000,2.0000]"));
  r.robot_x = r.robot_y = kNoEdge;
  EXPECT_TRUE(has(to_json(r), "\"robot_xy\":[null,null]"));
}

TEST(EvalHeartbeat, RealEvalNeedsGateHeartbeat)
{
  using recycle_mission::eval_heartbeat_violation;
  // 시뮬레이션·연습은 검사 안 함
  EXPECT_EQ(eval_heartbeat_violation("eval", true, false, false, true), "");
  EXPECT_EQ(eval_heartbeat_violation("practice", false, true, false, true), "");
  // 실물 평가: Gate 상태 없음 / heartbeat 안 요구 / 미션이 안 보냄 → 거부
  EXPECT_NE(eval_heartbeat_violation("eval", false, false, true, true).find("/safety/status"), std::string::npos);
  EXPECT_NE(eval_heartbeat_violation("eval", false, true, false, true).find("require_heartbeat"), std::string::npos);
  EXPECT_NE(eval_heartbeat_violation("eval", false, true, true, false).find("publish_heartbeat"), std::string::npos);
  EXPECT_EQ(eval_heartbeat_violation("eval", false, true, true, true), "");
}

// VLM 대상 선택 (SelectTarget) 의 순수 로직 (ROS 의존 없음, gtest 대상).
//   1) 아크릴 벽 반사 필터: 경기장 다각형 밖으로 margin 보다 멀리 · 깊이 없음 · (선택) 바닥 높이 아님 → 번호 상자 후보에서 뺀다
//   2) 판단은 VLM 이 한다. 필터는 번호 상자를 그릴 후보만 줄이고, 탐지기 수는 보류 쪽으로만 쓴다
//      (detector_guard · filter_conflict). 탐지기 수 때문에 이동하는 경우는 없다.
//   3) VLM 답 → 행동 (GO = 그 후보로 진행 / HOLD = 이동·팔 차단 / NEXT_PLACE = 다른 받침대 관측 / DONE = 더 없음)
// docs/mission_spec_v1.md 9절, project3overview ④. "답이 이상하니 그냥 간다" 는 없다.
#pragma once

#include <cstdint>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include "recycle_mission/mission_logic.hpp"

namespace recycle_mission
{

// ---------- 반사 필터 ----------
struct ArenaFilterParams
{
  bool enabled = true;           // false 면 경기장 다각형 검사를 하지 않는다 (깊이 검사는 항상)
  std::vector<Vec2> polygon;     // 경기장 안쪽 경계 (map). [임시값] SLAM 지도로 바꿀 예정
  // 다각형 밖으로 이 거리보다 멀면 뺀다 (여유는 바깥쪽으로). 벽 바로 안쪽의 진짜 물품은 남긴다.
  double margin_m = 0.05;
  // 요청 종류 후보가 벽 띠 (밖으로 margin_m 초과 ~ conflict_band_m 이내) 에서 빠졌으면 보류 (filter_conflict):
  // 진짜 물품을 반사로 잘못 뺐을 수 있다.
  double conflict_band_m = 0.15;
  bool floor_check = false;      // true 면 물체 중심 높이 z 가 [min_z_m, max_z_m] 밖이면 뺀다 (바닥에 놓인 물품만)
  double min_z_m = -0.05;
  double max_z_m = 0.20;
};

constexpr double kNoEdge = std::numeric_limits<double>::quiet_NaN();

struct SelectCandidate
{
  uint32_t id = 0;               // 1 부터 (영상에 그릴 번호)
  std::string cls;
  double score = 0.0;
  std::size_t observations = 0;
  double x = 0.0, y = 0.0, z = 0.0;  // ArenaFilterParams.polygon 과 같은 좌표계 (map)
  int u_min = -1, v_min = -1, u_max = -1, v_max = -1;  // 영상 상자 (모르면 -1)
  std::size_t cluster = 0;       // mission 의 ObservationMerger 묶음 index
  double edge_dist_m = kNoEdge;  // 경기장 경계까지 부호 거리 (+ 안, − 밖). 검사 안 했으면 NaN
};

enum class DropReason { NONE, NO_DEPTH, OUTSIDE_ARENA, NOT_ON_FLOOR };
const char * to_string(DropReason r);  // "" | no_depth | outside_arena | not_on_floor

// 점에서 다각형 경계까지 부호 거리 [m]: 안이면 +, 밖이면 −. 꼭짓점 3개 미만·유한하지 않은 점이면 NaN.
double signed_edge_distance(const std::vector<Vec2> & polygon, const Vec2 & p);
// 후보 하나 검사 (c.edge_dist_m 를 채운다). 순서: 깊이(좌표가 유한하지 않음) → 경기장 밖 → 바닥 높이
DropReason reflection_check(SelectCandidate & c, const ArenaFilterParams & p);

struct FilterResult
{
  std::vector<SelectCandidate> kept;
  std::vector<std::pair<SelectCandidate, DropReason>> dropped;
};
FilterResult filter_candidates(const std::vector<SelectCandidate> & in, const ArenaFilterParams & p);

// 필터가 진짜 물품을 뺐을 수 있나: 요청 종류(비면 전부) 후보가 outside_arena 로 빠졌고 경계 밖 거리가
// conflict_band_m 이내이면 그 사유 문자열, 아니면 "".
std::string filter_conflict(const FilterResult & f, const std::vector<std::string> & requested,
  const ArenaFilterParams & p);
// 깊이 없는 요청 종류(비면 전부) 탐지가 hold_frames 프레임 이상이면 사유 문자열 (투명 페트 등), 아니면 "".
// frames = 종류별 3D 위치 없는 탐지가 있던 프레임 수 (종류 이름순).
std::string no_depth_conflict(const std::vector<std::pair<std::string, unsigned>> & frames,
  const std::vector<std::string> & requested, unsigned hold_frames);
// 필터 충돌 전체 (filter_conflict 먼저, 없으면 no_depth_conflict). 비어 있지 않으면 SelectContext.filter_conflict.
std::string select_conflict(const FilterResult & f, const std::vector<std::pair<std::string, unsigned>> & no_depth,
  const std::vector<std::string> & requested, const ArenaFilterParams & p, unsigned hold_frames);
// 로봇 위치가 경기장 다각형 안(경계 포함)인가. edge 에 부호 거리를 남긴다. false 면 arena_map_mismatch 보류.
bool robot_inside_arena(const ArenaFilterParams & p, const Vec2 & robot, double * edge = nullptr);

// [x0, y0, x1, y1, ...] → 꼭짓점. 개수가 홀수거나 3점 미만이면 why 에 사유, 빈 벡터.
std::vector<Vec2> polygon_from_flat(const std::vector<double> & flat, std::string * why = nullptr);

// ---------- 판정 ----------
// UNMARKED = 지시에 맞는 진짜 물품이 보이지만 번호 상자가 없음 (필터·탐지가 놓침) → 보류
enum class Verdict { SELECT, AMBIGUOUS, ABSENT, UNMARKED, ERROR };
const char * to_string(Verdict v);  // select | ambiguous | absent | unmarked | error
Verdict parse_verdict(const std::string & s);  // 모르는 값은 ERROR

// 탐지기 기준 수 (기록·보류 쪽 검사용). 필터 통과 후보 중 요청 종류 수 (requested 가 비면 전부) —
// 0 → ABSENT, 1 → SELECT, 2 이상 → AMBIGUOUS. requested 가 비면 (전부 수거) 여러 개도 모호가 아니다.
std::size_t count_requested(const std::vector<SelectCandidate> & kept, const std::vector<std::string> & requested);
Verdict count_verdict(const std::vector<SelectCandidate> & kept, const std::vector<std::string> & requested);

enum class SelectAction { GO, HOLD, NEXT_PLACE, DONE };
const char * to_string(SelectAction a);  // go | hold | next_place | done

struct SelectContext
{
  // 이 회차에서 아직 대상을 수거(VERIFY 성공)한 적 없음. 이때의 부재는 항상 보류 (또는 아래 NEXT_PLACE)
  bool first_selection = true;
  bool more_places = false;      // stations: 아직 안 본 받침대가 있음
  // 부재일 때 다른 받침대로 가도 되나: test_type 이 정확히 full 이고 stations 모드일 때만 (mission 이 정함).
  // 그 밖 (unit_vlm*, 빈 값, 모르는 값) 은 그 자리에서 보류.
  bool allow_next_place = false;
  bool detector_guard = true;    // VLM 이 select 해도 탐지기 수가 1 이 아니면 보류 (요청 종류가 있을 때만)
  std::string filter_conflict;   // 비어 있지 않으면 VLM 답과 관계없이 HOLD(filter_conflict)
};

struct SelectDecision
{
  SelectAction action = SelectAction::HOLD;
  int id = -1;                   // GO 일 때 후보 id
  std::size_t cluster = 0;       // GO 일 때 묶음 index
  // HOLD: ambiguous | absent | vlm_error | invalid_id | class_mismatch | detector_disagree | filter_conflict
  //       | arena_map_mismatch
  std::string hold_reason;
  std::string detail;            // 사람이 읽는 설명
};

// VLM 답 (verdict 문자열·고른 id) → 행동.
//   ctx.filter_conflict 있음 → HOLD(filter_conflict) (VLM 답과 무관)
//   error·모르는 값 → HOLD(vlm_error) / unmarked → HOLD(filter_conflict)
//   select: id 가 후보에 없음 → HOLD(invalid_id) / 요청 종류 아님 → HOLD(class_mismatch)
//           / detector_guard 이고 요청 종류 수가 1 이 아님 → HOLD(detector_disagree) / 그 밖 → GO
//   ambiguous → HOLD(ambiguous)
//   absent: allow_next_place && more_places → NEXT_PLACE / first_selection → HOLD(absent) / 그 밖 → DONE
SelectDecision decide_select(const std::string & vlm_verdict, int selected_id,
  const std::vector<SelectCandidate> & kept, const std::vector<std::string> & requested, const SelectContext & ctx);
// GO 인데 고른 번호가 영상에 그린 번호(marked_ids) 가 아니면 HOLD(invalid_id) — 모델이 본 적 없는 후보.
// 그 밖은 d 그대로. decide_select 다음에 부른다 (mission·재계산 도구가 같이 씀).
SelectDecision require_marked(const SelectDecision & d, int selected_id, const std::vector<uint32_t> & marked_ids);

// VLM 선택 단계를 켜는가. 평가 회차(run_kind=eval)는 파라미터와 관계없이 켠다 (eval 에서 끌 수 없음).
bool vlm_select_required(bool enabled_param, const std::string & run_kind);
// 평가 회차에서 필터를 약하게 한 설정이면 사유 (회차 시작 거부), 아니면 "".
std::string eval_select_violation(const std::string & run_kind, bool arena_enabled, bool detector_guard);
// 실물(use_sim_time=false) 평가 회차는 Safety Gate 가 heartbeat 를 요구해야 한다 (미션·통신이 죽으면 정지).
// gate_status = 최근 /safety/status 를 받았나, heartbeat_required = 그 값, publish_heartbeat = 미션이 보내나.
// 시뮬레이션·연습 회차는 "" (연습은 경고만 — 호출 쪽). 위반이면 사유
std::string eval_heartbeat_violation(const std::string & run_kind, bool sim, bool gate_status, bool heartbeat_required,
  bool publish_heartbeat);
// test_type 이 VLM 단위 시험인가 (unit_vlm, unit_vlm_normal, unit_vlm_ambiguous, unit_vlm_absent)
bool is_vlm_unit_test(const std::string & test_type);

// 기록 한 줄 {"type":"vlm_select",...} (mission.jsonl · /mission/run_log). 채점·재계산은 이 기록을 쓴다.
struct SelectRecord
{
  std::string run_id;
  std::string test_type;
  double t = 0.0;
  double capture_stamp = 0.0;    // 후보·영상의 촬영 시각 [s]
  std::string frame;
  std::vector<std::string> requested;
  std::string instruction;
  std::vector<SelectCandidate> kept;
  std::vector<std::pair<SelectCandidate, DropReason>> dropped;
  std::vector<std::pair<std::string, unsigned>> no_depth_frames;  // 종류별 3D 위치 없는 탐지가 있던 프레임 수
  Verdict count = Verdict::ERROR;
  // 반사 필터 설정 (재계산 입력: 다각형·여유·바닥 검사 전부. 실행 중 ros2 param set 으로 바꿔도 기록값이 실행 당시 값)
  ArenaFilterParams arena;
  unsigned no_depth_hold_frames = 0;
  std::string polygon_sha256;
  bool robot_in_arena = true;
  double robot_x = kNoEdge, robot_y = kNoEdge;  // 촬영 시각 로봇 위치 (map, 반사 필터를 켰을 때만. 모르면 NaN)
  double robot_edge_dist_m = kNoEdge;
  std::string vlm_verdict;       // VLM 자신의 답 (select | ambiguous | absent | unmarked | error)
  int vlm_id = -1;
  std::string vlm_reason;
  std::string raw_output;
  std::string model, model_digest, prompt_sha256, image_sha256, request_options;  // request_options = JSON 문자열
  double latency_s = 0.0;
  std::vector<uint32_t> marked_ids, not_in_view_ids;
  std::string image_path;
  SelectDecision decision;       // final_action · hold_reason
  SelectContext ctx;
};
std::string to_json(const SelectRecord & r);

}  // namespace recycle_mission

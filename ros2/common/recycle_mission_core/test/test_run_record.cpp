// 회차 기록 (run_record) · 사이클 기록 JSON 검사 (ROS 없음).
#include <gtest/gtest.h>

#include <cstdlib>
#include <ctime>
#include <regex>
#include <string>
#include <utility>

#include "recycle_mission_core/record/cycle_log.hpp"
#include "recycle_mission_core/record/run_record.hpp"

using namespace recycle_mission;

namespace
{
std::time_t local_time(int y, int mo, int d, int h, int mi, int s)
{
  std::tm tm{};
  tm.tm_year = y - 1900;
  tm.tm_mon = mo - 1;
  tm.tm_mday = d;
  tm.tm_hour = h;
  tm.tm_min = mi;
  tm.tm_sec = s;
  tm.tm_isdst = -1;
  return std::mktime(&tm);
}
bool has(const std::string & s, const std::string & part) { return s.find(part) != std::string::npos; }
// 집계: 성공, 실패(관측 못 함 포함), 관측 못 함, 남긴 대상, 허용 재시도
RunTally tally(unsigned ok, unsigned fail, unsigned unobserved = 0, unsigned remaining = 0, unsigned allowed = 0)
{
  RunTally t;
  t.succeeded = ok;
  t.failed = fail;
  t.unconfirmed = unobserved;
  t.remaining = remaining;
  t.allowed_retries = allowed;
  return t;
}
std::size_t count(const std::string & s, const std::string & part)
{
  std::size_t n = 0;
  for (auto i = s.find(part); i != std::string::npos; i = s.find(part, i + 1)) {
    ++n;
  }
  return n;
}
}  // namespace

TEST(RunRecord, RunIdFormat)
{
  const std::time_t t = local_time(2026, 12, 2, 14, 15, 3);
  EXPECT_EQ(make_run_id(t, "eval", 3), "20261202-141503-eval-3");
  EXPECT_EQ(make_run_id(t, "practice", 12), "20261202-141503-practice-12");
  EXPECT_TRUE(std::regex_match(make_run_id(std::time(nullptr), "eval", 1),
    std::regex(R"(\d{8}-\d{6}-eval-1)")));
}

TEST(RunRecord, RunIdsDifferWithinSameSecond)
{
  RunRecorder r;
  const std::time_t t = local_time(2026, 12, 2, 9, 0, 0);
  const std::string a = r.begin(RunMeta{}, Instruction{}, 1.0, t);
  r.end(Outcome::SUCCESS, "", "", 2.0, t, 1, 1, 0);
  const std::string b = r.begin(RunMeta{}, Instruction{}, 3.0, t);
  EXPECT_NE(a, b);
  EXPECT_EQ(a, "20261202-090000-practice-1");
  EXPECT_EQ(b, "20261202-090000-practice-2");
}

TEST(RunRecord, OutcomeStrings)
{
  EXPECT_STREQ(to_string(Outcome::SUCCESS), "success");
  EXPECT_STREQ(to_string(Outcome::FAIL), "fail");
  EXPECT_STREQ(to_string(Outcome::UNCONFIRMED), "unconfirmed");
  EXPECT_STREQ(to_string(Outcome::NO_TARGET), "no_target");
  EXPECT_STREQ(to_string(Outcome::ABORTED), "aborted");
  EXPECT_STREQ(to_string(Outcome::HOLD), "hold");
  EXPECT_STREQ(to_string(Outcome::CYCLE_LIMIT), "cycle_limit");
}

TEST(RunRecord, DecideOutcome)
{
  // 성공: 더 찾을 대상이 없음(DONE) + 남긴 대상 0 + 실패 0 + 관측 못 함 0
  EXPECT_EQ(decide_outcome(RunEnd::DONE, tally(2, 0, 0, 0)), Outcome::SUCCESS);
  // 대상이 남아 있으면 (재시도 한도·갈 수 없음) 성공이 있어도 실패
  EXPECT_EQ(decide_outcome(RunEnd::DONE, tally(2, 0, 0, 1)), Outcome::FAIL);
  // 실패가 한 번이라도 있으면 (허용 재시도 0) 실패. 명세서가 1회 허용하면 성공
  EXPECT_EQ(decide_outcome(RunEnd::DONE, tally(1, 1)), Outcome::FAIL);
  EXPECT_EQ(decide_outcome(RunEnd::DONE, tally(1, 1, 0, 0, 1)), Outcome::SUCCESS);
  EXPECT_EQ(decide_outcome(RunEnd::DONE, tally(1, 3, 0, 1)), Outcome::FAIL);
  // 아무것도 못 찾음 (성공·실패 0) → no_target. 미확인이 아니다
  EXPECT_EQ(decide_outcome(RunEnd::DONE, tally(0, 0)), Outcome::NO_TARGET);
  // 성공 0 에 실패만 → 실패
  EXPECT_EQ(decide_outcome(RunEnd::DONE, tally(0, 2, 0, 0, 5)), Outcome::FAIL);
  // 미확인 = 최종 관측을 못 함 (VERIFY 프레임 부족). 그 밖 실패가 없을 때만
  EXPECT_EQ(decide_outcome(RunEnd::DONE, tally(1, 1, 1)), Outcome::UNCONFIRMED);
  EXPECT_EQ(decide_outcome(RunEnd::DONE, tally(0, 1, 1)), Outcome::UNCONFIRMED);
  EXPECT_EQ(decide_outcome(RunEnd::DONE, tally(1, 2, 1)), Outcome::FAIL);  // 관측 못 함 1 + 진짜 실패 1
  // 사람 정지 → aborted, 자율 실패로 스스로 멈춤 → fail, 복구 실패 → fail
  EXPECT_EQ(decide_outcome(RunEnd::ABORTED, tally(3, 0)), Outcome::ABORTED);
  EXPECT_EQ(decide_outcome(RunEnd::FAILED, tally(3, 0)), Outcome::FAIL);
  EXPECT_EQ(decide_outcome(RunEnd::RECOVER_FAILED, tally(1, 1)), Outcome::FAIL);
}

TEST(RunRecord, MetaValidation)
{
  RunMeta m;
  EXPECT_EQ(check_run_meta(m), "");
  m.run_kind = "evaluation";
  EXPECT_NE(check_run_meta(m), "");
  m = RunMeta{};
  m.test_type = "unit_vlm";
  EXPECT_EQ(check_run_meta(m), "");
  m.test_type = "unit_";
  EXPECT_NE(check_run_meta(m), "");
  m.test_type = "unit vlm";
  EXPECT_NE(check_run_meta(m), "");
  m = RunMeta{};
  m.env = "isaac";
  EXPECT_NE(check_run_meta(m), "");
  m = RunMeta{};
  m.mission_version = "";
  EXPECT_NE(check_run_meta(m), "");
  // 시뮬레이션 영상을 실물로, 실물 카메라를 시뮬레이션으로 적지 못하게
  m = RunMeta{};
  m.input_source = "sim_camera";
  EXPECT_NE(check_run_meta(m), "");
  m.env = "sim";
  EXPECT_EQ(check_run_meta(m), "");
  m.input_source = "live_camera";
  EXPECT_NE(check_run_meta(m), "");
  m = RunMeta{};
  m.env = "offline";
  m.input_source = "recorded";
  EXPECT_EQ(check_run_meta(m), "");
}

TEST(RunRecord, InterventionMakesRunNonAutonomous)
{
  RunRecorder r;
  EXPECT_FALSE(r.add_intervention(Intervention{}));  // 회차 없음
  RunMeta m;
  m.run_kind = "eval";
  r.begin(m, Instruction{"페트병 수거해", "{\"action\":\"collect\"}", "/mission/collect", {"pet"}, {}, 0.5}, 1.0,
    std::time(nullptr));
  EXPECT_TRUE(r.active());
  EXPECT_EQ(r.outcome_str(), "");
  EXPECT_TRUE(r.add_intervention(Intervention{5.0, "2026-12-02T10:00:00+0900", "reposition_object", "병이 넘어짐",
    "PICK"}));
  r.end(Outcome::SUCCESS, "PICK", "", 9.0, std::time(nullptr), 1, 1, 0);
  EXPECT_FALSE(r.active());
  EXPECT_EQ(r.outcome_str(), "success");
  EXPECT_FALSE(r.autonomous());
  EXPECT_FALSE(r.autonomous_success());  // 개입 회차는 자율 성공 수에 넣지 않는다
  EXPECT_FALSE(r.add_intervention(Intervention{}));  // 끝난 회차에는 더하지 않음
  EXPECT_FALSE(r.end(Outcome::FAIL, "", "", 10.0, std::time(nullptr), 0, 0, 0));  // 두 번 닫지 않음
  EXPECT_EQ(r.outcome_str(), "success");

  const std::string j = r.end_json();
  EXPECT_TRUE(has(j, "\"type\":\"run_end\""));
  EXPECT_TRUE(has(j, "\"run_id\":\"" + r.run_id() + "\""));
  EXPECT_TRUE(has(j, "\"run_kind\":\"eval\""));
  EXPECT_TRUE(has(j, "\"test_type\":\"full\""));
  EXPECT_TRUE(has(j, "\"env\":\"real\""));
  EXPECT_TRUE(has(j, "\"mission_version\":\"v1\""));
  EXPECT_TRUE(has(j, "\"input_source\":\"live_camera\""));
  EXPECT_TRUE(has(j, "\"instruction_text\":\"페트병 수거해\""));
  EXPECT_TRUE(has(j, "\"outcome\":\"success\""));
  EXPECT_TRUE(has(j, "\"fail_stage\":\"\""));  // 성공이면 실패 단계 없음
  EXPECT_TRUE(has(j, "\"autonomous\":false"));
  EXPECT_TRUE(has(j, "\"autonomous_success\":false"));
  EXPECT_TRUE(has(j, "\"kind\":\"reposition_object\""));
  EXPECT_TRUE(has(j, "\"reason\":\"병이 넘어짐\""));
  EXPECT_TRUE(has(j, "\"duration_s\":8.000"));
  EXPECT_TRUE(has(j, "\"wall_start\":\""));
  EXPECT_TRUE(has(j, "\"wall_end\":\""));
}

TEST(RunRecord, FailStageAndJsonEscape)
{
  RunRecorder r;
  r.begin(RunMeta{}, Instruction{"\"캔\" 치워\n", "", "/mission/collect", {"can"}, {"Space2"}, 0.0}, 0.0,
    std::time(nullptr));
  const std::string ins = r.instruction_json();
  EXPECT_TRUE(has(ins, "\"text\":\"\\\"캔\\\" 치워\\n\""));
  EXPECT_TRUE(has(ins, "\"classes\":[\"can\"]"));
  EXPECT_TRUE(has(ins, "\"stations\":[\"Space2\"]"));
  EXPECT_TRUE(has(ins, "\"source\":\"/mission/collect\""));
  EXPECT_TRUE(has(r.start_json(), "\"type\":\"run_start\""));
  r.end(Outcome::ABORTED, "TO_BIN", "E-stop 수신", 3.0, std::time(nullptr), 1, 0, 1);
  const std::string j = r.end_json();
  EXPECT_TRUE(has(j, "\"outcome\":\"aborted\""));
  EXPECT_TRUE(has(j, "\"fail_stage\":\"TO_BIN\""));
  EXPECT_TRUE(has(j, "\"autonomous\":true"));
  EXPECT_TRUE(has(j, "\"autonomous_success\":false"));
  EXPECT_TRUE(has(j, "\"interventions\":[]"));
}

TEST(RunRecord, InterventionKinds)
{
  EXPECT_EQ(check_intervention_kind("reinstruct"), "");
  EXPECT_EQ(check_intervention_kind("manual_drive"), "");
  EXPECT_NE(check_intervention_kind(""), "");
  EXPECT_NE(check_intervention_kind("oops"), "");
}

TEST(CycleLog, CycleJsonHasRunId)
{
  CycleRecord c;
  c.run_id = "20261202-141503-eval-3";
  c.cycle = 2;
  c.cls = "pet";
  c.success = true;
  c.stages.push_back(StageRecord{"PICK", 1.0, 2.5, "ok", "", ""});
  const std::string j = to_json(c);
  EXPECT_EQ(j.rfind("{\"type\":\"cycle\",\"run_id\":\"20261202-141503-eval-3\",\"cycle\":2,", 0), 0u);
  EXPECT_TRUE(has(j, "\"result\":\"success\""));
  EXPECT_TRUE(has(j, "\"duration_s\":1.500"));
}

TEST(RunRecord, CycleLimitIsNotSuccess)
{
  // max_cycles 에 닿아 끝난 회차는 모두 성공했어도 success 가 아니다 (남은 목표가 있을 수 있음)
  EXPECT_EQ(decide_outcome(RunEnd::CYCLE_LIMIT, tally(3, 0)), Outcome::CYCLE_LIMIT);
  EXPECT_EQ(decide_outcome(RunEnd::CYCLE_LIMIT, tally(0, 0)), Outcome::CYCLE_LIMIT);
  // 한도로 끝났는데 물품이 남아 있음 → 성공 아님 (fail)
  EXPECT_EQ(decide_outcome(RunEnd::CYCLE_LIMIT, tally(2, 0, 0, 1)), Outcome::FAIL);
  EXPECT_EQ(decide_outcome(RunEnd::CYCLE_LIMIT, tally(2, 3, 0, 1)), Outcome::FAIL);
  EXPECT_NE(decide_outcome(RunEnd::CYCLE_LIMIT, tally(5, 0, 0, 3)), Outcome::SUCCESS);
  RunRecorder r;
  r.begin(RunMeta{}, Instruction{}, 0.0, std::time(nullptr));
  r.end(decide_outcome(RunEnd::CYCLE_LIMIT, tally(1, 0)), "", "사이클 한도", 1.0, std::time(nullptr), 1, 1, 0);
  EXPECT_FALSE(r.autonomous_success());
  EXPECT_TRUE(has(r.end_json(), "\"outcome\":\"cycle_limit\""));
}

TEST(RunRecord, VlmHoldIsHold)
{
  // VLM 이 대상 선택에서 보류 (모호·부재) → hold, 성공 아님
  EXPECT_EQ(decide_outcome(RunEnd::HELD, tally(0, 0)), Outcome::HOLD);
  EXPECT_EQ(decide_outcome(RunEnd::HELD, tally(2, 1)), Outcome::HOLD);
  RunRecorder r;
  r.begin(RunMeta{}, Instruction{"캔 치워", "", "/mission/collect", {"can"}, {}, 0.0}, 0.0, std::time(nullptr));
  r.end(decide_outcome(RunEnd::HELD, tally(0, 0)), "SEARCH", "보류: 모호 (캔 2개)", 2.0, std::time(nullptr), 0, 0, 0);
  EXPECT_TRUE(has(r.end_json(), "\"outcome\":\"hold\""));
  EXPECT_FALSE(r.autonomous_success());
}

TEST(RunRecord, VlmVerifyMismatchIsFailWithCause)
{
  // 대상 지정 수거에서 재관측 뒤 VLM 확인 불일치로 멈춤 = 자율 확인 실패 → fail (aborted·hold 아님), 원인 남김
  EXPECT_EQ(decide_outcome(RunEnd::FAILED, tally(0, 1)), Outcome::FAIL);
  RunRecorder r;
  r.begin(RunMeta{}, Instruction{"캔 치워", "", "/mission/collect", {"can"}, {}, 0.0}, 0.0, std::time(nullptr));
  r.end(decide_outcome(RunEnd::FAILED, tally(0, 1)), "REOBSERVE", "확인 실패: 요청 can, VLM 답 pet", 2.0,
    std::time(nullptr), 1, 0, 1);
  const std::string j = r.end_json();
  EXPECT_TRUE(has(j, "\"outcome\":\"fail\""));
  EXPECT_TRUE(has(j, "\"fail_stage\":\"REOBSERVE\""));
  EXPECT_TRUE(has(j, "\"reason\":\"확인 실패: 요청 can, VLM 답 pet\""));
}

TEST(ParamSnapshot, Sha256KnownVectors)
{
  EXPECT_EQ(sha256_hex(""), "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");
  EXPECT_EQ(sha256_hex("abc"), "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
  // 두 블록 (56 바이트 경계)
  EXPECT_EQ(sha256_hex("abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq"),
    "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1");
  EXPECT_EQ(sha256_file("/nonexistent/mission.yaml"), "unreadable");
}

TEST(ParamSnapshot, GitUnknownNeverThrows)
{
  EXPECT_EQ(git_commit_of(""), std::make_pair(std::string("unknown"), std::string("unknown")));
  EXPECT_EQ(git_commit_of("/nonexistent/dir with 'quote"),
    std::make_pair(std::string("unknown"), std::string("unknown")));
  const auto g = git_commit_of("/");  // 저장소가 아니거나 git 이 없음
  EXPECT_TRUE(g.first == "unknown" || g.first.size() == 40);
}

TEST(ParamSnapshot, InRunStart)
{
  ParamSnapshot p;
  p.files.push_back(ParamFile{"/x/mission.yaml", sha256_hex("a: 1\n")});
  p.effective_sha256 = sha256_hex("x=1\n");
  RunRecorder r;
  r.begin(RunMeta{}, Instruction{}, 0.0, std::time(nullptr), p);
  const std::string j = r.start_json();
  EXPECT_TRUE(has(j, "\"params\":{\"files\":[{\"path\":\"/x/mission.yaml\",\"sha256\":\"" + sha256_hex("a: 1\n")));
  EXPECT_TRUE(has(j, "\"git_commit\":\"unknown\""));
  EXPECT_TRUE(has(j, "\"effective_sha256\":\"" + p.effective_sha256 + "\""));
}

TEST(RunRecord, ShutdownClosesOpenRunAsAborted)
{
  RunRecorder r;
  EXPECT_EQ(r.close_on_shutdown("IDLE", 0.0, std::time(nullptr), 0, 0, 0), "");  // 열린 회차 없음
  r.begin(RunMeta{}, Instruction{}, 0.0, std::time(nullptr));
  const std::string j = r.close_on_shutdown("TO_BIN", 5.0, std::time(nullptr), 1, 0, 1);
  EXPECT_TRUE(has(j, "\"type\":\"run_end\""));
  EXPECT_TRUE(has(j, "\"outcome\":\"aborted\""));
  EXPECT_TRUE(has(j, "\"reason\":\"node_shutdown\""));
  EXPECT_TRUE(has(j, "\"fail_stage\":\"TO_BIN\""));
  EXPECT_FALSE(r.active());
  EXPECT_EQ(r.close_on_shutdown("IDLE", 6.0, std::time(nullptr), 1, 0, 1), "");  // 두 번 닫지 않음
}

TEST(RunRecord, InterventionAfterRunEndGoesNowhere)
{
  // DONE 상태(회차 끝) 의 개입은 거부되고, 다음 회차에도 들어가지 않는다
  RunRecorder r;
  r.begin(RunMeta{}, Instruction{}, 0.0, std::time(nullptr));
  r.end(Outcome::SUCCESS, "", "", 1.0, std::time(nullptr), 1, 1, 0);
  const std::string first = r.run_id();
  const Intervention iv{2.0, "w", "reposition_object", "넘어진 병 세움", "DONE"};
  EXPECT_FALSE(r.add_intervention(iv));
  EXPECT_TRUE(r.interventions().empty());
  const std::string o = orphan_intervention_json(iv, first);
  EXPECT_TRUE(has(o, "\"run_id\":\"none\""));
  EXPECT_TRUE(has(o, "\"previous_run_id\":\"" + first + "\""));
  r.begin(RunMeta{}, Instruction{}, 3.0, std::time(nullptr));
  EXPECT_TRUE(r.interventions().empty());
  EXPECT_TRUE(r.autonomous());
  r.end(Outcome::SUCCESS, "", "", 4.0, std::time(nullptr), 1, 1, 0);
  EXPECT_TRUE(has(r.end_json(), "\"interventions\":[]"));
}

TEST(RunRecord, StopThenStartGivesTwoRunsEachWithOneEnd)
{
  RunRecorder r;
  std::string log;  // 기록 파일 흉내 (줄을 이어 붙임)
  const std::time_t t = std::time(nullptr);
  r.begin(RunMeta{}, Instruction{}, 0.0, t);
  const std::string a = r.run_id();
  log += r.start_json() + "\n";
  if (r.end(Outcome::ABORTED, "SEARCH", "/mission/stop", 1.0, t, 0, 0, 0)) {
    log += r.end_json() + "\n";
  }
  // 정지 뒤 한 번 더 정지 (DONE·IDLE 에서 /mission/stop) → 다시 닫지 않음
  if (r.end(Outcome::ABORTED, "IDLE", "/mission/stop", 1.5, t, 0, 0, 0)) {
    log += r.end_json() + "\n";
  }
  r.begin(RunMeta{}, Instruction{}, 2.0, t);
  const std::string b = r.run_id();
  log += r.start_json() + "\n";
  if (r.end(Outcome::SUCCESS, "", "", 3.0, t, 1, 1, 0)) {
    log += r.end_json() + "\n";
  }
  EXPECT_NE(a, b);
  EXPECT_EQ(count(log, "\"type\":\"run_end\",\"run_id\":\"" + a + "\""), 1u);
  EXPECT_EQ(count(log, "\"type\":\"run_end\",\"run_id\":\"" + b + "\""), 1u);
  EXPECT_EQ(count(log, "\"type\":\"run_start\""), 2u);
}

TEST(RunRecord, RunDirName)
{
  EXPECT_EQ(run_dir_name("20261202-141503-eval-3"), "20261202-141503-eval-3");
  EXPECT_EQ(run_dir_name(""), "no_run");
  EXPECT_EQ(run_dir_name(".."), "no_run");
  EXPECT_EQ(run_dir_name("../x"), "_x");
  EXPECT_EQ(run_dir_name("a/b"), "a_b");
}

// StageRecorder (mission_master): 사이클 기록 (cycle 줄) 과 그 안의 단계 기록 (stages) 을 모은다.
//   단계 = Task 하나 (이름 "Search"·"Drive"·…, 실패면 실패한 곳 "Task/ACTION" + FailureCode 이름).
//   사이클 = Search 가 대상을 고른 뒤 (open_cycle) 부터 Place 확인 성공 또는 Retry 끝까지. Retry 가 같은 물체로
//   PICK·PLACE 를 다시 하면 새 사이클 (attempt +1) 로 연다 (restart).
// 기록 형식은 cycle_log.hpp to_json (3단계에서 fail_code · retry · stages[].code 만 더함). 단일 소유자 = MissionMaster.
#pragma once

#include <string>

#include "recycle_mission_core/record/cycle_log.hpp"
#include "recycle_mission_core/logic/mission_logic.hpp"

namespace recycle_mission
{

class StageRecorder
{
public:
  // ---- 단계 ----
  // Task 하나를 연다 (이름 = Task)
  void begin_stage(const std::string & name, double t);
  // 연 단계를 닫아 사이클 기록에 넣는다. 실패 (result "fail") 면 이름을 fail_name ("Task/ACTION") 으로, code = FailureCode 이름
  void close_stage(const std::string & result, const std::string & reason, double t,
    const std::string & fail_name = "", const std::string & code = "");
  bool stage_open() const { return stage_open_; }

  // ---- 사이클 ----
  // 새 사이클 기록 (단계 비움). Search 시작 = 지금 연 단계의 시작 시각, Retry 뒤 다시 하기 = start
  void reset_cycle();
  void reset_cycle_at(double start);
  // 대상을 정함 → 사이클 열림
  void open_cycle(unsigned cycle, const std::string & cls, const std::string & frame, int attempt);
  bool cycle_open() const { return cycle_open_; }
  // 이 사이클을 실패시킨 첫 FailureCode 이름 (Fail·Retry 의 실패는 덮어쓰지 않음) · Fail 이 정한 다음 Task
  void note_failure(const std::string & code);
  void note_retry(RetryTarget t) { record_.retry = to_string(t); }
  // 사이클을 닫고 JSON 한 줄을 돌려준다 (cycle_log to_json)
  std::string close_cycle(bool success, const std::string & reason, double end, const std::string & run_id,
    double x, double y, double z);
  const CycleRecord & record() const { return record_; }

private:
  CycleRecord record_;
  StageRecord stage_;
  bool stage_open_ = false;
  bool cycle_open_ = false;
};

}  // namespace recycle_mission

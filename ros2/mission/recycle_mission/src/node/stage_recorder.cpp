#include "node/stage_recorder.hpp"

namespace recycle_mission
{

void StageRecorder::begin_stage(const std::string & name, double t)
{
  stage_ = StageRecord{name, t, 0.0, "", "", ""};
  stage_open_ = true;
}

void StageRecorder::close_stage(const std::string & result, const std::string & reason, double t,
  const std::string & fail_name, const std::string & code)
{
  if (!stage_open_) {
    return;
  }
  stage_.end = t;
  stage_.result = result;
  stage_.reason = reason;
  if (result == "fail") {
    if (!fail_name.empty()) {
      stage_.name = fail_name;
    }
    stage_.code = code;
  }
  record_.stages.push_back(stage_);
  stage_open_ = false;
}

void StageRecorder::reset_cycle()
{
  reset_cycle_at(stage_.start);
}

void StageRecorder::reset_cycle_at(double start)
{
  record_ = CycleRecord{};
  record_.start = start;
  cycle_open_ = false;
}

void StageRecorder::open_cycle(unsigned cycle, const std::string & cls, const std::string & frame, int attempt)
{
  record_.cycle = cycle;
  record_.cls = cls;
  record_.frame = frame;
  record_.attempt = attempt;
  cycle_open_ = true;
}

void StageRecorder::note_failure(const std::string & code)
{
  if (record_.fail_code.empty()) {
    record_.fail_code = code;
  }
}

std::string StageRecorder::close_cycle(bool success, const std::string & reason, double end,
  const std::string & run_id, double x, double y, double z)
{
  record_.end = end;
  record_.success = success;
  record_.reason = reason;
  record_.x = x;
  record_.y = y;
  record_.z = z;
  record_.run_id = run_id;
  if (success) {
    record_.fail_code.clear();
    record_.retry.clear();
  }
  cycle_open_ = false;
  return to_json(record_);
}

}  // namespace recycle_mission

// 사이클 기록을 JSON Lines 로 남긴다 (한 줄 = 한 사이클 또는 미션 끝 요약).
// 회차 시작·끝·개입 줄은 run_record.hpp (모든 줄에 run_id).
#pragma once

#include <fstream>
#include <string>
#include <vector>

namespace recycle_mission
{

std::string json_escape(const std::string & s);

struct StageRecord
{
  std::string name;
  double start = 0.0;  // [s] 노드 시계 (epoch)
  double end = 0.0;
  std::string result;  // ok | fail | cancel
  std::string reason;
  std::string code;    // 실패면 FailureCode 이름 (예: VLA_FAILED, ARM_FAILED), 아니면 "" (3단계에서 추가한 필드)
};

struct CycleRecord
{
  std::string run_id;  // 이 사이클이 속한 회차 (run_record.hpp)
  unsigned cycle = 0;
  std::string cls;
  double x = 0.0, y = 0.0, z = 0.0;  // odom
  std::string frame = "odom";
  double start = 0.0;
  double end = 0.0;
  std::vector<StageRecord> stages;
  bool success = false;
  std::string reason;
  int attempt = 1;  // 같은 목표의 몇 번째 시도인지
  // 3단계에서 추가한 필드 (앞 필드 형식은 그대로):
  std::string fail_code;  // 이 사이클을 실패시킨 FailureCode 이름 (VLA_FAILED · ARM_FAILED · GRASP_EMPTY …), 성공이면 ""
  std::string retry;      // Fail 이 정한 다음 Task (SEARCH | PICK | PLACE | ERROR, retry_policy), 성공이면 ""
};

std::string to_json(const CycleRecord & r);

// "~" 로 시작하면 $HOME 으로 바꾼다.
std::string expand_user(const std::string & path);

class JsonlWriter
{
public:
  // 디렉터리를 만들고 파일을 연다 (덧붙이기). 실패하면 false, error() 에 사유.
  bool open(const std::string & path);
  bool is_open() const { return out_.is_open(); }
  void write_line(const std::string & line);
  const std::string & path() const { return path_; }
  const std::string & error() const { return error_; }

private:
  std::ofstream out_;
  std::string path_;
  std::string error_;
};

}  // namespace recycle_mission

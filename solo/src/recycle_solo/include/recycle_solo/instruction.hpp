#pragma once
// 지시문 · VLM(Lens-0) 판정 · 회차 기록 (12-11, 팀 미션의 지시·보류·run_end 를 solo 에 옮김).
// mission_node 의 command 파라미터를 줄 때만 쓴다 (비우면 예전 solo 동작 그대로).
#include <chrono>
#include <ctime>
#include <fstream>
#include <sstream>
#include <string>

namespace recycle_solo
{

// 지시문 → 요청 종류. "" = 전부 (전부·모두·all, 또는 종류 낱말이 없음). 종류 낱말이 둘 이상이면 "" (전부로 봄)
inline std::string requested_class(const std::string & command)
{
  const auto has = [&](const char * w) {return command.find(w) != std::string::npos;};
  const bool can = has("캔") || has("can");
  const bool pet = has("페트") || has("병") || has("pet") || has("bottle");
  const bool carton = has("종이팩") || has("우유") || has("팩") || has("carton");
  if (can + pet + carton != 1) {
    return "";
  }
  return can ? "can" : pet ? "pet" : "carton";
}

// Lens-0 에 물을 문장 (요청 종류, "" = 전부)
inline std::string lens_command(const std::string & cls)
{
  if (cls == "can") {return "a drink can on the floor";}
  if (cls == "pet") {return "a plastic bottle on the floor";}
  if (cls == "carton") {return "a drink carton on the floor";}
  return "a drink can, plastic bottle or drink carton on the floor";
}

enum class Verdict { GO, ABSENT, AMBIGUOUS };

// Lens-0 판정 → 진행/보류. found = 하나라도 찾음, boxes = 찾은 상자 수 (multi_boxes 없으면 1).
// 부재: 아무 사진에서도 못 찾음. 모호: 종류를 정한 지시인데 한 사진에서 2 개 이상 (전부 수거는 여러 개가 정상)
inline Verdict judge(bool found, int boxes, bool specific, bool hold_ambiguous)
{
  if (!found) {return Verdict::ABSENT;}
  if (specific && hold_ambiguous && boxes >= 2) {return Verdict::AMBIGUOUS;}
  return Verdict::GO;
}

inline const char * to_string(Verdict v)
{
  return v == Verdict::GO ? "go" : v == Verdict::ABSENT ? "absent" : "ambiguous";
}

inline std::string json_escape(const std::string & s)
{
  std::string o;
  for (const char c : s) {
    switch (c) {
      case '"': o += "\\\""; break;
      case '\\': o += "\\\\"; break;
      case '\n': o += "\\n"; break;
      case '\r': break;
      case '\t': o += "\\t"; break;
      default: o += c;
    }
  }
  return o;
}

inline double wall_now()
{
  return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
}

// 회차 기록: <runs_dir>/<회차 ID>/mission.jsonl 한 줄에 한 사건 (팀 지표 도구와 같은 type 이름: run_start · vlm_select · cycle · run_end)
class RunLog
{
public:
  bool open(const std::string & runs_dir)
  {
    char id[32];
    const std::time_t t = std::time(nullptr);
    std::strftime(id, sizeof(id), "%Y%m%d-%H%M%S-solo", std::localtime(&t));
    id_ = id;
    dir_ = runs_dir + "/" + id_;
    if (std::system(("mkdir -p '" + dir_ + "'").c_str()) != 0) {
      return false;
    }
    out_.open(dir_ + "/mission.jsonl");
    return out_.good();
  }
  // fields = 이미 JSON 으로 만든 "key":value 들 (앞 쉼표 없이)
  void write(const std::string & type, const std::string & fields)
  {
    if (!out_.good()) {return;}
    std::ostringstream s;
    s.precision(15);
    s << "{\"type\":\"" << type << "\",\"run_id\":\"" << id_ << "\",\"t\":" << wall_now();
    if (!fields.empty()) {s << "," << fields;}
    s << "}\n";
    out_ << s.str();
    out_.flush();
  }
  const std::string & id() const {return id_;}
  const std::string & dir() const {return dir_;}

private:
  std::string id_, dir_;
  std::ofstream out_;
};

}  // namespace recycle_solo

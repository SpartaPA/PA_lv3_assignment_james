#include "recycle_mission_core/record/run_record.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <initializer_list>
#include <iterator>
#include <sstream>

#include "recycle_mission_core/record/cycle_log.hpp"  // json_escape

namespace recycle_mission
{

namespace
{
std::string num(double v)
{
  if (!std::isfinite(v)) {
    return "null";
  }
  std::ostringstream o;
  o.setf(std::ios::fixed);
  o.precision(3);
  o << v;
  return o.str();
}
std::string str(const std::string & s) { return "\"" + json_escape(s) + "\""; }
std::string arr(const std::vector<std::string> & v)
{
  std::string out = "[";
  for (std::size_t i = 0; i < v.size(); ++i) {
    out += (i ? "," : "") + str(v[i]);
  }
  return out + "]";
}
bool one_of(const std::string & s, std::initializer_list<const char *> set)
{
  return std::any_of(set.begin(), set.end(), [&](const char * x) {return s == x;});
}
bool word(const std::string & s)  // 소문자·숫자·_ 만 (파일 이름·회차 ID 에 들어감)
{
  return !s.empty() && std::all_of(s.begin(), s.end(), [](char c) {
             return (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '_';
           });
}
}  // namespace

const char * to_string(Outcome o)
{
  switch (o) {
    case Outcome::SUCCESS: return "success";
    case Outcome::FAIL: return "fail";
    case Outcome::UNCONFIRMED: return "unconfirmed";
    case Outcome::NO_TARGET: return "no_target";
    case Outcome::ABORTED: return "aborted";
    case Outcome::HOLD: return "hold";
    case Outcome::CYCLE_LIMIT: return "cycle_limit";
  }
  return "unconfirmed";
}

Outcome decide_outcome(RunEnd how, const RunTally & t)
{
  const unsigned unconfirmed = std::min(t.unconfirmed, t.failed);
  const unsigned hard_failed = t.failed - unconfirmed;  // 관측을 못 한 것 말고 실제로 실패한 사이클
  switch (how) {
    case RunEnd::ABORTED: return Outcome::ABORTED;
    case RunEnd::HELD: return Outcome::HOLD;
    case RunEnd::FAILED:
    case RunEnd::RECOVER_FAILED: return Outcome::FAIL;
    case RunEnd::CYCLE_LIMIT:
      return t.remaining > 0 || hard_failed > t.allowed_retries ? Outcome::FAIL : Outcome::CYCLE_LIMIT;
    case RunEnd::DONE: break;
  }
  if (t.remaining > 0) {
    return Outcome::FAIL;
  }
  if (t.succeeded == 0 && t.failed == 0) {
    return Outcome::NO_TARGET;
  }
  if (hard_failed > t.allowed_retries) {
    return Outcome::FAIL;
  }
  if (unconfirmed > 0) {
    return Outcome::UNCONFIRMED;
  }
  return t.succeeded > 0 ? Outcome::SUCCESS : Outcome::FAIL;
}

std::string check_run_meta(const RunMeta & m)
{
  if (!one_of(m.run_kind, {"practice", "eval"})) {
    return "run_kind 는 practice | eval: '" + m.run_kind + "'";
  }
  if (!(m.test_type == "full" || (m.test_type.rfind("unit_", 0) == 0 && word(m.test_type) && m.test_type.size() > 5))) {
    return "test_type 은 full 또는 unit_<기능> (unit_vlm, unit_vla, unit_nav, unit_pick ...): '" + m.test_type + "'";
  }
  if (!one_of(m.env, {"real", "sim", "offline"})) {
    return "env 는 real | sim | offline: '" + m.env + "'";
  }
  if (!one_of(m.input_source, {"live_camera", "sim_camera", "recorded", "test_input"})) {
    return "input_source 는 live_camera | sim_camera | recorded | test_input: '" + m.input_source + "'";
  }
  if (m.mission_version.empty()) {
    return "mission_version 이 비어 있음 (미션 명세서 버전, 예: v1)";
  }
  if (m.env == "real" && m.input_source == "sim_camera") {
    return "env=real 인데 input_source=sim_camera";
  }
  if (m.env == "sim" && m.input_source == "live_camera") {
    return "env=sim 인데 input_source=live_camera (시뮬레이션 영상은 sim_camera)";
  }
  return "";
}

std::string check_intervention_kind(const std::string & kind)
{
  if (one_of(kind, {"reinstruct", "select_target", "reposition_object", "reposition_robot", "manual_drive",
      "manual_arm", "other"}))
  {
    return "";
  }
  return "kind 는 reinstruct | select_target | reposition_object | reposition_robot | manual_drive | manual_arm | "
         "other: '" + kind + "'";
}

std::string make_run_id(std::time_t wall, const std::string & kind, unsigned n)
{
  std::tm tm{};
  localtime_r(&wall, &tm);
  char stamp[32];
  std::strftime(stamp, sizeof(stamp), "%Y%m%d-%H%M%S", &tm);
  return std::string(stamp) + "-" + kind + "-" + std::to_string(n);
}

// ---------------- 설정 지문 ----------------
namespace
{
constexpr std::array<std::uint32_t, 64> kK = {
  0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5,
  0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174,
  0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
  0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967,
  0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85,
  0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
  0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
  0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2};

std::uint32_t rotr(std::uint32_t x, int n) { return (x >> n) | (x << (32 - n)); }

// 쉘 작은따옴표 인용 (경로에 공백·따옴표가 있어도 git -C 에 그대로)
std::string shell_quote(const std::string & s)
{
  std::string out = "'";
  for (const char c : s) {
    out += c == '\'' ? std::string("'\\''") : std::string(1, c);
  }
  return out + "'";
}

// 명령 출력 (첫 줄, 공백 제거). 실패하면 ""
std::string run_line(const std::string & cmd, int * status = nullptr)
{
  FILE * f = popen(cmd.c_str(), "r");
  if (f == nullptr) {
    return "";
  }
  std::string out;
  char buf[256];
  while (std::fgets(buf, sizeof(buf), f) != nullptr) {
    out += buf;
  }
  const int rc = pclose(f);
  if (status) {
    *status = rc;
  }
  const auto nl = out.find('\n');
  if (nl != std::string::npos) {
    out.resize(nl);
  }
  while (!out.empty() && (out.back() == ' ' || out.back() == '\r')) {
    out.pop_back();
  }
  return out;
}
}  // namespace

std::string sha256_hex(const std::string & data)
{
  std::array<std::uint32_t, 8> h = {0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, 0x510e527f, 0x9b05688c,
    0x1f83d9ab, 0x5be0cd19};
  std::string m = data;
  const std::uint64_t bits = static_cast<std::uint64_t>(data.size()) * 8;
  m += static_cast<char>(0x80);
  while (m.size() % 64 != 56) {
    m += '\0';
  }
  for (int i = 7; i >= 0; --i) {
    m += static_cast<char>((bits >> (8 * i)) & 0xff);
  }
  for (std::size_t off = 0; off < m.size(); off += 64) {
    std::array<std::uint32_t, 64> w{};
    for (int i = 0; i < 16; ++i) {
      const auto b = [&](int k) {return static_cast<std::uint32_t>(static_cast<unsigned char>(m[off + 4 * i + k]));};
      w[i] = (b(0) << 24) | (b(1) << 16) | (b(2) << 8) | b(3);
    }
    for (int i = 16; i < 64; ++i) {
      const std::uint32_t s0 = rotr(w[i - 15], 7) ^ rotr(w[i - 15], 18) ^ (w[i - 15] >> 3);
      const std::uint32_t s1 = rotr(w[i - 2], 17) ^ rotr(w[i - 2], 19) ^ (w[i - 2] >> 10);
      w[i] = w[i - 16] + s0 + w[i - 7] + s1;
    }
    auto v = h;
    for (int i = 0; i < 64; ++i) {
      const std::uint32_t S1 = rotr(v[4], 6) ^ rotr(v[4], 11) ^ rotr(v[4], 25);
      const std::uint32_t ch = (v[4] & v[5]) ^ (~v[4] & v[6]);
      const std::uint32_t t1 = v[7] + S1 + ch + kK[i] + w[i];
      const std::uint32_t S0 = rotr(v[0], 2) ^ rotr(v[0], 13) ^ rotr(v[0], 22);
      const std::uint32_t maj = (v[0] & v[1]) ^ (v[0] & v[2]) ^ (v[1] & v[2]);
      const std::uint32_t t2 = S0 + maj;
      v = {t1 + t2, v[0], v[1], v[2], v[3] + t1, v[4], v[5], v[6]};
    }
    for (int i = 0; i < 8; ++i) {
      h[i] += v[i];
    }
  }
  char out[65];
  for (int i = 0; i < 8; ++i) {
    std::snprintf(out + 8 * i, 9, "%08x", h[i]);
  }
  return std::string(out, 64);
}

std::string sha256_file(const std::string & path)
{
  std::ifstream in(path, std::ios::binary);
  if (!in) {
    return "unreadable";
  }
  const std::string data((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
  return in.bad() ? "unreadable" : sha256_hex(data);
}

std::pair<std::string, std::string> git_commit_of(const std::string & dir)
{
  try {
    if (dir.empty()) {
      return {"unknown", "unknown"};
    }
    const std::string git = "git -C " + shell_quote(dir) + " ";
    int rc = -1;
    const std::string head = run_line(git + "rev-parse HEAD 2>/dev/null", &rc);
    if (rc != 0 || head.size() != 40) {
      return {"unknown", "unknown"};
    }
    int drc = -1;
    const std::string changes = run_line(git + "status --porcelain --untracked-files=no 2>/dev/null", &drc);
    return {head, drc != 0 ? "unknown" : changes.empty() ? "clean" : "dirty"};
  } catch (...) {
    return {"unknown", "unknown"};
  }
}

std::string to_json(const ParamSnapshot & p)
{
  std::ostringstream o;
  o << "{\"files\":[";
  for (std::size_t i = 0; i < p.files.size(); ++i) {
    o << (i ? "," : "") << "{\"path\":" << str(p.files[i].path) << ",\"sha256\":" << str(p.files[i].sha256) << "}";
  }
  o << "],\"effective_sha256\":" << str(p.effective_sha256) << ",\"git_commit\":" << str(p.git_commit)
    << ",\"git_dirty\":" << str(p.git_dirty) << ",\"arena_polygon_sha256\":" << str(p.arena_polygon_sha256) << "}";
  return o.str();
}

std::string wall_iso(std::time_t t)
{
  std::tm tm{};
  localtime_r(&t, &tm);
  char buf[40];
  std::strftime(buf, sizeof(buf), "%Y-%m-%dT%H:%M:%S%z", &tm);
  return buf;
}

const std::string & RunRecorder::begin(const RunMeta & meta, const Instruction & ins, double now, std::time_t wall,
  const ParamSnapshot & params)
{
  ++n_;
  active_ = true;
  meta_ = meta;
  ins_ = ins;
  params_ = params;
  run_id_ = make_run_id(wall, meta.run_kind, n_);
  start_ = now;
  end_ = 0.0;
  wall_start_ = wall_iso(wall);
  wall_end_.clear();
  outcome_ = Outcome::UNCONFIRMED;
  fail_stage_.clear();
  reason_.clear();
  cycles_ = succeeded_ = failed_ = 0;
  interventions_.clear();
  return run_id_;
}

bool RunRecorder::end(Outcome o, const std::string & stage, const std::string & reason, double now, std::time_t wall,
  unsigned cycles, unsigned succeeded, unsigned failed)
{
  if (!active_) {
    return false;
  }
  active_ = false;
  outcome_ = o;
  fail_stage_ = o == Outcome::SUCCESS ? "" : stage;
  reason_ = reason;
  end_ = now;
  wall_end_ = wall_iso(wall);
  cycles_ = cycles;
  succeeded_ = succeeded;
  failed_ = failed;
  return true;
}

bool RunRecorder::add_intervention(const Intervention & iv)
{
  if (!active_) {
    return false;
  }
  interventions_.push_back(iv);
  return true;
}

std::string RunRecorder::close_on_shutdown(const std::string & state, double now, std::time_t wall, unsigned cycles,
  unsigned succeeded, unsigned failed)
{
  if (!end(Outcome::ABORTED, state, "node_shutdown", now, wall, cycles, succeeded, failed)) {
    return "";
  }
  return end_json();
}

std::string orphan_intervention_json(const Intervention & iv, const std::string & previous_run_id)
{
  std::ostringstream o;
  o << "{\"type\":\"intervention\",\"run_id\":\"none\",\"previous_run_id\":" << str(previous_run_id)
    << ",\"t\":" << num(iv.t) << ",\"wall\":" << str(iv.wall) << ",\"kind\":" << str(iv.kind) << ",\"reason\":"
    << str(iv.reason) << ",\"state\":" << str(iv.state) << "}";
  return o.str();
}

std::string run_dir_name(const std::string & run_id)
{
  std::string out;
  for (const char c : run_id) {
    const bool ok = (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '-' ||
      c == '_' || c == '.';
    out += ok ? c : '_';
  }
  while (!out.empty() && out.front() == '.') {
    out.erase(out.begin());
  }
  return out.empty() ? "no_run" : out;
}

std::string RunRecorder::meta_fields() const
{
  std::ostringstream o;
  o << "\"run_id\":" << str(run_id_) << ",\"run_kind\":" << str(meta_.run_kind) << ",\"test_type\":"
    << str(meta_.test_type) << ",\"env\":" << str(meta_.env) << ",\"mission_version\":" << str(meta_.mission_version)
    << ",\"input_source\":" << str(meta_.input_source);
  return o.str();
}

std::string RunRecorder::instruction_json() const
{
  std::ostringstream o;
  o << "{" << meta_fields() << ",\"text\":" << str(ins_.text) << ",\"interpretation\":" << str(ins_.interpretation)
    << ",\"source\":" << str(ins_.source) << ",\"classes\":" << arr(ins_.classes) << ",\"stations\":"
    << arr(ins_.stations) << ",\"received\":" << num(ins_.received) << ",\"start\":" << num(start_)
    << ",\"wall_start\":" << str(wall_start_) << "}";
  return o.str();
}

std::string RunRecorder::start_json() const
{
  std::ostringstream o;
  o << "{\"type\":\"run_start\"," << meta_fields() << ",\"start\":" << num(start_) << ",\"wall_start\":"
    << str(wall_start_) << ",\"params\":" << to_json(params_) << ",\"instruction\":" << instruction_json() << "}";
  return o.str();
}

std::string RunRecorder::intervention_json(const Intervention & iv) const
{
  std::ostringstream o;
  o << "{\"type\":\"intervention\",\"run_id\":" << str(run_id_) << ",\"t\":" << num(iv.t) << ",\"wall\":"
    << str(iv.wall) << ",\"kind\":" << str(iv.kind) << ",\"reason\":" << str(iv.reason) << ",\"state\":"
    << str(iv.state) << "}";
  return o.str();
}

std::string RunRecorder::end_json() const
{
  std::ostringstream o;
  o << "{\"type\":\"run_end\"," << meta_fields() << ",\"instruction_text\":" << str(ins_.text)
    << ",\"classes\":" << arr(ins_.classes) << ",\"stations\":" << arr(ins_.stations)
    << ",\"start\":" << num(start_) << ",\"end\":" << num(end_) << ",\"duration_s\":" << num(end_ - start_)
    << ",\"wall_start\":" << str(wall_start_) << ",\"wall_end\":" << str(wall_end_)
    << ",\"outcome\":" << str(to_string(outcome_)) << ",\"fail_stage\":" << str(fail_stage_)
    << ",\"reason\":" << str(reason_) << ",\"cycles\":" << cycles_ << ",\"succeeded\":" << succeeded_
    << ",\"failed\":" << failed_ << ",\"autonomous\":" << (autonomous() ? "true" : "false")
    << ",\"autonomous_success\":" << (autonomous_success() ? "true" : "false") << ",\"interventions\":[";
  for (std::size_t i = 0; i < interventions_.size(); ++i) {
    const auto & iv = interventions_[i];
    o << (i ? "," : "") << "{\"t\":" << num(iv.t) << ",\"wall\":" << str(iv.wall) << ",\"kind\":" << str(iv.kind)
      << ",\"reason\":" << str(iv.reason) << ",\"state\":" << str(iv.state) << "}";
  }
  o << "]}";
  return o.str();
}

}  // namespace recycle_mission

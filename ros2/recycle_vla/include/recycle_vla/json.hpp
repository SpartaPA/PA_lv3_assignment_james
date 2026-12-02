// 기록용 아주 작은 JSON 객체 작성기 (외부 의존성 없이 JSONL 한 줄을 만든다)
#pragma once

#include <cmath>
#include <cstdio>
#include <sstream>
#include <string>
#include <vector>

namespace recycle_vla
{

inline std::string json_escape(const std::string & s)
{
  std::string out;
  out.reserve(s.size() + 2);
  for (const unsigned char c : s) {
    switch (c) {
      case '"': out += "\\\""; break;
      case '\\': out += "\\\\"; break;
      case '\n': out += "\\n"; break;
      case '\r': out += "\\r"; break;
      case '\t': out += "\\t"; break;
      default:
        if (c < 0x20) {
          char buf[8];
          std::snprintf(buf, sizeof(buf), "\\u%04x", c);
          out += buf;
        } else {
          out += static_cast<char>(c);  // UTF-8 바이트는 그대로
        }
    }
  }
  return out;
}

inline std::string json_number(double v)
{
  if (!std::isfinite(v)) {
    return "null";  // JSON 에는 NaN 이 없다 (원값은 문자열 필드로도 남김)
  }
  std::ostringstream ss;
  ss.precision(9);
  ss << v;
  return ss.str();
}

// 재계산용 원값 (raw_text·joint_state): double 을 되돌릴 수 있게 17 자리
inline std::string json_number_exact(double v)
{
  if (!std::isfinite(v)) {
    return "null";
  }
  std::ostringstream ss;
  ss.precision(17);
  ss << v;
  return ss.str();
}

class JsonObject
{
public:
  JsonObject & raw(const std::string & key, const std::string & json)
  {
    body_ += (body_.empty() ? "" : ",") + ("\"" + json_escape(key) + "\":") + json;
    return *this;
  }
  JsonObject & str(const std::string & key, const std::string & v) { return raw(key, "\"" + json_escape(v) + "\""); }
  JsonObject & num(const std::string & key, double v) { return raw(key, json_number(v)); }
  JsonObject & exact(const std::string & key, double v) { return raw(key, json_number_exact(v)); }
  JsonObject & integer(const std::string & key, long long v) { return raw(key, std::to_string(v)); }
  JsonObject & boolean(const std::string & key, bool v) { return raw(key, v ? "true" : "false"); }
  JsonObject & null(const std::string & key) { return raw(key, "null"); }
  JsonObject & nums(const std::string & key, const std::vector<double> & v)
  {
    std::string s = "[";
    for (size_t i = 0; i < v.size(); ++i) {
      s += (i ? "," : "") + json_number(v[i]);
    }
    return raw(key, s + "]");
  }
  JsonObject & strs(const std::string & key, const std::vector<std::string> & v)
  {
    std::string s = "[";
    for (size_t i = 0; i < v.size(); ++i) {
      s += (i ? ",\"" : "\"") + json_escape(v[i]) + "\"";
    }
    return raw(key, s + "]");
  }
  JsonObject & obj(const std::string & key, const JsonObject & o) { return raw(key, o.dump()); }
  std::string dump() const { return "{" + body_ + "}"; }

private:
  std::string body_;
};

}  // namespace recycle_vla

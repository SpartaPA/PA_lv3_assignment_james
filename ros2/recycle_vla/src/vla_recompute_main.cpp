// vla_recompute: VLA 어댑터 기록(vla.jsonl)의 원출력을 어댑터와 같은 decide() 로 다시 판정해 기록과 대조.
//
//   ros2 run recycle_vla vla_recompute <vla.jsonl> --urdf <robot.urdf>
//       [--params vla_adapter.yaml] [--gate-params safety_gate.yaml] [--json]
//
// --params / --gate-params 를 주지 않으면 설치된 recycle_vla·recycle_safety_gate 의 config 를 쓴다 (실행 당시와 같은
// 커밋인지 run_start.params.git_commit 으로 먼저 확인). URDF 는 bag 의 /robot_description 을 파일로 꺼내 쓰는 것이
// 실행 당시와 같다 (tools/metrics/replay_check.py 가 그렇게 한다).
// 종료 코드: 0 불일치 없음 · 1 불일치 있음 · 2 입력 오류
#include <cstring>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>

#include "ament_index_cpp/get_package_share_path.hpp"
#include "recycle_vla/recompute.hpp"

namespace
{
int usage()
{
  std::cerr << "사용: vla_recompute <vla.jsonl> --urdf <robot.urdf> [--params vla_adapter.yaml] "
    "[--gate-params safety_gate.yaml] [--json]\n";
  return 2;
}

std::string share(const char * pkg, const char * rel)
{
  try {
    return (ament_index_cpp::get_package_share_path(pkg) / rel).string();
  } catch (const std::exception &) {
    return "";
  }
}
}  // namespace

int main(int argc, char ** argv)
{
  std::string log, urdf, params, gate;
  bool as_json = false;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    auto next = [&]() -> std::string {return i + 1 < argc ? argv[++i] : "";};
    if (a == "--urdf") {
      urdf = next();
    } else if (a == "--params") {
      params = next();
    } else if (a == "--gate-params") {
      gate = next();
    } else if (a == "--json") {
      as_json = true;
    } else if (a == "-h" || a == "--help") {
      usage();
      return 0;
    } else if (log.empty()) {
      log = a;
    } else {
      return usage();
    }
  }
  if (log.empty() || urdf.empty()) {
    return usage();
  }
  if (params.empty()) {
    params = share("recycle_vla", "config/vla_adapter.yaml");
  }
  if (gate.empty()) {
    gate = share("recycle_safety_gate", "config/safety_gate.yaml");
  }
  try {
    std::ifstream f(urdf);
    if (!f) {
      std::cerr << "URDF 를 열 수 없음: " << urdf << "\n";
      return 2;
    }
    std::stringstream xml;
    xml << f.rdbuf();
    std::vector<std::string> warnings;
    const auto records = recycle_vla::read_jsonl(log, warnings);
    const recycle_vla::Recomputer rc(xml.str(), recycle_vla::load_adapter_params(params, gate));
    auto s = rc.run(records);
    s.warnings.insert(s.warnings.begin(), warnings.begin(), warnings.end());
    if (as_json) {
      nlohmann::json out;
      out["file"] = log;
      out["params"] = {params, gate};
      out["counts"] = s.counts;
      out["warnings"] = s.warnings;
      out["steps"] = nlohmann::json::array();
      for (const auto & r : s.steps) {
        out["steps"].push_back({{"seq", r.seq}, {"run_id", r.run_id}, {"status", r.status}, {"note", r.note},
            {"diffs", r.diffs}, {"logged_verdict", r.logged_verdict}, {"recomputed_verdict", r.recomputed_verdict}});
      }
      std::cout << out.dump(1) << "\n";
    } else {
      std::cout << "VLA 재계산: " << log << " (설정 " << params << ", " << gate << ")\n";
      for (const auto & w : s.warnings) {
        std::cout << "  경고: " << w << "\n";
      }
      for (const auto & r : s.steps) {
        if (r.status == "mismatch") {
          std::cout << "  불일치 [" << r.run_id << " seq " << r.seq << "]";
          for (const auto & d : r.diffs) {
            std::cout << "\n    " << d;
          }
          std::cout << "\n";
        }
      }
      std::cout << "결과:";
      for (const auto & [k, v] : s.counts) {
        std::cout << " " << k << " " << v;
      }
      std::cout << "\n";
      if (s.counts.count("partial")) {
        std::cout << "  partial = joint_state 가 기록에 없어 형식 검사까지만 재계산함\n";
      }
    }
    return s.any_mismatch() ? 1 : 0;
  } catch (const std::exception & e) {
    std::cerr << "재계산 실패: " << e.what() << "\n";
    return 2;
  }
}

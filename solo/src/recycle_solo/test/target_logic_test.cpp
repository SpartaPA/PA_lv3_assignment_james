// 대상 고르기 회귀 시험: 실물 회차에서 뽑은 데이터(test/fixtures/*.yaml)를 mission_node 와 같은 함수(target_logic.hpp)로
// 돌려, 엉뚱한 종류의 깊이 덩어리에 붙거나 수거함·같은 물체를 대상·장애물로 잘못 잡는지 본다.
//   target_logic_test <fixture.yaml>...        (실패가 하나라도 있으면 종료 코드 1)
//   target_logic_test --legacy <fixture.yaml>... 예전 동작(요청 종류만 비교·주행 탐지를 대상에 넣음·Lens 복사본 장애물)으로 —
//                                               시험이 예전 버그를 잡는지 확인용
#include <yaml-cpp/yaml.h>

#include <cstdio>
#include <string>
#include <vector>

#include "recycle_solo/target_logic.hpp"

namespace t = recycle_solo::target;
struct Pt {double x, y;};

int main(int argc, char ** argv)
{
  bool legacy = false;
  int failures = 0, checks = 0;
  for (int a = 1; a < argc; ++a) {
    const std::string arg = argv[a];
    if (arg == "--legacy") {legacy = true; continue;}
    const YAML::Node f = YAML::LoadFile(arg);
    const std::string req = f["requested"].as<std::string>();
    std::vector<Pt> bins, known, seen, lens_all, targets, dups;
    std::vector<std::string> lens_cls, target_cls;
    for (const auto & b : f["bins"]) {bins.push_back({b.second[0].as<double>(), b.second[1].as<double>()});}
    for (const auto & k : f["known"]) {known.push_back({k[0].as<double>(), k[1].as<double>()});}
    for (const auto & l : f["lens"]) {
      lens_all.push_back({l[1].as<double>(), l[2].as<double>()});
      lens_cls.push_back(l[0].as<std::string>());
    }
    // 미션 vlmGateServer 와 같게: 요청 종류·경기장 안 탐지를 차례로, 같은 종류 0.3 m 안은 하나로
    for (const auto & h : f["logged_requested_hits"]) {
      if (!h[3].as<bool>()) {continue;}
      const Pt p{h[1].as<double>(), h[2].as<double>()};
      const auto cls = h[0].as<std::string>();
      if (t::sameObject(p, cls, targets, target_cls)) {dups.push_back(p); continue;}
      targets.push_back(p);
      target_cls.push_back(cls);
    }
    // 주행 중 탐지: 수거함 앞은 버리고 장애물 전용 (예전: 그대로 known 에 넣음 = 집을 대상)
    for (const auto & d : f["driving"]) {
      const Pt p{d[0].as<double>(), d[1].as<double>()};
      if (legacy) {known.push_back(p); continue;}
      if (!t::nearBin(p, bins)) {seen.push_back(p);}
    }
    // 예전: 요청 종류 탐지끼리만 경쟁
    const std::vector<Pt> & rivals = legacy ? targets : lens_all;
    std::vector<Pt> placed;
    const auto fail = [&](const char * what, const Pt & p) {
        std::printf("  실패 %s (%.2f, %.2f)\n", what, p.x, p.y);
        ++failures;
      };
    std::printf("%s (요청 %s): 대상 %zu, 깊이 %zu, Lens %zu, 주행 탐지 %zu\n", f["run"].as<std::string>().c_str(),
      req.empty() ? "전부" : req.c_str(), targets.size(), known.size(), lens_all.size(), f["driving"].size());
    for (size_t i = 0; i < targets.size(); ++i) {
      const auto snap = t::snapToDepth(targets[i], known, rivals, 0.6);
      const Pt pos = snap ? *snap : targets[i];
      placed.push_back(pos);
      // A: 붙인 덩어리에 가장 가까운 Lens 탐지(모든 종류)가 대상과 같은 종류
      if (snap) {
        ++checks;
        size_t best = 0;
        for (size_t k = 1; k < lens_all.size(); ++k) {
          if (t::dist(lens_all[k], *snap) < t::dist(lens_all[best], *snap)) {best = k;}
        }
        if (lens_cls[best] != target_cls[i]) {fail(("A 종류가 다른 덩어리에 붙음: " + target_cls[i] + " → " + lens_cls[best]).c_str(), *snap);}
      }
      // B: 대상이 수거함 앞이 아님
      ++checks;
      if (t::nearBin(pos, bins)) {fail("B 대상이 수거함 앞", pos);}
      // E: 종류를 정한 지시면 그 종류만
      ++checks;
      if (!req.empty() && target_cls[i] != req) {fail("E 요청과 다른 종류가 대상", pos);}
    }
    // 예전 장애물: 깊이·대상 Lens 위치를 0.15 m 로만 합침 (같은 물체 두 점)
    std::vector<Pt> obstacles = legacy ? t::oneItemPerObject(known, seen, std::vector<Pt>{}, std::vector<Pt>{}) :
      t::oneItemPerObject(known, seen, targets, dups);
    if (legacy) {
      for (const auto & v : targets) {
        bool dup = false;
        for (const auto & k : obstacles) {dup = dup || t::dist(k, v) < 0.15;}
        if (!dup) {obstacles.push_back(v);}
      }
    }
    // C: 대상 자리 0.3 m 안에 대상 말고 그 대상의 Lens 복사본이 장애물로 남지 않음
    for (size_t i = 0; i < targets.size(); ++i) {
      if (t::dist(placed[i], targets[i]) < 0.01) {continue;}  // 덩어리에 안 붙은 대상은 Lens 위치가 곧 대상
      ++checks;
      for (const auto & o : obstacles) {
        if (t::dist(o, targets[i]) < 0.01 && t::dist(o, placed[i]) < 0.3) {fail("C 같은 물체가 장애물 두 점 (Lens 복사본)", o);}
      }
    }
    // D: 주행 중 본 수거함 앞 물체가 장애물·대상에 없음
    for (const auto & d : f["driving"]) {
      const Pt p{d[0].as<double>(), d[1].as<double>()};
      if (!t::nearBin(p, bins)) {continue;}
      ++checks;
      for (const auto & o : obstacles) {
        if (t::dist(o, p) < 0.01) {fail("D 수거함 앞 주행 탐지가 장애물·대상", p); break;}
      }
    }
  }
  std::printf("\n%s: 검사 %d 개 중 실패 %d 개\n", legacy ? "예전 동작" : "지금 코드", checks, failures);
  return failures ? 1 : 0;
}

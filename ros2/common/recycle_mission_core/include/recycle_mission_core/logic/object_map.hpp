// 물체 지도 (2026-12-07): 바닥 물체를 한 좌표계(보통 map)에 하나씩 기억한다.
//
// 예전 방식(ObservationMerger)의 약점을 고친다:
//   - 전체 스캔마다 비워졌다 → 회차 동안 계속 기억하고, 집은 물체만 지운다
//   - 한 번 보인 것도 후보 → 여러 프레임에서 보이고 퍼짐이 작아야 "확정"
//   - 묶음 평균에 반경으로 붙여 같은 프레임의 가까운 두 물체가 하나로 합쳐질 수 있었다
//     → 프레임마다 가까운 순으로 짝짓기, 한 항목에 한 프레임 한 관측만
//   - 먼 관측(깊이 오차 큼)도 같은 무게 → 거리에 따라 무게를 줄인다
// 좌표 변환·발행은 노드(perception_master)가 한다. 이 클래스는 ROS 를 모른다 (단위 테스트).
#pragma once

#include <cmath>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "recycle_mission_core/logic/mission_logic.hpp"

namespace recycle_mission
{

struct ObjectMapParams
{
  double gate_m = 0.12;            // 같은 물체로 짝지을 거리 (+ 항목 퍼짐 × 2)
  int confirm_observations = 3;    // 확정에 필요한 관측 프레임 수
  double confirm_std_m = 0.04;     // 확정에 필요한 위치 퍼짐 상한
  double max_range_m = 2.5;        // 카메라에서 이보다 먼 관측은 버림 (먼 관측은 무게가 작아 확정에 거의 안 쓰임)
  double full_weight_range_m = 0.6;  // 이보다 가까우면 무게 1, 멀면 (이 값/거리)^2
  double tentative_timeout_s = 20.0; // 확정 못 한 항목을 이 시간 동안 다시 못 보면 버림
  double remove_radius_m = 0.10;   // 집은 자리에서 이 안의 같은 종류 항목을 지움
};

struct MapItem
{
  uint32_t id = 0;
  std::string cls;
  double w = 0.0, wx = 0.0, wy = 0.0, wz = 0.0, wxx = 0.0, wyy = 0.0;  // 무게 합과 무게 곱 합
  int observations = 0;            // 관측 프레임 수 (스캔 씨앗은 seen 수)
  double score_sum = 0.0;          // 관측 점수 합 (무게 없이)
  double max_score = 0.0;
  double axis_yaw = 0.0;            // 처음 얻은 유효 주축. axis_length > 0 일 때만 유효
  double axis_length = 0.0;
  double first_seen = 0.0, last_seen = 0.0;  // [s] (노드 시계)
  bool confirmed = false;
  bool seeded = false;             // 전체 스캔(overview) 결과로 들어옴

  Vec2 position() const { return {wx / w, wy / w}; }
  double z() const { return wz / w; }
  double mean_score() const { return observations > 0 ? score_sum / observations : 0.0; }
  double std_xy() const;           // 무게 퍼짐 sqrt(var_x + var_y)
};

class ObjectMap
{
public:
  explicit ObjectMap(const ObjectMapParams & p = ObjectMapParams{}) : p_(p) {}

  // 한 프레임의 관측 (이 지도 좌표계) 과 그때 카메라 위치. 새로 확정된 항목 id 를 돌려준다
  std::vector<uint32_t> add_frame(const std::vector<Observation> & frame, const Vec2 & camera, double now_s);
  // 전체 스캔 결과 하나 (seen = 본 장 수). seen 이 confirm_observations 이상이면 바로 확정. 새로 확정되면 id
  std::optional<uint32_t> seed(const std::string & cls, const Vec2 & xy, int seen, double now_s);
  // 집은 자리 근처 같은 종류 항목 지우기 (cls 가 비면 종류 무관). 지운 수
  std::size_t remove_near(const std::string & cls, const Vec2 & xy);
  // 확정 못 한 오래된 항목 버리기
  void prune(double now_s);
  void clear() { items_.clear(); }

  const std::vector<MapItem> & items() const { return items_; }
  std::vector<MapItem> confirmed() const;
  // 확정 항목을 예전 Cluster 꼴로 (select_target 에 그대로 넣기 위해). to 로 좌표를 바꿔서
  template<class Fn>
  std::vector<Cluster> confirmed_clusters(Fn to, double yaw_offset = 0.0) const
  {
    std::vector<Cluster> out;
    for (const auto & it : items_) {
      if (!it.confirmed) {
        continue;
      }
      const Vec2 q = to(it.position());
      Cluster c;
      c.cls = it.cls;
      c.n = static_cast<std::size_t>(it.observations);
      const double n = static_cast<double>(c.n);
      const double s = it.std_xy() / std::sqrt(2.0);  // 축마다 같은 퍼짐으로 나눠 넣는다
      c.sx = q.x * n;
      c.sy = q.y * n;
      c.sz = it.z() * n;
      c.sxx = (q.x * q.x + s * s) * n;
      c.syy = (q.y * q.y + s * s) * n;
      c.score_sum = it.mean_score() * n;
      c.max_score = it.max_score;
      if (it.axis_length > 0.0) {
        const double yaw = it.axis_yaw + yaw_offset;
        c.axis_yaw = 0.5 * std::atan2(std::sin(2.0 * yaw), std::cos(2.0 * yaw));
        c.axis_length = it.axis_length;
      }
      out.push_back(c);
    }
    return out;
  }

  const ObjectMapParams & params() const { return p_; }

private:
  double weight(const Observation & o, const Vec2 & camera) const;
  bool try_confirm(MapItem & it) const;

  ObjectMapParams p_;
  std::vector<MapItem> items_;
  uint32_t next_id_ = 1;
};

}  // namespace recycle_mission

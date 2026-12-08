#include "recycle_mission_core/logic/object_map.hpp"

#include <algorithm>
#include <cmath>
#include <tuple>

namespace recycle_mission
{

double MapItem::std_xy() const
{
  if (w <= 0.0) {
    return 0.0;
  }
  const Vec2 m = position();
  const double vx = std::max(0.0, wxx / w - m.x * m.x);
  const double vy = std::max(0.0, wyy / w - m.y * m.y);
  return std::sqrt(vx + vy);
}

double ObjectMap::weight(const Observation & o, const Vec2 & camera) const
{
  const double r = distance(camera, {o.x, o.y});
  if (r > p_.max_range_m) {
    return 0.0;
  }
  if (r <= p_.full_weight_range_m) {
    return 1.0;
  }
  const double k = p_.full_weight_range_m / r;
  return k * k;
}

bool ObjectMap::try_confirm(MapItem & it) const
{
  if (it.confirmed) {
    return false;
  }
  if (it.observations >= p_.confirm_observations && it.std_xy() <= p_.confirm_std_m) {
    it.confirmed = true;
    return true;
  }
  return false;
}

std::vector<uint32_t> ObjectMap::add_frame(const std::vector<Observation> & frame, const Vec2 & camera, double now_s)
{
  // 쓸 관측 (깊이 있고 너무 멀지 않은 것)
  std::vector<std::pair<const Observation *, double>> obs;
  for (const auto & o : frame) {
    if (!std::isfinite(o.x) || !std::isfinite(o.y)) {
      continue;
    }
    const double wgt = weight(o, camera);
    if (wgt > 0.0) {
      obs.emplace_back(&o, wgt);
    }
  }
  // 가까운 짝부터: (거리, 관측, 항목)
  std::vector<std::tuple<double, std::size_t, std::size_t>> pairs;
  for (std::size_t i = 0; i < obs.size(); ++i) {
    const auto & o = *obs[i].first;
    for (std::size_t j = 0; j < items_.size(); ++j) {
      const auto & it = items_[j];
      if (it.cls != o.cls) {
        continue;
      }
      const double d = distance(it.position(), {o.x, o.y});
      if (d <= p_.gate_m + 2.0 * it.std_xy()) {
        pairs.emplace_back(d, i, j);
      }
    }
  }
  std::sort(pairs.begin(), pairs.end());
  std::vector<int> obs_to_item(obs.size(), -1);
  std::vector<bool> item_used(items_.size(), false);
  for (const auto & [d, i, j] : pairs) {
    (void)d;
    if (obs_to_item[i] >= 0 || item_used[j]) {
      continue;
    }
    obs_to_item[i] = static_cast<int>(j);
    item_used[j] = true;
  }
  std::vector<uint32_t> newly;
  for (std::size_t i = 0; i < obs.size(); ++i) {
    const auto & o = *obs[i].first;
    const double wgt = obs[i].second;
    MapItem * it = nullptr;
    if (obs_to_item[i] >= 0) {
      it = &items_[static_cast<std::size_t>(obs_to_item[i])];
    } else {
      items_.push_back(MapItem{});
      it = &items_.back();
      it->id = next_id_++;
      it->cls = o.cls;
      it->first_seen = now_s;
    }
    it->w += wgt;
    it->wx += wgt * o.x;
    it->wy += wgt * o.y;
    it->wz += wgt * o.z;
    it->wxx += wgt * o.x * o.x;
    it->wyy += wgt * o.y * o.y;
    it->observations += 1;
    it->score_sum += o.score;
    it->max_score = std::max(it->max_score, o.score);
    if (it->axis_length <= 0.0 && o.length > 0.0 && std::isfinite(o.axis_yaw) && std::isfinite(o.length)) {
      it->axis_yaw = o.axis_yaw;
      it->axis_length = o.length;
    }
    it->last_seen = now_s;
    if (try_confirm(*it)) {
      newly.push_back(it->id);
    }
  }
  return newly;
}

std::optional<uint32_t> ObjectMap::seed(const std::string & cls, const Vec2 & xy, int seen, double now_s)
{
  // 이미 같은 물체가 있으면 그 항목에 더한다 (스캔 결과를 무게 1 관측 seen 번으로)
  MapItem * it = nullptr;
  double best = p_.gate_m;
  for (auto & c : items_) {
    if (c.cls != cls) {
      continue;
    }
    const double d = distance(c.position(), xy);
    if (d <= best + 2.0 * c.std_xy()) {
      best = d;
      it = &c;
    }
  }
  if (it == nullptr) {
    items_.push_back(MapItem{});
    it = &items_.back();
    it->id = next_id_++;
    it->cls = cls;
    it->first_seen = now_s;
  }
  const int n = std::max(1, seen);
  it->w += n;
  it->wx += n * xy.x;
  it->wy += n * xy.y;
  it->wxx += n * xy.x * xy.x;
  it->wyy += n * xy.y * xy.y;
  it->observations += n;
  it->score_sum += n * 1.0;
  it->max_score = std::max(it->max_score, 1.0);
  it->last_seen = now_s;
  it->seeded = true;
  if (try_confirm(*it)) {
    return it->id;
  }
  return std::nullopt;
}

std::size_t ObjectMap::remove_near(const std::string & cls, const Vec2 & xy)
{
  const auto before = items_.size();
  items_.erase(std::remove_if(items_.begin(), items_.end(), [&](const MapItem & it) {
      return (cls.empty() || it.cls == cls) && distance(it.position(), xy) <= p_.remove_radius_m;
    }), items_.end());
  return before - items_.size();
}

void ObjectMap::prune(double now_s)
{
  items_.erase(std::remove_if(items_.begin(), items_.end(), [&](const MapItem & it) {
      return !it.confirmed && now_s - it.last_seen > p_.tentative_timeout_s;
    }), items_.end());
}

std::vector<MapItem> ObjectMap::confirmed() const
{
  std::vector<MapItem> out;
  for (const auto & it : items_) {
    if (it.confirmed) {
      out.push_back(it);
    }
  }
  return out;
}

}  // namespace recycle_mission

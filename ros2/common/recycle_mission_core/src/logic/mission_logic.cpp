#include "recycle_mission_core/logic/mission_logic.hpp"

#include <cstdio>

#include <algorithm>
#include <cmath>
#include <limits>

namespace recycle_mission
{

double wrap_angle(double a) { return std::atan2(std::sin(a), std::cos(a)); }

double distance(const Vec2 & a, const Vec2 & b) { return std::hypot(a.x - b.x, a.y - b.y); }

Vec2 position(const Pose2d & p) { return {p.x, p.y}; }

Vec2 to_world(const Pose2d & p, const Vec2 & v)
{
  const double c = std::cos(p.yaw), s = std::sin(p.yaw);
  return {p.x + c * v.x - s * v.y, p.y + s * v.x + c * v.y};
}

Vec2 to_local(const Pose2d & p, const Vec2 & w)
{
  const double c = std::cos(p.yaw), s = std::sin(p.yaw);
  const double dx = w.x - p.x, dy = w.y - p.y;
  return {c * dx + s * dy, -s * dx + c * dy};
}

namespace
{
double bearing(const Pose2d & from, const Vec2 & to)
{
  const double dx = to.x - from.x, dy = to.y - from.y;
  // 같은 점이면 현재 방향 유지
  return (std::hypot(dx, dy) < 1e-9) ? from.yaw : std::atan2(dy, dx);
}
}  // namespace

Pose2d standoff_pose(const Pose2d & robot, const Vec2 & object, double standoff)
{
  const double th = bearing(robot, object);
  return {object.x - standoff * std::cos(th), object.y - standoff * std::sin(th), th};
}

Pose2d grasp_pose(const Pose2d & robot, const Vec2 & object, const Vec2 & cell)
{
  const double th = bearing(robot, object);
  const double c = std::cos(th), s = std::sin(th);
  return {object.x - (c * cell.x - s * cell.y), object.y - (s * cell.x + c * cell.y), th};
}

Pose2d pre_pose(const Pose2d & goal, double back)
{
  return {goal.x - back * std::cos(goal.yaw), goal.y - back * std::sin(goal.yaw), goal.yaw};
}

Pose2d verify_pose(const Pose2d & robot, const Vec2 & object, double min_dist, double max_dist)
{
  const double d = distance(position(robot), object);
  if (d >= min_dist && d <= max_dist) {
    return {robot.x, robot.y, bearing(robot, object)};
  }
  const double r = d < min_dist ? min_dist : max_dist;
  // 물체→차체 방향 (같은 점이면 현재 방향의 반대쪽으로 물러남)
  const double away = d < 1e-9 ? robot.yaw + M_PI : std::atan2(robot.y - object.y, robot.x - object.x);
  return {object.x + r * std::cos(away), object.y + r * std::sin(away), wrap_angle(away + M_PI)};
}

ArmLookAt arm_look_at(const Pose2d & robot, const Vec2 & target, double j1x, double min_dist, double max_dist,
  double max_joint1)
{
  constexpr double kDeg = M_PI / 180.0;
  const Vec2 b = to_local(robot, target);  // base_footprint
  ArmLookAt a;
  a.dist = std::hypot(b.x - j1x, b.y);
  a.joint1 = a.dist < 1e-9 ? 0.0 : std::atan2(b.y, b.x - j1x);
  char buf[160];
  if (a.dist < min_dist || a.dist > max_dist) {
    std::snprintf(buf, sizeof(buf), "거리 %.2f m — 팔로 보기 범위 %.2f~%.2f m 밖", a.dist, min_dist, max_dist);
    a.why = buf;
    return a;
  }
  if (std::fabs(a.joint1) > max_joint1) {
    std::snprintf(buf, sizeof(buf), "방향 %+.0f° — joint1 한도 ±%.0f° 밖", a.joint1 / kDeg, max_joint1 / kDeg);
    a.why = buf;
    return a;
  }
  a.ok = true;
  std::snprintf(buf, sizeof(buf), "거리 %.2f m, joint1 %+.0f°", a.dist, a.joint1 / kDeg);
  a.why = buf;
  return a;
}

// ---------- 관측 ----------
double Cluster::std_xy() const
{
  const Vec2 m = mean();
  const double vx = std::max(0.0, sxx / n - m.x * m.x);
  const double vy = std::max(0.0, syy / n - m.y * m.y);
  return std::sqrt(vx + vy);
}

void ObservationMerger::add(const Observation & o)
{
  Cluster * best = nullptr;
  double best_d = radius_;
  for (auto & c : clusters_) {
    if (c.cls != o.cls) {
      continue;
    }
    const double d = distance(c.mean(), {o.x, o.y});
    if (d <= best_d) {
      best_d = d;
      best = &c;
    }
  }
  if (best == nullptr) {
    clusters_.push_back(Cluster{});
    best = &clusters_.back();
    best->cls = o.cls;
  }
  best->sx += o.x;
  best->sy += o.y;
  best->sz += o.z;
  best->sxx += o.x * o.x;
  best->syy += o.y * o.y;
  best->score_sum += o.score;
  best->max_score = std::max(best->max_score, o.score);
  if (best->axis_length <= 0.0 && o.length > 0.0 && std::isfinite(o.axis_yaw) && std::isfinite(o.length)) {
    best->axis_yaw = o.axis_yaw;
    best->axis_length = o.length;
  }
  ++best->n;
}

std::optional<MeanStd> mean_std(const std::vector<Observation> & obs)
{
  if (obs.empty()) {
    return std::nullopt;
  }
  MeanStd r;
  for (const auto & o : obs) {
    r.mean.x += o.x;
    r.mean.y += o.y;
    r.z += o.z;
  }
  const double n = static_cast<double>(obs.size());
  r.mean.x /= n;
  r.mean.y /= n;
  r.z /= n;
  double v = 0.0;
  for (const auto & o : obs) {
    v += (o.x - r.mean.x) * (o.x - r.mean.x) + (o.y - r.mean.y) * (o.y - r.mean.y);
  }
  r.std = std::sqrt(v / n);
  return r;
}

std::optional<Observation> nearest_match(
  const std::vector<Observation> & frame, const std::string & cls, const Vec2 & near, double radius)
{
  std::optional<Observation> best;
  double best_d = radius;
  for (const auto & o : frame) {
    if (o.cls != cls) {
      continue;
    }
    const double d = distance(near, {o.x, o.y});
    if (d <= best_d) {
      best_d = d;
      best = o;
    }
  }
  return best;
}

// ---------- 재시도 ----------
int RetryBook::record_failure(const std::string & cls, const Vec2 & p)
{
  if (excluded_classes_.count(cls)) {
    return kExcluded;
  }
  for (auto & e : entries_) {
    if (e.cls == cls && distance(e.p, p) <= radius_) {
      e.p = p;  // 최근 위치로 갱신
      return ++e.count;
    }
  }
  entries_.push_back({cls, p, 1});
  return 1;
}

int RetryBook::failures(const std::string & cls, const Vec2 & p) const
{
  if (excluded_classes_.count(cls)) {
    return kExcluded;
  }
  for (const auto & e : entries_) {
    if (e.cls == cls && distance(e.p, p) <= radius_) {
      return e.count;
    }
  }
  return 0;
}

void RetryBook::exclude(const std::string & cls, const Vec2 & p)
{
  for (auto & e : entries_) {
    if (e.cls == cls && distance(e.p, p) <= radius_) {
      e.count = kExcluded;
      return;
    }
  }
  entries_.push_back({cls, p, kExcluded});
}

void RetryBook::exclude_class(const std::string & cls)
{
  excluded_classes_.insert(cls);
  entries_.push_back({cls, {0.0, 0.0}, kExcluded});
}

bool vlm_allows(bool accepted, const std::string & answer, const std::string & cls,
  const std::vector<std::string> & only)
{
  if (!accepted || answer == "error") {
    return false;
  }
  return only.empty() || answer == cls;
}

namespace
{
// 점 o 가 선분 a-b 에서 clearance 안에 있고 양 끝 사이(끝점 제외)에 투영되면 그 위치 t (0~1), 아니면 음수
double blocking_t(const Vec2 & a, const Vec2 & b, const Vec2 & o, double clearance)
{
  const double dx = b.x - a.x, dy = b.y - a.y;
  const double len2 = dx * dx + dy * dy;
  if (len2 < 1e-9) {
    return -1.0;
  }
  const double t = ((o.x - a.x) * dx + (o.y - a.y) * dy) / len2;
  if (t <= 0.0 || t >= 1.0) {
    return -1.0;
  }
  const double px = a.x + t * dx - o.x, py = a.y + t * dy - o.y;
  return std::hypot(px, py) < clearance ? t : -1.0;
}

int count_blocking(const Vec2 & a, const Vec2 & b, const std::vector<Vec2> & obs, double clearance)
{
  int n = 0;
  for (const auto & o : obs) {
    n += blocking_t(a, b, o, clearance) >= 0.0 ? 1 : 0;
  }
  return n;
}
}  // namespace

std::vector<Vec2> detour_waypoints(const Vec2 & a, const Vec2 & b, const std::vector<Vec2> & obstacles,
  double clearance)
{
  const Vec2 * first = nullptr;
  double first_t = 2.0;
  for (const auto & o : obstacles) {
    const double t = blocking_t(a, b, o, clearance);
    if (t >= 0.0 && t < first_t) {
      first_t = t;
      first = &o;
    }
  }
  if (!first) {
    return {};
  }
  const double len = distance(a, b);
  const Vec2 n{-(b.y - a.y) / len, (b.x - a.x) / len};  // 진행 방향 왼쪽
  const double off = clearance + 0.03;
  std::optional<Vec2> best;
  int best_block = 0;
  double best_len = 0.0;
  for (const double side : {1.0, -1.0}) {
    const Vec2 w{first->x + side * off * n.x, first->y + side * off * n.y};
    const int block = count_blocking(a, w, obstacles, clearance) + count_blocking(w, b, obstacles, clearance);
    const double l = distance(a, w) + distance(w, b);
    if (!best || block < best_block || (block == best_block && l < best_len)) {
      best = w;
      best_block = block;
      best_len = l;
    }
  }
  return {*best};
}

namespace
{
// 짝홀 규칙 (다각형 꼭짓점 순서 무관)
bool inside_polygon(const std::vector<Vec2> & poly, double x, double y)
{
  bool inside = false;
  for (std::size_t i = 0, j = poly.size() - 1; i < poly.size(); j = i++) {
    const Vec2 & a = poly[i];
    const Vec2 & b = poly[j];
    if ((a.y > y) != (b.y > y) && x < a.x + (y - a.y) * (b.x - a.x) / (b.y - a.y)) {
      inside = !inside;
    }
  }
  return inside;
}

// 오목한 경기장에서는 같은 방위에 있는 점이라도 벽 너머일 수 있다. 로봇이 경계 바로 밖에 있는 경우는
// 처음 경기장에 들어갈 때까지만 허용하고, 한 번 들어온 뒤 경계를 다시 벗어나는 선분은 가려진 것으로 본다.
bool visible_in_polygon(const std::vector<Vec2> & poly, const Vec2 & from, const Vec2 & to)
{
  const double d = distance(from, to);
  const int steps = std::max(1, static_cast<int>(std::ceil(d / 0.025)));
  bool entered = inside_polygon(poly, from.x, from.y);
  for (int i = 1; i <= steps; ++i) {
    const double t = static_cast<double>(i) / static_cast<double>(steps);
    const bool inside = inside_polygon(poly, from.x + t * (to.x - from.x), from.y + t * (to.y - from.y));
    if (inside) {
      entered = true;
    } else if (entered && i < steps) {
      return false;
    }
  }
  return entered;
}

// 카메라 중심선이 실제로 볼 수 있는 바닥 길이. 화각 가장자리에만 내부 점이 걸리고 중심은 벽인 후보를 거른다.
double visible_floor_depth(const std::vector<Vec2> & poly, const Pose2d & robot, double angle,
  double min_dist, double max_dist)
{
  constexpr double kStep = 0.05;
  const double world = robot.yaw + angle;
  bool entered = false;
  double depth = 0.0;
  for (double r = std::max(0.0, min_dist); r <= max_dist; r += kStep) {
    const bool inside = inside_polygon(poly, robot.x + r * std::cos(world), robot.y + r * std::sin(world));
    if (inside) {
      entered = true;
      depth += kStep;
    } else if (entered) {
      break;
    }
  }
  return depth;
}
}  // namespace

std::vector<double> sweep_angles(const Pose2d & robot, const std::vector<Vec2> & polygon, double hfov,
  double overlap, double min_dist, double limit, double min_share, double max_dist,
  std::optional<Vec2> focus_target)
{
  if (polygon.size() < 3) {
    return {};
  }
  double x0 = polygon[0].x, x1 = x0, y0 = polygon[0].y, y1 = y0;
  for (const auto & v : polygon) {
    x0 = std::min(x0, v.x);
    x1 = std::max(x1, v.x);
    y0 = std::min(y0, v.y);
    y1 = std::max(y1, v.y);
  }
  struct FloorPoint
  {
    double angle;
    double weight;
    bool covered = false;
  };
  // 보이는 바닥 표본. 오목한 경계 뒤쪽은 빼고, 먼 끝보다 탐지 누락 영향이 큰 근·중거리 바닥에 조금 더 무게를 준다.
  std::vector<FloorPoint> floor;
  constexpr double kGrid = 0.05;
  const double arena_diag = std::hypot(x1 - x0, y1 - y0);
  const double priority_range = std::max(min_dist + 0.25, arena_diag * 0.55);
  const Vec2 origin{robot.x, robot.y};
  double far_range = 0.0;
  for (const auto & v : polygon) {
    far_range = std::max(far_range, distance(origin, v));
  }
  for (double y = y0 + kGrid / 2.0; y < y1; y += kGrid) {
    for (double x = x0 + kGrid / 2.0; x < x1; x += kGrid) {
      const Vec2 p{x, y};
      const double d = distance(origin, p);
      if (focus_target) {
        const double dx = focus_target->x - origin.x, dy = focus_target->y - origin.y;
        const double length2 = dx * dx + dy * dy;
        if (length2 < 1e-6) {
          continue;
        }
        const double t = std::clamp(((x - origin.x) * dx + (y - origin.y) * dy) / length2, 0.0, 1.0);
        const double path_distance = std::hypot(x - origin.x - t * dx, y - origin.y - t * dy);
        if (path_distance > 0.35) {  // 차체 반폭·물체 크기·위치 오차를 포함하는 관측 통로
          continue;
        }
      }
      if (!inside_polygon(polygon, x, y) || d <= min_dist || (max_dist > 0.0 && d > max_dist) ||
        !visible_in_polygon(polygon, origin, p))
      {
        continue;
      }
      const double angle = wrap_angle(std::atan2(y - robot.y, x - robot.x) - robot.yaw);
      if (angle >= -limit - hfov / 2.0 && angle <= limit + hfov / 2.0) {
        const double q = d / priority_range;
        floor.push_back({angle, 1.0 / (1.0 + 0.35 * q * q), false});
      }
    }
  }
  if (floor.empty()) {
    return {};
  }
  const double half = hfov / 2.0 * (1.0 - overlap);  // 한 장이 확실히 덮는 반폭
  if (!(half > 0.0)) {
    return {};
  }
  double total_weight = 0.0;
  std::vector<double> candidates;
  candidates.reserve(floor.size());
  for (const auto & p : floor) {
    total_weight += p.weight;
    candidates.push_back(std::clamp(p.angle, -limit, limit));
  }
  std::sort(candidates.begin(), candidates.end());
  candidates.erase(std::unique(candidates.begin(), candidates.end(), [](double a, double b) {
    return std::abs(a - b) < M_PI / 360.0;  // 0.5°보다 가까운 후보는 같은 자세
  }), candidates.end());

  const double minimum_gain = std::max(0.0, min_share) * total_weight;
  std::vector<double> angles;
  double current = 0.0;
  while (true) {
    double best = 0.0;
    double best_gain = 0.0;
    double best_score = 0.0;
    for (const double a : candidates) {
      // 이미 고른 자세와 유효 반폭보다 가까운 장은 중복으로 본다.
      if (std::any_of(angles.begin(), angles.end(), [a, half](double used) {return std::abs(a - used) < half;})) {
        continue;
      }
      const double ray_max = max_dist > 0.0 ? max_dist : far_range + kGrid;
      if (visible_floor_depth(polygon, robot, a, min_dist, ray_max) < 0.20) {
        continue;
      }
      double gain = 0.0;
      for (const auto & p : floor) {
        if (!p.covered && std::abs(p.angle - a) <= half) {
          gain += p.weight;
        }
      }
      // 같은 면적이면 현재 joint1 에서 가까운 자세를 먼저 골라 불필요한 왕복을 줄인다.
      const double score = gain / (1.0 + 0.12 * std::abs(a - current));
      if (score > best_score) {
        best = a;
        best_gain = gain;
        best_score = score;
      }
    }
    if (best_gain + 1e-12 < minimum_gain || best_score <= 0.0) {
      break;
    }
    angles.push_back(best);
    current = best;
    for (auto & p : floor) {
      if (std::abs(p.angle - best) <= half) {
        p.covered = true;
      }
    }
  }
  return angles;
}

std::optional<std::size_t> select_target(
  const std::vector<Cluster> & clusters, const Pose2d & robot, const SelectParams & p, const RetryBook & retries)
{
  std::optional<std::size_t> best;
  double best_d = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < clusters.size(); ++i) {
    const Cluster & c = clusters[i];
    if (!p.classes.empty() && std::find(p.classes.begin(), p.classes.end(), c.cls) == p.classes.end()) {
      continue;
    }
    if (c.n < p.min_observations || c.mean_score() < p.min_score) {
      continue;
    }
    if (retries.failures(c.cls, c.mean()) > p.max_retries) {
      continue;
    }
    const double d = distance(position(robot), c.mean());
    if (d > p.max_distance || d >= best_d) {
      continue;
    }
    best_d = d;
    best = i;
  }
  return best;
}

// ---------- 이동 ----------
const char * to_string(GoToPhase p)
{
  switch (p) {
    case GoToPhase::ROTATE_TO_PATH: return "rotate_to_path";
    case GoToPhase::DRIVE: return "drive";
    case GoToPhase::ROTATE_FINAL: return "rotate_final";
    case GoToPhase::DONE: return "done";
  }
  return "?";
}

namespace
{
double clamp_abs(double v, double hi) { return std::clamp(v, -hi, hi); }

Twist2d rotate_cmd(double err, const GoToParams & p)
{
  double w = clamp_abs(p.k_angular * err, p.max_angular);
  if (std::abs(w) < p.min_angular) {
    w = std::copysign(std::min(p.min_angular, p.max_angular), err);
  }
  return {0.0, w};
}

GoToStep arrived(const Pose2d & cur, const Pose2d & goal, const GoToParams & p)
{
  if (!p.final_yaw) {
    return {{}, GoToPhase::DONE};
  }
  const double err = wrap_angle(goal.yaw - cur.yaw);
  if (std::abs(err) < p.yaw_tolerance) {
    return {{}, GoToPhase::DONE};
  }
  return {rotate_cmd(err, p), GoToPhase::ROTATE_FINAL};
}
}  // namespace

GoToStep goto_step(GoToPhase phase, const Pose2d & cur, const Pose2d & goal, const GoToParams & p)
{
  const double dx = goal.x - cur.x, dy = goal.y - cur.y;
  const double dist = std::hypot(dx, dy);
  switch (phase) {
    case GoToPhase::DONE:
      return {{}, GoToPhase::DONE};
    case GoToPhase::ROTATE_FINAL:
      return arrived(cur, goal, p);
    case GoToPhase::ROTATE_TO_PATH: {
        if (dist < p.position_tolerance) {
          return arrived(cur, goal, p);
        }
        const double err = wrap_angle(std::atan2(dy, dx) - cur.yaw);
        // 12-11: 목표가 가까우면 옆으로 4 cm 어긋남에 해당하는 각도까지 허용 (0.2~0.5 m 목표에서 제자리 회전이 60 s 도는 문제, bag 18:47:31)
        const double lateral_tol = std::clamp(std::atan2(0.04, dist), p.yaw_tolerance, p.heading_tolerance);
        const double tol = dist < p.near_goal_drive ? p.heading_tolerance : lateral_tol;
        if (std::abs(err) >= tol) {
          return {rotate_cmd(err, p), GoToPhase::ROTATE_TO_PATH};
        }
        [[fallthrough]];
      }
    case GoToPhase::DRIVE: {
        if (dist < p.position_tolerance) {
          return arrived(cur, goal, p);
        }
        const double err = wrap_angle(std::atan2(dy, dx) - cur.yaw);
        const double along = dist * std::cos(err);
        if (along <= 0.0) {
          // 지나쳤다. 조금이면 도착으로, 많이면 다시 돌아서 간다.
          if (dist < 3.0 * p.position_tolerance) {
            return arrived(cur, goal, p);
          }
          return {rotate_cmd(err, p), GoToPhase::ROTATE_TO_PATH};
        }
        if (std::abs(err) > p.heading_tolerance) {
          return {rotate_cmd(err, p), GoToPhase::ROTATE_TO_PATH};
        }
        const double v = std::clamp(p.k_linear * along, std::min(p.min_linear, p.max_linear), p.max_linear);
        // 가까우면 방위가 불안정하므로 방향 보정을 끈다
        const double w = dist > p.steer_off_distance ? clamp_abs(p.k_angular * err, p.max_angular) : 0.0;
        return {{v, w}, GoToPhase::DRIVE};
      }
  }
  return {{}, GoToPhase::DONE};
}

GoToStep reverse_step(const Pose2d & cur, const Pose2d & goal, const GoToParams & p)
{
  // goal 은 뒤쪽: 남은 거리 = (cur − goal) 의 goal 방향 성분
  const double remain = (cur.x - goal.x) * std::cos(goal.yaw) + (cur.y - goal.y) * std::sin(goal.yaw);
  if (remain < p.position_tolerance) {
    return {{}, GoToPhase::DONE};
  }
  const double v = -std::clamp(p.k_linear * remain, std::min(p.min_linear, p.max_linear), p.max_linear);
  const double w = clamp_abs(p.k_angular * wrap_angle(goal.yaw - cur.yaw), p.max_angular);
  return {{v, w}, GoToPhase::DRIVE};
}

double sector_min_range(
  const std::vector<float> & ranges, double angle_min, double angle_increment, double range_min,
  double range_max, double half_angle, double yaw_offset)
{
  double best = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < ranges.size(); ++i) {
    const double r = ranges[i];
    if (!std::isfinite(r) || r < range_min || r > range_max) {
      continue;
    }
    const double a = wrap_angle(angle_min + static_cast<double>(i) * angle_increment + yaw_offset);
    if (std::abs(a) <= half_angle) {
      best = std::min(best, r);
    }
  }
  return best;
}

double sector_min_range(
  const std::vector<float> & ranges, double angle_min, double angle_increment, double range_min,
  double range_max, double half_angle, double yaw_offset, const Vec2 & ignore, double ignore_r)
{
  double best = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < ranges.size(); ++i) {
    const double r = ranges[i];
    if (!std::isfinite(r) || r < range_min || r > range_max) {
      continue;
    }
    const double a = wrap_angle(angle_min + static_cast<double>(i) * angle_increment + yaw_offset);
    if (std::abs(a) > half_angle) {
      continue;
    }
    if (std::hypot(r * std::cos(a) - ignore.x, r * std::sin(a) - ignore.y) < ignore_r) {
      continue;
    }
    best = std::min(best, r);
  }
  return best;
}

// ---------- 미션 3계층 ----------
const char * to_string(Mission m)
{
  switch (m) {
    case Mission::IDLE: return "IDLE";
    case Mission::RUN: return "RUN";
    case Mission::COMPLETE: return "COMPLETE";
    case Mission::ERROR: return "ERROR";
  }
  return "?";
}

const char * to_string(MissionResult r)
{
  switch (r) {
    case MissionResult::NONE: return "";
    case MissionResult::SUCCESS: return "success";
    case MissionResult::NO_TARGET: return "no_target";
    case MissionResult::CYCLE_LIMIT: return "cycle_limit";
    case MissionResult::HOLD: return "hold";
  }
  return "";
}

const char * to_string(Task t)
{
  switch (t) {
    case Task::SEARCH: return "Search";
    case Task::DRIVE: return "Drive";
    case Task::PICK: return "Pick";
    case Task::PLACE: return "Place";
    case Task::FAIL: return "Fail";
    case Task::RETRY: return "Retry";
  }
  return "?";
}

const char * to_string(Action a)
{
  switch (a) {
    case Action::NONE: return "";
    case Action::DETECT_ITEMS: return "DETECT_ITEMS";
    case Action::ESTIMATE_POSE: return "ESTIMATE_POSE";
    case Action::SELECT_TARGET: return "SELECT_TARGET";
    case Action::SET_DRIVE_GOAL: return "SET_DRIVE_GOAL";
    case Action::PLAN_PATH: return "PLAN_PATH";
    case Action::PATH_CHECK: return "PATH_CHECK";
    case Action::FOLLOW_PATH: return "FOLLOW_PATH";
    case Action::RELOCALIZE: return "RELOCALIZE";
    case Action::ARRIVE_CHECK: return "ARRIVE_CHECK";
    case Action::CONFIRM_TARGET: return "CONFIRM_TARGET";
    case Action::ALIGN_BASE: return "ALIGN_BASE";
    case Action::MOVE_ARM_TO_PREGRASP: return "MOVE_ARM_TO_PREGRASP";
    case Action::APPROACH_OBJECT: return "APPROACH_OBJECT";
    case Action::CLOSE_GRIPPER: return "CLOSE_GRIPPER";
    case Action::LIFT_OBJECT: return "LIFT_OBJECT";
    case Action::CHECK_GRASP_SUCCESS: return "CHECK_GRASP_SUCCESS";
    case Action::MOVE_ARM_TO_PLACE_POSE: return "MOVE_ARM_TO_PLACE_POSE";
    case Action::OPEN_GRIPPER: return "OPEN_GRIPPER";
    case Action::RETRACT_ARM: return "RETRACT_ARM";
    case Action::CHECK_RELEASE_SUCCESS: return "CHECK_RELEASE_SUCCESS";
    case Action::CONFIRM_IN_BIN: return "CONFIRM_IN_BIN";
    case Action::CLASSIFY_FAILURE: return "CLASSIFY_FAILURE";
    case Action::SAFE_ARM: return "SAFE_ARM";
    case Action::SELECT_RETRY: return "SELECT_RETRY";
  }
  return "";
}

std::optional<Action> action_from_string(const std::string & name)
{
  for (int i = static_cast<int>(Action::DETECT_ITEMS); i <= static_cast<int>(Action::SELECT_RETRY); ++i) {
    const auto a = static_cast<Action>(i);
    if (name == to_string(a)) {
      return a;
    }
  }
  return std::nullopt;
}

const char * to_string(DriveTarget g)
{
  switch (g) {
    case DriveTarget::NONE: return "";
    case DriveTarget::OBJECT: return "OBJECT";
    case DriveTarget::BIN: return "BIN";
  }
  return "";
}

std::string stage_name(Task t, Action a)
{
  const std::string act = to_string(a);
  return act.empty() ? std::string(to_string(t)) : std::string(to_string(t)) + "/" + act;
}

namespace
{
// 팔 PICK 안 순서 (앞으로만 간다). PICK 의 팔 구간이 아니면 0
int pick_arm_rank(Action a)
{
  switch (a) {
    case Action::MOVE_ARM_TO_PREGRASP: return 1;
    case Action::APPROACH_OBJECT: return 2;
    case Action::CLOSE_GRIPPER: return 3;
    case Action::LIFT_OBJECT: return 4;
    case Action::CHECK_GRASP_SUCCESS: return 5;
    default: return 0;
  }
}
}  // namespace

Action pick_action_for_arm_stage(Action cur, const std::string & stage)
{
  if (pick_arm_rank(cur) == 0) {
    return cur;  // 팔 PICK 중이 아님
  }
  Action to = cur;
  if (stage == "descend" || stage == "grasp") {
    to = Action::APPROACH_OBJECT;
  } else if (stage == "close") {
    to = Action::CLOSE_GRIPPER;
  } else if (stage == "lift" || stage == "carry") {
    to = Action::LIFT_OBJECT;
  }
  return pick_arm_rank(to) > pick_arm_rank(cur) ? to : cur;
}

Action pick_action_for_arm_result(Action cur, bool ok, const std::string & msg)
{
  if (pick_arm_rank(cur) == 0) {
    return cur;
  }
  if (ok || msg.find("빈손") != std::string::npos) {  // arm_task_server 빈손 판정 (닫은 뒤·들어 올린 뒤)
    return Action::CHECK_GRASP_SUCCESS;
  }
  if (msg.find("그리퍼가 닫히지 않음") != std::string::npos) {
    return Action::CLOSE_GRIPPER;
  }
  return cur;
}

std::string failure_code_name(uint16_t code)
{
  static const char * const kNames[] = {"", "CANCELED", "BUSY", "INVALID_GOAL", "STALE_INPUT", "TF_FAIL", "TIMEOUT",
    "ODOM_LOST", "SCAN_LOST", "BLOCKED", "NAV_FAILED", "STALLED", "DROPPED", "NO_TARGET", "HOLD", "VLM_REJECTED",
    "VLM_ERROR", "TARGET_MOVED", "ARM_FAILED", "VLA_FAILED", "GRASP_EMPTY", "RELEASE_FAILED", "NOT_IN_BIN",
    "UNOBSERVED", "SAFETY_STOP", "INTERLOCK", "LEASE_EXPIRED", "CONFIG_ERROR", "MASTER_LOST"};
  if (code < sizeof(kNames) / sizeof(kNames[0])) {
    return kNames[code];
  }
  return "CODE_" + std::to_string(code);
}

const char * to_string(RetryTarget t)
{
  switch (t) {
    case RetryTarget::SEARCH: return "SEARCH";
    case RetryTarget::PICK: return "PICK";
    case RetryTarget::PLACE: return "PLACE";
    case RetryTarget::DRIVE_BIN: return "DRIVE_BIN";
    case RetryTarget::ERROR: return "ERROR";
  }
  return "";
}

RetryTarget retry_policy(const RetryInput & in)
{
  if (!in.enabled) {
    return RetryTarget::SEARCH;  // 예전 동작: 항상 다시 찾기
  }
  switch (in.code) {
    case fc::SAFETY_STOP:
    case fc::LEASE_EXPIRED:
    case fc::CONFIG_ERROR:
    case fc::MASTER_LOST:
      // 안전 정지·생존 신호 끊김·설정 오류·하위 Master 사망: 다시 시도하지 않고 사람 확인
      // (ERROR 전 팔 안전 자세는 recover_before_error 가 정한다)
      return RetryTarget::ERROR;
    default:
      break;
  }
  // 팔 서버·운반 감시가 빈손을 확인한 실패는 들고 있다고 보지 않는다
  const bool holding = in.holding && in.code != fc::GRASP_EMPTY && in.code != fc::DROPPED;
  // 집기 실패 (빈손 판정·팔 실패) 인데 빈손이면 같은 물체를 다시 (재관측부터). 한도를 넘으면 RetryBook 이 제외 → 다시 찾기.
  // 팔 계획이 도달 불가 (IK 해 없음) 면 다시 해도 같다 → 다시 찾기 (Fail 이 그 물체를 제외)
  if (in.task == Task::PICK && (in.code == fc::GRASP_EMPTY || in.code == fc::ARM_FAILED) && !holding) {
    if (in.arm_unreachable) {
      return RetryTarget::SEARCH;
    }
    return in.target_valid && in.target_failures <= in.max_retries ? RetryTarget::PICK : RetryTarget::SEARCH;
  }
  // 놓기 팔 실패인데 아직 들고 있으면 한 번 더 놓기, 그래도 안 되면 사람 확인 (든 채 다시 찾으러 다니지 않음)
  if (in.task == Task::PLACE && in.action != Action::CONFIRM_IN_BIN && holding &&
    (in.code == fc::ARM_FAILED || in.code == fc::RELEASE_FAILED || in.code == fc::INTERLOCK))
  {
    return in.place_retries < kPlaceRetryMax ? RetryTarget::PLACE : RetryTarget::ERROR;
  }
  // 그 밖인데 아직 들고 있음 (수거함 가는 길 막힘·주행 실패, 놓은 뒤 확인 실패인데 들고 있음 등):
  // 다른 물체를 찾거나 집으러 가지 않고 수거함으로 다시 (같은 목표 실패 한도), 넘으면 사람 확인
  if (holding) {
    return in.target_valid && in.target_failures <= in.max_retries ? RetryTarget::DRIVE_BIN : RetryTarget::ERROR;
  }
  // VLM 거부 (그 물체 제외) · 물체 흔들림·오래된 입력 · 주행 실패·막힘 · 떨어뜨림 · 수거 확인 실패·관측 불가 · 그 밖
  return RetryTarget::SEARCH;
}

RetryTarget after_recover(RetryTarget t, bool holding, bool target_valid)
{
  if ((t == RetryTarget::PLACE || t == RetryTarget::DRIVE_BIN) && !holding) {
    return RetryTarget::SEARCH;  // Recover 중 떨어뜨림 → 놓을 것이 없다
  }
  if ((t == RetryTarget::SEARCH || t == RetryTarget::PICK) && holding) {
    return target_valid ? RetryTarget::DRIVE_BIN : RetryTarget::ERROR;  // 든 채 다른 물체를 찾거나 집지 않는다
  }
  return t;
}

bool recover_before_error(uint16_t code, bool control_alive)
{
  return code != fc::SAFETY_STOP && control_alive;
}

bool arm_unreachable(const std::string & arm_message)
{
  return arm_message.find("IK 해 없음") != std::string::npos ||
         arm_message.find("IK 해가 모두 충돌 근사에 걸림") != std::string::npos;
}

TaskNext next_task(const TaskEnd & e)
{
  TaskNext n;
  auto run = [&n](Task t, DriveTarget g = DriveTarget::NONE) {
      n.mission = Mission::RUN;
      n.task = t;
      n.drive_target = g;
      return n;
    };
  auto complete = [&n](MissionResult r) {
      n.mission = Mission::COMPLETE;
      n.result = r;
      return n;
    };
  if (e.task == Task::SEARCH && e.hold) {
    return complete(MissionResult::HOLD);
  }
  auto error = [&n]() {
      n.mission = Mission::ERROR;
      return n;
    };
  if (e.task == Task::FAIL) {
    if (!e.ok) {
      return error();  // 원인 판단 실패 (방어)
    }
    if (e.retry_target == RetryTarget::ERROR) {
      // 복구하지 않을 원인 (안전 정지·lease·설정 오류·하위 Master 사망·놓기 재실패): control 이 살아 있으면 팔 안전 자세만
      return e.recover_before_error ? run(Task::RETRY) : error();
    }
    return run(Task::RETRY);
  }
  if (e.task == Task::RETRY) {
    if (!e.ok || e.retry_target == RetryTarget::ERROR) {
      return error();  // 팔을 안전 자세로 못 둠 · 안전 자세만 하고 사람 확인
    }
    if (e.holding) {  // 든 채: 한도와 무관하게 놓으러 가거나 사람 확인 (든 채 COMPLETE·SEARCH·PICK 하지 않음)
      switch (e.retry_target) {
        case RetryTarget::PLACE: return run(Task::PLACE);
        case RetryTarget::DRIVE_BIN: return run(Task::DRIVE, DriveTarget::BIN);
        default: return error();
      }
    }
    if (e.cycle_limit) {
      return complete(MissionResult::CYCLE_LIMIT);
    }
    switch (e.retry_target) {
      case RetryTarget::PICK: return run(Task::DRIVE, DriveTarget::OBJECT);  // 12-11: 집기 재시도는 제자리 재시도가 아니라 물체로 다시 접근 (target_far 반복 방지)
      case RetryTarget::PLACE: return run(Task::PLACE);
      case RetryTarget::DRIVE_BIN: return run(Task::DRIVE, DriveTarget::BIN);
      case RetryTarget::ERROR: return error();  // 위에서 처리 (방어)
      case RetryTarget::SEARCH: break;
    }
    return run(Task::SEARCH);
  }
  if (!e.ok) {
    return run(Task::FAIL);
  }
  switch (e.task) {
    case Task::SEARCH:
      if (!e.target_found) {
        return complete(e.collected ? MissionResult::SUCCESS : MissionResult::NO_TARGET);
      }
      return run(Task::DRIVE, DriveTarget::OBJECT);
    case Task::DRIVE:
      if (e.drive_target == DriveTarget::OBJECT) {
        return run(Task::PICK);
      }
      return e.drive_target == DriveTarget::BIN ? run(Task::PLACE) : run(Task::FAIL);
    case Task::PICK: return run(Task::DRIVE, DriveTarget::BIN);
    case Task::PLACE: return e.cycle_limit ? complete(MissionResult::CYCLE_LIMIT) : run(Task::SEARCH);
    case Task::FAIL:
    case Task::RETRY:
      break;  // 위에서 처리
  }
  return run(Task::FAIL);
}

bool can_start(Mission m, bool config_error)
{
  switch (m) {
    case Mission::IDLE:
    case Mission::COMPLETE:
      return true;
    case Mission::ERROR:
      return !config_error;
    case Mission::RUN:
      return false;
  }
  return false;
}


namespace
{
double seg_distance(const Vec2 & p, const Vec2 & a, const Vec2 & b)
{
  const double dx = b.x - a.x, dy = b.y - a.y, l2 = dx * dx + dy * dy;
  const double u = l2 > 1e-12 ? std::clamp(((p.x - a.x) * dx + (p.y - a.y) * dy) / l2, 0.0, 1.0) : 0.0;
  return std::hypot(p.x - (a.x + u * dx), p.y - (a.y + u * dy));
}
double wall_distance(const std::vector<Vec2> & poly, const Vec2 & p)
{
  double d = 1e9;
  for (std::size_t i = 0, j = poly.size() - 1; i < poly.size(); j = i++) {
    d = std::min(d, seg_distance(p, poly[j], poly[i]));
  }
  return d;
}
}  // namespace

bool covers(const SeenView & v, const Vec2 & p, const std::vector<Vec2> & poly, const ViewpointParams & q)
{
  const double d = distance(v.cam, p);
  if (d < q.min_dist || d > q.max_dist) {
    return false;
  }
  if (std::abs(wrap_angle(std::atan2(p.y - v.cam.y, p.x - v.cam.x) - v.yaw)) > q.hfov / 2.0) {
    return false;
  }
  return visible_in_polygon(poly, v.cam, p);
}

ViewpointPlan plan_viewpoint(const Pose2d & robot, const std::vector<Vec2> & poly, const std::vector<SeenView> & seen,
  const std::vector<Vec2> & objects, const std::vector<Vec2> & bins_unseen, const ViewpointParams & q)
{
  ViewpointPlan out;
  if (poly.size() < 3) {
    out.why = "경기장 다각형 없음";
    return out;
  }
  double x0 = poly[0].x, x1 = x0, y0 = poly[0].y, y1 = y0;
  for (const auto & v : poly) {
    x0 = std::min(x0, v.x); x1 = std::max(x1, v.x); y0 = std::min(y0, v.y); y1 = std::max(y1, v.y);
  }
  // 안 본 바닥 칸 (벽에 붙은 칸은 물체가 놓일 수 없어 뺀다)
  std::vector<Vec2> unseen;
  for (double y = y0 + q.grid / 2.0; y < y1; y += q.grid) {
    for (double x = x0 + q.grid / 2.0; x < x1; x += q.grid) {
      const Vec2 p{x, y};
      if (!inside_polygon(poly, x, y) || wall_distance(poly, p) < 0.05) {
        continue;
      }
      ++out.total;
      if (std::none_of(seen.begin(), seen.end(), [&](const SeenView & v) {return covers(v, p, poly, q);})) {
        unseen.push_back(p);
      }
    }
  }
  out.unseen = static_cast<int>(unseen.size());
  const double share = out.total > 0 ? static_cast<double>(out.unseen) / out.total : 0.0;
  if (share < q.min_unseen_share && bins_unseen.empty()) {
    char buf[96];
    std::snprintf(buf, sizeof(buf), "안 본 바닥 %.0f%% (%d/%d 칸), 못 본 수거함 없음 → 옮기지 않음", share * 100.0, out.unseen,
      out.total);
    out.why = buf;
    return out;
  }
  // 한 자리에서 360° (팔 joint1) 로 보이는가: 거리·경기장 가림만
  auto seeable = [&](const Vec2 & c, const Vec2 & p, double far) {
      const double d = distance(c, p);
      return d >= q.min_dist && d <= far && visible_in_polygon(poly, c, p);
    };
  double best = -1e9;
  Vec2 best_c{robot.x, robot.y};
  int best_gain = 0, best_bins = 0;
  for (double y = y0 + q.cand_grid / 2.0; y < y1; y += q.cand_grid) {
    if (q.center_band_y > 0.0 && std::abs(y - 0.5 * (y0 + y1)) > q.center_band_y) {
      continue;
    }
    for (double x = x0 + q.cand_grid / 2.0; x < x1; x += q.cand_grid) {
      const Vec2 c{x, y};
      if (!inside_polygon(poly, x, y) || wall_distance(poly, c) < q.wall_clear) {
        continue;
      }
      if (std::any_of(objects.begin(), objects.end(), [&](const Vec2 & o) {return distance(o, c) < q.obj_clear;}) ||
        std::any_of(bins_unseen.begin(), bins_unseen.end(), [&](const Vec2 & b) {return distance(b, c) < q.wall_clear;}))
      {
        continue;
      }
      int gain = 0, bins = 0;
      for (const auto & p : unseen) {
        gain += seeable(c, p, q.max_dist) ? 1 : 0;
      }
      for (const auto & b : bins_unseen) {
        bins += seeable(c, b, q.max_dist - 0.2) ? 1 : 0;  // 태그는 조금 더 가까이서
      }
      const double score = gain + q.bin_weight * bins - q.dist_cost * distance(c, {robot.x, robot.y});
      if (score > best) {
        best = score; best_c = c; best_gain = gain; best_bins = bins;
      }
    }
  }
  if (best_gain + best_bins == 0) {
    out.why = "새로 보일 곳이 있는 자리가 없음 (안 본 바닥 " + std::to_string(out.unseen) + " 칸)";
    return out;
  }
  // 그 자리에서 볼 것: 새로 보일 바닥 칸 (무게 1) + 수거함 (무게 bin_weight). 차체 방향 = 무게 중심 쪽
  struct T { Vec2 p; double w; bool done = false; };
  std::vector<T> targets;
  double sx = 0.0, sy = 0.0, sw = 0.0;
  for (const auto & p : unseen) {
    if (seeable(best_c, p, q.max_dist)) {targets.push_back({p, 1.0}); }
  }
  for (const auto & b : bins_unseen) {
    if (seeable(best_c, b, q.max_dist - 0.2)) {targets.push_back({b, q.bin_weight}); }
  }
  for (const auto & t : targets) {sx += t.w * (t.p.x - best_c.x); sy += t.w * (t.p.y - best_c.y); sw += t.w; }
  const double yaw = std::atan2(sy, sx);
  const double half = q.hfov / 2.0 * (1.0 - q.overlap);
  const double min_w = std::max(static_cast<double>(q.min_gain), q.min_angle_share * sw);
  while (static_cast<int>(out.angles.size()) < q.max_angles) {
    double best_a = 0.0, best_w = 0.0;
    for (double a = -q.limit; a <= q.limit + 1e-9; a += 5.0 * M_PI / 180.0) {
      if (std::any_of(out.angles.begin(), out.angles.end(), [&](double u) {return std::abs(u - a) < half;})) {
        continue;
      }
      double w = 0.0;
      for (const auto & t : targets) {
        if (!t.done && std::abs(wrap_angle(std::atan2(t.p.y - best_c.y, t.p.x - best_c.x) - yaw - a)) <= half) {w += t.w; }
      }
      if (w > best_w) {best_w = w; best_a = a; }
    }
    if (best_w < min_w) {
      break;
    }
    out.angles.push_back(best_a);
    for (auto & t : targets) {
      if (std::abs(wrap_angle(std::atan2(t.p.y - best_c.y, t.p.x - best_c.x) - yaw - best_a)) <= half) {t.done = true; }
    }
  }
  std::sort(out.angles.begin(), out.angles.end());
  out.move = !out.angles.empty();
  out.pose = Pose2d{best_c.x, best_c.y, yaw};
  out.gain = best_gain;
  out.bins = best_bins;
  char buf[200];
  std::snprintf(buf, sizeof(buf), "관측 자리 (%.2f, %.2f, %.0f°): 안 본 바닥 %d/%d 칸 중 %d 칸 + 수거함 %d 개, 각도 %zu 개", best_c.x,
    best_c.y, yaw * 180.0 / M_PI, out.unseen, out.total, best_gain, best_bins, out.angles.size());
  out.why = buf;
  return out;
}

}  // namespace recycle_mission

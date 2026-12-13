#include "recycle_kinematics/arm_kinematics.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <stdexcept>

namespace recycle_kinematics
{
namespace
{

double wrap(double a) { return std::atan2(std::sin(a), std::cos(a)); }

// y축 기준 +theta 회전을 (x, z) 평면 벡터에 적용 (URDF 오른손 규칙)
Eigen::Vector2d rot_y(double theta, const Eigen::Vector2d & v)
{
  const double c = std::cos(theta), s = std::sin(theta);
  return {c * v.x() + s * v.y(), -s * v.x() + c * v.y()};
}

Eigen::Vector2d planar(const std::vector<const Joint *> & joints)
{
  Eigen::Vector3d sum = Eigen::Vector3d::Zero();
  for (const Joint * j : joints) {
    sum += j->origin.translation();
  }
  return {sum.x(), sum.z()};
}

// center 기준 크기 size 상자의 여섯 면을 step 이하 간격 격자로 샘플 (모서리·꼭짓점 포함, 중복 점은 허용)
std::vector<Eigen::Vector3d> box_surface(const Eigen::Isometry3d & center, const Eigen::Vector3d & size, double step)
{
  std::array<int, 3> n{};
  for (int i = 0; i < 3; ++i) {
    n[i] = std::max(1, static_cast<int>(std::ceil(size[i] / step)));
  }
  const Eigen::Vector3d half = size / 2.0;
  std::vector<Eigen::Vector3d> out;
  for (int axis = 0; axis < 3; ++axis) {
    const int u = (axis + 1) % 3, v = (axis + 2) % 3;
    for (double sign : {-1.0, 1.0}) {
      for (int i = 0; i <= n[u]; ++i) {
        for (int k = 0; k <= n[v]; ++k) {
          Eigen::Vector3d p;
          p[axis] = sign * half[axis];
          p[u] = -half[u] + size[u] * i / n[u];
          p[v] = -half[v] + size[v] * k / n[v];
          out.push_back(center * p);
        }
      }
    }
  }
  return out;
}

}  // namespace

JointValues IkSolution::values() const
{
  JointValues out;
  for (size_t i = 0; i < kArmJoints.size(); ++i) {
    out[kArmJoints[i]] = q[i];
  }
  return out;
}

ArmKinematics::ArmKinematics(const RobotModel & model, std::string base, std::string tip)
: model_(model), base_(std::move(base)), tip_(std::move(tip))
{
  auto chain = model_.chain(base_, tip_);
  std::vector<std::string> movable;
  for (const Joint * j : chain) {
    if (j->movable()) {
      movable.push_back(j->name);
    }
  }
  if (movable != std::vector<std::string>(kArmJoints.begin(), kArmJoints.end())) {
    throw std::runtime_error("팔 가동 관절이 joint1..joint4 와 다름");
  }
  auto index = [&chain](const std::string & name) {
      return static_cast<size_t>(std::find_if(chain.begin(), chain.end(),
             [&name](const Joint * j) {return j->name == name;}) - chain.begin());
    };
  const size_t i1 = index("joint1"), i2 = index("joint2"), i3 = index("joint3"), i4 = index("joint4");
  if (!chain[i1]->axis.isApprox(Eigen::Vector3d::UnitZ())) {
    throw std::runtime_error("joint1 축이 z 가 아님");
  }
  for (size_t i : {i2, i3, i4}) {
    if (!chain[i]->axis.isApprox(Eigen::Vector3d::UnitY())) {
      throw std::runtime_error(chain[i]->name + " 축이 y 가 아님");
    }
  }
  for (size_t i = i1 + 1; i < chain.size(); ++i) {
    if (!chain[i]->origin.linear().isApprox(Eigen::Matrix3d::Identity()) ||
      std::abs(chain[i]->origin.translation().y()) > 1e-9)
    {
      throw std::runtime_error(chain[i]->name + " 원점이 팔 평면 밖이거나 회전이 있음");
    }
  }
  Eigen::Isometry3d t_j1 = model_.fk(base_, chain[i1]->parent) * chain[i1]->origin;
  if (!t_j1.linear().isApprox(Eigen::Matrix3d::Identity())) {
    throw std::runtime_error("joint1 프레임이 base 와 평행하지 않음");
  }
  j1_origin_ = t_j1.translation();
  auto slice = [&chain](size_t from, size_t to) {
      return std::vector<const Joint *>(chain.begin() + from, chain.begin() + to);
    };
  j2 = planar(slice(i1 + 1, i2 + 1));
  a = planar(slice(i2 + 1, i3 + 1));
  b = planar(slice(i3 + 1, i4 + 1));
  c = planar(slice(i4 + 1, chain.size()));
  if (model_.has_joint("gripper_left_joint")) {
    const Joint & g = model_.joint("gripper_left_joint");
    has_fingers_ = true;
    finger_origin_ = model_.fk("link5", g.child, {{g.name, g.upper.value_or(0.0)}}).translation();
  }
  // 손목 카메라·브라켓: link5 에 고정 관절로만 이어진 링크만 (차체에 단 카메라나 손가락처럼 움직이는 링크는 제외)
  auto rigid_on_link5 = [this](const std::string & link) {
      try {
        const auto ch = model_.chain("link5", link);  // link5 의 자손이 아니면 throw
        return std::none_of(ch.begin(), ch.end(), [](const Joint * j) {return j->movable();});
      } catch (const std::runtime_error &) {
        return false;
      }
    };
  for (const Box & box : model_.boxes()) {
    if (box.link != "link5" && rigid_on_link5(box.link)) {
      wrist_boxes_.push_back({box.link, model_.fk("link5", box.link) * box.origin, box.size});
    }
  }
  if (rigid_on_link5("wrist_bracket")) {
    has_bracket_ = true;
    bracket_frame_ = model_.fk("link5", "wrist_bracket");
  }
}

std::vector<IkSolution> ArmKinematics::solve(
  const Eigen::Vector3d & target, double approach_pitch, double limit_margin, bool outward_only,
  double pos_tol, double ang_tol) const
{
  const Eigen::Vector3d p = target - j1_origin_;
  const double horiz = std::hypot(p.x(), p.y());
  const double yaw = horiz > 1e-9 ? std::atan2(p.y(), p.x()) : 0.0;
  const double phi = approach_pitch;
  struct Branch { double q1, r, s; };
  // 앞쪽 가지와 joint1 을 반 바퀴 돌린 가지. 평면 각 s = q2+q3+q4 가 phi 면 도구가 바깥, pi-phi 면 안쪽을 향한다.
  std::vector<Branch> branches{{yaw, horiz, phi}, {wrap(yaw + M_PI), -horiz, M_PI - phi}};
  if (!outward_only) {
    branches.push_back({yaw, horiz, M_PI - phi});
    branches.push_back({wrap(yaw + M_PI), -horiz, phi});
  }
  const double A = a.dot(b);
  const double B = a.x() * b.y() - a.y() * b.x();
  const double rho = std::hypot(A, B);
  std::vector<IkSolution> out;
  for (const auto & br : branches) {
    const Eigen::Vector2d w = Eigen::Vector2d(br.r, p.z()) - rot_y(br.s, c);
    const Eigen::Vector2d d = w - j2;
    const double k = (d.squaredNorm() - a.squaredNorm() - b.squaredNorm()) / 2.0;
    if (rho < 1e-12 || std::abs(k / rho) > 1.0) {
      continue;
    }
    const double delta = std::atan2(B, A);
    for (int sign : {1, -1}) {
      const double q3 = wrap(delta + sign * std::acos(k / rho));
      const Eigen::Vector2d v = a + rot_y(q3, b);
      // rot_y 는 표준 반시계 회전의 반대 방향이므로 각도 차의 부호가 뒤집힌다
      const double q2 = wrap(std::atan2(v.y(), v.x()) - std::atan2(d.y(), d.x()));
      const double q4 = wrap(br.s - q2 - q3);
      const std::array<double, 4> q{br.q1, q2, q3, q4};
      IkSolution sol;
      sol.q = q;
      if (!model_.within_limits(sol.values(), limit_margin)) {
        continue;
      }
      sol = verify(q, target, approach_pitch);
      if (sol.position_error <= pos_tol && sol.approach_error <= ang_tol) {
        out.push_back(sol);
      }
    }
  }
  return out;
}

IkSolution ArmKinematics::verify(
  const std::array<double, 4> & q, const Eigen::Vector3d & target, double approach_pitch) const
{
  IkSolution sol;
  sol.q = q;
  const Eigen::Isometry3d t = model_.fk(base_, tip_, sol.values());
  sol.position_error = (t.translation() - target).norm();
  const Eigen::Vector3d tool = t.linear().col(0);
  const double pitch = std::atan2(-tool.z(), std::hypot(tool.x(), tool.y()));
  sol.approach_error = std::abs(pitch - approach_pitch);
  return sol;
}

std::vector<std::pair<std::string, Eigen::Vector3d>> ArmKinematics::link_points(const JointValues & q) const
{
  std::vector<std::pair<std::string, Eigen::Vector3d>> out;
  for (const std::string & link : {std::string("link2"), std::string("link3"), std::string("link4"),
      std::string("link5"), tip_})
  {
    out.emplace_back(link, model_.fk(base_, link, q).translation());
  }
  return out;
}

std::vector<std::vector<Eigen::Vector3d>> ArmKinematics::finger_outline(
  const JointValues & q, const ArmCollisionConfig & c) const
{
  std::vector<std::vector<Eigen::Vector3d>> out;
  if (!has_fingers_) {
    return out;
  }
  const Eigen::Isometry3d t = model_.fk(base_, "link5", q);
  const Eigen::Vector3d & o = finger_origin_;
  const double y0 = std::abs(o.y());
  for (double sy : {1.0, -1.0}) {
    for (double sz : {1.0, -1.0}) {
      auto pt = [&](double x, double outer_y, double half_h) {
          return t * Eigen::Vector3d(o.x() + x, sy * (y0 + outer_y), o.z() + sz * half_h);
        };
      out.push_back({pt(c.finger_root_back, c.finger_root_outer_y, c.finger_root_half_height),
          pt(c.finger_root_front, c.finger_root_outer_y, c.finger_root_half_height),
          pt(c.finger_root_front, c.finger_tip_outer_y, c.finger_tip_half_height),
          pt(c.finger_tip, c.finger_tip_outer_y, c.finger_tip_half_height)});
    }
  }
  return out;
}

std::vector<std::pair<std::string, std::vector<Eigen::Vector3d>>> ArmKinematics::wrist_outline(
  const JointValues & q, const ArmCollisionConfig & c) const
{
  std::vector<std::pair<std::string, std::vector<Eigen::Vector3d>>> out;
  if (wrist_boxes_.empty() && !has_bracket_) {
    return out;
  }
  const Eigen::Isometry3d t = model_.fk(base_, "link5", q);
  const double step = c.segment_step > 1e-4 ? c.segment_step : 1e-4;
  for (const auto & b : wrist_boxes_) {
    out.emplace_back(b.name, box_surface(t * b.center, b.size, step));
  }
  if (has_bracket_) {
    Eigen::Isometry3d center = bracket_frame_;
    center.translate((c.wrist_bracket_lo + c.wrist_bracket_hi) / 2.0);
    out.emplace_back("wrist_bracket", box_surface(t * center, c.wrist_bracket_hi - c.wrist_bracket_lo, step));
  }
  return out;
}

std::string ArmKinematics::collision(const JointValues & q, const KeepOut * keepout, const ArmCollisionConfig & c) const
{
  auto fmt = [](double v) {
      char buf[32];
      std::snprintf(buf, sizeof(buf), "%.3f", v);
      return std::string(buf);
    };
  const auto pts = link_points(q);  // link2, link3, link4, link5, tip
  const auto fingers = finger_outline(q, c);
  const auto wrist = wrist_outline(q, c);
  for (const auto & [link, p] : pts) {
    const double clearance = link == tip_ ? c.tip_floor_clearance : c.floor_clearance;
    if (p.z() < clearance) {
      return link + " 이(가) 바닥 여유 " + fmt(clearance) + " m 아래 (z=" + fmt(p.z()) + ")";
    }
  }
  for (const auto & line : fingers) {
    for (const auto & p : line) {
      if (p.z() < c.finger_floor_clearance) {
        return "손가락이 바닥 여유 " + fmt(c.finger_floor_clearance) + " m 아래 (z=" + fmt(p.z()) + ")";
      }
    }
  }
  for (const auto & [name, surface] : wrist) {
    for (const auto & p : surface) {
      if (p.z() < c.wrist_floor_clearance) {
        return "손목 " + name + " 이(가) 바닥 여유 " + fmt(c.wrist_floor_clearance) + " m 아래 (z=" + fmt(p.z()) + ")";
      }
    }
  }
  if (!keepout) {
    return {};
  }
  struct Seg { std::string name; Eigen::Vector3d a, b; double radius; };
  std::vector<Seg> segs;
  for (size_t i = 1; i + 1 < pts.size(); ++i) {  // link3→link4, link4→link5, link5→tip
    segs.push_back({pts[i].first + "→" + pts[i + 1].first, pts[i].second, pts[i + 1].second, 0.0});
  }
  // 윤곽은 표면 점: 상자 margin 을 finger_keepout_margin 으로 바꿔 비교 (hit 의 radius 는 margin 에 더해짐)
  const double finger_radius = c.finger_keepout_margin - keepout->margin();
  for (const auto & line : fingers) {
    for (size_t i = 0; i + 1 < line.size(); ++i) {
      segs.push_back({"손가락 윤곽", line[i], line[i + 1], finger_radius});
    }
  }
  const double step = c.segment_step > 1e-4 ? c.segment_step : 1e-4;
  for (const auto & s : segs) {
    const int n = std::max(1, static_cast<int>(std::ceil((s.b - s.a).norm() / step)));
    for (int k = 0; k <= n; ++k) {
      const Eigen::Vector3d p = s.a + (s.b - s.a) * (static_cast<double>(k) / n);
      const std::string hit = keepout->hit(p, s.radius);
      if (!hit.empty()) {
        return s.name + " 선분이 " + hit + " 상자와 충돌 (" + fmt(p.x()) + ", " + fmt(p.y()) + ", " + fmt(p.z()) + ")";
      }
    }
  }
  // 손목 윤곽도 표면 점: 손가락과 같은 방식으로 margin 을 wrist_keepout_margin 으로 바꿔 비교
  const double wrist_radius = c.wrist_keepout_margin - keepout->margin();
  for (const auto & [name, surface] : wrist) {
    for (const auto & p : surface) {
      const std::string hit = keepout->hit(p, wrist_radius);
      if (!hit.empty()) {
        return "손목 " + name + " 윤곽이 " + hit + " 상자와 충돌 (" + fmt(p.x()) + ", " + fmt(p.y()) + ", " +
               fmt(p.z()) + ")";
      }
    }
  }
  return {};
}

double finger_gap(const RobotModel & model, double q)
{
  const JointValues v{{"gripper_left_joint", q}};
  const Eigen::Vector3d l = model.fk("link5", "gripper_left_link", v).translation();
  const Eigen::Vector3d r = model.fk("link5", "gripper_right_link", v).translation();
  return (l - r).norm();
}

}  // namespace recycle_kinematics

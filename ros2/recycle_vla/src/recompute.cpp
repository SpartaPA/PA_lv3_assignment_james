#include "recycle_vla/recompute.hpp"

#include <yaml-cpp/yaml.h>

#include <cmath>
#include <fstream>
#include <limits>
#include <sstream>
#include <stdexcept>

#include "recycle_kinematics/arm_kinematics.hpp"
#include "recycle_kinematics/robot_model.hpp"

namespace recycle_vla
{

using nlohmann::json;

// ---------------- 파라미터 (vla_adapter_node.cpp 생성자와 같은 기본값) ----------------

recycle_safety_gate::TrajectoryLimits AdapterParams::default_arm_limits()
{
  recycle_safety_gate::TrajectoryLimits l;
  l.limit_margin = 0.05;
  l.max_velocity = 0.6;
  l.min_first_point_time = 0.5;
  l.max_duration = 60.0;
  l.check_collision = true;
  l.floor_clearance = 0.01;
  l.tip_floor_clearance = 0.0;
  l.sample_step = 0.02;
  return l;
}

recycle_safety_gate::TrajectoryLimits AdapterParams::default_gripper_limits()
{
  recycle_safety_gate::TrajectoryLimits l;
  l.limit_margin = 0.0;
  l.max_velocity = 0.03;
  l.min_first_point_time = 0.3;
  l.max_duration = 10.0;
  l.check_collision = false;
  return l;
}

DecisionConfig AdapterParams::default_cfg()
{
  return DecisionConfig{};  // decision.hpp 기본값 = 노드 declare_parameter 기본값
}

namespace
{
YAML::Node params_of(const std::string & path, const std::string & node)
{
  const YAML::Node root = YAML::LoadFile(path);
  const YAML::Node p = root[node]["ros__parameters"];
  if (!p) {
    throw std::runtime_error(path + ": " + node + ".ros__parameters 없음");
  }
  return p;
}

// "a.b.c" 경로 (중첩 맵)
YAML::Node at(const YAML::Node & n, const std::string & dotted)
{
  YAML::Node cur = YAML::Clone(n);
  std::stringstream ss(dotted);
  std::string part;
  while (std::getline(ss, part, '.')) {
    if (!cur.IsMap() || !cur[part]) {
      return YAML::Node();
    }
    cur = cur[part];
  }
  return cur;
}

template<typename T>
void read(const YAML::Node & n, const std::string & key, T & out)
{
  const YAML::Node v = at(n, key);
  if (v && !v.IsNull()) {
    out = v.as<T>();
  }
}
}  // namespace

AdapterParams load_adapter_params(const std::string & adapter_yaml, const std::string & gate_yaml)
{
  AdapterParams p;
  p.cfg.floor_clearance = p.arm_limits.floor_clearance;
  p.cfg.tip_floor_clearance = p.arm_limits.tip_floor_clearance;
  if (!gate_yaml.empty()) {
    // launch gate_params: joint_state_timeout · keepout.* · arm.* · gripper.* (노드가 읽는 키만)
    const YAML::Node g = params_of(gate_yaml, "safety_gate");
    read(g, "keepout.links", p.keepout_links);
    read(g, "keepout.margin", p.keepout_margin);
    read(g, "arm.joints", p.arm_joints);
    read(g, "arm.limit_margin", p.arm_limits.limit_margin);
    read(g, "arm.max_velocity", p.arm_limits.max_velocity);
    read(g, "arm.min_first_point_time", p.arm_limits.min_first_point_time);
    read(g, "arm.max_duration", p.arm_limits.max_duration);
    read(g, "arm.check_collision", p.arm_limits.check_collision);
    read(g, "arm.floor_clearance", p.arm_limits.floor_clearance);
    read(g, "arm.tip_floor_clearance", p.arm_limits.tip_floor_clearance);
    read(g, "arm.sample_step", p.arm_limits.sample_step);
    read(g, "gripper.joints", p.gripper_joints);
    read(g, "gripper.limit_margin", p.gripper_limits.limit_margin);
    read(g, "gripper.max_velocity", p.gripper_limits.max_velocity);
    read(g, "gripper.min_first_point_time", p.gripper_limits.min_first_point_time);
    read(g, "gripper.max_duration", p.gripper_limits.max_duration);
    read(g, "joint_state_timeout", p.cfg.joint_state_timeout);
    p.cfg.floor_clearance = p.arm_limits.floor_clearance;
    p.cfg.tip_floor_clearance = p.arm_limits.tip_floor_clearance;
    p.sources.push_back(gate_yaml);
  }
  if (!adapter_yaml.empty()) {
    const YAML::Node a = params_of(adapter_yaml, "vla_adapter");
    read(a, "max_stamp_age", p.cfg.max_stamp_age);
    read(a, "future_tolerance", p.cfg.future_tolerance);
    read(a, "step_time", p.cfg.step_time);
    read(a, "arm_max_step", p.cfg.arm_max_step);
    read(a, "gripper_max_step", p.cfg.gripper_max_step);
    read(a, "hold_tolerance_arm", p.cfg.hold_tolerance_arm);
    read(a, "hold_tolerance_gripper", p.cfg.hold_tolerance_gripper);
    read(a, "base_zero_tolerance", p.cfg.base_zero_tolerance);
    read(a, "gripper_close_threshold", p.cfg.gripper_close_threshold);
    p.sources.push_back(adapter_yaml);
  }
  return p;
}

// ---------------- 검사기 ----------------

struct Recomputer::Checkers
{
  std::unique_ptr<recycle_kinematics::RobotModel> model;
  std::unique_ptr<recycle_kinematics::ArmKinematics> kin;
  std::unique_ptr<recycle_kinematics::KeepOut> keepout;
  std::unique_ptr<recycle_safety_gate::TrajectoryChecker> arm, gripper;
  DecisionConfig cfg;
};

namespace
{
std::shared_ptr<const Recomputer::Checkers> build(const std::string & urdf, const AdapterParams & p)
{
  auto c = std::make_shared<Recomputer::Checkers>();
  c->model = std::make_unique<recycle_kinematics::RobotModel>(recycle_kinematics::RobotModel::from_urdf_string(urdf));
  c->kin = std::make_unique<recycle_kinematics::ArmKinematics>(*c->model);
  c->keepout = std::make_unique<recycle_kinematics::KeepOut>(*c->model, p.keepout_links, p.keepout_margin);
  c->arm = std::make_unique<recycle_safety_gate::TrajectoryChecker>(
    *c->model, p.arm_joints, p.arm_limits, c->keepout.get(), c->kin.get());
  c->gripper = std::make_unique<recycle_safety_gate::TrajectoryChecker>(*c->model, p.gripper_joints, p.gripper_limits);
  c->cfg = p.cfg;
  return c;
}

std::optional<double> num(const json & j, const char * key)
{
  if (j.contains(key) && j[key].is_number()) {
    return j[key].get<double>();
  }
  return std::nullopt;
}

std::string str(const json & j, const char * key)
{
  return j.contains(key) && j[key].is_string() ? j[key].get<std::string>() : std::string();
}

std::string fmtd(double v)
{
  std::ostringstream o;
  o.precision(9);
  o << v;
  return o.str();
}
}  // namespace

Recomputer::Recomputer(const std::string & urdf_xml, AdapterParams params)
: urdf_(urdf_xml), p_(std::move(params)), base_(build(urdf_, p_))
{
}

// 창에 기록된 설정값이 파라미터 파일과 다르면 기록값으로 (실행 당시 값). 검사기 값이 다르면 그 창용으로 다시 만든다
std::shared_ptr<const Recomputer::Checkers> Recomputer::checkers_for(
  const WindowInfo * win, std::vector<std::string> & warnings) const
{
  if (!win) {
    return base_;
  }
  const auto it = per_window_.find(win->run_id);
  if (it != per_window_.end()) {
    return it->second;
  }
  AdapterParams p = p_;
  bool changed = false;
  auto take = [&](const char * key, double & field) {
      if (auto v = num(win->record, key)) {
        if (std::abs(*v - field) > 1e-9) {
          warnings.push_back("창 " + win->run_id + ": " + key + " 기록 " + fmtd(*v) + " ≠ 파라미터 파일 " + fmtd(field) +
            " → 기록값(실행 당시)으로 재계산");
          field = *v;
          changed = true;
        }
      }
    };
  take("step_time", p.cfg.step_time);
  take("arm_max_step", p.cfg.arm_max_step);
  take("gripper_max_step", p.cfg.gripper_max_step);
  take("max_stamp_age", p.cfg.max_stamp_age);
  take("limit_margin_arm", p.arm_limits.limit_margin);
  take("floor_clearance", p.arm_limits.floor_clearance);
  take("keepout_margin", p.keepout_margin);
  take("tip_floor_clearance", p.arm_limits.tip_floor_clearance);
  take("arm_max_velocity", p.arm_limits.max_velocity);
  take("arm_min_first_point_time", p.arm_limits.min_first_point_time);
  take("arm_max_duration", p.arm_limits.max_duration);
  take("arm_sample_step", p.arm_limits.sample_step);
  take("limit_margin_gripper", p.gripper_limits.limit_margin);
  take("gripper_max_velocity", p.gripper_limits.max_velocity);
  take("gripper_min_first_point_time", p.gripper_limits.min_first_point_time);
  take("gripper_max_duration", p.gripper_limits.max_duration);
  take("joint_state_timeout", p.cfg.joint_state_timeout);
  take("future_tolerance", p.cfg.future_tolerance);
  take("hold_tolerance_arm", p.cfg.hold_tolerance_arm);
  take("hold_tolerance_gripper", p.cfg.hold_tolerance_gripper);
  take("base_zero_tolerance", p.cfg.base_zero_tolerance);
  take("gripper_close_threshold", p.cfg.gripper_close_threshold);
  if (win->record.contains("arm_check_collision") && win->record["arm_check_collision"].is_boolean()) {
    const bool v = win->record["arm_check_collision"].get<bool>();
    if (v != p.arm_limits.check_collision) {
      warnings.push_back("창 " + win->run_id + ": arm_check_collision 기록과 파라미터 파일이 다름 → 기록값으로 재계산");
      p.arm_limits.check_collision = v;
      changed = true;
    }
  }
  auto take_list = [&](const char * key, std::vector<std::string> & field) {
      if (win->record.contains(key) && win->record[key].is_array()) {
        const auto v = win->record[key].get<std::vector<std::string>>();
        if (v != field) {
          warnings.push_back("창 " + win->run_id + ": " + key + " 기록과 파라미터 파일이 다름 → 기록값으로 재계산");
          field = v;
          changed = true;
        }
      }
    };
  take_list("keepout_links", p.keepout_links);
  take_list("arm_joints", p.arm_joints);
  take_list("gripper_joints", p.gripper_joints);
  p.cfg.floor_clearance = p.arm_limits.floor_clearance;
  p.cfg.tip_floor_clearance = p.arm_limits.tip_floor_clearance;
  const auto c = changed ? build(urdf_, p) : base_;
  per_window_[win->run_id] = c;
  return c;
}

double parse_raw_text(const std::string & s)
{
  std::string t;
  for (char ch : s) {
    t += static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
  }
  if (t.find("nan") != std::string::npos) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  if (t.find("inf") != std::string::npos) {
    return t[0] == '-' ? -std::numeric_limits<double>::infinity() : std::numeric_limits<double>::infinity();
  }
  return std::stod(s);
}

StepResult Recomputer::check_step(const json & step, const WindowInfo * win, std::vector<std::string> & warnings) const
{
  StepResult r;
  r.seq = step.value("seq", -1LL);
  r.run_id = str(step, "run_id");
  r.logged_verdict = str(step, "verdict");
  if (r.logged_verdict == "busy") {
    r.status = "skipped";
    r.note = "busy (판정 없이 건너뛴 원출력)";
    return r;
  }
  const auto ck = checkers_for(win, warnings);

  DecisionInput in;
  in.raw.names = step.value("raw_names", std::vector<std::string>{});
  if (step.contains("raw_text") && step["raw_text"].is_array()) {
    for (const auto & v : step["raw_text"]) {
      in.raw.values.push_back(parse_raw_text(v.get<std::string>()));
    }
  } else if (step.contains("raw") && step["raw"].is_array()) {
    for (const auto & v : step["raw"]) {
      in.raw.values.push_back(v.is_number() ? v.get<double>() : std::numeric_limits<double>::quiet_NaN());
    }
  }
  // 영상 stamp 는 정수 sec/nanosec 로 정확히. 받은 시각은 now_sec/now_nanosec (옛 기록은 stamp + latency_s)
  if (step.contains("image_stamp_sec")) {
    in.raw.stamp = step.value("image_stamp_sec", 0LL) + step.value("image_stamp_nanosec", 0LL) * 1e-9;
  } else {
    in.raw.stamp = num(step, "image_stamp").value_or(0.0);
  }
  if (step.contains("now_sec") && step["now_sec"].is_number_integer()) {
    // 어댑터가 decide() 에 넣은 받은 시각 (정수 sec/nanosec 그대로)
    in.now = step.value("now_sec", 0LL) + step.value("now_nanosec", 0LL) * 1e-9;
  } else {
    in.now = in.raw.stamp + num(step, "latency_s").value_or(std::numeric_limits<double>::quiet_NaN());
  }
  in.window_open = win != nullptr;
  in.last_stamp = num(step, "prev_image_stamp");  // 옛 기록엔 없음 → 검사 안 함
  if (win) {
    in.role = str(step, "role").empty() ? win->role : str(step, "role");
    in.role_joints = win->role_joints;
    in.pregrasp = win->pregrasp;
    in.pos_tolerance = win->pos_tolerance;
  }
  const bool have_state = step.contains("joint_state") && step["joint_state"].is_object();
  if (have_state) {
    for (const auto & [k, v] : step["joint_state"].items()) {
      in.current[k] = v.is_number() ? v.get<double>() : std::numeric_limits<double>::quiet_NaN();
    }
    in.joint_state_age = num(step, "joint_state_age_s").value_or(0.0);
  } else {
    in.joint_state_age = 0.0;  // 기록 없음: 형식 검사까지만 재계산
  }

  const Decision d = decide(in, ck->arm.get(), ck->gripper.get(), ck->kin.get(), ck->cfg);
  r.recomputed_verdict = d.verdict;

  if (!have_state && win) {
    const bool needs_state = d.verdict == "reject" && d.check == "format" &&
      d.reason.rfind("현재 관절 상태 없음", 0) == 0;
    if (needs_state) {
      // 형식 검사(이름·개수·NaN·관측 나이)는 통과. 기록도 그 검사에서 거부되지 않았어야 한다
      const std::string lc = str(step, "check"), lr = str(step, "reason");
      const bool logged_format_fail = r.logged_verdict == "reject" && lc == "format" &&
        lr.find("joint_states") == std::string::npos && lr.find("현재 관절") == std::string::npos &&
        lr.find("robot_description") == std::string::npos;
      r.status = logged_format_fail ? "mismatch" : "partial";
      if (logged_format_fail) {
        r.diffs.push_back("형식 검사: 기록은 거부 (" + lr + ") ≠ 재계산 통과");
      }
      r.note = "joint_state 기록 없음 → 형식 검사까지만 재계산 (목표·걸음·성분 판정은 재계산 불가)";
      return r;
    }
  }

  auto cmp = [&r](const std::string & field, const std::string & logged, const std::string & got) {
      if (logged != got) {
        r.diffs.push_back(field + ": 기록 '" + logged + "' ≠ 재계산 '" + got + "'");
      }
    };
  cmp("verdict", r.logged_verdict, d.verdict);
  if (step.contains("check")) {
    cmp("check", str(step, "check"), d.check);
  }
  if (step.contains("components") && step["components"].is_object()) {
    const auto & c = step["components"];
    const std::pair<const char *, const Component *> parts[] = {
      {"base", &d.base}, {"arm", &d.arm_part}, {"gripper", &d.gripper_part}};
    for (const auto & [name, comp] : parts) {
      if (c.contains(name)) {
        cmp(std::string("components.") + name + ".verdict", str(c[name], "verdict"), comp->verdict);
        cmp(std::string("components.") + name + ".check", str(c[name], "check"), comp->check);
      }
    }
  }
  const bool logged_sent = step.value("sent", false);
  if (logged_sent != d.send) {
    r.diffs.push_back(std::string("sent: 기록 ") + (logged_sent ? "true" : "false") + " ≠ 재계산 " +
      (d.send ? "true" : "false"));
  }
  if (logged_sent && d.send && step.contains("sent_target") && step["sent_target"].is_array()) {
    // 5 값: joint1..4, gripper (안 보낸 채널은 null) — 노드와 같은 순서
    std::vector<double> got(5, std::numeric_limits<double>::quiet_NaN());
    if (d.arm) {
      for (size_t i = 0; i < d.arm->joints.size(); ++i) {
        for (size_t k = 0; k < kArmJoints.size(); ++k) {
          if (kArmJoints[k] == d.arm->joints[i]) {
            got[k] = d.arm->step[i];
          }
        }
      }
    }
    if (d.gripper && !d.gripper->step.empty()) {
      got[4] = d.gripper->step.front();
    }
    const auto & st = step["sent_target"];
    for (size_t i = 0; i < 5 && i < st.size(); ++i) {
      const bool ln = !st[i].is_number(), gn = !std::isfinite(got[i]);
      if (ln != gn || (!ln && std::abs(st[i].get<double>() - got[i]) > 1e-6)) {
        r.diffs.push_back("sent_target[" + std::to_string(i) + "]: 기록 " + (ln ? "null" : fmtd(st[i].get<double>())) +
          " ≠ 재계산 " + (gn ? "null" : fmtd(got[i])));
      }
    }
  }
  r.status = r.diffs.empty() ? "match" : "mismatch";
  if (have_state && !step.contains("joint_state_age_s")) {
    r.note = "joint_state_age_s 기록 없음 → 0 s 로 봄";
  }
  return r;
}

RecomputeSummary Recomputer::run(const std::vector<json> & records) const
{
  RecomputeSummary s;
  std::map<std::string, WindowInfo> windows;
  for (const auto & rec : records) {
    const std::string type = str(rec, "type");
    if (type == "window_open") {
      WindowInfo w;
      w.run_id = str(rec, "run_id");
      w.role = str(rec, "role");
      w.role_joints = rec.value("role_joints", std::vector<std::string>{});
      if (rec.contains("pregrasp_target") && rec["pregrasp_target"].is_array() && rec["pregrasp_target"].size() == 3) {
        const auto & p = rec["pregrasp_target"];
        w.pregrasp = Eigen::Vector3d(p[0].get<double>(), p[1].get<double>(), p[2].get<double>());
      }
      w.pos_tolerance = num(rec, "pos_tolerance_m").value_or(0.015);
      w.record = rec;
      windows[w.run_id] = w;
    } else if (type == "step") {
      const std::string rid = str(rec, "run_id");
      const WindowInfo * win = nullptr;
      if (!rid.empty()) {
        const auto it = windows.find(rid);
        if (it == windows.end()) {
          StepResult r;
          r.seq = rec.value("seq", -1LL);
          r.run_id = rid;
          r.status = "skipped";
          r.note = "창 " + rid + " 의 window_open 줄이 이 파일에 없음 (역할·관절·pre-grasp 모름)";
          r.logged_verdict = str(rec, "verdict");
          s.steps.push_back(r);
          ++s.counts[r.status];
          continue;
        }
        win = &it->second;
      }
      try {
        s.steps.push_back(check_step(rec, win, s.warnings));
      } catch (const std::exception & e) {
        StepResult r;
        r.seq = rec.value("seq", -1LL);
        r.run_id = rid;
        r.status = "skipped";
        r.note = std::string("기록을 읽지 못함: ") + e.what();
        s.steps.push_back(r);
      }
      ++s.counts[s.steps.back().status];
    }
  }
  return s;
}

std::vector<json> read_jsonl(const std::string & path, std::vector<std::string> & warnings)
{
  std::ifstream in(path);
  if (!in) {
    throw std::runtime_error("파일을 열 수 없음: " + path);
  }
  std::vector<json> out;
  std::string line;
  int n = 0;
  while (std::getline(in, line)) {
    ++n;
    if (line.find_first_not_of(" \t\r") == std::string::npos) {
      continue;
    }
    try {
      out.push_back(json::parse(line));
    } catch (const json::exception &) {
      warnings.push_back(path + ":" + std::to_string(n) + " JSON 아님 — 건너뜀");
    }
  }
  return out;
}

}  // namespace recycle_vla

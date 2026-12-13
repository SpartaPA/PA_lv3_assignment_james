#include "pick/vla_approach.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <ctime>
#include <sstream>

#include <geometry_msgs/msg/point_stamped.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include "recycle_mission_core/record/cycle_log.hpp"
#include "recycle_mission_core/record/run_record.hpp"

namespace recycle_mission
{

using namespace std::chrono_literals;
using VlaEnable = recycle_interfaces::srv::VlaEnable;
using VlaResult = recycle_interfaces::msg::VlaResult;
using recycle_kinematics::kArmJoints;

VlaApproachParams declare_vla_approach(rclcpp::Node & n)
{
  VlaApproachParams p;
  p.use = n.declare_parameter("use_vla_approach", p.use);
  p.policy.fallback_in_practice = n.declare_parameter("vla_fallback_in_practice", p.policy.fallback_in_practice);
  const std::string k = "vla_approach.";
  auto d = [&](const std::string & name, auto def) {return n.declare_parameter(k + name, def);};
  p.enable_service = d("enable_service", p.enable_service);
  p.result_topic = d("result_topic", p.result_topic);
  p.status_topic = d("status_topic", p.status_topic);
  p.joint_states_topic = d("joint_states_topic", p.joint_states_topic);
  p.role = d("role", p.role);
  p.instruction = d("instruction", p.instruction);
  p.timeout_s = d("timeout_s", p.timeout_s);
  p.pos_tolerance_m = d("pos_tolerance_m", p.pos_tolerance_m);
  p.result_grace_s = d("result_grace_s", p.result_grace_s);
  p.enable_response_timeout_s = d("enable_response_timeout_s", p.enable_response_timeout_s);
  p.tf_max_age_s = d("tf_max_age_s", p.tf_max_age_s);
  p.param_fetch_timeout_s = d("param_fetch_timeout_s", p.param_fetch_timeout_s);
  p.arm_server_node = d("arm_server_node", p.arm_server_node);
  p.retry_arm_task = d("retry_arm_task", p.retry_arm_task);
  p.policy.max_attempts = static_cast<int>(d("max_attempts", static_cast<int64_t>(p.policy.max_attempts)));
  p.settle.timeout_s = d("settle_timeout_s", p.settle.timeout_s);
  p.settle.max_joint_velocity = d("settle_max_joint_velocity", p.settle.max_joint_velocity);
  p.settle.hold_s = d("settle_hold_s", p.settle.hold_s);
  if (p.timeout_s <= 0.0 || p.pos_tolerance_m <= 0.0 || p.result_grace_s <= 0.0 || p.policy.max_attempts < 1 ||
    p.enable_response_timeout_s <= 0.0 || p.tf_max_age_s <= 0.0 || p.param_fetch_timeout_s <= 0.0 ||
    p.settle.timeout_s <= 0.0 || p.settle.max_joint_velocity <= 0.0 || p.settle.hold_s < 0.0)
  {
    throw std::invalid_argument("vla_approach: 시간·오차·속도 값은 > 0, max_attempts ≥ 1");
  }
  if (p.retry_arm_task != "home" && p.retry_arm_task != "carry") {
    throw std::invalid_argument("vla_approach.retry_arm_task 는 home | carry: '" + p.retry_arm_task + "'");
  }
  return p;
}

VlaApproach::VlaApproach(rclcpp::Node & node, tf2_ros::Buffer & tf, VlaApproachParams params)
: node_(node), tf_(tf), p_(std::move(params))
{
  enable_ = node_.create_client<VlaEnable>(p_.enable_service);
  result_sub_ = node_.create_subscription<VlaResult>(p_.result_topic, rclcpp::QoS(10).reliable(),
      [this](VlaResult::ConstSharedPtr m) {
        if (state_ != St::OPEN && state_ != St::WAIT_ENABLE) {
          return;
        }
        if (m->run_id != cur_.window_id) {
          const bool ours_before = std::find(closed_ids_.begin(), closed_ids_.end(), m->run_id) != closed_ids_.end();
          if (state_ == St::WAIT_ENABLE || ours_before) {
            // 앞서 끝낸 창이 늦게 닫힌 결과 (또는 열기 응답 전): 이 창과 무관
            RCLCPP_INFO(node_.get_logger(), "VLA 결과 [%s] 무시 (지금 창 %s, %s)", m->run_id.c_str(),
              cur_.window_id.c_str(), ours_before ? "이미 끝낸 창" : "열기 응답 전");
            return;
          }
          // 창이 열려 있는데 다른 run_id 의 결과 = 어댑터가 우리 창이 아닌 창을 닫았다. 우리 창 상태를 알 수 없다
          RCLCPP_WARN(node_.get_logger(), "VLA 결과 run_id '%s' ≠ 창 '%s' → no_result", m->run_id.c_str(),
            cur_.window_id.c_str());
          send_close("결과 run_id 불일치");
          return finish("no_result", "어댑터 결과 run_id '" + m->run_id + "' ≠ 창 '" + cur_.window_id + "' (" +
                   m->outcome + ")");
        }
        cur_.final_ee_error_m = m->final_ee_error_m;
        cur_.duration_s = m->duration_s;
        cur_.sent = m->sent;
        cur_.rejected = m->rejected;
        cur_.gate_rejected = m->gate_rejected;
        finish(m->outcome, m->reason);
      });
  status_sub_ = node_.create_subscription<recycle_interfaces::msg::SafetyStatus>(p_.status_topic, 10,
      [this](recycle_interfaces::msg::SafetyStatus::ConstSharedPtr m) {
        arm_busy_ = m->arm_busy;
        status_after_close_ = settle_needed_;  // 창이 닫힌 뒤(기다림 시작 뒤) 받은 상태만 센다
      });
  joint_sub_ = node_.create_subscription<sensor_msgs::msg::JointState>(p_.joint_states_topic,
      rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::JointState::ConstSharedPtr m) {on_joint_states(*m);});
  arm_params_ = std::make_shared<rclcpp::AsyncParametersClient>(&node_, p_.arm_server_node);
  // arm_task_server 파라미터·robot_description 이 모두 오면 목표 계산기를 만든다
  setup_timer_ = node_.create_wall_timer(1s, [this]() {
        if (fetching_ && (steady_.now() - fetch_sent_).seconds() > p_.param_fetch_timeout_s) {
          ++fetch_seq_;  // 늦게 온 응답은 버린다
          fetching_ = false;
          not_ready_ = p_.arm_server_node + " 파라미터 응답 없음 (" + std::to_string(p_.param_fetch_timeout_s) + " s)";
          RCLCPP_WARN(node_.get_logger(), "VLA 접근: %s — 다시 요청", not_ready_.c_str());
        }
        if ((!cfg_ || refetch_) && !fetching_) {
          fetch_arm_params();
        }
      });
}

void VlaApproach::set_robot_description(const std::string & xml)
{
  xml_ = xml;
  if (state_ == St::IDLE) {  // 창 진행 중에는 모델을 바꾸지 않는다 (다음 회차 시작 때 다시 만든다)
    build_planner();
  }
}

VlaRunPlan VlaApproach::prepare_run(const std::string & run_kind)
{
  const VlaRunPlan r = plan_vla_run(p_.use, run_kind, enable_->service_is_ready(), planner_ ? "" : not_ready_);
  run_use_ = r.use && r.refuse.empty();
  if (r.use) {
    refetch_ = true;  // 회차마다 arm_task_server 값을 다시 읽는다 (바뀌었으면 경고, 기록 줄에 그 값)
    if (!fetching_) {
      fetch_arm_params();
    }
  }
  return r;
}

void VlaApproach::refresh_arm_params()
{
  refetch_ = true;
  if (!fetching_) {
    fetch_arm_params();
  }
}

void VlaApproach::fetch_arm_params()
{
  if (!arm_params_->service_is_ready()) {
    if (!cfg_) {
      not_ready_ = p_.arm_server_node + " 파라미터 서비스 없음 (arm_task_server 가 떠 있어야 pre-grasp 목표를 계산)";
    }
    return;
  }
  fetching_ = true;
  refetch_ = false;
  fetch_sent_ = steady_.now();
  const unsigned seq = ++fetch_seq_;
  const auto & names = recycle_manipulation::planner_param_names();
  arm_params_->get_parameters(names, [this, seq, names](std::shared_future<std::vector<rclcpp::Parameter>> f) {
      if (seq != fetch_seq_) {
        return;  // 시간 초과로 버린 요청
      }
      fetching_ = false;
      try {
        const auto ps = f.get();
        if (ps.size() != names.size()) {
          throw std::runtime_error("응답 개수 " + std::to_string(ps.size()));
        }
        recycle_manipulation::PlannerConfig c;
        std::string base;
        for (const auto & x : ps) {
          const auto & n = x.get_name();
          if (x.get_type() == rclcpp::ParameterType::PARAMETER_NOT_SET) {
            throw std::runtime_error(n + " 없음");
          }
          if (n == "carry_pose") {c.carry = x.as_double_array();}
          else if (n == "pregrasp_offset") {c.pregrasp_offset = x.as_double();}
          else if (n == "lift_height") {c.lift_height = x.as_double();}
          else if (n == "max_speed") {c.max_speed = x.as_double();}
          else if (n == "carry_speed") {c.carry_speed = x.as_double();}
          else if (n == "min_segment_time") {c.min_segment_time = x.as_double();}
          else if (n == "limit_margin") {c.limit_margin = x.as_double();}
          else if (n == "floor_clearance") {c.floor_clearance = x.as_double();}
          else if (n == "tip_floor_clearance") {c.tip_floor_clearance = x.as_double();}
          else if (n == "finger_floor_clearance") {c.finger_floor_clearance = x.as_double();}
          else if (n == "finger_keepout_margin") {c.finger_keepout_margin = x.as_double();}
          else if (n == "wrist_floor_clearance") {c.wrist_floor_clearance = x.as_double();}
          else if (n == "wrist_keepout_margin") {c.wrist_keepout_margin = x.as_double();}
          else if (n == "segment_step") {c.segment_step = x.as_double();}
          else if (n == "keepout_links") {c.keepout_links = x.as_string_array();}
          else if (n == "keepout_margin") {c.keepout_margin = x.as_double();}
          else if (n == "base_frame") {base = x.as_string();}
          else {throw std::runtime_error("모르는 이름 " + n);}
        }
        const bool changed = cfg_ && (cfg_->pregrasp_offset != c.pregrasp_offset ||
          cfg_->limit_margin != c.limit_margin || cfg_->keepout_margin != c.keepout_margin || base_frame_ != base);
        if (changed) {
          RCLCPP_WARN(node_.get_logger(), "VLA 접근: %s 파라미터가 바뀜 (pregrasp_offset %.3f → %.3f)",
            p_.arm_server_node.c_str(), cfg_->pregrasp_offset, c.pregrasp_offset);
        }
        cfg_ = c;
        base_frame_ = base;
        params_wall_ = wall_iso(std::time(nullptr));
        RCLCPP_INFO(node_.get_logger(), "VLA 접근: %s 파라미터 받음 (pregrasp_offset %.3f m, base %s)",
          p_.arm_server_node.c_str(), c.pregrasp_offset, base.c_str());
        if (state_ == St::IDLE) {
          build_planner();
        }
      } catch (const std::exception & e) {
        not_ready_ = p_.arm_server_node + " 파라미터 읽기 실패: " + e.what();
        RCLCPP_WARN(node_.get_logger(), "VLA 접근: %s", not_ready_.c_str());
      }
    });
}

void VlaApproach::build_planner()
{
  if (!cfg_ || xml_.empty()) {
    return;
  }
  try {
    auto model = std::make_unique<recycle_kinematics::RobotModel>(
      recycle_kinematics::RobotModel::from_urdf_string(xml_));
    auto planner = std::make_unique<recycle_manipulation::ArmPlanner>(*model, *cfg_);
    if (planner->kinematics().base() != base_frame_) {
      throw std::runtime_error("arm_task_server base_frame '" + base_frame_ + "' ≠ 기구학 기준 '" +
              planner->kinematics().base() + "'");
    }
    planner_ = std::move(planner);
    model_ = std::move(model);
    not_ready_.clear();
  } catch (const std::exception & e) {
    planner_.reset();
    not_ready_ = std::string("pre-grasp 계산기 준비 실패: ") + e.what();
    RCLCPP_ERROR(node_.get_logger(), "VLA 접근: %s", not_ready_.c_str());
  }
}

void VlaApproach::start(const ArmTask::Goal & pick, const std::string & window_id, const std::string & run_instruction)
{
  ++seq_;
  cur_ = VlaApproachResult{};
  cur_.window_id = window_id;
  cur_.frame = base_frame_;
  cur_.run_instruction = run_instruction;
  cur_.policy_instruction = p_.instruction.empty() ? run_instruction : p_.instruction;
  started_ = steady_.now();
  state_ = St::WAIT_ENABLE;
  if (!planner_) {
    return finish("target_error", "pre-grasp 계산기 없음: " + not_ready_);
  }
  // PICK 목표 → base (arm_task_server 와 같이 최신 TF). 오래된 TF 로 만든 목표는 쓰지 않는다
  geometry_msgs::msg::PointStamped out;
  try {
    const auto tf = tf_.lookupTransform(base_frame_, pick.target.header.frame_id, tf2::TimePointZero);
    const rclcpp::Time stamp(tf.header.stamp, node_.get_clock()->get_clock_type());
    // stamp 0 = 정적 변환 (같은 frame 포함). 그 밖은 나이 검사
    if (stamp.nanoseconds() != 0) {
      const double age = (node_.now() - stamp).seconds();
      if (age > p_.tf_max_age_s) {
        return finish("target_error", pick.target.header.frame_id + "→" + base_frame_ + " TF 가 " +
                 std::to_string(age) + " s 지남 (> tf_max_age_s " + std::to_string(p_.tf_max_age_s) + ")");
      }
    }
    tf2::doTransform(pick.target, out, tf);
  } catch (const tf2::TransformException & e) {
    return finish("target_error", std::string("TF 변환 실패: ") + e.what());
  }
  std::string why;
  const auto t = vla_pregrasp_target(*planner_, {out.point.x, out.point.y, out.point.z}, pick.approach_pitch_rad,
      pick.grasp_depth_m, &why);
  if (!t) {
    return finish("target_error", "pre-grasp 목표 IK: " + why);
  }
  cur_.has_target = true;
  cur_.target = *t;
  if (!enable_->service_is_ready()) {
    return finish("enable_refused", p_.enable_service + " 서비스 없음 (VLA 어댑터가 떠 있지 않음)");
  }
  auto req = std::make_shared<VlaEnable::Request>();
  req->run_id = window_id;
  req->instruction = cur_.policy_instruction;
  req->role = p_.role;
  req->has_pregrasp_target = true;
  req->pregrasp_target.x = t->x();
  req->pregrasp_target.y = t->y();
  req->pregrasp_target.z = t->z();
  req->pos_tolerance_m = p_.pos_tolerance_m;
  req->timeout_s = p_.timeout_s;
  req->enable = true;
  const unsigned seq = seq_;
  enable_->async_send_request(req, [this, seq, window_id](rclcpp::Client<VlaEnable>::SharedFuture f) {
      const auto r = f.get();
      if (seq != seq_ || state_ != St::WAIT_ENABLE) {
        // 이미 포기한 요청(응답 시간 초과·취소)이 늦게 성공 → 어댑터에 창이 열려 팔이 움직일 수 있다. 바로 닫는다
        if (r->success) {
          RCLCPP_WARN(node_.get_logger(), "VLA 창 [%s] 이 포기한 뒤에 열림 → 닫음", window_id.c_str());
          send_close("늦게 열린 창");
          need_settle();
        }
        return;
      }
      if (!r->success) {
        return finish("enable_refused", r->message);
      }
      if (!r->run_id.empty() && r->run_id != cur_.window_id) {
        RCLCPP_WARN(node_.get_logger(), "VLA 창 run_id '%s' ≠ 요청 '%s' → 닫고 no_result", r->run_id.c_str(),
          cur_.window_id.c_str());
        send_close("열기 응답 run_id 불일치");
        need_settle();
        return finish("no_result", "어댑터 창 run_id '" + r->run_id + "' ≠ 요청 '" + cur_.window_id + "'");
      }
      state_ = St::OPEN;
      need_settle();  // 창이 열렸다 = 팔이 움직일 수 있다 → 끝난 뒤 멈춤 확인
      started_ = steady_.now();
      RCLCPP_INFO(node_.get_logger(), "VLA 접근 창 열림 [%s] 목표 (%.3f, %.3f, %.3f) %s: %s", cur_.window_id.c_str(),
        cur_.target.x(), cur_.target.y(), cur_.target.z(), cur_.frame.c_str(), r->message.c_str());
    });
  RCLCPP_INFO(node_.get_logger(), "VLA 접근 요청 [%s] pre-grasp (%.3f, %.3f, %.3f) %s, %.1f s, ±%.3f m",
    window_id.c_str(), t->x(), t->y(), t->z(), base_frame_.c_str(), p_.timeout_s, p_.pos_tolerance_m);
}

std::optional<VlaApproachResult> VlaApproach::poll()
{
  // 창 시간은 어댑터가 잰다 (wall). 미션은 steady 시계로 넉넉히 기다린 뒤에만 스스로 닫는다
  const double elapsed = state_ == St::IDLE ? 0.0 : (steady_.now() - started_).seconds();
  if (state_ == St::WAIT_ENABLE && elapsed > p_.enable_response_timeout_s) {
    ++seq_;
    // 응답은 없지만 어댑터가 창을 열었을 수 있다 → 닫기를 보내고 멈춤을 확인한다
    send_close("열기 응답 없음");
    need_settle();
    finish("enable_refused", p_.enable_service + " 응답 없음 (" + std::to_string(p_.enable_response_timeout_s) + " s)");
  } else if (state_ == St::OPEN && elapsed > p_.timeout_s + p_.result_grace_s) {
    send_close("결과 없음");
    finish("no_result", "창을 연 뒤 " + std::to_string(static_cast<int>(elapsed)) + " s 동안 /vla/result 없음");
  }
  if (state_ != St::DONE) {
    return std::nullopt;
  }
  state_ = St::IDLE;
  if (cfg_ && xml_.size() && !planner_) {
    build_planner();
  }
  return cur_;
}

void VlaApproach::cancel(const std::string & why)
{
  if (state_ == St::OPEN || state_ == St::WAIT_ENABLE) {
    RCLCPP_WARN(node_.get_logger(), "VLA 접근 창 닫음 [%s]: %s", cur_.window_id.c_str(), why.c_str());
    send_close(why);
    need_settle();
    closed_ids_.push_back(cur_.window_id);
  }
  ++seq_;
  state_ = St::IDLE;
}

void VlaApproach::send_close(const std::string & why)
{
  if (!enable_->service_is_ready()) {
    RCLCPP_WARN(node_.get_logger(), "VLA 창 닫기 (%s): %s 서비스 없음", why.c_str(), p_.enable_service.c_str());
    return;
  }
  auto req = std::make_shared<VlaEnable::Request>();
  req->enable = false;
  enable_->async_send_request(req, [](rclcpp::Client<VlaEnable>::SharedFuture) {});
}

void VlaApproach::need_settle()
{
  settle_needed_ = true;
  settle_since_ = steady_.now();
  status_after_close_ = false;
  still_since_.reset();
  settle_target_ = cur_.has_target ? std::optional<Eigen::Vector3d>(cur_.target) : std::nullopt;
  settle_window_ = cur_.window_id;
}

void VlaApproach::finish(const std::string & outcome, const std::string & reason)
{
  cur_.outcome = outcome;
  cur_.reason = reason;
  if (cur_.duration_s <= 0.0) {
    cur_.duration_s = (steady_.now() - started_).seconds();
  }
  closed_ids_.push_back(cur_.window_id);
  while (closed_ids_.size() > 20) {
    closed_ids_.pop_front();
  }
  if (settle_needed_) {
    // 창이 닫히는 순간부터 다시 센다 (그 뒤의 /safety/status 만 인정)
    settle_since_ = steady_.now();
    status_after_close_ = false;
    still_since_.reset();
  }
  state_ = St::DONE;
}

void VlaApproach::on_joint_states(const sensor_msgs::msg::JointState & m)
{
  const auto t = steady_.now();
  double vmax = 0.0;
  bool all = true;
  const bool has_vel = m.velocity.size() == m.name.size();
  const double dt = (t - prev_joints_t_).seconds();
  for (const auto & name : kArmJoints) {
    const auto it = std::find(m.name.begin(), m.name.end(), name);
    if (it == m.name.end()) {
      all = false;
      continue;
    }
    const size_t i = static_cast<size_t>(it - m.name.begin());
    if (i >= m.position.size()) {
      all = false;
      continue;
    }
    joints_[name] = m.position[i];
    if (has_vel) {
      vmax = std::max(vmax, std::abs(m.velocity[i]));
    } else if (prev_joints_.count(name) && dt > 1e-3) {  // 속도가 없으면 위치 차분
      vmax = std::max(vmax, std::abs(m.position[i] - prev_joints_.at(name)) / dt);
    }
  }
  if (!all) {
    return;  // 팔 관절이 없는 메시지 (그리퍼만 등)
  }
  if (!has_vel && !prev_joints_.empty() && dt <= 1e-3) {
    return;
  }
  prev_joints_ = joints_;
  prev_joints_t_ = t;
  joints_rx_ = t;
  if (vmax > p_.settle.max_joint_velocity) {
    still_since_.reset();
  } else if (!still_since_) {
    still_since_ = t;
  }
}

std::optional<double> VlaApproach::ee_error_now() const
{
  if (!settle_target_ || !model_ || !planner_ || joints_.size() < kArmJoints.size()) {
    return std::nullopt;
  }
  const auto & k = planner_->kinematics();
  return (model_->fk(k.base(), k.tip(), joints_).translation() - *settle_target_).norm();
}

Settle VlaApproach::settle(const std::string & run_id, std::string * json)
{
  if (!settle_needed_) {
    return Settle::OK;
  }
  const auto t = steady_.now();
  const double elapsed = (t - settle_since_).seconds();
  // joint_states 가 오래됐으면 멈춤을 판단하지 않는다
  const bool fresh = (t - joints_rx_).seconds() <= 0.5;
  const double still = fresh && still_since_ ? (t - *still_since_).seconds() : 0.0;
  const Settle s = judge_settle(elapsed, status_after_close_, arm_busy_, still, p_.settle);
  if (s == Settle::WAIT) {
    return s;
  }
  // 멈춤을 확인했을 때만 기다림을 끝낸다. 시간 초과면 계속 "기다림 필요" (Retry 가 HOME 을 보내지 않게), 시계만 다시
  settle_needed_ = s != Settle::OK;
  settle_since_ = t;
  if (json) {
    const auto err = ee_error_now();
    std::ostringstream o;
    o.precision(4);
    o << std::fixed << "{\"type\":\"vla_settle\",\"run_id\":\"" << json_escape(run_id) << "\",\"window_id\":\""
      << json_escape(settle_window_) << "\",\"settled\":" << (s == Settle::OK ? "true" : "false")
      << ",\"waited_s\":" << elapsed << ",\"arm_busy\":" << (arm_busy_ ? "true" : "false")
      << ",\"status_after_close\":" << (status_after_close_ ? "true" : "false") << ",\"still_s\":" << still
      << ",\"joint_states_fresh\":" << (fresh ? "true" : "false")
      << ",\"ee_error_after_settle_m\":" << (err ? *err : -1.0) << "}";
    *json = o.str();
  }
  return s;
}

std::string VlaApproach::arm_params_json() const
{
  if (!cfg_) {
    return "null";
  }
  std::ostringstream o;
  o.precision(4);
  o << std::fixed << "{\"node\":\"" << json_escape(p_.arm_server_node) << "\",\"received\":\""
    << json_escape(params_wall_) << "\",\"base_frame\":\"" << json_escape(base_frame_)
    << "\",\"pregrasp_offset\":" << cfg_->pregrasp_offset << ",\"limit_margin\":" << cfg_->limit_margin
    << ",\"keepout_margin\":" << cfg_->keepout_margin << ",\"floor_clearance\":" << cfg_->floor_clearance
    << ",\"tip_floor_clearance\":" << cfg_->tip_floor_clearance << "}";
  return o.str();
}

std::string VlaApproach::result_json(const VlaApproachResult & r, const std::string & run_id, unsigned cycle,
  int attempt, const std::string & action, double t) const
{
  std::ostringstream o;
  o.precision(4);
  o << std::fixed << "{\"type\":\"vla_approach\",\"run_id\":\"" << json_escape(run_id) << "\",\"t\":" << t
    << ",\"cycle\":" << cycle << ",\"attempt\":" << attempt << ",\"window_id\":\"" << json_escape(r.window_id)
    << "\",\"outcome\":\"" << json_escape(r.outcome) << "\",\"reason\":\"" << json_escape(r.reason)
    << "\",\"action\":\"" << json_escape(action) << "\",\"run_instruction\":\"" << json_escape(r.run_instruction)
    << "\",\"policy_instruction\":\"" << json_escape(r.policy_instruction)
    << "\",\"final_ee_error_m\":" << r.final_ee_error_m << ",\"pos_tolerance_m\":" << p_.pos_tolerance_m
    << ",\"duration_s\":" << r.duration_s << ",\"sent\":" << r.sent << ",\"rejected\":" << r.rejected
    << ",\"gate_rejected\":" << r.gate_rejected;
  if (r.has_target) {
    o << ",\"pregrasp_target\":[" << r.target.x() << "," << r.target.y() << "," << r.target.z() << "],\"frame\":\""
      << json_escape(r.frame) << "\"";
  }
  o << ",\"arm_params\":" << arm_params_json() << "}";
  return o.str();
}

}  // namespace recycle_mission

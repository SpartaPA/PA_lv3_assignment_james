// MasterClient (mission → 하위 Master action 클라이언트) 단위 시험: 가짜 Pick action 서버 하나 (한 프로세스).
//   - 서버가 REJECT 하면 거부 사유 찾기 함수 (mission: /control/status last_reject_*) 로 FailureCode·사유를 결과로
//   - 사유를 reject_wait_s 안에 못 찾으면 INVALID_GOAL "goal 거부"
//   - 취소한 goal 의 결과 (canceled) 에 실린 기록 줄 (VLA 접근 기록) 을 버리지 않고 지난 결과 처리 함수로 (run_id 와 함께)
//   - 새 goal 로 대체된 goal 의 결과도 같은 함수로, 지금 goal 의 결과만 poll() 로
#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include "recycle_interfaces/action/pick.hpp"
#include "recycle_interfaces/msg/failure_code.hpp"
#include "node/master_client.hpp"

using namespace std::chrono_literals;
using PickT = recycle_interfaces::action::Pick;
using Code = recycle_interfaces::msg::FailureCode;
using ServerGH = rclcpp_action::ServerGoalHandle<PickT>;

namespace
{

class MasterClientTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void SetUp() override
  {
    const std::string name = "/test_mc" + std::to_string(++n_) + "/pick";
    server_node_ = std::make_shared<rclcpp::Node>("fake_control_" + std::to_string(n_));
    client_node_ = std::make_shared<rclcpp::Node>("fake_mission_" + std::to_string(n_));
    server_ = rclcpp_action::create_server<PickT>(server_node_, name,
        [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const PickT::Goal> g) {
          seen_.push_back({g->seq, g->run_id});
          return reject_ ? rclcpp_action::GoalResponse::REJECT : rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },
        [](std::shared_ptr<ServerGH>) {return rclcpp_action::CancelResponse::ACCEPT;},
        [this](std::shared_ptr<ServerGH> gh) {accepted_.push_back(gh);});
    client_ = std::make_unique<recycle_mission::MasterClient<PickT>>(*client_node_, name);
    exec_.add_node(server_node_);
    exec_.add_node(client_node_);
    ASSERT_TRUE(spin_until([this] {return client_->ready();}, 5.0));
  }

  void TearDown() override
  {
    client_.reset();
    exec_.remove_node(server_node_);
    exec_.remove_node(client_node_);
  }

  template<class F>
  bool spin_until(F f, double sec)
  {
    const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(sec);
    while (std::chrono::steady_clock::now() < end) {
      exec_.spin_some(10ms);
      if (f()) {
        return true;
      }
      std::this_thread::sleep_for(2ms);
    }
    return false;
  }

  void spin_for_ms(int ms) { spin_until([] {return false;}, ms / 1000.0); }

  PickT::Goal goal(const std::string & run_id) const
  {
    PickT::Goal g;
    g.run_id = run_id;
    g.cycle = 1;
    return g;
  }

  std::optional<PickT::Result> wait_result(double sec)
  {
    std::optional<PickT::Result> r;
    spin_until([&] {r = client_->poll(); return r.has_value();}, sec);
    return r;
  }

  static inline int n_ = 0;
  rclcpp::executors::SingleThreadedExecutor exec_;
  rclcpp::Node::SharedPtr server_node_, client_node_;
  rclcpp_action::Server<PickT>::SharedPtr server_;
  std::unique_ptr<recycle_mission::MasterClient<PickT>> client_;
  bool reject_ = false;
  std::vector<std::pair<unsigned, std::string>> seen_;
  std::vector<std::shared_ptr<ServerGH>> accepted_;
};

}  // namespace

// REJECT → 서버가 남긴 사유 (늦게 도착) 를 seq·run_id 로 찾아 FailureCode·사유가 결과에
TEST_F(MasterClientTest, RejectReasonFromLookup)
{
  reject_ = true;
  bool status_arrived = false;
  unsigned asked_seq = 0;
  std::string asked_run;
  client_->set_reject_lookup([&](unsigned seq, const std::string & run_id)
    -> std::optional<std::pair<uint16_t, std::string>> {
      asked_seq = seq;
      asked_run = run_id;
      if (!status_arrived) {
        return std::nullopt;  // 상태 토픽이 응답보다 늦게 옴
      }
      return std::make_pair(Code::INTERLOCK, std::string("[INTERLOCK] Pick goal 거부: 인터록: Drive 진행 중"));
    }, 2.0);
  client_->send(goal("run-a"), 3.0, 10.0);
  ASSERT_TRUE(spin_until([&] {return !seen_.empty();}, 3.0));
  spin_for_ms(200);
  EXPECT_FALSE(client_->poll()) << "사유를 받기 전에는 결과를 내지 않음";
  EXPECT_TRUE(client_->busy());
  status_arrived = true;
  const auto r = wait_result(2.0);
  ASSERT_TRUE(r);
  EXPECT_FALSE(r->success);
  EXPECT_EQ(r->code, Code::INTERLOCK);
  EXPECT_NE(r->reason.find("인터록"), std::string::npos) << r->reason;
  EXPECT_EQ(asked_seq, seen_.front().first);
  EXPECT_EQ(asked_run, "run-a");
  EXPECT_FALSE(client_->busy());
}

// 사유를 못 찾으면 reject_wait_s 뒤 INVALID_GOAL
TEST_F(MasterClientTest, RejectWithoutReasonFallsBack)
{
  reject_ = true;
  client_->set_reject_lookup([](unsigned, const std::string &) -> std::optional<std::pair<uint16_t, std::string>> {
      return std::nullopt;
    }, 0.3);
  client_->send(goal("run-b"), 3.0, 10.0);
  const auto r = wait_result(3.0);
  ASSERT_TRUE(r);
  EXPECT_EQ(r->code, Code::INVALID_GOAL);
  EXPECT_NE(r->reason.find("goal 거부"), std::string::npos) << r->reason;
}

// 취소한 goal 의 결과 (canceled, 기록 줄 실림) → poll() 에는 안 나오고 지난 결과 처리 함수로
TEST_F(MasterClientTest, CanceledGoalRecordLinesAreKept)
{
  std::vector<std::string> kept;
  std::string kept_run;
  client_->set_stale_result_handler([&](const PickT::Result & r, const std::string & run_id) {
      kept.insert(kept.end(), r.record_lines.begin(), r.record_lines.end());
      kept_run = run_id;
    });
  client_->send(goal("run-c"), 3.0, 10.0);
  ASSERT_TRUE(spin_until([&] {return !accepted_.empty();}, 3.0));
  spin_for_ms(100);  // 수락 응답
  client_->cancel();  // 정지·E-stop·Task 실패
  ASSERT_TRUE(spin_until([&] {return accepted_.front()->is_canceling();}, 3.0));
  auto res = std::make_shared<PickT::Result>();
  res->code = Code::CANCELED;
  res->record_lines = {"{\"type\":\"vla_approach\",\"run_id\":\"run-c\",\"outcome\":\"reached\"}",
    "{\"type\":\"vla_settle\",\"run_id\":\"run-c\",\"settled\":true}"};
  accepted_.front()->canceled(res);
  ASSERT_TRUE(spin_until([&] {return kept.size() == 2;}, 3.0)) << "취소된 goal 의 기록 줄이 넘어오지 않음";
  EXPECT_EQ(kept_run, "run-c");
  EXPECT_NE(kept[0].find("vla_approach"), std::string::npos);
  EXPECT_FALSE(client_->poll()) << "취소한 goal 의 결과는 지금 결과가 아님";
}

// 새 goal 로 대체된 goal 의 결과도 지난 결과로, 새 goal 의 결과만 poll()
TEST_F(MasterClientTest, SupersededGoalGoesToStaleHandler)
{
  int stale = 0;
  client_->set_stale_result_handler([&](const PickT::Result &, const std::string &) {++stale;});
  client_->send(goal("run-d"), 3.0, 10.0);
  ASSERT_TRUE(spin_until([&] {return accepted_.size() == 1;}, 3.0));
  spin_for_ms(100);
  client_->send(goal("run-d"), 3.0, 10.0);  // 앞 goal 취소 + 앞 결과를 받은 뒤 새 goal (R7)
  ASSERT_TRUE(spin_until([&] {return accepted_.front()->is_canceling();}, 3.0));
  accepted_.front()->canceled(std::make_shared<PickT::Result>());
  // 기다리던 새 goal 은 poll() 이 보낸다 (mission tick 처럼)
  ASSERT_TRUE(spin_until([&] {client_->poll(); return accepted_.size() == 2;}, 5.0)) << "새 goal 이 안 감";
  EXPECT_EQ(stale, 1);
  auto ok = std::make_shared<PickT::Result>();
  ok->success = true;
  ok->reason = "집음";
  spin_for_ms(100);
  accepted_.back()->succeed(ok);
  const auto r = wait_result(3.0);
  ASSERT_TRUE(r);
  EXPECT_TRUE(r->success);
  EXPECT_EQ(r->reason, "집음");
  EXPECT_EQ(stale, 1);
}

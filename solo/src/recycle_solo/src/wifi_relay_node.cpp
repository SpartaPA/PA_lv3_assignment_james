// Wi-Fi 중계 노드: 로봇(Pi) 도메인과 노트북 안 Nav2 도메인 사이에서 토픽을 하나씩만 옮긴다.
// Nav2 노드들이 Pi 토픽을 각자 Wi-Fi 너머로 받으면 Pi 송신이 늘어 Wi-Fi 가 막힌다
// (팀 실측 2026-12-03: 8.7 MB/s, ping 600 ms). 이 중계만 Pi 와 통신하고 Nav2 는 노트북 안 도메인에서 돈다.
// 센서 토픽은 best effort 로 받아 Wi-Fi 재전송이 없다. 메시지는 풀지 않고 직렬화된 그대로 옮긴다.
//   ros2 run recycle_solo wifi_relay_node <로봇 도메인> <노트북 도메인>
#include <atomic>
#include <map>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>

namespace
{
rclcpp::QoS makeQos(size_t depth, bool reliable, bool latched = false)
{
  rclcpp::QoS qos(depth);
  reliable ? qos.reliable() : qos.best_effort();
  latched ? qos.transient_local() : qos.durability_volatile();
  return qos;
}

struct Route
{
  std::string topic;
  std::string type;
  rclcpp::QoS in;   // 받는 쪽 QoS
  rclcpp::QoS out;  // 내는 쪽 QoS
};
}  // namespace

int main(int argc, char ** argv)
{
  const auto args = rclcpp::remove_ros_arguments(argc, argv);
  const size_t robot_domain = args.size() > 1 ? std::stoul(args[1]) : 55;
  const size_t local_domain = args.size() > 2 ? std::stoul(args[2]) : 56;

  // 도메인마다 따로 context 를 만든다
  auto robot_context = std::make_shared<rclcpp::Context>();
  auto local_context = std::make_shared<rclcpp::Context>();
  rclcpp::InitOptions robot_init;
  robot_init.set_domain_id(robot_domain);
  rclcpp::InitOptions local_init;
  local_init.set_domain_id(local_domain);
  robot_context->init(argc, argv, robot_init);
  local_context->init(argc, argv, local_init);
  auto robot_node = std::make_shared<rclcpp::Node>(
    "wifi_relay_robot", rclcpp::NodeOptions().context(robot_context));
  auto local_node = std::make_shared<rclcpp::Node>(
    "wifi_relay_local", rclcpp::NodeOptions().context(local_context));

  // 로봇 → 노트북 (팀 wifi_relay.py 와 같은 목록)
  const std::vector<Route> robot_to_local = {
    {"/tf", "tf2_msgs/msg/TFMessage", makeQos(50, false), makeQos(100, true)},
    {"/tf_static", "tf2_msgs/msg/TFMessage", makeQos(20, true, true), makeQos(20, true, true)},
    {"/scan", "sensor_msgs/msg/LaserScan", makeQos(5, false), makeQos(5, false)},
    {"/odom", "nav_msgs/msg/Odometry", makeQos(20, false), makeQos(20, true)},
    {"/imu", "sensor_msgs/msg/Imu", makeQos(20, false), makeQos(20, true)},
    {"/joint_states", "sensor_msgs/msg/JointState", makeQos(20, false), makeQos(20, true)},
    {"/robot_description", "std_msgs/msg/String", makeQos(1, true, true), makeQos(1, true, true)},
  };
  // 노트북 → 로봇: Nav2 속도 명령, 그리고 로봇 도메인의 내 노드들이 지도 위 위치를 알 수 있게 AMCL 결과
  const std::vector<Route> local_to_robot = {
    {"/cmd_vel", "geometry_msgs/msg/TwistStamped", makeQos(10, true), makeQos(10, true)},
    {"/amcl_pose", "geometry_msgs/msg/PoseWithCovarianceStamped", makeQos(5, true, true),
      makeQos(5, true, true)},
  };

  std::map<std::string, std::atomic<int>> counts;
  std::vector<rclcpp::GenericPublisher::SharedPtr> publishers;
  std::vector<rclcpp::GenericSubscription::SharedPtr> subscriptions;
  auto bridge = [&](rclcpp::Node & from, rclcpp::Node & to, const Route & route) {
      auto publisher = to.create_generic_publisher(route.topic, route.type, route.out);
      counts[route.topic] = 0;
      auto & count = counts[route.topic];
      subscriptions.push_back(
        from.create_generic_subscription(
          route.topic, route.type, route.in,
          [publisher, &count](std::shared_ptr<const rclcpp::SerializedMessage> msg) {
            publisher->publish(*msg);
            ++count;
          }));
      publishers.push_back(publisher);
    };
  for (const auto & route : robot_to_local) {
    bridge(*robot_node, *local_node, route);
  }
  for (const auto & route : local_to_robot) {
    bridge(*local_node, *robot_node, route);
  }

  // 5 초마다 토픽별로 옮긴 개수
  auto timer = local_node->create_wall_timer(
    std::chrono::seconds(5), [&]() {
      std::string line = "5 s:";
      for (auto & [topic, count] : counts) {
        line += " " + topic + " " + std::to_string(count.exchange(0));
      }
      RCLCPP_INFO(local_node->get_logger(), "%s", line.c_str());
    });

  RCLCPP_INFO(
    local_node->get_logger(), "중계 시작: 로봇 도메인 %zu ↔ 노트북 도메인 %zu", robot_domain, local_domain);
  rclcpp::ExecutorOptions robot_options;
  robot_options.context = robot_context;
  rclcpp::ExecutorOptions local_options;
  local_options.context = local_context;
  rclcpp::executors::SingleThreadedExecutor robot_executor(robot_options);
  rclcpp::executors::SingleThreadedExecutor local_executor(local_options);
  robot_executor.add_node(robot_node);
  local_executor.add_node(local_node);
  std::thread robot_thread([&]() {robot_executor.spin();});
  local_executor.spin();  // Ctrl+C 로 끝남

  robot_context->shutdown("끝");
  local_context->shutdown("끝");
  robot_executor.cancel();
  robot_thread.join();
  return 0;
}

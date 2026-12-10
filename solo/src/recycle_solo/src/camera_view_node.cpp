// 영상 보기 노드: 손목 카메라 컬러 영상을 압축(compressed)으로 받아 창에 띄운다. 가운데 십자선을 그린다.
// look 자세를 맞출 때 쓴다. 다 맞추면 꺼서 Wi-Fi 를 비운다.
//   ros2 run recycle_solo camera_view_node
// 창에서 q 또는 Esc 를 누르면 끝난다.
#include <memory>
#include <mutex>
#include <string>

#include <cv_bridge/cv_bridge.hpp>
#include <image_transport/image_transport.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("camera_view_node");
  const auto topic = node->declare_parameter<std::string>("image_topic", "/camera/color/image_raw");
  const auto transport = node->declare_parameter<std::string>("transport", "compressed");

  // 받은 영상은 콜백에서 담아만 두고, 창 그리기는 아래 반복문(이 스레드)에서 한다 (OpenCV 창은 한 스레드에서만)
  std::mutex mutex;
  cv::Mat latest;
  auto subscriber = image_transport::create_subscription(
    *node, topic,
    [&](const sensor_msgs::msg::Image::ConstSharedPtr & msg) {
      try {
        cv::Mat bgr = cv_bridge::toCvCopy(msg, "bgr8")->image;
        std::lock_guard<std::mutex> lock(mutex);
        latest = bgr;
      } catch (const cv_bridge::Exception & e) {
        RCLCPP_WARN(node->get_logger(), "영상 변환 실패: %s", e.what());
      }
    },
    transport, rclcpp::SensorDataQoS());
  RCLCPP_INFO(node->get_logger(), "영상 %s (%s). 창에서 q 또는 Esc 로 끝냄", topic.c_str(), transport.c_str());

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  const std::string window = "camera";
  cv::namedWindow(window, cv::WINDOW_AUTOSIZE);
  while (rclcpp::ok()) {
    executor.spin_some();
    cv::Mat frame;
    {
      std::lock_guard<std::mutex> lock(mutex);
      frame = latest;
    }
    if (!frame.empty()) {
      const cv::Point center(frame.cols / 2, frame.rows / 2);
      cv::line(frame, center - cv::Point(20, 0), center + cv::Point(20, 0), cv::Scalar(0, 255, 0), 1);
      cv::line(frame, center - cv::Point(0, 20), center + cv::Point(0, 20), cv::Scalar(0, 255, 0), 1);
      cv::imshow(window, frame);
    }
    const int key = cv::waitKey(30);
    if (key == 'q' || key == 27) {
      break;
    }
  }
  cv::destroyAllWindows();
  rclcpp::shutdown();
  return 0;
}

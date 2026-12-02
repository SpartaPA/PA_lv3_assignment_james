// TurtleBot3 + OpenMANIPULATOR-X 펌웨어 (ROBOTIS turtlebot3_ros2 1.0.0 기반)
// 변경점: 무거운 모터 통신 사이마다 PC 요청을 처리해 응답 지연을 줄인다 (원본은 루프당 1번)
#include "src/turtlebot3_ros2/src/TurtleBot3_ROS2.h"

void setup()
{
  TurtleBot3Core::begin("Waffle_OpenManipulator");
}

void loop()
{
  TurtleBot3Core::run();
}

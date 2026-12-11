// teach 노드: 키보드로 팔·그리퍼를 조금씩 움직여 자세를 기록하고, 기록한 자세·동작 순서를 재생한다.
// 실물 검증 1단계(집기 단독)용. 물체를 손으로 이상적인 위치에 놓고 집기 순서를 만들고 시험한다.
//   ros2 run recycle_solo teach_node
//
// 기록하는 값은 "보낸 명령값"이다 (측정값이 아님). 팔이 무게로 조금 처져도 같은 명령을 다시 보내면 같은 자리로 간다.
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <string>
#include <thread>

#include <rclcpp/rclcpp.hpp>

#include "recycle_solo/solo_paths.hpp"
#include "recycle_solo/arm_client.hpp"
#include "recycle_solo/pose_store.hpp"

namespace recycle_solo
{
namespace
{

// 터미널을 "키 하나씩 바로 읽기" 모드로 바꾸고, 끝나면 원래대로 돌린다
class RawTerminal
{
public:
  RawTerminal()
  {
    tcgetattr(STDIN_FILENO, &original_);
    enable();
  }
  ~RawTerminal() {disable();}
  void enable()
  {
    termios raw = original_;
    raw.c_lflag &= ~(ICANON | ECHO);  // Ctrl+C(ISIG)는 그대로 둔다
    tcsetattr(STDIN_FILENO, TCSANOW, &raw);
  }
  void disable() {tcsetattr(STDIN_FILENO, TCSANOW, &original_);}

private:
  termios original_{};
};

// 키 하나를 기다린다 (최대 timeout_ms). 없으면 0
char readKey(int timeout_ms)
{
  pollfd fd{STDIN_FILENO, POLLIN, 0};
  if (poll(&fd, 1, timeout_ms) <= 0) {
    return 0;
  }
  char c = 0;
  return read(STDIN_FILENO, &c, 1) == 1 ? c : 0;
}

const char * kHelp =
  "\n"
  "── teach 키 ─────────────────────────────────────────\n"
  "  q/a  joint1 +/-      w/s  joint2 +/-\n"
  "  e/d  joint3 +/-      r/f  joint4 +/-\n"
  "  t/g  그리퍼 닫기/열기 쪽으로 조금\n"
  "  ]    그리퍼 끝까지 닫기      [   그리퍼 끝까지 열기\n"
  "  1/2/3  움직임 단위 작게/보통/크게\n"
  "  p  지금 자세를 이름 붙여 저장    m  저장한 자세로 이동\n"
  "  x  동작 순서 실행 (집기 시험)    l  자세·순서 목록\n"
  "  u  자세 파일 다시 읽기 (sequences 를 고친 뒤)\n"
  "  space  현재 값 보기    h  도움말    z  끝내기\n"
  "─────────────────────────────────────────────────────\n";

class Teach
{
public:
  Teach(rclcpp::Node & node, ArmClient & arm, RawTerminal & terminal)
  : arm_(arm), terminal_(terminal),
    store_(node.declare_parameter<std::string>(
        "poses_file", recycle_solo::solo_ws() + "/data/poses.yaml"))
  {
    gripper_open_ = node.declare_parameter<double>("gripper_open", -0.014);
    gripper_close_ = node.declare_parameter<double>("gripper_close", 0.019);
    // 닫은 뒤 그리퍼 값이 이 이상이면 빈손으로 본다.
    // 실측 (2026-12-07): 빈손으로 닫으면 0.0150 에서 멈춤, 쥐었을 때 -0.0063 ~ -0.0011 (6 조합) → 가운데 0.007
    gripper_empty_min_ = node.declare_parameter<double>("gripper_empty_min", 0.007);
  }

  // 관절 값을 받을 때까지 기다리고, 지금 자세를 명령 시작점으로 삼는다
  bool start()
  {
    std::cout << "관절 값(/joint_states) 기다리는 중...\n";
    for (int i = 0; i < 100 && rclcpp::ok(); ++i) {
      const auto arm = arm_.armPosition();
      const auto gripper = arm_.gripperPosition();
      if (arm && gripper) {
        target_ = *arm;
        gripper_target_ = *gripper;
        std::cout << "자세 파일: " << store_.path() << kHelp;
        printState();
        return true;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    std::cout << "10 s 동안 /joint_states 가 안 옴 — Pi 드라이버와 env.bash 연결 확인\n";
    return false;
  }

  void run()
  {
    while (rclcpp::ok()) {
      const char key = readKey(200);
      if (key == 0) {
        continue;
      }
      if (key == 'z') {
        break;
      }
      handle(key);
    }
  }

private:
  void handle(char key)
  {
    switch (key) {
      case 'q': jogArm(0, +1); break;
      case 'a': jogArm(0, -1); break;
      case 'w': jogArm(1, +1); break;
      case 's': jogArm(1, -1); break;
      case 'e': jogArm(2, +1); break;
      case 'd': jogArm(2, -1); break;
      case 'r': jogArm(3, +1); break;
      case 'f': jogArm(3, -1); break;
      case 't': moveGripper(gripper_target_ + kGripperSteps[step_]); break;
      case 'g': moveGripper(gripper_target_ - kGripperSteps[step_]); break;
      case ']': moveGripper(gripper_close_); break;
      case '[': moveGripper(gripper_open_); break;
      case '1': case '2': case '3':
        step_ = key - '1';
        std::cout << "움직임 단위: 팔 " << kArmSteps[step_] << " rad, 그리퍼 "
                  << kGripperSteps[step_] << " m\n";
        break;
      case 'p': savePose(); break;
      case 'm': gotoPose(); break;
      case 'x': runSequence(); break;
      case 'l': list(); break;
      case 'u':
        std::cout << (store_.reload() ? "자세 파일 다시 읽음\n" : "다시 읽기 실패, 이전 내용 유지\n");
        break;
      case ' ': printState(); break;
      case 'h': std::cout << kHelp; break;
      default: break;
    }
  }

  void jogArm(size_t joint, int direction)
  {
    ArmJoints goal = target_;
    goal[joint] += direction * kArmSteps[step_];
    moveArm(goal);  // moveArm 안에서 한계값으로 자른다
  }

  // 성공하면 명령값을 한계 안으로 자른 목표로 바꾼다 (ArmClient 도 같은 값으로 잘라 보낸다)
  bool moveArm(const ArmJoints & goal)
  {
    const ArmJoints clamped = clampArm(goal);
    const bool ok = arm_.moveArm(clamped);
    if (ok) {
      target_ = clamped;
    }
    printState();
    return ok;
  }

  bool moveGripper(double goal)
  {
    goal = clampGripper(goal);
    const bool ok = arm_.moveGripper(goal);
    gripper_target_ = goal;  // 물체에 막혀 실패로 끝나도 명령값은 바뀐 것으로 둔다
    printState();
    return ok;
  }

  // 한 줄 입력 (이름 등). 잠시 일반 입력 모드로 바꾼다
  std::string askLine(const std::string & prompt)
  {
    terminal_.disable();
    std::cout << prompt << std::flush;
    std::string line;
    std::getline(std::cin, line);
    terminal_.enable();
    return line;
  }

  void savePose()
  {
    const std::string name = askLine("저장할 자세 이름 (빈칸이면 취소): ");
    if (name.empty()) {
      return;
    }
    store_.setPose(name, target_);
    if (store_.save()) {
      std::cout << "저장: " << name << " = " << format(target_) << "\n";
    }
  }

  void gotoPose()
  {
    const std::string name = askLine("이동할 자세 이름: ");
    const auto pose = store_.pose(name);
    if (!pose) {
      std::cout << "없는 자세: " << name << "\n";
      return;
    }
    moveArm(*pose);
  }

  // 동작 순서를 한 단계씩 실행한다. close 뒤에는 그리퍼 값으로 잡았는지 판단해 보여 준다
  void runSequence()
  {
    const std::string name = askLine("실행할 동작 순서 이름: ");
    const auto steps = store_.sequence(name);
    if (!steps) {
      std::cout << "없는 순서: " << name << " (자세 파일의 sequences 에 쓰고 u 로 다시 읽기)\n";
      return;
    }
    for (const auto & step : *steps) {
      if (!rclcpp::ok()) {
        return;
      }
      std::cout << "▶ " << step << "\n";
      if (step == "open") {
        moveGripper(gripper_open_);
      } else if (step == "close") {
        moveGripper(gripper_close_);  // 물체에 막히면 실패로 끝날 수 있다 → 값으로 판단
        reportGrip();
      } else if (const auto pose = store_.pose(step)) {
        if (!moveArm(*pose)) {
          std::cout << "자세 이동 실패로 순서를 멈춤: " << step << "\n";
          return;
        }
      } else {
        std::cout << "없는 자세라 순서를 멈춤: " << step << "\n";
        return;
      }
    }
    std::cout << "동작 순서 끝: " << name << "\n";
    reportGrip();
  }

  void reportGrip()
  {
    std::this_thread::sleep_for(std::chrono::milliseconds(300));  // 그리퍼가 멈출 때까지 잠깐
    const auto gripper = arm_.gripperPosition();
    if (!gripper) {
      return;
    }
    const bool empty = *gripper >= gripper_empty_min_;
    std::cout << "그리퍼 값 " << *gripper << " → " << (empty ? "빈손으로 보임" : "물체를 쥔 것으로 보임")
              << " (빈손 기준 " << gripper_empty_min_ << " 이상)\n";
  }

  void list() const
  {
    std::cout << "자세:";
    for (const auto & name : store_.poseNames()) {
      std::cout << " " << name;
    }
    std::cout << "\n동작 순서:";
    for (const auto & name : store_.sequenceNames()) {
      std::cout << " " << name;
    }
    std::cout << "\n";
  }

  void printState() const
  {
    std::cout << "명령 " << format(target_) << " 그리퍼 " << gripper_target_;
    if (const auto arm = arm_.armPosition()) {
      std::cout << " | 측정 " << format(*arm);
    }
    if (const auto gripper = arm_.gripperPosition()) {
      std::cout << " 그리퍼 " << *gripper;
    }
    std::cout << "\n";
  }

  static std::string format(const ArmJoints & joints)
  {
    char text[96];
    std::snprintf(
      text, sizeof(text), "[%.3f, %.3f, %.3f, %.3f]",
      joints[0], joints[1], joints[2], joints[3]);
    return text;
  }

  static constexpr double kArmSteps[3] = {0.02, 0.05, 0.15};        // rad
  static constexpr double kGripperSteps[3] = {0.001, 0.003, 0.008};  // m

  ArmClient & arm_;
  RawTerminal & terminal_;
  PoseStore store_;
  double gripper_open_;
  double gripper_close_;
  double gripper_empty_min_;
  ArmJoints target_{};
  double gripper_target_ = 0.0;
  int step_ = 1;
};

}  // namespace
}  // namespace recycle_solo

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("teach_node");
  recycle_solo::ArmClient arm(*node);

  // 노드는 뒤에서 계속 spin 하고, 앞에서는 키보드를 읽는다 (팔 명령은 결과를 기다리며 멈추기 때문)
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::thread spinner([&executor]() {executor.spin();});

  {
    recycle_solo::RawTerminal terminal;
    recycle_solo::Teach teach(*node, arm, terminal);
    if (teach.start()) {
      teach.run();
    }
  }  // 여기서 터미널이 원래 모드로 돌아온다

  executor.cancel();
  spinner.join();
  rclcpp::shutdown();
  return 0;
}

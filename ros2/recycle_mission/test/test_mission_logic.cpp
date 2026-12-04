// 미션 순수 로직 검사 (ROS 없음).
#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "recycle_mission/cycle_log.hpp"
#include "recycle_mission/mission_logic.hpp"

using namespace recycle_mission;

TEST(Geometry, GraspPosePutsObjectOnCell)
{
  const Pose2d robot{0.3, -0.2, 1.0};
  const Vec2 obj{1.2, 0.7};
  const Vec2 cell{-0.06, 0.215};
  const Pose2d g = grasp_pose(robot, obj, cell);
  const Vec2 local = to_local(g, obj);
  EXPECT_NEAR(local.x, cell.x, 1e-9);
  EXPECT_NEAR(local.y, cell.y, 1e-9);
  // 방향 = 현재 위치→물체 방위
  EXPECT_NEAR(g.yaw, std::atan2(0.9, 0.9), 1e-9);
}

TEST(Geometry, StandoffAndPre)
{
  const Pose2d robot{0, 0, 0};
  const Pose2d s = standoff_pose(robot, {2.0, 0.0}, 0.55);
  EXPECT_NEAR(s.x, 1.45, 1e-9);
  EXPECT_NEAR(s.y, 0.0, 1e-9);
  EXPECT_NEAR(s.yaw, 0.0, 1e-9);
  const Pose2d pre = pre_pose({1.0, 1.0, M_PI / 2}, 0.4);
  EXPECT_NEAR(pre.x, 1.0, 1e-9);
  EXPECT_NEAR(pre.y, 0.6, 1e-9);
}

TEST(Geometry, FinalApproachKeepsObjectBesideBody)
{
  // 대기점에서 pre → grasp 직진 구간 동안 물체가 차체 중심선에서 cell.y 만큼 옆에 있어야 한다
  const Vec2 obj{1.0, 0.0};
  const Pose2d s = standoff_pose({0, 0, 0}, obj, 0.55);
  const Vec2 cell{-0.06, 0.215};
  const Pose2d g = grasp_pose(s, obj, cell);
  const Pose2d pre = pre_pose(g, 0.4);
  EXPECT_NEAR(to_local(pre, obj).y, cell.y, 1e-9);
  EXPECT_NEAR(to_local(pre, obj).x, cell.x + 0.4, 1e-9);
  EXPECT_GT(distance(position(s), position(pre)), 0.1);
}

TEST(Geometry, VerifyPose)
{
  const Vec2 obj{1.0, 0.0};
  // 충분히 멀면 제자리에서 바라보기
  Pose2d v = verify_pose({0.0, 0.0, 2.0}, obj, 0.5, 2.0);
  EXPECT_NEAR(v.x, 0.0, 1e-9);
  EXPECT_NEAR(v.yaw, 0.0, 1e-9);
  // 너무 가까우면 0.5 m 지점으로
  v = verify_pose({0.8, 0.0, 0.0}, obj, 0.5, 2.0);
  EXPECT_NEAR(v.x, 0.5, 1e-9);
  EXPECT_NEAR(v.yaw, 0.0, 1e-9);
  // 너무 멀면 2.0 m 지점으로
  v = verify_pose({1.0, 5.0, 0.0}, obj, 0.5, 2.0);
  EXPECT_NEAR(v.y, 2.0, 1e-9);
  EXPECT_NEAR(v.yaw, -M_PI / 2, 1e-9);
}

TEST(Observations, MergeByClassAndRadius)
{
  ObservationMerger m(0.1);
  m.add({"can", 1.00, 0.00, 0.03, 0.9});
  m.add({"can", 1.04, 0.02, 0.03, 0.7});
  m.add({"pet", 1.02, 0.01, 0.03, 0.9});  // 같은 자리라도 다른 클래스
  m.add({"can", 1.50, 0.00, 0.03, 0.9});  // 멀리
  ASSERT_EQ(m.clusters().size(), 3u);
  const Cluster & c = m.clusters()[0];
  EXPECT_EQ(c.n, 2u);
  EXPECT_NEAR(c.mean().x, 1.02, 1e-9);
  EXPECT_NEAR(c.mean().y, 0.01, 1e-9);
  EXPECT_NEAR(c.mean_score(), 0.8, 1e-9);
  EXPECT_NEAR(c.std_xy(), std::sqrt(0.02 * 0.02 + 0.01 * 0.01), 1e-9);
}

TEST(Observations, MeanStdAndMatch)
{
  std::vector<Observation> obs{{"can", 1.0, 0.0, 0.0, 1}, {"can", 1.02, 0.0, 0.0, 1}};
  const auto ms = mean_std(obs);
  ASSERT_TRUE(ms);
  EXPECT_NEAR(ms->mean.x, 1.01, 1e-9);
  EXPECT_NEAR(ms->std, 0.01, 1e-9);
  EXPECT_FALSE(mean_std({}));

  std::vector<Observation> frame{{"can", 2.0, 0, 0, 1}, {"pet", 1.0, 0, 0, 1}, {"can", 1.05, 0, 0, 1}};
  auto hit = nearest_match(frame, "can", {1.0, 0.0}, 0.12);
  ASSERT_TRUE(hit);
  EXPECT_NEAR(hit->x, 1.05, 1e-9);
  EXPECT_FALSE(nearest_match(frame, "carton", {1.0, 0.0}, 0.12));
}

TEST(Observations, SelectNearestPassingTarget)
{
  ObservationMerger m(0.1);
  for (int i = 0; i < 5; ++i) {
    m.add({"can", 2.0, 0.0, 0, 0.9});     // 0: 멀지만 통과
    m.add({"pet", 0.8, 0.0, 0, 0.3});     // 1: 가깝지만 score 낮음
  }
  m.add({"carton", 0.5, 0.0, 0, 0.9});    // 2: 관측 1회
  for (int i = 0; i < 3; ++i) {
    m.add({"can", 1.0, 1.0, 0, 0.8});     // 3: 통과, 더 가까움
  }
  SelectParams sp;
  sp.classes = {"can", "pet", "carton"};
  RetryBook rb(0.15);
  auto idx = select_target(m.clusters(), {0, 0, 0}, sp, rb);
  ASSERT_TRUE(idx);
  EXPECT_EQ(*idx, 3u);

  // 3 번을 max_retries 초과로 실패시키면 0 번
  for (int i = 0; i <= sp.max_retries; ++i) {
    rb.record_failure("can", {1.02, 1.0});
  }
  idx = select_target(m.clusters(), {0, 0, 0}, sp, rb);
  ASSERT_TRUE(idx);
  EXPECT_EQ(*idx, 0u);

  // 허용 클래스 밖이면 제외, 거리 초과도 제외
  sp.classes = {"pet"};
  EXPECT_FALSE(select_target(m.clusters(), {0, 0, 0}, sp, rb));
  sp.classes = {};
  sp.max_distance = 1.0;
  EXPECT_FALSE(select_target(m.clusters(), {0, 0, 0}, sp, rb));
}

TEST(Observations, RetryBook)
{
  RetryBook rb(0.15);
  EXPECT_EQ(rb.record_failure("can", {1, 0}), 1);
  EXPECT_EQ(rb.record_failure("can", {1.1, 0}), 2);
  EXPECT_EQ(rb.record_failure("pet", {1, 0}), 1);
  EXPECT_EQ(rb.failures("can", {1.1, 0.05}), 2);
  EXPECT_EQ(rb.failures("can", {3, 0}), 0);
}

// 단순 유니사이클 적분으로 P 제어가 목표에 수렴하고 속도 한계를 지키는지
Pose2d simulate(Pose2d cur, const Pose2d & goal, const GoToParams & p, GoToPhase phase, int & steps,
  bool & drove_backward)
{
  const double dt = 0.05;
  drove_backward = false;
  for (steps = 0; steps < 4000 && phase != GoToPhase::DONE; ++steps) {
    const GoToStep st = goto_step(phase, cur, goal, p);
    EXPECT_LE(std::abs(st.cmd.v), p.max_linear + 1e-12);
    EXPECT_LE(std::abs(st.cmd.w), p.max_angular + 1e-12);
    drove_backward |= st.cmd.v < 0;
    phase = st.phase;
    cur.x += st.cmd.v * std::cos(cur.yaw) * dt;
    cur.y += st.cmd.v * std::sin(cur.yaw) * dt;
    cur.yaw = wrap_angle(cur.yaw + st.cmd.w * dt);
  }
  return cur;
}

TEST(Motion, GoToConverges)
{
  GoToParams p;
  const Pose2d goals[] = {{1.0, 0.5, 1.0}, {-0.5, -0.3, 3.0}, {0.0, 0.0, -2.0}, {0.3, 0.0, 0.0}};
  for (const auto & goal : goals) {
    int steps = 0;
    bool back = false;
    const Pose2d end = simulate({0, 0, 0}, goal, p, GoToPhase::ROTATE_TO_PATH, steps, back);
    EXPECT_LT(steps, 4000);
    EXPECT_FALSE(back) << "후진 금지";
    EXPECT_LT(distance(position(end), position(goal)), p.position_tolerance * 1.5);
    EXPECT_LT(std::abs(wrap_angle(end.yaw - goal.yaw)), p.yaw_tolerance);
  }
}

TEST(Motion, RotateOnlyAndPhases)
{
  GoToParams p;
  // 회전만: 위치는 바뀌지 않음
  int steps = 0;
  bool back = false;
  const Pose2d end = simulate({1, 1, 0}, {5, 5, 0.5}, p, GoToPhase::ROTATE_FINAL, steps, back);
  EXPECT_NEAR(end.x, 1.0, 1e-12);
  EXPECT_NEAR(end.yaw, 0.5, p.yaw_tolerance);
  // 목표가 옆이면 먼저 제자리 회전 (선속 0)
  const GoToStep st = goto_step(GoToPhase::ROTATE_TO_PATH, {0, 0, 0}, {0, 1, 0}, p);
  EXPECT_EQ(st.phase, GoToPhase::ROTATE_TO_PATH);
  EXPECT_EQ(st.cmd.v, 0.0);
  EXPECT_GT(st.cmd.w, 0.0);
  // 이미 방향이 맞으면 곧바로 직진
  const GoToStep d = goto_step(GoToPhase::ROTATE_TO_PATH, {0, 0, 0}, {1, 0, 0}, p);
  EXPECT_TRUE(d.driving());
  EXPECT_NEAR(d.cmd.v, p.max_linear, 1e-12);
  // 최소 각속 보장
  const GoToStep small = goto_step(GoToPhase::ROTATE_FINAL, {0, 0, 0}, {0, 0, 0.04}, p);
  EXPECT_NEAR(small.cmd.w, p.min_angular, 1e-12);
}

TEST(Select, VlmAllows)
{
  // 전부 수거: vlm_verifier 판정만 따른다 (enforce 꺼짐 → 답이 달라도 accepted)
  EXPECT_TRUE(vlm_allows(true, "other", "can", {}));
  EXPECT_FALSE(vlm_allows(false, "other", "can", {}));
  // 대상 지정 수거: 답이 요청 종류와 같아야
  EXPECT_TRUE(vlm_allows(true, "pet", "pet", {"pet"}));
  EXPECT_FALSE(vlm_allows(true, "can", "pet", {"pet"}));
  EXPECT_FALSE(vlm_allows(true, "other", "pet", {"pet"}));
  // 판단 불가는 언제나 집지 않음
  EXPECT_FALSE(vlm_allows(true, "error", "pet", {}));
  EXPECT_FALSE(vlm_allows(true, "error", "pet", {"pet"}));
}

TEST(Motion, ReverseStraight)
{
  GoToParams p;
  // 0.4 m 뒤 목표: 회전 없이 후진만, 방향 유지
  Pose2d cur{1.0, 2.0, 0.5};
  const Pose2d goal{1.0 - 0.4 * std::cos(0.5), 2.0 - 0.4 * std::sin(0.5), 0.5};
  int steps = 0;
  for (; steps < 4000; ++steps) {
    const GoToStep st = reverse_step(cur, goal, p);
    if (st.phase == GoToPhase::DONE) {
      break;
    }
    EXPECT_LT(st.cmd.v, 0.0);
    EXPECT_LE(std::abs(st.cmd.v), p.max_linear + 1e-12);
    cur.x += st.cmd.v * std::cos(cur.yaw) * 0.05;
    cur.y += st.cmd.v * std::sin(cur.yaw) * 0.05;
    cur.yaw = wrap_angle(cur.yaw + st.cmd.w * 0.05);
  }
  EXPECT_LT(steps, 4000);
  EXPECT_LT(distance(position(cur), position(goal)), p.position_tolerance * 1.5);
  EXPECT_NEAR(cur.yaw, 0.5, 1e-9);
  // 이미 목표선 뒤면 바로 끝
  EXPECT_EQ(reverse_step({0, 0, 0}, {0.1, 0, 0}, p).phase, GoToPhase::DONE);
}

TEST(Scan, FrontSector)
{
  // -pi..pi, 1 도 간격
  std::vector<float> r(360, 5.0f);
  const double amin = -M_PI, inc = 2 * M_PI / 360;
  auto idx = [&](double deg) {return static_cast<size_t>(std::lround((deg * M_PI / 180 - amin) / inc));};
  r[idx(40)] = 0.2f;   // 섹터 밖
  EXPECT_NEAR(sector_min_range(r, amin, inc, 0.1, 10, 30 * M_PI / 180), 5.0, 1e-6);
  r[idx(-10)] = 0.3f;  // 섹터 안
  EXPECT_NEAR(sector_min_range(r, amin, inc, 0.1, 10, 30 * M_PI / 180), 0.3, 1e-6);
  r[idx(5)] = 0.05f;   // range_min 미만은 무시
  r[idx(0)] = std::numeric_limits<float>::infinity();
  EXPECT_NEAR(sector_min_range(r, amin, inc, 0.1, 10, 30 * M_PI / 180), 0.3, 1e-6);
  // yaw_offset: 스캐너가 뒤를 0 으로 쓰면 +pi
  std::vector<float> r2(360, 5.0f);
  r2[idx(179)] = 0.2f;
  EXPECT_NEAR(sector_min_range(r2, amin, inc, 0.1, 10, 10 * M_PI / 180, M_PI), 0.2, 1e-6);
}

// 정상 흐름 (팀 설계 4.2): IDLE →(시작) RUN: Search → Drive(OBJECT) → Pick → Drive(BIN) → Place → Search
TEST(TaskMachine, HappyPath)
{
  TaskEnd e;
  e.task = Task::SEARCH;
  struct Want
  {
    Task task;
    DriveTarget target;
  };
  const Want seq[] = {{Task::DRIVE, DriveTarget::OBJECT}, {Task::PICK, DriveTarget::NONE},
    {Task::DRIVE, DriveTarget::BIN}, {Task::PLACE, DriveTarget::NONE}, {Task::SEARCH, DriveTarget::NONE}};
  for (const auto & w : seq) {
    const TaskNext n = next_task(e);
    EXPECT_EQ(n.mission, Mission::RUN) << to_string(e.task);
    EXPECT_EQ(n.task, w.task) << to_string(e.task);
    EXPECT_EQ(n.drive_target, w.target) << to_string(e.task);
    EXPECT_EQ(n.result, MissionResult::NONE);
    e = TaskEnd{};
    e.task = n.task;
    e.drive_target = n.drive_target;
  }
}

TEST(TaskMachine, SearchOutcomes)
{
  TaskEnd e;
  e.task = Task::SEARCH;
  e.target_found = false;  // 처음부터 대상 없음
  TaskNext n = next_task(e);
  EXPECT_EQ(n.mission, Mission::COMPLETE);
  EXPECT_EQ(n.result, MissionResult::NO_TARGET);
  e.collected = true;  // 하나 이상 수거한 뒤 남은 대상 없음
  EXPECT_EQ(next_task(e).result, MissionResult::SUCCESS);
  // VLM 보류 (모호·부재·VLM 오류) → COMPLETE(hold). 성공 여부·한도와 무관
  for (const bool ok : {true, false}) {
    TaskEnd h;
    h.task = Task::SEARCH;
    h.ok = ok;
    h.hold = true;
    h.cycle_limit = true;
    n = next_task(h);
    EXPECT_EQ(n.mission, Mission::COMPLETE);
    EXPECT_EQ(n.result, MissionResult::HOLD);
  }
  // hold 는 Search 만 뜻이 있다
  TaskEnd p;
  p.task = Task::PICK;
  p.hold = true;
  EXPECT_EQ(next_task(p).task, Task::DRIVE);
  EXPECT_EQ(next_task(p).drive_target, DriveTarget::BIN);
}

// 일반 실패는 모두 FAIL → RETRY (팀 설계 4.7)
TEST(TaskMachine, EveryFailureGoesToFailThenRetry)
{
  for (const Task t : {Task::SEARCH, Task::DRIVE, Task::PICK, Task::PLACE}) {
    for (const DriveTarget g : {DriveTarget::NONE, DriveTarget::OBJECT, DriveTarget::BIN}) {
      TaskEnd e;
      e.task = t;
      e.drive_target = g;
      e.ok = false;
      e.cycle_limit = true;  // 실패는 한도와 무관하게 Fail 먼저
      const TaskNext n = next_task(e);
      EXPECT_EQ(n.mission, Mission::RUN) << to_string(t);
      EXPECT_EQ(n.task, Task::FAIL) << to_string(t);
      EXPECT_EQ(n.drive_target, DriveTarget::NONE);
    }
  }
  // 목표가 없는 Drive 는 잘못된 호출 → Fail
  TaskEnd d;
  d.task = Task::DRIVE;
  EXPECT_EQ(next_task(d).task, Task::FAIL);
  // Fail (원인 판단) 은 한도와 무관하게 항상 Retry
  for (const bool lim : {false, true}) {
    TaskEnd f;
    f.task = Task::FAIL;
    f.cycle_limit = lim;
    const TaskNext n = next_task(f);
    EXPECT_EQ(n.mission, Mission::RUN);
    EXPECT_EQ(n.task, Task::RETRY);
  }
}

TEST(TaskMachine, CycleLimitAndRetry)
{
  TaskEnd e;
  e.task = Task::PLACE;
  e.cycle_limit = true;
  TaskNext n = next_task(e);
  EXPECT_EQ(n.mission, Mission::COMPLETE);
  EXPECT_EQ(n.result, MissionResult::CYCLE_LIMIT);
  // 한도는 Place·Retry 뒤에만 본다 (중간 Task 는 그대로 진행)
  e.task = Task::PICK;
  EXPECT_EQ(next_task(e).task, Task::DRIVE);
  e.task = Task::DRIVE;
  e.drive_target = DriveTarget::OBJECT;
  EXPECT_EQ(next_task(e).task, Task::PICK);

  TaskEnd r;
  r.task = Task::RETRY;
  n = next_task(r);
  EXPECT_EQ(n.mission, Mission::RUN);
  EXPECT_EQ(n.task, Task::SEARCH);  // SELECT_RETRY: 지금은 항상 Search 로 다시
  r.cycle_limit = true;
  n = next_task(r);
  EXPECT_EQ(n.mission, Mission::COMPLETE);
  EXPECT_EQ(n.result, MissionResult::CYCLE_LIMIT);
  // Retry 실패 (팔 HOME 실패) → ERROR (한도와 무관)
  for (const bool lim : {false, true}) {
    r.ok = false;
    r.cycle_limit = lim;
    n = next_task(r);
    EXPECT_EQ(n.mission, Mission::ERROR);
    EXPECT_EQ(n.result, MissionResult::NONE);
  }
}

// 실패 흐름 전체: Pick 실패 → Fail → Retry → Search, Retry 실패면 ERROR
TEST(TaskMachine, FailRetryChain)
{
  TaskEnd e;
  e.task = Task::PICK;
  e.ok = false;
  TaskNext n = next_task(e);
  ASSERT_EQ(n.task, Task::FAIL);
  e = TaskEnd{};
  e.task = n.task;
  n = next_task(e);
  ASSERT_EQ(n.task, Task::RETRY);
  e = TaskEnd{};
  e.task = n.task;
  EXPECT_EQ(next_task(e).task, Task::SEARCH);
  e.ok = false;
  EXPECT_EQ(next_task(e).mission, Mission::ERROR);
}

TEST(TaskMachine, StartRules)
{
  EXPECT_TRUE(can_start(Mission::IDLE, false));
  EXPECT_TRUE(can_start(Mission::COMPLETE, false));
  EXPECT_FALSE(can_start(Mission::RUN, false));
  EXPECT_TRUE(can_start(Mission::ERROR, false));   // Retry 실패: 사람 확인 뒤 새 지시로 다시
  EXPECT_FALSE(can_start(Mission::ERROR, true));   // 설정 오류: 다시 시작 불가
}

TEST(TaskMachine, Names)
{
  EXPECT_STREQ(to_string(Mission::COMPLETE), "COMPLETE");
  EXPECT_STREQ(to_string(Task::DRIVE), "Drive");
  EXPECT_STREQ(to_string(Task::FAIL), "Fail");
  EXPECT_STREQ(to_string(Task::RETRY), "Retry");
  EXPECT_STREQ(to_string(Action::MOVE_ARM_TO_PREGRASP), "MOVE_ARM_TO_PREGRASP");
  EXPECT_STREQ(to_string(Action::CHECK_RELEASE_SUCCESS), "CHECK_RELEASE_SUCCESS");
  EXPECT_STREQ(to_string(Action::NONE), "");
  EXPECT_STREQ(to_string(DriveTarget::BIN), "BIN");
  EXPECT_STREQ(to_string(DriveTarget::NONE), "");
  EXPECT_STREQ(to_string(MissionResult::NO_TARGET), "no_target");
  EXPECT_EQ(stage_name(Task::PICK, Action::MOVE_ARM_TO_PREGRASP), "Pick/MOVE_ARM_TO_PREGRASP");
  EXPECT_EQ(stage_name(Task::DRIVE, Action::FOLLOW_PATH), "Drive/FOLLOW_PATH");
  EXPECT_EQ(stage_name(Task::SEARCH, Action::NONE), "Search");
}

// 하위 Master feedback.step·failed_step → Action (to_string 의 반대, 모든 값 왕복)
TEST(TaskMachine, ActionFromString)
{
  for (int i = static_cast<int>(Action::DETECT_ITEMS); i <= static_cast<int>(Action::SELECT_RETRY); ++i) {
    const auto a = static_cast<Action>(i);
    const auto back = action_from_string(to_string(a));
    ASSERT_TRUE(back.has_value()) << to_string(a);
    EXPECT_EQ(*back, a);
  }
  EXPECT_FALSE(action_from_string("").has_value());
  EXPECT_FALSE(action_from_string("REOBSERVE").has_value());
}

// 팔 PICK feedback (arm_task_server·arm_planner 단계 이름) → Pick Action. 앞으로만 간다
TEST(TaskMachine, PickArmStages)
{
  // 계산 접근: MOVE_ARM_TO_PREGRASP 에서 시작
  Action a = Action::MOVE_ARM_TO_PREGRASP;
  for (const char * s : {"open", "fold", "turn", "above", "pregrasp"}) {
    a = pick_action_for_arm_stage(a, s);
    EXPECT_EQ(a, Action::MOVE_ARM_TO_PREGRASP) << s;
  }
  a = pick_action_for_arm_stage(a, "descend");
  EXPECT_EQ(a, Action::APPROACH_OBJECT);
  a = pick_action_for_arm_stage(a, "grasp");
  EXPECT_EQ(a, Action::APPROACH_OBJECT);
  a = pick_action_for_arm_stage(a, "close");
  EXPECT_EQ(a, Action::CLOSE_GRIPPER);
  a = pick_action_for_arm_stage(a, "lift");
  EXPECT_EQ(a, Action::LIFT_OBJECT);
  a = pick_action_for_arm_stage(a, "carry");
  EXPECT_EQ(a, Action::LIFT_OBJECT);
  // VLA 뒤 pre-grasp 에서 시작 (APPROACH_OBJECT): open·pregrasp_align 은 뒤로 돌리지 않는다
  EXPECT_EQ(pick_action_for_arm_stage(Action::APPROACH_OBJECT, "open"), Action::APPROACH_OBJECT);
  EXPECT_EQ(pick_action_for_arm_stage(Action::APPROACH_OBJECT, "pregrasp_align"), Action::APPROACH_OBJECT);
  EXPECT_EQ(pick_action_for_arm_stage(Action::LIFT_OBJECT, "descend"), Action::LIFT_OBJECT);
  // 팔 PICK 밖이면 그대로
  EXPECT_EQ(pick_action_for_arm_stage(Action::ALIGN_BASE, "close"), Action::ALIGN_BASE);
  EXPECT_EQ(pick_action_for_arm_stage(Action::CONFIRM_IN_BIN, "release"), Action::CONFIRM_IN_BIN);

  // 결과: 성공·빈손 판정 → CHECK_GRASP_SUCCESS, 닫힘 실패 → CLOSE_GRIPPER, 그 밖은 그대로
  EXPECT_EQ(pick_action_for_arm_result(Action::LIFT_OBJECT, true, "집음"), Action::CHECK_GRASP_SUCCESS);
  EXPECT_EQ(pick_action_for_arm_result(Action::LIFT_OBJECT, false, "arm_task 실패: 들어 올린 뒤 빈손 (물체가 빠짐)"),
    Action::CHECK_GRASP_SUCCESS);
  EXPECT_EQ(pick_action_for_arm_result(Action::LIFT_OBJECT, false, "arm_task 실패: 그리퍼가 닫히지 않음"),
    Action::CLOSE_GRIPPER);
  EXPECT_EQ(pick_action_for_arm_result(Action::MOVE_ARM_TO_PREGRASP, false, "arm_task 실패: IK 해 없음"),
    Action::MOVE_ARM_TO_PREGRASP);
  EXPECT_EQ(pick_action_for_arm_result(Action::ALIGN_BASE, true, ""), Action::ALIGN_BASE);
}

TEST(CycleLog, JsonLine)
{
  EXPECT_EQ(json_escape("a\"b\\c\n"), "a\\\"b\\\\c\\n");
  CycleRecord r;
  r.cycle = 3;
  r.cls = "can";
  r.x = 1.0;
  r.start = 10.0;
  r.end = 25.5;
  r.reason = "Pick/CHECK_GRASP_SUCCESS: 빈손";
  r.stages.push_back({"Search", 10.0, 12.0, "ok", ""});
  const std::string j = to_json(r);
  EXPECT_NE(j.find("\"cycle\":3"), std::string::npos);
  EXPECT_NE(j.find("\"cycle_time_s\":15.500"), std::string::npos);
  EXPECT_NE(j.find("\"result\":\"fail\""), std::string::npos);
  EXPECT_NE(j.find("\"name\":\"Search\""), std::string::npos);
  EXPECT_NE(j.find("Pick/CHECK_GRASP_SUCCESS: 빈손"), std::string::npos);
  EXPECT_EQ(j.find('\n'), std::string::npos);
}

TEST(RetryBookExclude, ExcludedTargetIsNotSelectedAgain)
{
  recycle_mission::RetryBook book(0.15);
  book.exclude("pet", {1.0, 0.0});
  EXPECT_GT(book.failures("pet", {1.05, 0.0}), 1000);
  EXPECT_EQ(book.failures("can", {1.0, 0.0}), 0);
}

// 가까운 목표: 방향 오차가 yaw_tolerance 보다 커도 heading_tolerance 안이면 제자리 회전하지 않고 직진 (진동 방지)
TEST(Motion, NearGoalDrivesWithinHeadingTolerance)
{
  GoToParams p;
  p.near_goal_drive = 0.10;
  const Pose2d cur{0.0, 0.0, 0.0};
  const double err = 0.07;  // yaw_tolerance 0.03 < 0.07 < heading_tolerance 0.15
  const Pose2d near{0.07 * std::cos(err), 0.07 * std::sin(err), 0.0};
  const auto s = goto_step(GoToPhase::ROTATE_TO_PATH, cur, near, p);
  EXPECT_EQ(s.phase, GoToPhase::DRIVE);
  EXPECT_GT(s.cmd.v, 0.0);
  // 먼 목표는 그대로 yaw_tolerance 까지 제자리 회전
  const Pose2d far{1.0 * std::cos(err), 1.0 * std::sin(err), 0.0};
  const auto f = goto_step(GoToPhase::ROTATE_TO_PATH, cur, far, p);
  EXPECT_EQ(f.phase, GoToPhase::ROTATE_TO_PATH);
  EXPECT_DOUBLE_EQ(f.cmd.v, 0.0);
  // 가까워도 heading_tolerance 를 넘으면 회전
  const Pose2d side{0.07 * std::cos(0.5), 0.07 * std::sin(0.5), 0.0};
  EXPECT_EQ(goto_step(GoToPhase::ROTATE_TO_PATH, cur, side, p).phase, GoToPhase::ROTATE_TO_PATH);
  // near_goal_drive 0 이면 예전과 같음
  p.near_goal_drive = 0.0;
  EXPECT_EQ(goto_step(GoToPhase::ROTATE_TO_PATH, cur, near, p).phase, GoToPhase::ROTATE_TO_PATH);
}

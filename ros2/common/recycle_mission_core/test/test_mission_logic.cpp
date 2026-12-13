// 미션 순수 로직 검사 (ROS 없음).
#include <gtest/gtest.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <regex>
#include <set>
#include <sstream>

#include "recycle_mission_core/record/cycle_log.hpp"
#include "recycle_mission_core/logic/mission_logic.hpp"
#include "recycle_interfaces/msg/failure_code.hpp"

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

// 다음 대상 쪽 보기: 선 자리에서 팔 joint1 을 기억 대상 쪽으로 (joint1 축은 차체 정면 j1x)
TEST(Geometry, ArmLookAt)
{
  constexpr double kDeg = M_PI / 180.0;
  const double j1x = -0.08, lim = 150.0 * kDeg;
  // 정면 1 m (joint1 축에서 1.08 m) → 0°
  ArmLookAt a = arm_look_at({0.0, 0.0, 0.0}, {1.0, 0.0}, j1x, 0.45, 2.5, lim);
  EXPECT_TRUE(a.ok);
  EXPECT_NEAR(a.joint1, 0.0, 1e-9);
  EXPECT_NEAR(a.dist, 1.08, 1e-9);
  // 차체가 +90° (odom y 방향) 를 보고, 대상은 odom +x → 차체 오른쪽 (-) 로
  a = arm_look_at({0.0, 0.0, M_PI / 2}, {1.0, 0.0}, 0.0, 0.45, 2.5, lim);
  EXPECT_TRUE(a.ok);
  EXPECT_NEAR(a.joint1, -M_PI / 2, 1e-9);
  // 차체 위치가 있어도 차체 기준 (수거함 앞 (2, 1) 에서 -x 방향을 보고 섬, 대상은 왼쪽 뒤 비스듬히)
  a = arm_look_at({2.0, 1.0, M_PI}, {1.0, 0.0}, 0.0, 0.45, 2.5, lim);
  EXPECT_TRUE(a.ok);
  EXPECT_NEAR(a.joint1, 45.0 * kDeg, 1e-9);
  EXPECT_NEAR(a.dist, std::sqrt(2.0), 1e-9);
  // 바로 뒤 (180°) 는 joint1 한도 밖
  a = arm_look_at({0.0, 0.0, 0.0}, {-1.5, 0.01}, j1x, 0.45, 2.5, lim);
  EXPECT_FALSE(a.ok);
  EXPECT_GT(std::fabs(a.joint1), lim);
  EXPECT_NE(a.why.find("joint1"), std::string::npos);
  // 너무 멀거나 너무 가까우면 안 봄
  EXPECT_FALSE(arm_look_at({0.0, 0.0, 0.0}, {3.0, 0.0}, j1x, 0.45, 2.5, lim).ok);
  a = arm_look_at({0.0, 0.0, 0.0}, {0.3, 0.0}, j1x, 0.45, 2.5, lim);
  EXPECT_FALSE(a.ok);
  EXPECT_NE(a.why.find("거리"), std::string::npos);
  // joint1 축 위 (거리 0) 는 0° 로 두고 범위 밖
  a = arm_look_at({0.0, 0.0, 0.0}, {j1x, 0.0}, j1x, 0.45, 2.5, lim);
  EXPECT_FALSE(a.ok);
  EXPECT_NEAR(a.joint1, 0.0, 1e-9);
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

TEST(Observations, ClusterKeepsFirstValidAxis)
{
  ObservationMerger m(0.1);
  m.add({"pet", 1.0, 0.0, 0.0, 0.9, 0.0, 0.0});
  m.add({"pet", 1.0, 0.0, 0.0, 0.9, 0.35, 0.18});
  m.add({"pet", 1.0, 0.0, 0.0, 0.9, -0.8, 0.22});
  ASSERT_EQ(m.clusters().size(), 1u);
  EXPECT_NEAR(m.clusters()[0].axis_yaw, 0.35, 1e-9);
  EXPECT_NEAR(m.clusters()[0].axis_length, 0.18, 1e-9);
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

// 다음 대상 쪽 보기에서 기억 위치에 없으면 mission 이 RetryBook::exclude 로 빼고 다시 고른다 → 다음 기억 대상
TEST(Observations, ExcludedMemoryPicksNext)
{
  ObservationMerger m(0.1);
  for (int i = 0; i < 3; ++i) {
    m.add({"can", 1.0, 0.0, 0, 0.9});   // 0: 가장 가까움 (보니 없음)
    m.add({"pet", 1.5, 0.5, 0, 0.9});   // 1: 다음
  }
  SelectParams sp;
  RetryBook rb(0.15);
  auto idx = select_target(m.clusters(), {0, 0, 0}, sp, rb);
  ASSERT_TRUE(idx);
  EXPECT_EQ(*idx, 0u);
  rb.exclude("can", {1.0, 0.0});
  idx = select_target(m.clusters(), {0, 0, 0}, sp, rb);
  ASSERT_TRUE(idx);
  EXPECT_EQ(*idx, 1u);
  // 다 빼면 대상 없음 (mission 은 그 자리에서 전체 스캔)
  rb.exclude("pet", {1.5, 0.5});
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

TEST(Scan, FrontSectorIgnoresTarget)
{
  std::vector<float> r(360, 5.0f);
  const double amin = -M_PI, inc = 2 * M_PI / 360;
  auto idx = [&](double deg) {return static_cast<size_t>(std::lround((deg * M_PI / 180 - amin) / inc));};
  r[idx(0)] = 0.20f;   // 집을 물체 (정면 0.23 m 중심, 앞면 0.20 m)
  r[idx(-2)] = 0.21f;
  const double h = 15 * M_PI / 180;
  EXPECT_NEAR(sector_min_range(r, amin, inc, 0.1, 10, h), 0.20, 1e-6);
  EXPECT_NEAR(sector_min_range(r, amin, inc, 0.1, 10, h, 0.0, Vec2{0.23, 0.0}, 0.10), 5.0, 1e-6);
  r[idx(12)] = 0.45f;  // 물체에서 0.10 m 밖 (0.23 m 떨어짐) 의 다른 장애물은 그대로
  EXPECT_NEAR(sector_min_range(r, amin, inc, 0.1, 10, h, 0.0, Vec2{0.23, 0.0}, 0.10), 0.45, 1e-6);
  r[idx(-14)] = 0.12f;  // 물체보다 가까운 장애물 (물체에서 0.117 m, 반경 밖) 도 그대로
  EXPECT_NEAR(sector_min_range(r, amin, inc, 0.1, 10, h, 0.0, Vec2{0.23, 0.0}, 0.10), 0.12, 1e-6);
}

TEST(ScanPlan, CornerOnlyLooksIntoArena)
{
  const std::vector<Vec2> arena{{0, 0}, {3, 0}, {3, 3}, {0, 3}};
  const auto angles = sweep_angles({0.12, 0.12, 0.0}, arena, 55.0 * M_PI / 180.0, 0.15, 0.45, 2.677, 0.03);
  ASSERT_GT(angles.size(), 1u);
  for (const double a : angles) {
    EXPECT_GT(a, -5.0 * M_PI / 180.0);  // 남쪽 벽을 향하지 않는다
    EXPECT_LT(a, 95.0 * M_PI / 180.0);  // 서쪽 벽을 향하지 않는다
  }
}

TEST(ScanPlan, CornerFacingOutStillUsesReachableInterior)
{
  const std::vector<Vec2> arena{{0, 0}, {3, 0}, {3, 3}, {0, 3}};
  const auto angles = sweep_angles({0.12, 0.12, M_PI}, arena, 55.0 * M_PI / 180.0, 0.15, 0.45, 2.677, 0.03);
  ASSERT_FALSE(angles.empty());
  EXPECT_TRUE(std::all_of(angles.begin(), angles.end(), [](double a) {return a < -70.0 * M_PI / 180.0;}));
}

TEST(ScanPlan, ConcaveArenaOnlyUsesInteriorBranches)
{
  // ㄱ자 경기장: 빠진 오른쪽 위 영역은 표본/커버리지에 포함되지 않는다.
  const std::vector<Vec2> arena{{0, 0}, {3, 0}, {3, 1}, {1, 1}, {1, 3}, {0, 3}};
  const auto angles = sweep_angles({0.2, 0.2, 0.0}, arena, 50.0 * M_PI / 180.0, 0.15, 0.30, 2.677, 0.02);
  ASSERT_FALSE(angles.empty());
  for (const double a : angles) {
    EXPECT_GT(a, -5.0 * M_PI / 180.0);
    EXPECT_LT(a, 110.0 * M_PI / 180.0);
  }
}

TEST(ScanPlan, NoVisibleFloorHasNoBlindForwardFallback)
{
  const std::vector<Vec2> arena{{0, 0}, {1, 0}, {1, 1}, {0, 1}};
  EXPECT_TRUE(sweep_angles({2, 2, 0}, arena, 55.0 * M_PI / 180.0, 0.15, 0.45, 0.2, 0.03).empty());
}

TEST(ScanPlan, MaximumRangeDoesNotClaimFarFloor)
{
  const std::vector<Vec2> arena{{2, 0}, {3, 0}, {3, 1}, {2, 1}};
  EXPECT_FALSE(sweep_angles({0, 0.5, 0}, arena, 55.0 * M_PI / 180.0, 0.15, 0.45, 2.677, 0.03).empty());
  EXPECT_TRUE(sweep_angles({0, 0.5, 0}, arena, 55.0 * M_PI / 180.0, 0.15, 0.45, 2.677, 0.03, 1.5).empty());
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

// one_cycle_per_command: 종류를 정한 지시는 PLACE 성공 하나로 끝 (COMPLETE success, 다시 SEARCH 하지 않음)
TEST(TaskMachine, JobDoneCompletesAfterPlace)
{
  TaskEnd e;
  e.task = Task::PLACE;
  e.job_done = true;
  TaskNext n = next_task(e);
  EXPECT_EQ(n.mission, Mission::COMPLETE);
  EXPECT_EQ(n.result, MissionResult::SUCCESS);
  e.cycle_limit = true;  // 한도와 겹쳐도 지시 완료 (success) 가 먼저
  EXPECT_EQ(next_task(e).result, MissionResult::SUCCESS);
  // 끔 (전부 수거) → 예전처럼 SEARCH
  e.job_done = false;
  e.cycle_limit = false;
  n = next_task(e);
  EXPECT_EQ(n.mission, Mission::RUN);
  EXPECT_EQ(n.task, Task::SEARCH);
  // PLACE 실패는 job_done 이어도 FAIL 먼저
  e.job_done = true;
  e.ok = false;
  EXPECT_EQ(next_task(e).task, Task::FAIL);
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

// ---------------- RetryPolicy (팀 설계 문서 4.7) ----------------
// mission_logic 의 fc 값이 recycle_interfaces/msg/FailureCode.msg 와 같고, 이름이 상수 이름 그대로인지
TEST(RetryPolicy, FailureCodesMatchMessage)
{
  using M = recycle_interfaces::msg::FailureCode;
  const std::pair<uint16_t, uint16_t> same[] = {
    {fc::NONE, M::NONE}, {fc::CANCELED, M::CANCELED}, {fc::BUSY, M::BUSY}, {fc::INVALID_GOAL, M::INVALID_GOAL},
    {fc::STALE_INPUT, M::STALE_INPUT}, {fc::TF_FAIL, M::TF_FAIL}, {fc::TIMEOUT, M::TIMEOUT},
    {fc::ODOM_LOST, M::ODOM_LOST}, {fc::SCAN_LOST, M::SCAN_LOST}, {fc::BLOCKED, M::BLOCKED},
    {fc::NAV_FAILED, M::NAV_FAILED}, {fc::STALLED, M::STALLED}, {fc::DROPPED, M::DROPPED},
    {fc::NO_TARGET, M::NO_TARGET}, {fc::HOLD, M::HOLD}, {fc::VLM_REJECTED, M::VLM_REJECTED},
    {fc::VLM_ERROR, M::VLM_ERROR}, {fc::TARGET_MOVED, M::TARGET_MOVED}, {fc::ARM_FAILED, M::ARM_FAILED},
    {fc::VLA_FAILED, M::VLA_FAILED}, {fc::GRASP_EMPTY, M::GRASP_EMPTY}, {fc::RELEASE_FAILED, M::RELEASE_FAILED},
    {fc::NOT_IN_BIN, M::NOT_IN_BIN}, {fc::UNOBSERVED, M::UNOBSERVED}, {fc::SAFETY_STOP, M::SAFETY_STOP},
    {fc::INTERLOCK, M::INTERLOCK}, {fc::LEASE_EXPIRED, M::LEASE_EXPIRED}, {fc::CONFIG_ERROR, M::CONFIG_ERROR},
    {fc::MASTER_LOST, M::MASTER_LOST}};
  for (const auto & [a, b] : same) {
    EXPECT_EQ(a, b);
  }
  EXPECT_EQ(failure_code_name(fc::NONE), "");
  EXPECT_EQ(failure_code_name(M::VLA_FAILED), "VLA_FAILED");
  EXPECT_EQ(failure_code_name(M::ARM_FAILED), "ARM_FAILED");
  EXPECT_EQ(failure_code_name(M::CONFIG_ERROR), "CONFIG_ERROR");
  EXPECT_EQ(failure_code_name(M::MASTER_LOST), "MASTER_LOST");
  EXPECT_EQ(failure_code_name(999), "CODE_999");
}

namespace
{
RetryInput fail_at(Task t, Action a, uint16_t code, bool holding = false)
{
  RetryInput in;
  in.task = t;
  in.action = a;
  in.code = code;
  in.holding = holding;
  in.target_valid = true;
  in.target_failures = 1;
  in.max_retries = 2;
  return in;
}
}  // namespace

// 표 전부: 실패 (Task·Action·FailureCode·든 상태) → retry_target
TEST(RetryPolicy, Table)
{
  struct Row
  {
    Task task;
    Action action;
    uint16_t code;
    bool holding;
    RetryTarget want;
    const char * why;
  };
  const Row rows[] = {
    // 빈손 집기 (같은 물체) → PICK
    {Task::PICK, Action::CHECK_GRASP_SUCCESS, fc::GRASP_EMPTY, false, RetryTarget::PICK, "빈손 판정"},
    {Task::PICK, Action::MOVE_ARM_TO_PREGRASP, fc::ARM_FAILED, false, RetryTarget::PICK, "계산 접근 pre-grasp 팔 실패"},
    {Task::PICK, Action::CLOSE_GRIPPER, fc::ARM_FAILED, false, RetryTarget::PICK, "그리퍼 닫힘 실패"},
    // 집기 실패인데 들고 있음 → PICK·SEARCH 아님, 수거함으로 (든 채 다른 물체를 집지 않음)
    {Task::PICK, Action::LIFT_OBJECT, fc::ARM_FAILED, true, RetryTarget::DRIVE_BIN, "들고 있음"},
    // 빈손 판정은 holding 값과 무관하게 빈손
    {Task::PICK, Action::CHECK_GRASP_SUCCESS, fc::GRASP_EMPTY, true, RetryTarget::PICK, "빈손 판정 (holding 늦음)"},
    // VLA 실패는 표에 없음 → 그 밖 (SEARCH)
    {Task::PICK, Action::MOVE_ARM_TO_PREGRASP, fc::VLA_FAILED, false, RetryTarget::SEARCH, "VLA 실패"},
    // VLM 거부 → 그 물체 제외하고 SEARCH
    {Task::PICK, Action::CONFIRM_TARGET, fc::VLM_REJECTED, false, RetryTarget::SEARCH, "VLM 거부"},
    // 위치 바뀜·오래된 입력·주행 실패·막힘 → SEARCH
    {Task::PICK, Action::CONFIRM_TARGET, fc::TARGET_MOVED, false, RetryTarget::SEARCH, "물체 흔들림"},
    {Task::PICK, Action::CONFIRM_TARGET, fc::UNOBSERVED, false, RetryTarget::SEARCH, "재관측 프레임 부족"},
    {Task::DRIVE, Action::FOLLOW_PATH, fc::STALE_INPUT, false, RetryTarget::SEARCH, "오래된 입력"},
    {Task::DRIVE, Action::FOLLOW_PATH, fc::NAV_FAILED, false, RetryTarget::SEARCH, "주행 실패"},
    {Task::DRIVE, Action::FOLLOW_PATH, fc::BLOCKED, false, RetryTarget::SEARCH, "전방 막힘 (OBJECT)"},
    {Task::PICK, Action::ALIGN_BASE, fc::NAV_FAILED, false, RetryTarget::SEARCH, "차체 정렬 오차"},
    {Task::PICK, Action::ALIGN_BASE, fc::BLOCKED, false, RetryTarget::SEARCH, "정렬 중 막힘"},
    // 떨어뜨림 → SEARCH
    {Task::DRIVE, Action::FOLLOW_PATH, fc::DROPPED, false, RetryTarget::SEARCH, "운반 중 떨어뜨림"},
    {Task::PLACE, Action::MOVE_ARM_TO_PLACE_POSE, fc::DROPPED, false, RetryTarget::SEARCH, "놓기 전 빈손"},
    {Task::DRIVE, Action::FOLLOW_PATH, fc::DROPPED, true, RetryTarget::SEARCH, "떨어뜨림 (holding 늦음)"},
    // 든 채 수거함 가는 길 실패 → 수거함으로 다시 (SEARCH 아님)
    {Task::DRIVE, Action::FOLLOW_PATH, fc::NAV_FAILED, true, RetryTarget::DRIVE_BIN, "Drive(BIN) 주행 실패"},
    {Task::DRIVE, Action::FOLLOW_PATH, fc::BLOCKED, true, RetryTarget::DRIVE_BIN, "Drive(BIN) 막힘"},
    {Task::DRIVE, Action::RELOCALIZE, fc::TIMEOUT, true, RetryTarget::DRIVE_BIN, "Drive(BIN) 시간 초과"},
    {Task::PLACE, Action::CONFIRM_IN_BIN, fc::NOT_IN_BIN, true, RetryTarget::DRIVE_BIN, "확인 실패인데 들고 있음"},
    // 놓기 팔 실패 (들고 있음) → PLACE 한 번
    {Task::PLACE, Action::OPEN_GRIPPER, fc::RELEASE_FAILED, true, RetryTarget::PLACE, "놓기 팔 실패"},
    {Task::PLACE, Action::MOVE_ARM_TO_PLACE_POSE, fc::ARM_FAILED, true, RetryTarget::PLACE, "놓기 팔 실패"},
    {Task::PLACE, Action::MOVE_ARM_TO_PLACE_POSE, fc::INTERLOCK, true, RetryTarget::PLACE, "인터록"},
    // 놓기 팔 실패인데 빈손 → SEARCH
    {Task::PLACE, Action::OPEN_GRIPPER, fc::RELEASE_FAILED, false, RetryTarget::SEARCH, "놓기 실패·빈손"},
    // 수거 확인 실패·관측 불가 → SEARCH
    {Task::PLACE, Action::CONFIRM_IN_BIN, fc::NOT_IN_BIN, false, RetryTarget::SEARCH, "수거 확인 실패"},
    {Task::PLACE, Action::CONFIRM_IN_BIN, fc::UNOBSERVED, false, RetryTarget::SEARCH, "수거 확인 관측 불가"},
    // 안전·설정 → ERROR (어느 Task 든)
    {Task::DRIVE, Action::FOLLOW_PATH, fc::SAFETY_STOP, false, RetryTarget::ERROR, "E-stop"},
    {Task::PICK, Action::MOVE_ARM_TO_PREGRASP, fc::SAFETY_STOP, false, RetryTarget::ERROR, "E-stop (팔)"},
    {Task::SEARCH, Action::DETECT_ITEMS, fc::LEASE_EXPIRED, false, RetryTarget::ERROR, "lease 만료"},
    {Task::PLACE, Action::MOVE_ARM_TO_PLACE_POSE, fc::LEASE_EXPIRED, true, RetryTarget::ERROR, "lease 만료 (운반)"},
    {Task::DRIVE, Action::SET_DRIVE_GOAL, fc::CONFIG_ERROR, false, RetryTarget::ERROR, "서버 없음"},
    {Task::SEARCH, Action::DETECT_ITEMS, fc::MASTER_LOST, false, RetryTarget::ERROR, "perception 사망"},
    {Task::DRIVE, Action::FOLLOW_PATH, fc::MASTER_LOST, true, RetryTarget::ERROR, "control 사망 (운반)"},
    // 그 밖 → SEARCH
    {Task::SEARCH, Action::DETECT_ITEMS, fc::TIMEOUT, false, RetryTarget::SEARCH, "시간 초과"},
    {Task::SEARCH, Action::SELECT_TARGET, fc::VLM_ERROR, false, RetryTarget::SEARCH, "VLM 오류"},
    {Task::DRIVE, Action::FOLLOW_PATH, fc::ODOM_LOST, false, RetryTarget::SEARCH, "odom 끊김"},
    {Task::DRIVE, Action::FOLLOW_PATH, fc::INTERLOCK, false, RetryTarget::SEARCH, "주행 거부 (인터록)"},
    {Task::PICK, Action::ALIGN_BASE, fc::BUSY, false, RetryTarget::SEARCH, "BUSY 거부"},
    {Task::DRIVE, Action::SET_DRIVE_GOAL, fc::INVALID_GOAL, false, RetryTarget::SEARCH, "잘못된 goal"},
    {Task::SEARCH, Action::SELECT_TARGET, fc::NONE, false, RetryTarget::SEARCH, "code 없음"},
  };
  for (const auto & r : rows) {
    EXPECT_EQ(retry_policy(fail_at(r.task, r.action, r.code, r.holding)), r.want)
      << r.why << " (" << to_string(r.task) << "/" << to_string(r.action) << " " << failure_code_name(r.code) << ")";
  }
}

// 같은 물체 PICK 다시는 RetryBook 한도 (max_retries) 까지, 넘거나 제외·대상 없음이면 SEARCH
TEST(RetryPolicy, PickRetryLimitedBySameTargetCount)
{
  RetryInput in = fail_at(Task::PICK, Action::CHECK_GRASP_SUCCESS, fc::GRASP_EMPTY);
  in.max_retries = 2;
  for (int n = 1; n <= 2; ++n) {
    in.target_failures = n;
    EXPECT_EQ(retry_policy(in), RetryTarget::PICK) << n;
  }
  in.target_failures = 3;  // 3 회 실패 > max_retries 2 → RetryBook 이 제외 → 다시 찾기
  EXPECT_EQ(retry_policy(in), RetryTarget::SEARCH);
  in.target_failures = RetryBook::kExcluded + 1;  // exclude() 된 목표
  EXPECT_EQ(retry_policy(in), RetryTarget::SEARCH);
  in.target_failures = 1;
  in.target_valid = false;
  EXPECT_EQ(retry_policy(in), RetryTarget::SEARCH);
  in.target_valid = true;
  in.max_retries = 0;  // 재시도 없음
  EXPECT_EQ(retry_policy(in), RetryTarget::SEARCH);
}

// PLACE 다시는 한 번만, 그다음 ERROR (든 채 다시 찾으러 다니지 않음)
TEST(RetryPolicy, PlaceRetryOnceThenError)
{
  RetryInput in = fail_at(Task::PLACE, Action::OPEN_GRIPPER, fc::RELEASE_FAILED, true);
  in.place_retries = 0;
  EXPECT_EQ(retry_policy(in), RetryTarget::PLACE);
  in.place_retries = kPlaceRetryMax;
  EXPECT_EQ(retry_policy(in), RetryTarget::ERROR);
}

// 든 채 수거함으로 다시 (DRIVE_BIN) 는 같은 목표 실패 한도 (max_retries) 까지, 넘거나 대상 없음이면 ERROR
TEST(RetryPolicy, DriveBinRetryLimitedThenError)
{
  RetryInput in = fail_at(Task::DRIVE, Action::FOLLOW_PATH, fc::NAV_FAILED, true);
  in.max_retries = 2;
  for (int n = 1; n <= 2; ++n) {
    in.target_failures = n;
    EXPECT_EQ(retry_policy(in), RetryTarget::DRIVE_BIN) << n;
  }
  in.target_failures = 3;
  EXPECT_EQ(retry_policy(in), RetryTarget::ERROR);
  in.target_failures = 1;
  in.target_valid = false;  // 어느 수거함인지 모름
  EXPECT_EQ(retry_policy(in), RetryTarget::ERROR);
}

// 팔 계획 도달 불가 (arm_planner 사유) → 같은 물체 PICK 대신 SEARCH (Fail 이 제외)
TEST(RetryPolicy, ArmUnreachableSearchesInstead)
{
  // arm_planner best_ik 의 사유 (앞에 "파지점: "·"pregrasp: "·"lift: ", mission 쪽에서 "Pick/...: " 가 붙음)
  EXPECT_TRUE(arm_unreachable("Pick/MOVE_ARM_TO_PREGRASP: 파지점: IK 해 없음: (0.100, 0.200, 0.030), pitch 90.0°"));
  EXPECT_TRUE(arm_unreachable("pregrasp: IK 해가 모두 충돌 근사에 걸림 (link3-floor)"));
  EXPECT_TRUE(arm_unreachable("lift: IK 해 없음: (0.1, 0.2, 0.1), pitch 45.0°"));
  EXPECT_FALSE(arm_unreachable("그리퍼가 닫히지 않음"));
  EXPECT_FALSE(arm_unreachable("pregrasp 에서 시작: 현재 손끝이 pregrasp 에서 30.0 mm (허용 20.0 mm)"));
  EXPECT_FALSE(arm_unreachable("궤적 실패: 결과 없음"));
  RetryInput in = fail_at(Task::PICK, Action::MOVE_ARM_TO_PREGRASP, fc::ARM_FAILED);
  EXPECT_EQ(retry_policy(in), RetryTarget::PICK);
  in.arm_unreachable = true;
  EXPECT_EQ(retry_policy(in), RetryTarget::SEARCH);
}

// ERROR 전 팔 안전 자세: E-stop 은 자동 동작 없이, control 이 죽었으면 보낼 곳이 없다
TEST(RetryPolicy, RecoverBeforeError)
{
  EXPECT_FALSE(recover_before_error(fc::SAFETY_STOP, true));
  EXPECT_FALSE(recover_before_error(fc::MASTER_LOST, false));   // control 사망
  EXPECT_TRUE(recover_before_error(fc::MASTER_LOST, true));     // perception 만 사망
  EXPECT_TRUE(recover_before_error(fc::RELEASE_FAILED, true));  // 놓기 재실패
  EXPECT_TRUE(recover_before_error(fc::LEASE_EXPIRED, true));
  EXPECT_TRUE(recover_before_error(fc::CONFIG_ERROR, true));
  EXPECT_FALSE(recover_before_error(fc::CONFIG_ERROR, false));  // control 서버 없음
}

// retry_policy.enabled=false → 예전처럼 항상 SEARCH (안전·설정 원인도 Retry 를 거쳐 SEARCH)
TEST(RetryPolicy, DisabledAlwaysSearch)
{
  for (const uint16_t code : {fc::GRASP_EMPTY, fc::ARM_FAILED, fc::RELEASE_FAILED, fc::SAFETY_STOP, fc::LEASE_EXPIRED,
      fc::CONFIG_ERROR, fc::VLM_REJECTED})
  {
    for (const bool holding : {false, true}) {
      RetryInput in = fail_at(code == fc::RELEASE_FAILED ? Task::PLACE : Task::PICK, Action::OPEN_GRIPPER, code,
          holding);
      in.enabled = false;
      EXPECT_EQ(retry_policy(in), RetryTarget::SEARCH) << failure_code_name(code);
    }
  }
}

// Recover 뒤 든 상태로 다시 맞춤
TEST(RetryPolicy, AfterRecover)
{
  EXPECT_EQ(after_recover(RetryTarget::PLACE, true), RetryTarget::PLACE);
  EXPECT_EQ(after_recover(RetryTarget::PLACE, false), RetryTarget::SEARCH);  // Recover 중 떨어뜨림
  EXPECT_EQ(after_recover(RetryTarget::PICK, false), RetryTarget::PICK);
  // 든 채 SEARCH·PICK 로 가지 않음 → 수거함으로 (대상 없으면 ERROR)
  EXPECT_EQ(after_recover(RetryTarget::PICK, true), RetryTarget::DRIVE_BIN);
  EXPECT_EQ(after_recover(RetryTarget::SEARCH, true), RetryTarget::DRIVE_BIN);
  EXPECT_EQ(after_recover(RetryTarget::SEARCH, true, false), RetryTarget::ERROR);
  EXPECT_EQ(after_recover(RetryTarget::SEARCH, false), RetryTarget::SEARCH);
  EXPECT_EQ(after_recover(RetryTarget::DRIVE_BIN, true), RetryTarget::DRIVE_BIN);
  EXPECT_EQ(after_recover(RetryTarget::DRIVE_BIN, false), RetryTarget::SEARCH);
  EXPECT_EQ(after_recover(RetryTarget::ERROR, false), RetryTarget::ERROR);
  EXPECT_EQ(after_recover(RetryTarget::ERROR, true), RetryTarget::ERROR);
  EXPECT_STREQ(to_string(RetryTarget::DRIVE_BIN), "DRIVE_BIN");
  EXPECT_STREQ(to_string(RetryTarget::PICK), "PICK");
  EXPECT_STREQ(to_string(RetryTarget::ERROR), "ERROR");
}

// next_task: FAIL → (ERROR | RETRY), RETRY 성공 → retry_target, 한도·Retry 실패는 예전과 같음
TEST(TaskMachine, RetryTargetTransitions)
{
  TaskEnd f;
  f.task = Task::FAIL;
  for (const RetryTarget t : {RetryTarget::SEARCH, RetryTarget::PICK, RetryTarget::PLACE}) {
    f.retry_target = t;
    EXPECT_EQ(next_task(f).mission, Mission::RUN);
    EXPECT_EQ(next_task(f).task, Task::RETRY);
  }
  f.retry_target = RetryTarget::ERROR;  // 복구하지 않을 원인: Retry (자동 팔·바퀴) 없이 ERROR
  EXPECT_EQ(next_task(f).mission, Mission::ERROR);
  f.recover_before_error = true;  // control 이 살아 있음: 팔 안전 자세만 (Retry) 하고 ERROR
  EXPECT_EQ(next_task(f).mission, Mission::RUN);
  EXPECT_EQ(next_task(f).task, Task::RETRY);
  f.retry_target = RetryTarget::DRIVE_BIN;
  f.recover_before_error = false;
  EXPECT_EQ(next_task(f).task, Task::RETRY);

  TaskEnd r;
  r.task = Task::RETRY;
  r.retry_target = RetryTarget::PICK;
  TaskNext n = next_task(r);
  EXPECT_EQ(n.mission, Mission::RUN);
  EXPECT_EQ(n.task, Task::PICK);
  r.retry_target = RetryTarget::PLACE;
  EXPECT_EQ(next_task(r).task, Task::PLACE);
  r.retry_target = RetryTarget::SEARCH;
  EXPECT_EQ(next_task(r).task, Task::SEARCH);
  r.retry_target = RetryTarget::ERROR;  // FAIL 이 거르지만 방어
  EXPECT_EQ(next_task(r).mission, Mission::ERROR);
  // 한도는 retry_target 보다 먼저 (사이클 수 의미 그대로)
  r.retry_target = RetryTarget::PICK;
  r.cycle_limit = true;
  n = next_task(r);
  EXPECT_EQ(n.mission, Mission::COMPLETE);
  EXPECT_EQ(n.result, MissionResult::CYCLE_LIMIT);
  // Recover 실패는 retry_target 과 무관하게 ERROR
  r.cycle_limit = false;
  r.ok = false;
  EXPECT_EQ(next_task(r).mission, Mission::ERROR);
  // ERROR 전 팔 안전 자세 뒤: 성공해도 실패해도 ERROR (한도보다 먼저)
  r.retry_target = RetryTarget::ERROR;
  r.ok = true;
  r.cycle_limit = true;
  EXPECT_EQ(next_task(r).mission, Mission::ERROR);
  r.ok = false;
  EXPECT_EQ(next_task(r).mission, Mission::ERROR);
  // DRIVE_BIN → Drive(BIN)
  r.ok = true;
  r.cycle_limit = false;
  r.holding = true;
  r.retry_target = RetryTarget::DRIVE_BIN;
  n = next_task(r);
  EXPECT_EQ(n.mission, Mission::RUN);
  EXPECT_EQ(n.task, Task::DRIVE);
  EXPECT_EQ(n.drive_target, DriveTarget::BIN);
}

// 든 채 COMPLETE 하지 않음: 사이클 한도여도 들고 있으면 놓으러 가고 (PLACE·Drive(BIN)), 그 밖이면 ERROR
TEST(TaskMachine, NoCompleteWhileHolding)
{
  TaskEnd r;
  r.task = Task::RETRY;
  r.cycle_limit = true;
  r.holding = true;
  r.retry_target = RetryTarget::PLACE;
  TaskNext n = next_task(r);
  EXPECT_EQ(n.mission, Mission::RUN);
  EXPECT_EQ(n.task, Task::PLACE);
  r.retry_target = RetryTarget::DRIVE_BIN;
  n = next_task(r);
  EXPECT_EQ(n.mission, Mission::RUN);
  EXPECT_EQ(n.task, Task::DRIVE);
  EXPECT_EQ(n.drive_target, DriveTarget::BIN);
  for (const RetryTarget t : {RetryTarget::SEARCH, RetryTarget::PICK}) {  // after_recover 가 바꾸지만 방어
    r.retry_target = t;
    EXPECT_EQ(next_task(r).mission, Mission::ERROR) << to_string(t);
    r.cycle_limit = false;
    EXPECT_EQ(next_task(r).mission, Mission::ERROR) << to_string(t);
    r.cycle_limit = true;
  }
  // 빈손이면 예전처럼 한도 → COMPLETE
  r.holding = false;
  r.retry_target = RetryTarget::SEARCH;
  EXPECT_EQ(next_task(r).mission, Mission::COMPLETE);
  // 한도 뒤 PLACE 가 성공하면 그때 COMPLETE
  TaskEnd p;
  p.task = Task::PLACE;
  p.cycle_limit = true;
  EXPECT_EQ(next_task(p).mission, Mission::COMPLETE);
}

// 놓기 두 번째 실패: Fail (ERROR, control 살아 있음) → Retry (팔 안전 자세) → ERROR
TEST(TaskMachine, PlaceSecondFailureSafeArmThenError)
{
  RetryInput in = fail_at(Task::PLACE, Action::MOVE_ARM_TO_PLACE_POSE, fc::ARM_FAILED, true);
  in.place_retries = kPlaceRetryMax;
  TaskEnd f;
  f.task = Task::FAIL;
  f.retry_target = retry_policy(in);
  ASSERT_EQ(f.retry_target, RetryTarget::ERROR);
  f.recover_before_error = recover_before_error(in.code, true);
  TaskNext n = next_task(f);
  ASSERT_EQ(n.mission, Mission::RUN);
  ASSERT_EQ(n.task, Task::RETRY);
  TaskEnd r;
  r.task = Task::RETRY;
  r.holding = true;
  r.retry_target = after_recover(f.retry_target, true);
  EXPECT_EQ(next_task(r).mission, Mission::ERROR);
  // control 이 죽었으면 Retry 없이 바로 ERROR
  f.recover_before_error = recover_before_error(fc::MASTER_LOST, false);
  EXPECT_EQ(next_task(f).mission, Mission::ERROR);
}

// 빈손 흐름 전체: Pick 실패 (GRASP_EMPTY) → Fail (PICK) → Retry → Pick → … 한도 넘으면 Search
TEST(TaskMachine, EmptyGraspRetriesPickThenSearch)
{
  RetryBook book(0.15);
  const Vec2 obj{1.2, 0.3};
  std::vector<Task> seq;
  Task t = Task::PICK;
  for (int i = 0; i < 12 && t != Task::SEARCH; ++i) {
    seq.push_back(t);
    TaskEnd e;
    e.task = t;
    e.ok = t != Task::PICK;  // Pick 은 늘 빈손
    if (t == Task::FAIL) {
      RetryInput in = fail_at(Task::PICK, Action::CHECK_GRASP_SUCCESS, fc::GRASP_EMPTY);
      in.target_failures = book.record_failure("pet", obj);
      e.retry_target = retry_policy(in);
    }
    if (t == Task::RETRY) {
      RetryInput in = fail_at(Task::PICK, Action::CHECK_GRASP_SUCCESS, fc::GRASP_EMPTY);
      in.target_failures = book.failures("pet", obj);
      e.retry_target = retry_policy(in);
    }
    const TaskNext n = next_task(e);
    ASSERT_EQ(n.mission, Mission::RUN);
    t = n.task;
  }
  // max_retries 2: Pick 3 번 (처음 + 다시 2) 실패 뒤 Search
  const std::vector<Task> want = {Task::PICK, Task::FAIL, Task::RETRY, Task::PICK, Task::FAIL, Task::RETRY,
    Task::PICK, Task::FAIL, Task::RETRY};
  EXPECT_EQ(seq, want);
  EXPECT_EQ(t, Task::SEARCH);
  EXPECT_EQ(book.failures("pet", obj), 3);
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

// control_master 가 내는 feedback.step 이름 (recycle_control_master/src/**/*.cpp 의 feedback("…"), 하위 폴더까지)
// 이 모두 mission 의 Action 이름인가.
// mission 은 action_from_string 으로 MissionStatus.action·fail_stage 를 정하므로, 모르는 이름이면 표시·기록이 조용히 빠진다
TEST(TaskMachine, ControlFeedbackStepsAreActions)
{
  const std::regex lit(R"re(feedback\("([A-Za-z_]+)")re");
  std::set<std::string> steps;
  for (const auto & e : std::filesystem::recursive_directory_iterator(CONTROL_SRC_DIR)) {
    if (e.path().extension() != ".cpp") {
      continue;
    }
    std::ifstream f(e.path());
    std::stringstream ss;
    ss << f.rdbuf();
    const std::string src = ss.str();
    for (std::sregex_iterator it(src.begin(), src.end(), lit), end; it != end; ++it) {
      steps.insert((*it)[1].str());
    }
  }
  ASSERT_GE(steps.size(), 10u) << "control 소스에서 feedback 단계를 못 찾음: " << CONTROL_SRC_DIR;
  for (const auto & s : steps) {
    EXPECT_TRUE(action_from_string(s).has_value()) << "control feedback.step \"" << s << "\" 가 Action 이름이 아님";
  }
  // 팔 PICK 단계 변환 결과도 Action 이름
  for (const char * st : {"open", "pregrasp", "descend", "grasp", "close", "lift", "carry"}) {
    EXPECT_TRUE(action_from_string(to_string(pick_action_for_arm_stage(Action::MOVE_ARM_TO_PREGRASP, st))));
  }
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
  r.stages.push_back({"Search", 10.0, 12.0, "ok", "", ""});
  const std::string j = to_json(r);
  EXPECT_NE(j.find("\"cycle\":3"), std::string::npos);
  EXPECT_NE(j.find("\"cycle_time_s\":15.500"), std::string::npos);
  EXPECT_NE(j.find("\"result\":\"fail\""), std::string::npos);
  EXPECT_NE(j.find("\"name\":\"Search\""), std::string::npos);
  EXPECT_NE(j.find("Pick/CHECK_GRASP_SUCCESS: 빈손"), std::string::npos);
  EXPECT_EQ(j.find('\n'), std::string::npos);
  // 3단계: 필드 추가만 (fail_code · retry · stages[].code), 앞 필드 순서·형식은 그대로
  EXPECT_NE(j.find("\"reason\":\"Pick/CHECK_GRASP_SUCCESS: 빈손\",\"fail_code\":\"\",\"retry\":\"\",\"stages\":["),
    std::string::npos) << j;
  r.fail_code = "VLA_FAILED";
  r.retry = "SEARCH";
  r.stages[0].code = "VLA_FAILED";
  const std::string k = to_json(r);
  EXPECT_NE(k.find("\"fail_code\":\"VLA_FAILED\",\"retry\":\"SEARCH\""), std::string::npos) << k;
  EXPECT_NE(k.find("\"reason\":\"\",\"code\":\"VLA_FAILED\"}"), std::string::npos) << k;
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

// 12-09: 통신·주행 실패는 물체 위치와 무관 → 같은 물체 재시도 때 재관측 생략. 집기·인식 실패는 다시 본다
TEST(MissionLogic, TransientFailureSkipsReobserve)
{
  EXPECT_TRUE(is_transient_failure(fc::ODOM_LOST));
  EXPECT_TRUE(is_transient_failure(fc::NAV_FAILED));
  EXPECT_TRUE(is_transient_failure(fc::BLOCKED));
  EXPECT_FALSE(is_transient_failure(fc::UNOBSERVED));
  EXPECT_FALSE(is_transient_failure(fc::GRASP_EMPTY));
  EXPECT_FALSE(is_transient_failure(fc::TARGET_MOVED));
  EXPECT_FALSE(is_transient_failure(fc::ARM_FAILED));
}

// 12-09: 관측 자리 — 이미 본 곳은 빼고 안 본 바닥·못 본 수거함 쪽으로, 다 봤으면 옮기지 않음
namespace
{
std::vector<SeenView> scan_from(const Vec2 & c, double step_deg = 30.0)
{
  std::vector<SeenView> v;
  for (double a = -180.0; a < 180.0; a += step_deg) {v.push_back({c, a * M_PI / 180.0}); }
  return v;
}
}  // namespace

TEST(MissionLogic, ViewpointMovesTowardUnseenFloor)
{
  const std::vector<Vec2> poly{{0, 0}, {4.0, 0}, {4.0, 2.0}, {0, 2.0}};
  ViewpointParams q;
  const auto seen = scan_from({0.5, 1.0});           // 왼쪽 끝에서 한 바퀴: 오른쪽 1.6 m 너머는 안 봄
  const auto r = plan_viewpoint({0.5, 1.0, 0.0}, poly, seen, {}, {}, q);
  ASSERT_TRUE(r.move) << r.why;
  EXPECT_GT(r.pose.x, 1.5) << r.why;
  EXPECT_FALSE(r.angles.empty());
  for (const double a : r.angles) {EXPECT_LE(std::abs(a), q.limit + 1e-6); }
}

TEST(MissionLogic, ViewpointStaysWhenAllSeen)
{
  const std::vector<Vec2> poly{{0, 0}, {2.0, 0}, {2.0, 2.0}, {0, 2.0}};
  auto seen = scan_from({0.5, 0.5}, 20.0);
  for (const Vec2 c : {Vec2{1.5, 0.5}, Vec2{0.5, 1.5}, Vec2{1.5, 1.5}, Vec2{1.0, 1.0}}) {
    const auto s = scan_from(c, 20.0); seen.insert(seen.end(), s.begin(), s.end());
  }
  const auto r = plan_viewpoint({1.0, 1.0, 0.0}, poly, seen, {}, {}, ViewpointParams{});
  EXPECT_FALSE(r.move) << r.why;
}

TEST(MissionLogic, ViewpointSeesUnseenBinAndAvoidsObjects)
{
  const std::vector<Vec2> poly{{0, 0}, {4.0, 0}, {4.0, 2.0}, {0, 2.0}};
  ViewpointParams q;
  auto seen = scan_from({0.5, 1.0}, 20.0);
  const auto s2 = scan_from({2.0, 1.0}, 20.0); seen.insert(seen.end(), s2.begin(), s2.end());
  const Vec2 bin{3.7, 1.0};
  const std::vector<Vec2> objects{{2.6, 1.0}};
  const auto r = plan_viewpoint({0.5, 1.0, 0.0}, poly, seen, objects, {bin}, q);
  ASSERT_TRUE(r.move) << r.why;
  EXPECT_EQ(r.bins, 1) << r.why;
  EXPECT_LE(distance({r.pose.x, r.pose.y}, bin), q.max_dist - 0.2 + 1e-6);
  EXPECT_GE(distance({r.pose.x, r.pose.y}, objects[0]), q.obj_clear - 1e-6);
}

// 12-09: 관측 자리는 세로 (y) 가운데 줄
TEST(MissionLogic, ViewpointStaysOnCenterLineY)
{
  using namespace recycle_mission;
  const std::vector<Vec2> poly{{-2.2, -0.75}, {0.1, -0.75}, {0.1, 1.28}, {-2.2, 1.28}};
  ViewpointParams q;
  const std::vector<SeenView> seen{{{-1.85, 0.87}, -0.3}};
  const auto v = plan_viewpoint(Pose2d{-1.85, 0.87, 0.0}, poly, seen, {}, {}, q);
  ASSERT_TRUE(v.move) << v.why;
  EXPECT_LE(std::abs(v.pose.y - 0.265), 0.15 + 1e-9);
}

// 12-10: 집기 전 재관측을 안 하면 (pick_confirm_target false) 집기 실패 재시도는 Search 로 (근처 다시 보기로 위치 고침)
TEST(RetryPolicy, PickRetryViaSearchWhenNoReobserve)
{
  RetryInput in;
  in.task = Task::PICK;
  in.code = fc::ARM_FAILED;
  in.target_valid = true;
  in.target_failures = 1;
  in.max_retries = 2;
  EXPECT_EQ(retry_policy(in), RetryTarget::PICK);  // 예전 그대로 (켜지 않으면)
  in.pick_retry_via_search = true;
  EXPECT_EQ(retry_policy(in), RetryTarget::SEARCH);
  in.holding = true;  // 들고 있으면 이 규칙과 무관 (수거함으로)
  EXPECT_EQ(retry_policy(in), RetryTarget::DRIVE_BIN);
}

// 12-10: 둘러보기 각도는 한쪽 끝에서 반대쪽 끝으로 (시뮬 계획 순서 그대로면 팔 회전 약 1000°)
TEST(MissionLogic, SweepOrderOneDirection)
{
  const double d = M_PI / 180.0;
  const std::vector<double> plan{-153 * d, -81 * d, 151 * d, 29 * d, -34 * d, 103 * d, -106 * d, 54 * d};
  const auto s = sweep_order(plan);
  ASSERT_EQ(s.size(), plan.size());
  double travel = std::abs(s[0]), before = std::abs(plan[0]);
  for (std::size_t i = 1; i < s.size(); ++i) {
    EXPECT_GT(s[i - 1], s[i]);  // 0 에서 가까운 끝 151° 부터 내려감
    travel += std::abs(s[i] - s[i - 1]);
    before += std::abs(plan[i] - plan[i - 1]);
  }
  EXPECT_LT(travel, 0.5 * before);
  // 시작이 +쪽에 가까우면 + 끝부터
  const auto r = sweep_order({-1.0, 0.5, 2.0}, 1.8);
  EXPECT_DOUBLE_EQ(r.front(), 2.0);
  EXPECT_DOUBLE_EQ(r.back(), -1.0);
}

// mission_manager 의 순수 로직 (ROS 의존 없음, gtest 대상).
// 좌표: 물체·차체 pose 는 odom, 파지 cell 은 base_footprint (x 앞, y 왼쪽).
#pragma once

#include <cstddef>
#include <optional>
#include <string>
#include <vector>

namespace recycle_mission
{

// ---------- 기하 ----------
struct Vec2
{
  double x = 0.0;
  double y = 0.0;
};

struct Pose2d
{
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
};

double wrap_angle(double a);
double distance(const Vec2 & a, const Vec2 & b);
Vec2 position(const Pose2d & p);
// p 기준 벡터 v 를 odom 으로: p + R(yaw)·v
Vec2 to_world(const Pose2d & p, const Vec2 & v);
// odom 점 w 를 p 기준으로: R(yaw)^T (w - p)
Vec2 to_local(const Pose2d & p, const Vec2 & w);

// 물체를 바라보며 standoff 만큼 떨어진 대기점. 방향 = 현재 위치→물체.
Pose2d standoff_pose(const Pose2d & robot, const Vec2 & object, double standoff);
// 물체가 base_footprint 의 cell 에 오는 차체 pose. θ = 현재 위치→물체 방위, p = o − R(θ)·cell.
Pose2d grasp_pose(const Pose2d & robot, const Vec2 & object, const Vec2 & cell);
// goal 에서 진행 방향 뒤로 back 만큼 물러난 점 (마지막 구간을 직진으로 들어가기 위함).
Pose2d pre_pose(const Pose2d & goal, double back);
// 원위치를 바라보는 pose. 거리가 [min_dist, max_dist] 안이면 제자리 회전,
// 아니면 물체→차체 방향 직선 위의 가까운 끝(min 또는 max) 지점.
Pose2d verify_pose(const Pose2d & robot, const Vec2 & object, double min_dist, double max_dist);

// ---------- 관측 병합 ----------
struct Observation
{
  std::string cls;
  double x = 0.0, y = 0.0, z = 0.0;
  double score = 0.0;
  double axis_yaw = 0.0;  // 물체 수평 주축 방향 (탐지기가 주면, 0 = 모름) — 바닥 파지 정렬
  double length = 0.0;    // 주축 방향 보이는 길이 (0 = 모름)
};

struct Cluster
{
  std::string cls;
  double sx = 0.0, sy = 0.0, sz = 0.0;
  double sxx = 0.0, syy = 0.0;
  double score_sum = 0.0;
  double max_score = 0.0;
  std::size_t n = 0;

  Vec2 mean() const { return {sx / n, sy / n}; }
  double mean_z() const { return sz / n; }
  double mean_score() const { return score_sum / n; }
  double std_xy() const;  // sqrt(var_x + var_y)
};

class ObservationMerger
{
public:
  explicit ObservationMerger(double merge_radius) : radius_(merge_radius) {}
  void add(const Observation & o);  // 같은 클래스·평균에서 radius 이내면 합치고, 아니면 새 묶음
  void clear() { clusters_.clear(); }
  const std::vector<Cluster> & clusters() const { return clusters_; }

private:
  double radius_;
  std::vector<Cluster> clusters_;
};

// 위치 평균과 sqrt(var_x + var_y). 빈 입력이면 nullopt.
struct MeanStd
{
  Vec2 mean;
  double z = 0.0;
  double std = 0.0;
};
std::optional<MeanStd> mean_std(const std::vector<Observation> & obs);

// 한 프레임에서 cls 이고 near 에서 radius 이내인 가장 가까운 관측
std::optional<Observation> nearest_match(
  const std::vector<Observation> & frame, const std::string & cls, const Vec2 & near, double radius);

// ---------- 재시도 기록 ----------
class RetryBook
{
public:
  explicit RetryBook(double match_radius) : radius_(match_radius) {}
  // 실패 1회 기록, 누적 횟수 반환
  int record_failure(const std::string & cls, const Vec2 & p);
  int failures(const std::string & cls, const Vec2 & p) const;
  // 재시도 없이 이번 미션에서 제외 (예: VLM 이 대상이 아니라고 판단)
  void exclude(const std::string & cls, const Vec2 & p);
  void clear() { entries_.clear(); }

private:
  struct Entry
  {
    std::string cls;
    Vec2 p;
    int count;
  };
  double radius_;
  std::vector<Entry> entries_;
};

struct SelectParams
{
  double min_score = 0.5;
  std::size_t min_observations = 3;
  double max_distance = 3.0;
  int max_retries = 2;  // 실패 횟수가 이 값을 넘으면 제외
  std::vector<std::string> classes;  // 비어 있으면 전부 허용
};

// VLM 답으로 집어도 되나. accepted = vlm_verifier 판정 (enforce 꺼지면 항상 true).
// 대상 지정 수거(only 가 비지 않음)에서는 답이 요청 종류 cls 와 같아야 한다. answer "error" 는 판단 불가 → false.
bool vlm_allows(bool accepted, const std::string & answer, const std::string & cls,
  const std::vector<std::string> & only);

// 조건을 통과한 묶음 중 차체에서 가장 가까운 것의 index
std::optional<std::size_t> select_target(
  const std::vector<Cluster> & clusters, const Pose2d & robot, const SelectParams & p, const RetryBook & retries);

// ---------- 이동 (회전 → 직진 → 회전, P 제어) ----------
struct Twist2d
{
  double v = 0.0;
  double w = 0.0;
};

struct GoToParams
{
  double max_linear = 0.10;
  double max_angular = 0.5;
  double min_linear = 0.02;   // 이보다 작은 명령은 바퀴가 못 움직임 (opencr 0.01 단위 절삭)
  double min_angular = 0.10;
  double k_linear = 1.0;
  double k_angular = 1.5;
  double position_tolerance = 0.02;
  double yaw_tolerance = 0.03;
  double heading_tolerance = 0.15;  // 직진 중 방향 오차가 이보다 크면 다시 제자리 회전
  // 목표가 이 거리 안이면 진행 방향을 yaw_tolerance 까지 맞추지 않고 heading_tolerance 안에서 바로 직진하며 보정.
  // 가까운 목표는 조금만 움직여도 방위가 크게 바뀌어, 제자리 회전이 yaw_tolerance 에 못 들어오고 진동했다 (Isaac 페트병 60 s)
  double near_goal_drive = 0.10;
  double steer_off_distance = 0.05;  // 목표가 이 거리 안이면 직진 중 방향 보정을 끔 (방위가 불안정)
  bool final_yaw = true;             // false 면 위치 도착에서 끝
};

enum class GoToPhase { ROTATE_TO_PATH, DRIVE, ROTATE_FINAL, DONE };
const char * to_string(GoToPhase p);

struct GoToStep
{
  Twist2d cmd;
  GoToPhase phase;
  bool driving() const { return phase == GoToPhase::DRIVE; }  // 전방 장애물 검사 대상
};

// 한 스텝. phase 는 호출자가 보관 (처음엔 ROTATE_TO_PATH, 회전만 하려면 ROTATE_FINAL).
GoToStep goto_step(GoToPhase phase, const Pose2d & cur, const Pose2d & goal, const GoToParams & p);

// 회전 없이 똑바로 후진해 goal 을 지나는 (goal.yaw 에 수직인) 선까지. 방향은 goal.yaw 로 유지.
// 받침대 옆에서 물품을 든 채 제자리 회전하면 물품이 받침대를 쳤다 (Isaac) → 들어온 길로 물러날 때 쓴다.
// 남은 거리(goal 쪽 진행 방향 성분)가 position_tolerance 보다 작으면 DONE. 선속은 항상 0 이하.
GoToStep reverse_step(const Pose2d & cur, const Pose2d & goal, const GoToParams & p);

// ---------- LaserScan 전방 섹터 ----------
// angle(=angle_min + i·inc + yaw_offset) 이 [-half, half] 인 유효 거리 중 최솟값. 없으면 +inf.
double sector_min_range(
  const std::vector<float> & ranges, double angle_min, double angle_increment, double range_min,
  double range_max, double half_angle, double yaw_offset = 0.0);

// ---------- 미션 3계층 (상위 Mission → 중위 Task → 하위 Action) ----------
// 상위: 회차 하나의 상태. RUN 안에서 Task 가 차례로 돌고, 각 Task 는 Action 을 위에서 아래로 진행한다.
// Task 의 마지막 Action 이 결과를 검사하고, 실패하면 Recover 로 간다 (따로 VERIFY 상태 없음).
enum class Mission
{
  IDLE,      // 지시 대기 (처음, 사람 정지·E-stop 뒤)
  RUN,       // 회차 진행 중 (Task 가 돈다)
  COMPLETE,  // 회차 끝 (MissionResult: success · no_target · cycle_limit · hold). 새 지시를 받는다
  ERROR      // 복구 불가 (Recover 실패 = 사람 확인 뒤 새 지시로 다시 시작 가능) · 설정 오류 (다시 시작 불가)
};
const char * to_string(Mission m);  // IDLE | RUN | COMPLETE | ERROR

// COMPLETE 의 이유 (회차 결과 run_outcome 은 run_record decide_outcome 이 따로 정한다)
enum class MissionResult
{
  NONE,         // COMPLETE 가 아님
  SUCCESS,      // 남은 대상 없음 (이 회차에서 하나 이상 수거함)
  NO_TARGET,    // 처음부터 대상 없음
  CYCLE_LIMIT,  // max_cycles 도달
  HOLD          // VLM 대상 선택 보류 (모호·부재·VLM 오류) — 이동·팔 없이 멈춤
};
const char * to_string(MissionResult r);  // "" | success | no_target | cycle_limit | hold

enum class Task
{
  PRE_SEARCH,     // 수거함 위치 준비 (PR1: yaml bin_pose 그대로)
  SEARCH,         // 제자리 회전 관측 → 후보 위치 → 대상 선택 (VLM 선택·보류)
  PLAN_PATH,      // 목표(PathGoal) 자세를 정하고 경로 방식(Nav2 / odom 직선) 선택
  TRACKING_PATH,  // 경로 따라가기 (전방 장애물·운반 중 낙하 감시) → 도착
  PICK,           // 재관측·VLM 확인 → 차체 정렬 → (VLA) pre-grasp 접근 → 집어 들기
  PLACE,          // 수거함 위로 → 그리퍼 열기 → 팔 거두기 → 수거함에 들어갔는지 확인
  RECOVER         // 실패 분류(RetryBook) → 팔 안전 자세 → 다음 시도 선택 (PR1: 항상 Search)
};
const char * to_string(Task t);  // PreSearch | Search | PlanPath | TrackingPath | Pick | Place | Recover

enum class Action
{
  NONE,
  // PreSearch
  OBSERVE_POSE,       // 관측 자세 (PR2 — 아직 안 씀)
  FIND_BINS,          // 수거함 탐지 (PR2 — 아직 안 씀)
  STORE_BIN_POSES,    // 수거함 위치 저장 (PR1: yaml bin_pose 사용, 바로 성공)
  // Search
  DETECT_ITEMS,       // 제자리 회전하며 탐지 관측 모으기
  ESTIMATE_POSE,      // 관측 묶음 → 후보 위치
  SELECT_TARGET,      // 대상 선택 (규칙 또는 VLM SelectTarget)
  // PlanPath
  SET_GOAL,           // 목표 자세 (OBJECT: 물체 앞 standoff, BIN: bin_pose)
  COMPUTE_PATH,       // 경로 방식 선택 (Nav2 / odom 직선)
  // TrackingPath
  FOLLOW_PATH,        // 이동 중
  MONITOR,            // 전방 장애물로 멈춰 기다림 · 운반 중 낙하 감지
  ARRIVE_CHECK,       // 도착 판정
  // Pick
  CONFIRM_TARGET,     // 재관측 (위치 흔들림) + VLM 종류 확인
  ALIGN_BASE,         // 물체가 grasp_cell 에 오도록 차체 정렬
  APPROACH_PREGRASP,  // VLA 접근 창 (spec §7 6단계)
  GRASP_LIFT,         // 팔 PICK (집기·들기·빈손 판정)
  // Place
  MOVE_TO_PLACE,      // 팔을 놓을 자세로
  OPEN_GRIPPER,       // 그리퍼 열기
  RETRACT_ARM,        // 팔 거두기 (운반 자세)
  CONFIRM_IN_BIN,     // 수거 확인 (verify_method)
  // Recover
  CLASSIFY_FAILURE,   // 실패 기록 (RetryBook)
  SAFE_ARM,           // 팔 HOME (든 채면 CARRY)
  SELECT_RETRY        // 다음 시도 준비 (물러나기). PR3 전까지 항상 Search
};
const char * to_string(Action a);  // 이름 그대로 (예: APPROACH_PREGRASP), NONE 은 ""

// PlanPath·TrackingPath 의 목표 (같은 Task 를 목표만 바꿔 재사용)
enum class PathGoal { NONE, OBJECT, BIN };
const char * to_string(PathGoal g);  // "" | OBJECT | BIN

// 회차 기록·상태 표시용 위치 이름: "Task/ACTION" (Action 이 NONE 이면 "Task")
std::string stage_name(Task t, Action a);

// 지금 Task 가 끝났을 때 (next_task 입력)
struct TaskEnd
{
  Task task = Task::PRE_SEARCH;
  bool ok = true;
  bool target_found = true;         // Search: 대상을 골랐나
  bool cycle_limit = false;         // max_cycles 도달 (Place·Recover 성공 뒤에만 봄)
  PathGoal goal = PathGoal::NONE;   // PlanPath·TrackingPath 의 목표
  bool hold = false;                // Search: VLM 보류
  bool collected = false;           // 이 회차에서 하나 이상 수거함 (Search 목표 없음 → success / no_target)
};

struct TaskNext
{
  Mission mission = Mission::RUN;
  Task task = Task::SEARCH;         // mission == RUN 일 때만 뜻이 있음
  PathGoal goal = PathGoal::NONE;   // 다음 Task 가 PlanPath·TrackingPath 일 때
  MissionResult result = MissionResult::NONE;  // mission == COMPLETE 일 때
};

// Task 결과 → 다음 (순수 함수).
//  PreSearch → Search. Search: 보류 → COMPLETE(hold), 목표 없음 → COMPLETE(success|no_target), 있음 → PlanPath(OBJECT).
//  PlanPath → TrackingPath (같은 목표). TrackingPath(OBJECT) → Pick, TrackingPath(BIN) → Place. Pick → PlanPath(BIN).
//  Place → (한도 ? COMPLETE(cycle_limit) : Search). 어느 Task 든 실패 → Recover.
//  Recover 성공 → (한도 ? COMPLETE(cycle_limit) : Search), 실패(팔 HOME 실패) → ERROR (사람 확인).
TaskNext next_task(const TaskEnd & e);

// 새 지시로 회차를 시작할 수 있나: IDLE·COMPLETE 와 Recover 실패 ERROR 는 가능, RUN·설정 오류 ERROR 는 불가
bool can_start(Mission m, bool config_error);

}  // namespace recycle_mission

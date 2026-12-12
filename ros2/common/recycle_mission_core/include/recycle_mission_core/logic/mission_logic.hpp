// 3 Master (mission·perception·control) 가 같이 쓰는 순수 로직 (ROS 의존 없음, gtest 대상).
// 좌표: 물체·차체 pose 는 odom, 파지 cell 은 base_footprint (x 앞, y 왼쪽).
#pragma once

#include <cstddef>
#include <cstdint>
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

// 선 자리에서 odom 점 target 쪽으로 팔 joint1 만 돌려 볼 수 있나 (다음 대상 쪽 보기: 수거함에 넣은 자리에서 차체는 그대로).
// joint1 축은 차체 정면 j1x [m] (base_footprint). joint1 = joint1 축에서 본 target 방향 (차체 정면 0, 왼쪽 +) [rad],
// dist = joint1 축 ~ target [m]. dist 가 [min_dist, max_dist] 밖이거나 |joint1| > max_joint1 이면 ok = false (why 에 사유)
struct ArmLookAt
{
  bool ok = false;
  double joint1 = 0.0;
  double dist = 0.0;
  std::string why;
};
ArmLookAt arm_look_at(const Pose2d & robot, const Vec2 & target, double j1x, double min_dist, double max_dist,
  double max_joint1);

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
  double axis_yaw = 0.0;   // 처음 얻은 유효 주축. axis_length > 0 일 때만 유효
  double axis_length = 0.0;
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
  struct Entry
  {
    std::string cls;
    Vec2 p;
    int count;
  };
  static constexpr int kExcluded = 1 << 20;  // exclude() 가 넣는 횟수

  explicit RetryBook(double match_radius) : radius_(match_radius) {}
  // 실패 1회 기록, 누적 횟수 반환
  int record_failure(const std::string & cls, const Vec2 & p);
  int failures(const std::string & cls, const Vec2 & p) const;
  // 재시도 없이 이번 미션에서 제외 (예: VLM 이 대상이 아니라고 판단)
  void exclude(const std::string & cls, const Vec2 & p);
  void clear() { entries_.clear(); }
  // 기록 그대로 (Master 사이 goal 로 옮길 때: mission → perception SearchObject.retry_*)
  const std::vector<Entry> & entries() const { return entries_; }
  double radius() const { return radius_; }
  // 옮겨 받은 기록을 순서대로 다시 넣는다 (같은 종류·가까운 항목과 합치지 않음 — failures() 의 첫 일치 순서 유지)
  void append(const std::string & cls, const Vec2 & p, int count) { entries_.push_back({cls, p, count}); }

private:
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

// 바닥 물체 피해 가기 (12-05 실물): 탐색에서 찾은 물체는 라이다(차체 위 높이)에 안 보여 직선 이동이 밟고 지나간다.
// a→b 직선이 obstacles 중 하나에서 clearance 안으로 지나가면, 처음 걸리는 물체 옆 (clearance + 0.03 m) 에
// 경유점 하나를 둔다. 양쪽 중 두 구간 모두 걸림이 적은 쪽, 같으면 짧은 쪽. 안 걸리면 빈 목록.
std::vector<Vec2> detour_waypoints(const Vec2 & a, const Vec2 & b, const std::vector<Vec2> & obstacles,
  double clearance);

// 전체 스캔 각도 (tools/overview_scan/scan_geometry.py sweep_angles 와 같은 계산).
// 경기장 다각형 안의 보이는 바닥점(5 cm 간격, robot 에서 min_dist 넘게 떨어진 것)을 모아, 아직 안 본 근·중거리 바닥을
// 많이 덮고 현재 joint1 에서 가까운 순서로 고르는 joint1 각도 [rad] 목록. 오목한 경계 뒤와 중심선이 벽인 자세는 뺀다.
// 한 장의 유효 폭은 hfov × (1 − overlap), joint1 은 ±limit. 전체 가중 면적의 min_share 미만인 장과 중복 장은 뺀다.
// robot 은 카메라를 회전시키는 joint1 축의 map 자세여야 한다. 유효한 바닥이 없으면 빈 목록.
std::vector<double> sweep_angles(const Pose2d & robot, const std::vector<Vec2> & polygon, double hfov,
  double overlap, double min_dist, double limit, double min_share, double max_dist = 0.0);

// ---------- 관측 자리 (12-09 실물: 가운데로만 가던 것을 대체) ----------
// 이미 본 시야 (카메라 위치·방향) 를 빼고, 아직 안 본 경기장 바닥과 아직 태그를 못 본 수거함이 가장 많이 보이는 자리.
// 후보 = 경기장 안 grid 점 (벽 wall_clear, 아는 물체 obj_clear 밖). 점수 = 새로 보일 바닥 칸 + bin_weight × 수거함 − dist_cost × 거리.
// 안 본 바닥이 min_unseen_share 미만이고 못 본 수거함이 없으면 move = false (옮기지 않음).
// angles = 그 자리에서 볼 joint1 각도 (안 본 곳·수거함 쪽만, 작은 각부터). 가림은 경기장 다각형만 본다
// ponytail: 물체·수거함에 가려지는 바닥은 계산 안 함. 놓치는 일이 잦으면 occupancy 격자로 ray 검사
struct SeenView
{
  Vec2 cam;
  double yaw = 0.0;  // 카메라가 보는 map 방향
};
struct ViewpointParams
{
  double hfov = 1.2;           // rad
  double overlap = 0.15;
  double min_dist = 0.45;      // 둘러보기 자세에서 보이는 바닥 시작
  double max_dist = 1.9;
  double limit = 2.6;          // joint1 ±
  double grid = 0.10;
  double cand_grid = 0.15;
  // 12-09 실물: 관측 자리는 경기장 세로 (map y) 가운데 줄에서 고른다 (가운데서 양쪽이 다 보여 효율적). 0 = 제한 없음
  double center_band_y = 0.15;
  // 12-09: 방향마다 이득·비용 — 새로 보이는 몫이 전체의 min_angle_share 미만이면 버리고, 최대 max_angles 개 (팔 회전 3~4 s 씩)
  int max_angles = 3;
  double min_angle_share = 0.10;
  double wall_clear = 0.32;    // 회전 반경 0.26 + 여유
  double obj_clear = 0.35;
  double bin_weight = 60.0;    // 수거함 하나 = 바닥 칸 몇 개
  double dist_cost = 10.0;     // 1 m 이동 = 바닥 칸 몇 개
  double min_unseen_share = 0.08;
  int min_gain = 4;            // 한 각도가 이 칸 수보다 적게 새로 보면 안 본다
};
struct ViewpointPlan
{
  bool move = false;
  Pose2d pose;
  std::vector<double> angles;
  int unseen = 0, total = 0, gain = 0, bins = 0;
  std::string why;
};
bool covers(const SeenView & v, const Vec2 & p, const std::vector<Vec2> & poly, const ViewpointParams & q);
// 팔 둘러보기 각도를 한쪽 끝에서 반대쪽 끝으로 한 번에 훑는 순서로 (지금 joint1 = start 에 가까운 끝부터).
// 12-10 시뮬: 계획 순서 (-153 → -81 → 151 → 29 → …) 로 왔다 갔다 해 8 방향에 팔 회전만 약 1000° · 63 s
std::vector<double> sweep_order(std::vector<double> angles, double start = 0.0);

ViewpointPlan plan_viewpoint(const Pose2d & robot, const std::vector<Vec2> & poly, const std::vector<SeenView> & seen,
  const std::vector<Vec2> & objects, const std::vector<Vec2> & bins_unseen, const ViewpointParams & q);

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
// 위와 같되 섹터 안의 점 (스캐너 기준 xy, 각도에 yaw_offset 적용) 중 ignore 에서 ignore_r 안의 것은 뺀다.
// Pick/ALIGN_BASE 가 집을 물체 자체를 전방 장애물로 보고 멈추지 않게 (물체가 정면 grasp_cell 0.23 m < stop 0.25 m)
double sector_min_range(
  const std::vector<float> & ranges, double angle_min, double angle_increment, double range_min,
  double range_max, double half_angle, double yaw_offset, const Vec2 & ignore, double ignore_r);

// ---------- 미션 3계층 (상위 Mission → 중위 Task → 하위 Action) ----------
// 팀 설계 문서 (recycling_robot_master_state_task_architecture.md 4절·13절) 이름을 따른다.
// 상위: 회차 하나의 상태. RUN 안에서 Task 가 차례로 돌고, 각 Task 는 Action 을 위에서 아래로 진행한다.
// 성공 확인은 Task 안 마지막 Action 이 한다 (PICK/CHECK_GRASP_SUCCESS, PLACE/CHECK_RELEASE_SUCCESS·CONFIRM_IN_BIN).
// 따로 VERIFY 상태 없음. 일반 실패는 FAIL → RETRY 로 간다.
enum class Mission
{
  IDLE,      // 지시 대기 (처음, 사람 정지·E-stop 뒤). IDLE→RUN 시작 검사 안에서 수거함 위치를 준비한다 (지금은 yaml bin_pose)
  RUN,       // 회차 진행 중 (Task 가 돈다)
  COMPLETE,  // 회차 끝 (MissionResult: success · no_target · cycle_limit · hold). 새 지시를 받는다
  ERROR      // 복구 불가 (RETRY 실패 = 사람 확인 뒤 새 지시로 다시 시작 가능) · 설정 오류 (다시 시작 불가)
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
  SEARCH,  // 제자리 회전 관측 → 후보 위치 → 대상 선택 (VLM 선택·보류)
  DRIVE,   // 목표(DriveTarget OBJECT·BIN)까지 베이스 이동. 같은 Task 를 목표만 바꿔 두 번 부른다
  PICK,    // 재관측·VLM 확인 → 차체 정렬 → 팔 pre-grasp (VLA) → 접근·닫기·들기 → 집기 확인
  PLACE,   // 팔을 놓을 자세로 → 그리퍼 열기 → 놓기 확인 → 팔 거두기 → 수거함에 들어갔는지 확인
  FAIL,    // 실패 원인·재시도 횟수 판단 (RetryBook). 끝나면 항상 RETRY
  RETRY    // 팔 안전 자세 → Fail 이 정한 다시 할 Task (retry_policy: SEARCH | PICK | PLACE). 복구 실패 → ERROR
};
const char * to_string(Task t);  // Search | Drive | Pick | Place | Fail | Retry

enum class Action
{
  NONE,
  // SEARCH
  DETECT_ITEMS,          // 제자리 회전하며 탐지 관측 모으기
  ESTIMATE_POSE,         // 관측 묶음 → 후보 위치
  SELECT_TARGET,         // 대상 선택 (규칙 또는 VLM SelectTarget)
  // DRIVE (전방 장애물·운반 중 낙하 감시 PATH_MONITOR 는 Action 이 아니라 FOLLOW_PATH 중 상시 기능)
  SET_DRIVE_GOAL,        // 목표 자세 (OBJECT: 물체 앞 standoff, BIN: bin_pose)
  PLAN_PATH,             // 경로 방식 선택 (Nav2 / odom 직선)
  PATH_CHECK,            // 경로 통과 검사: Nav2 경로는 Nav2 (planner·costmap) 에 맡기고, odom 직선은 FOLLOW_PATH 중 전방 scan 검사 → 통과 단계
  FOLLOW_PATH,           // 이동 중 (전방 장애물이면 멈춰 기다림, 운반 중 낙하 감지)
  RELOCALIZE,            // Nav2 로 수거함 앞 도착 뒤 AMCL 재보정 (bin_path_method nav2_approach)
  ARRIVE_CHECK,          // 도착 판정
  // PICK
  CONFIRM_TARGET,        // 재관측 (위치 흔들림) + VLM 종류 확인 (다음 PR 에서 Perception 으로 옮김)
  ALIGN_BASE,            // 물체가 grasp_cell 에 오도록 차체 정렬 (다음 PR 에서 Control 로 옮김)
  MOVE_ARM_TO_PREGRASP,  // 팔 pre-grasp 까지: VLA 접근 창 (spec §7 6단계), VLA 를 안 쓰면 팔 PICK 의 pre-grasp 구간
  APPROACH_OBJECT,       // 팔 PICK: pre-grasp → 물체로 내려감 (feedback descend·grasp)
  CLOSE_GRIPPER,         // 팔 PICK: 그리퍼 닫기 (feedback close)
  LIFT_OBJECT,           // 팔 PICK: 들어 올려 운반 자세로 (feedback lift·carry)
  CHECK_GRASP_SUCCESS,   // 팔 PICK 결과 (arm_task_server 빈손 판정) → 든 채 이동 상태
  // PLACE
  MOVE_ARM_TO_PLACE_POSE,  // 팔을 놓을 자세로
  OPEN_GRIPPER,          // 그리퍼 열기 (feedback release)
  RETRACT_ARM,           // 팔 거두기 (운반 자세)
  CHECK_RELEASE_SUCCESS,  // 팔 PLACE 결과 확인 → 빈손 상태로 (팔 결과가 거두기 뒤에 오므로 RETRACT_ARM 다음)
  CONFIRM_IN_BIN,        // 수거 확인 (verify_method)
  // FAIL
  CLASSIFY_FAILURE,      // 실패 원인·재시도 횟수 기록 (RetryBook)
  // RETRY
  SAFE_ARM,              // 팔 HOME (든 채면 CARRY)
  SELECT_RETRY           // 다음 시도 준비 (물러나기, PLACE 다시 하기면 안 물러남) → retry_target
};
const char * to_string(Action a);  // 이름 그대로 (예: MOVE_ARM_TO_PREGRASP), NONE 은 ""
// to_string 의 반대 (하위 Master feedback.step·result.failed_step → Action). 모르는 이름·"" 이면 nullopt
std::optional<Action> action_from_string(const std::string & name);

// DRIVE 의 목표 (같은 Task 를 목표만 바꿔 재사용)
enum class DriveTarget { NONE, OBJECT, BIN };
const char * to_string(DriveTarget g);  // "" | OBJECT | BIN

// 회차 기록·상태 표시용 위치 이름: "Task/ACTION" (Action 이 NONE 이면 "Task")
std::string stage_name(Task t, Action a);

// 팔 PICK feedback 단계 → PICK Action (앞으로만 간다). 단계 이름은 arm_task_server·arm_planner:
//   open·fold·turn·above·pregrasp·pregrasp_align (pre-grasp 까지, 그대로) → descend·grasp → close → lift·carry
Action pick_action_for_arm_stage(Action cur, const std::string & stage);
// 팔 PICK 결과 → 실패를 기록할 PICK Action. 성공·빈손 판정 실패는 CHECK_GRASP_SUCCESS,
// "그리퍼가 닫히지 않음" 은 CLOSE_GRIPPER (그 뒤 거두기 feedback 이 와도), 그 밖은 cur
Action pick_action_for_arm_result(Action cur, bool ok, const std::string & msg);

// ---------- 실패 원인 (recycle_interfaces/msg/FailureCode.msg 와 같은 값, gtest 가 대조) ----------
// mission_logic 은 ROS 메시지에 기대지 않으므로 값을 따로 둔다
namespace fc
{
constexpr uint16_t NONE = 0, CANCELED = 1, BUSY = 2, INVALID_GOAL = 3, STALE_INPUT = 4, TF_FAIL = 5, TIMEOUT = 6,
  ODOM_LOST = 7, SCAN_LOST = 8, BLOCKED = 9, NAV_FAILED = 10, STALLED = 11, DROPPED = 12, NO_TARGET = 13, HOLD = 14,
  VLM_REJECTED = 15, VLM_ERROR = 16, TARGET_MOVED = 17, ARM_FAILED = 18, VLA_FAILED = 19, GRASP_EMPTY = 20,
  RELEASE_FAILED = 21, NOT_IN_BIN = 22, UNOBSERVED = 23, SAFETY_STOP = 24, INTERLOCK = 25, LEASE_EXPIRED = 26,
  CONFIG_ERROR = 27, MASTER_LOST = 28;
}  // namespace fc
// 물체 위치와 무관한 실패 (통신·주행·막힘): 같은 물체를 다시 시도할 때 재관측이 필요 없다
inline bool is_transient_failure(uint16_t code)
{
  return code == fc::ODOM_LOST || code == fc::SCAN_LOST || code == fc::TIMEOUT || code == fc::STALE_INPUT ||
         code == fc::NAV_FAILED || code == fc::BLOCKED || code == fc::STALLED;
}
// 상수 이름 그대로 (예: "VLA_FAILED"). 0 = "" (실패 아님), 모르는 값 = "CODE_<n>"
std::string failure_code_name(uint16_t code);

// ---------- 재시도 정책 (팀 설계 문서 4.7 RetryPolicy) ----------
// Fail/CLASSIFY_FAILURE 가 실패한 Task·Action·FailureCode 로 Retry 뒤 다시 할 Task (retry_target) 를 정한다.
//   SAFETY_STOP · LEASE_EXPIRED · CONFIG_ERROR · MASTER_LOST → ERROR (recover_before_error 면 Recover 한 번 뒤)
//   GRASP_EMPTY · ARM_FAILED (Pick, 빈손)        → PICK (같은 물체, ObserveCheck(TARGET) 부터) — 같은 목표 실패가
//                                                   max_retries 이하일 때만. 넘으면 SEARCH (RetryBook 이 제외).
//                                                   팔 사유가 IK 해 없음·도달 불가 (arm_unreachable) 면 SEARCH (제외)
//   PLACE 팔 실패 (ARM_FAILED·RELEASE_FAILED·INTERLOCK, 아직 들고 있음) → PLACE 한 번 더, 그다음 ERROR
//   그 밖인데 아직 들고 있음 (Drive(BIN) NAV_FAILED·BLOCKED, Place 확인 실패 등) → DRIVE_BIN (수거함으로 다시) —
//                                                   같은 목표 실패가 max_retries 이하일 때만, 넘으면 ERROR.
//                                                   든 채 다른 물체를 찾거나 집으러 가지 않는다 (control Pick 도 REJECT)
//   VLM_REJECTED (제외) · TARGET_MOVED · STALE_INPUT · NAV_FAILED · BLOCKED · DROPPED · NOT_IN_BIN · UNOBSERVED · 그 밖 → SEARCH
// GRASP_EMPTY · DROPPED 는 빈손으로 본다 (팔 서버·운반 감시가 빈손을 확인함).
// Retry (Recover) 실패는 next_task 가 ERROR 로 보낸다. enabled=false 면 예전처럼 항상 SEARCH.
enum class RetryTarget { SEARCH, PICK, PLACE, DRIVE_BIN, ERROR };
const char * to_string(RetryTarget t);  // SEARCH | PICK | PLACE | DRIVE_BIN | ERROR

constexpr int kPlaceRetryMax = 1;  // PLACE 팔 실패 뒤 PLACE 다시 하기 (같은 물체) 최대 횟수

struct RetryInput
{
  bool enabled = true;           // retry_policy.enabled
  Task task = Task::SEARCH;      // 실패한 Task
  Action action = Action::NONE;  // 실패한 Action
  uint16_t code = fc::NONE;      // FailureCode
  bool holding = false;          // 실패 직후 아직 들고 있나 (/manipulation/holding, 결과의 holding)
  bool target_valid = false;     // 고른 물체가 있나
  int target_failures = 0;       // 이 실패까지 같은 목표의 실패 횟수 (RetryBook, 제외면 매우 큼)
  int max_retries = 2;           // 같은 목표 실패가 이 값을 넘으면 제외
  int place_retries = 0;         // 이 물체로 이미 한 PLACE 다시 하기 수
  bool arm_unreachable = false;  // Pick 팔 실패 사유가 IK 해 없음·도달 불가 (arm_unreachable(사유))
  // Pick 이 집기 전에 다시 보지 않으면 (pick_confirm_target false) 같은 물체 재시도를 Search 로 보낸다 → 물러난 자리에서
  // 기억 위치 근처를 팔로 다시 보고 (다음 대상 쪽 보기) 고친 위치로 집음. 밀려났거나 없으면 다시 찾기 (12-10 시뮬: 밀린 캔)
  bool pick_retry_via_search = false;
};
RetryTarget retry_policy(const RetryInput & in);
// Recover 뒤 실제 든 상태로 다시 맞춤:
//   PLACE · DRIVE_BIN 인데 빈손 (Recover 중 떨어뜨림) → SEARCH
//   SEARCH · PICK 인데 들고 있음 → DRIVE_BIN (대상이 있으면, 없으면 어느 수거함인지 몰라 ERROR)
RetryTarget after_recover(RetryTarget t, bool holding, bool target_valid = true);
// retry_target 이 ERROR 일 때 ERROR 전에 팔 안전 자세 (Recover CARRY_IF_HOLDING, 물러나기 없음) 를 한 번 시도하나.
// E-stop (SAFETY_STOP) 은 자동 동작 없이, control_master 가 죽었으면 (control_alive=false) Recover 를 보낼 곳이 없다 → false.
// 그 밖 (놓기 재실패·LEASE_EXPIRED·CONFIG_ERROR·perception 만 죽은 MASTER_LOST) 은 control 이 살아 있으면 true.
// Recover 가 실패해도 ERROR 로 간다 (next_task).
bool recover_before_error(uint16_t code, bool control_alive);
// arm_task_server (arm_planner) 의 팔 실패 사유가 계획 단계의 도달 불가인가: "IK 해 없음" · "IK 해가 모두 충돌 근사에 걸림"
// (파지점·pregrasp·lift 앞에 붙음). 같은 물체를 같은 방법으로 다시 집어도 같은 결과라 같은 물체 PICK 대신 SEARCH (제외)
bool arm_unreachable(const std::string & arm_message);

// 지금 Task 가 끝났을 때 (next_task 입력)
struct TaskEnd
{
  Task task = Task::SEARCH;
  bool ok = true;
  bool target_found = true;         // SEARCH: 대상을 골랐나
  bool cycle_limit = false;         // max_cycles 도달 (PLACE·RETRY 성공 뒤에만 봄)
  bool job_done = false;            // 지시가 한 개만 원함 (one_cycle_per_command, 종류 지정) — PLACE 성공 → COMPLETE(success)
  DriveTarget drive_target = DriveTarget::NONE;  // DRIVE 의 목표
  bool hold = false;                // SEARCH: VLM 보류
  bool collected = false;           // 이 회차에서 하나 이상 수거함 (SEARCH 목표 없음 → success / no_target)
  RetryTarget retry_target = RetryTarget::SEARCH;  // FAIL·RETRY: Fail 이 정한 다시 할 Task (retry_policy)
  bool recover_before_error = false;  // FAIL: retry_target ERROR 인데 Recover 를 한 번 하고 ERROR (recover_before_error)
  bool holding = false;             // RETRY: Recover 뒤 실제로 들고 있나 (든 채 COMPLETE·SEARCH·PICK 로 가지 않는다)
};

struct TaskNext
{
  Mission mission = Mission::RUN;
  Task task = Task::SEARCH;         // mission == RUN 일 때만 뜻이 있음
  DriveTarget drive_target = DriveTarget::NONE;  // 다음 Task 가 DRIVE 일 때
  MissionResult result = MissionResult::NONE;  // mission == COMPLETE 일 때
};

// Task 결과 → 다음 (순수 함수).
//  SEARCH: 보류 → COMPLETE(hold), 목표 없음 → COMPLETE(success|no_target), 있음 → DRIVE(OBJECT).
//  DRIVE(OBJECT) → PICK, DRIVE(BIN) → PLACE. PICK → DRIVE(BIN).
//  PLACE → (job_done ? COMPLETE(success) : 한도 ? COMPLETE(cycle_limit) : SEARCH). 어느 Task 든 실패 → FAIL → RETRY.
//  FAIL → retry_target 이 ERROR 면 (recover_before_error ? RETRY (팔 안전 자세만) : ERROR), 아니면 RETRY.
//  RETRY 실패(팔 HOME 실패 등) → ERROR (사람 확인). RETRY 성공 → retry_target ERROR 면 ERROR,
//    빈손이면 (한도 ? COMPLETE(cycle_limit) : retry_target (SEARCH | PICK | PLACE | DRIVE_BIN → DRIVE(BIN))),
//    들고 있으면 한도와 무관하게 PLACE · DRIVE(BIN) 만 이어서 (든 채 COMPLETE 하지 않음), SEARCH · PICK 이면 ERROR.
TaskNext next_task(const TaskEnd & e);

// 새 지시로 회차를 시작할 수 있나: IDLE·COMPLETE 와 RETRY 실패 ERROR 는 가능, RUN·설정 오류 ERROR 는 불가
bool can_start(Mission m, bool config_error);

}  // namespace recycle_mission

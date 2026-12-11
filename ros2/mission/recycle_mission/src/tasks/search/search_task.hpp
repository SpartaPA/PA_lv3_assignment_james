// SearchTask (Task SEARCH): 전체 스캔으로 물체 위치를 대부분 알아 두고, 고른 대상 근처로 가서 한 번 더 본다.
//   0) 회차 첫 Search 이고 클래스 scan_items (도구 전체 스캔 물품, map) 가 있으면 SearchObject SEED 로 기억을 채우고 2) 로
//   1) 전체 스캔 (회차 첫 Search, 또는 기억한 대상을 다 쓴 뒤 — search_reuse=false 면 매번):
//      perception SearchObject PLAN 으로 joint1 각도 (경기장 모양, 실패하면 search_max·step 고정 간격) →
//      각도마다 control Drive(ARM_LOOK) 로 팔 joint1 방향과 관측 자세(q2~q4)를 바꾸고 SearchObject OBSERVE → 팔을 원래 자세로 → 원래 자세로 한 번
//      더 관측 (가까운 바닥). 차체는 돌지 않는다.
//   2) SELECT_TARGET: 기억(전체 스캔 관측 묶음)에서 고름 (규칙 또는 VLM 선택·보류). 수거를 마친 대상은 뺀다.
//   3) 근처 다시 보기 (local_search): Drive(VIEW) 로 대상을 [local_view_min_m, local_view_max_m] 에서 바라봄 →
//      팔 자세는 그대로 joint1 만 ±local_look_deg 로 SearchObject OBSERVE(local) → 팔 원래 자세로 →
//      SearchObject SELECT(local): 기억 위치 local_match_radius_m 안의 같은 종류로 위치를 고침.
//      없으면 그 기억을 빼고 2) 로 (기억이 다 떨어졌으면 지금 자리에서 1) 부터).
//   2') 다음 대상 쪽 보기 (look_next, 3) 대신): 앞 사이클 기억으로 고른 대상이면 (보통 수거함에 넣은 자리) 차체는 그대로
//      팔 joint1 만 대상 쪽으로 돌려 (둘러보기 자세) SearchObject OBSERVE(local) → 팔 원래 자세로 → SELECT(local) 로
//      위치를 고친다 (3) 과 같은 근처 묶음·선택). 없으면 그 기억을 빼고 2) 로. 거리·각도가 범위 밖이면 3) 또는 바로.
// 관측 병합·선택은 perception_master (SearchServer), 팔·바퀴는 control_master (DriveServer). Perception 은 Control 을
// 직접 부르지 않는다 — 이 Task 가 번갈아 부른다.
// 결과: 대상 고름 → OK (사이클 열림), 목표 없음 → OK(target_found=false), VLM 보류 → ABORT(HELD), 그 밖 → FAIL.
// 수거함 위치 준비는 IDLE→RUN 시작 처리 안 (MissionMaster::start_mission). bin_source live 에서 고른 대상의 수거함을
// 아직 못 봤으면 4) 수거함 찾으러 가기: 이미 본 수거함 앞에서 물러나 서서 (Nav2) 팔 둘러보기 → 다시 확인.
#pragma once

#include <std_srvs/srv/empty.hpp>

#include <chrono>
#include <vector>

#include "tasks/task_base.hpp"

namespace recycle_mission
{

class SearchTask : public TaskBase
{
public:
  using TaskBase::TaskBase;
  Task id() const override { return Task::SEARCH; }
  void cancel() override;

protected:
  void enter() override;
  std::optional<TaskResult> tick() override;

private:
  // 지금 기다리는 하위 Master 응답
  rclcpp::Client<std_srvs::srv::Empty>::SharedPtr reloc_;  // AMCL 재보정 (관측 직전)
  bool refine_skip_ = false;  // 이번 선택은 다시 보지 않음 (같은 물체 통신·주행 실패 재시도)
  bool view_mode_ = false;  // 관측 자리로 옮겨 안 본 방향을 관측 중 (끝나면 새 정보로 다시 고름)
  enum class Phase { SEED, PLAN, SCAN_LOOK, SCAN_OBSERVE, SELECT, VIEW, LOCAL_LOOK, LOCAL_OBSERVE, LOCAL_SELECT,
    BIN_DRIVE, BIN_LOOK, BIN_DWELL, VIEW_PLAN };

  bool start_seed();
  void start_viewpoint();  // 안 본 바닥·못 본 수거함 쪽 관측 자리 (perception VIEWPOINT)
  std::optional<TaskResult> after_viewpoint();
  void start_scan();
  void on_plan(const SearchObjectA::Result & r);
  void send_look(double joint1, bool keep_pose, bool restore, std::size_t pose_index = 0);
  void send_observe(bool reset, bool local);
  void begin_select();
  std::optional<TaskResult> on_select_result(const SearchObjectA::Result & r);
  // 다음 대상 쪽 보기 (look_next). 시작했으면 true
  bool start_look_next();
  void start_view();
  std::optional<TaskResult> step_view();
  void begin_local_select();
  std::optional<TaskResult> on_local_select_result(const SearchObjectA::Result & r);
  std::optional<TaskResult> step_look(Phase observe_phase, bool local);
  std::optional<TaskResult> step_observe(Phase look_phase, bool local);
  std::optional<TaskResult> select_and_finish(const recycle_interfaces::msg::ObjectTarget & t, unsigned clusters,
    const std::string & how);
  // 수거함 찾으러 가기: 고른 대상의 수거함이 없으면 이미 본 수거함 앞에서 둘러본다. 시작했으면 true
  bool start_bin_locate(const std::string & cls, std::string & why);
  std::optional<TaskResult> step_bin_locate();
  std::optional<TaskResult> finish_bin_locate();

  Phase phase_ = Phase::PLAN;
  std::vector<double> angles_;  // 지금 둘러보기의 joint1 각도 [rad] (전체 스캔 또는 근처)
  std::size_t index_ = 0;
  std::size_t look_pose_index_ = 0;
  bool restoring_ = false;      // 팔을 둘러보기 전 자세로 되돌리는 중
  bool rest_observed_ = false;  // 전체 스캔: 원래 자세로 돌아와 마지막 관측 중
  bool scanned_ = false;        // 이번 Search 에서 전체 스캔을 했다 (기억이 떨어져도 다시 하지 않음)
  bool initial_observe_pending_ = false;  // 중앙 이동 전, 현재 위치 정면 1회 관측
  bool reused_ = false;         // 이번 Search 는 앞 사이클 기억으로 시작했다 (다음 대상 쪽 보기 조건)
  bool looking_next_ = false;   // 지금 근처 둘러보기가 다음 대상 쪽 보기 (look_next) 다
  unsigned clusters_ = 0;       // 마지막 SELECT 결과의 관측 묶음 수
  Target mem_;                  // 기억에서 고른 대상 (근처 다시 보기 전)
  // 수거함 찾으러 가기 (대상을 고른 뒤 그 종류 수거함을 못 봤을 때). 끝나면 고른 대상으로 select_and_finish 를 다시
  bool bin_located_ = false;    // 이번 Search 에서 한 번만
  recycle_interfaces::msg::ObjectTarget pending_t_;
  unsigned pending_clusters_ = 0;
  std::string pending_how_;
  std::chrono::steady_clock::time_point dwell_until_;
};

}  // namespace recycle_mission

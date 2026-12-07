// SearchTask (Task SEARCH): 전체 스캔으로 물체 위치를 대부분 알아 두고, 고른 대상 근처로 가서 한 번 더 본다.
//   0) 회차 첫 Search 이고 클래스 scan_items (도구 전체 스캔 물품, map) 가 있으면 SearchObject SEED 로 기억을 채우고 2) 로
//   1) 전체 스캔 (회차 첫 Search, 또는 기억한 대상을 다 쓴 뒤 — search_reuse=false 면 매번):
//      perception SearchObject PLAN 으로 joint1 각도 (경기장 모양, 실패하면 search_max·step 고정 간격) →
//      각도마다 control Drive(ARM_LOOK) 로 팔 joint1 만 돌리고 SearchObject OBSERVE → 팔을 원래 자세로 → 원래 자세로 한 번
//      더 관측 (가까운 바닥). 차체는 돌지 않는다.
//   2) SELECT_TARGET: 기억(전체 스캔 관측 묶음)에서 고름 (규칙 또는 VLM 선택·보류). 수거를 마친 대상은 뺀다.
//   3) 근처 다시 보기 (local_search): Drive(VIEW) 로 대상을 [local_view_min_m, local_view_max_m] 에서 바라봄 →
//      팔 자세는 그대로 joint1 만 ±local_look_deg 로 SearchObject OBSERVE(local) → 팔 원래 자세로 →
//      SearchObject SELECT(local): 기억 위치 local_match_radius_m 안의 같은 종류로 위치를 고침.
//      없으면 그 기억을 빼고 2) 로 (기억이 다 떨어졌으면 지금 자리에서 1) 부터).
// 관측 병합·선택은 perception_master (SearchServer), 팔·바퀴는 control_master (DriveServer). Perception 은 Control 을
// 직접 부르지 않는다 — 이 Task 가 번갈아 부른다.
// 결과: 대상 고름 → OK (사이클 열림), 목표 없음 → OK(target_found=false), VLM 보류 → ABORT(HELD), 그 밖 → FAIL.
// 수거함 위치 준비는 Task 가 아니라 IDLE→RUN 시작 처리 안 (MissionMaster::start_mission).
#pragma once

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
  enum class Phase { SEED, PLAN, SCAN_LOOK, SCAN_OBSERVE, SELECT, VIEW, LOCAL_LOOK, LOCAL_OBSERVE, LOCAL_SELECT };

  bool start_seed();
  void start_scan();
  void on_plan(const SearchObjectA::Result & r);
  void send_look(double joint1, bool keep_pose, bool restore);
  void send_observe(bool reset, bool local);
  void begin_select();
  std::optional<TaskResult> on_select_result(const SearchObjectA::Result & r);
  void start_view();
  std::optional<TaskResult> step_view();
  void begin_local_select();
  std::optional<TaskResult> on_local_select_result(const SearchObjectA::Result & r);
  std::optional<TaskResult> step_look(Phase observe_phase, bool local);
  std::optional<TaskResult> step_observe(Phase look_phase, bool local);
  TaskResult select_and_finish(const recycle_interfaces::msg::ObjectTarget & t, unsigned clusters,
    const std::string & how);

  Phase phase_ = Phase::PLAN;
  std::vector<double> angles_;  // 지금 둘러보기의 joint1 각도 [rad] (전체 스캔 또는 근처)
  std::size_t index_ = 0;
  bool restoring_ = false;      // 팔을 둘러보기 전 자세로 되돌리는 중
  bool rest_observed_ = false;  // 전체 스캔: 원래 자세로 돌아와 마지막 관측 중
  bool scanned_ = false;        // 이번 Search 에서 전체 스캔을 했다 (기억이 떨어져도 다시 하지 않음)
  unsigned clusters_ = 0;       // 마지막 SELECT 결과의 관측 묶음 수
  Target mem_;                  // 기억에서 고른 대상 (근처 다시 보기 전)
};

}  // namespace recycle_mission

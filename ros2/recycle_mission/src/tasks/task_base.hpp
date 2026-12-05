// TaskBase (mission_master): 중위 Task 하나 (팀 설계 문서 4절). Task 마다 클래스 하나:
//   SearchTask · DriveTask · PickTask · PlaceTask · FailTask · RetryTask.
//   begin()  Task 에 들어감 (MissionMaster::enter_task). 바로 끝낼 일 (설정 누락 등) 은 end_later 로 → 다음 step()
//   step()   주기마다 (20 Hz). 끝나면 TaskResult (OK · FAIL · ABORT) → MissionMaster::finish 가 next_task 로 다음을 정한다
//   cancel() 이 Task 의 하위 Master goal 취소 (Task 끝·정지·E-stop·보류 때 MissionMaster 가 부른다)
// 공통 상태는 MissionContext (단일 소유자 MissionMaster) 로 받는다. Task 는 서로 직접 부르지 않는다.
#pragma once

#include <optional>
#include <utility>

#include "node/mission_context.hpp"

namespace recycle_mission
{

class TaskBase
{
public:
  explicit TaskBase(MissionContext & c) : c_(c) {}
  virtual ~TaskBase() = default;

  virtual Task id() const = 0;

  void begin()
  {
    pending_.reset();
    enter();
  }

  std::optional<TaskResult> step()
  {
    if (pending_) {
      auto r = std::move(pending_);
      pending_.reset();
      return r;
    }
    return tick();
  }

  virtual void cancel() {}

protected:
  virtual void enter() = 0;
  virtual std::optional<TaskResult> tick() = 0;
  // enter 안에서 바로 끝남 → 다음 step() 에서 돌려준다 (들어간 호출 안에서 전이하지 않음)
  void end_later(TaskResult r) { pending_ = std::move(r); }

  MissionContext & c_;

private:
  std::optional<TaskResult> pending_;
};

}  // namespace recycle_mission

// 회차(run) 기록: 지시 하나 = 회차 하나. 회차 ID 로 지시·VLM 원출력·상태 전이·개입·결과를 묶는다.
// project3overview 2-4 (시험·기록·안전 규칙), ⑨ 수동 개입, ⑩ 공정 지표, ⑪ bag 재현.
// ROS 의존 없음 (단위 시험 가능). mission_manager 는 이 클래스로 회차를 열고 닫고 JSON 줄을 받아 기록·발행만 한다.
#pragma once

#include <ctime>
#include <string>
#include <utility>
#include <vector>

namespace recycle_mission
{

// 회차 결과 (docs/mission_spec_v1 10절). 전체 공정 자율 성공률의 분자는 SUCCESS 이면서 개입이 없는 회차만.
//   SUCCESS     = 요청 대상을 모두 수거하고 새 관측으로 확인, 허용 재시도를 넘는 실패 없음
//   FAIL        = 자율 동작이 실패해 끝남 (남긴 대상, 재시도 초과, 복구 실패, 떨어뜨린 물품 다시 집기 실패 등)
//   UNCONFIRMED = 최종 관측을 못 해 (Place/CONFIRM_IN_BIN 프레임 부족·시간 초과) 완료를 판단할 수 없음
//   NO_TARGET   = 요청 대상을 하나도 찾지 못하고 끝남 (실패한 사이클도 없음)
//   ABORTED     = 사람이 멈춤 (/mission/stop, 사람이 보낸 /safety/estop) 또는 노드 종료
//   HOLD        = VLM 이 대상 선택 단계에서 보류 (모호·부재, 후속 동작 차단). VLM SelectTarget 이 쓴다
//   CYCLE_LIMIT = max_cycles 에 닿아 끝남 (남은 목표가 있을 수 있어 성공으로 세지 않는다)
enum class Outcome { SUCCESS, FAIL, UNCONFIRMED, NO_TARGET, ABORTED, HOLD, CYCLE_LIMIT };
const char * to_string(Outcome o);

// 회차가 어떻게 끝났는지 (mission_manager 의 종료 지점)
enum class RunEnd
{
  DONE,            // 더 할 목표 없음 (Search 가 목표를 못 찾음)
  CYCLE_LIMIT,     // max_cycles 에 닿아 끝남
  ABORTED,         // 사람이 멈춤 (/mission/stop, /safety/estop) 또는 노드 종료
  HELD,            // VLM 이 대상 선택에서 보류 (모호·부재) — VLM SelectTarget 용
  FAILED,          // 자율 동작 실패로 스스로 멈춤 (다시 집기 실패·시간 초과, 대상 지정 수거의 VLM 확인 불일치 등)
  RECOVER_FAILED,  // 복구 실패로 정지 (사람 확인 필요)
};

// 회차 동안의 사이클 집계
struct RunTally
{
  unsigned succeeded = 0;    // CONFIRM_IN_BIN 까지 확인한 사이클
  unsigned failed = 0;       // 실패한 사이클 (unconfirmed 포함)
  unsigned unconfirmed = 0;  // 그중 CONFIRM_IN_BIN 에서 관측을 못 해 실패한 사이클
  unsigned remaining = 0;    // 재시도 한도·갈 수 없음으로 수거하지 못하고 남긴 대상 수
  unsigned allowed_retries = 0;  // 성공으로 인정하는 실패 사이클 수 (미션 명세서의 허용 재시도. 기본 0)
};

// 종료 방식과 집계로 결과를 정한다. 순서:
//   ABORTED → ABORTED, HELD → HOLD, FAILED·RECOVER_FAILED → FAIL
//   CYCLE_LIMIT: 남긴 대상·허용 초과 실패가 있으면 FAIL, 아니면 CYCLE_LIMIT (성공 아님)
//   DONE: 남긴 대상 있음 → FAIL / 성공·실패 모두 0 → NO_TARGET / 관측 못 한 실패 말고 실패가 허용 초과 → FAIL
//         / 관측 못 한 사이클 있음 → UNCONFIRMED / 성공 0 → FAIL / 그 밖 → SUCCESS
Outcome decide_outcome(RunEnd how, const RunTally & t);

// 회차 조건. 실행 전에 정하고 (파라미터), 회차가 시작되면 바꾸지 않는다.
struct RunMeta
{
  std::string run_kind = "practice";     // practice | eval  (연습은 평가 지표에 넣지 않음)
  std::string test_type = "full";        // full | unit_vlm | unit_vla | unit_nav | unit_pick | unit_<기능>
  std::string env = "real";              // real | sim | offline
  std::string mission_version = "v1";    // 미션 명세서 버전 (조건을 바꾸면 새 버전)
  std::string input_source = "live_camera";  // live_camera | sim_camera | recorded | test_input
};

// 값 검사. 문제가 없으면 "", 있으면 사유.
std::string check_run_meta(const RunMeta & m);

// "<YYYYmmdd-HHMMSS>-<kind>-<n>" (현지 시각). 예: 20261202-141503-eval-3
std::string make_run_id(std::time_t wall, const std::string & kind, unsigned n);

// 지시 (회차를 시작한 초기 입력)
struct Instruction
{
  std::string text;            // 사람이 한 원문 (없으면 "")
  std::string interpretation;  // 명령 해석기(VLM) 원출력 (없으면 "")
  std::string source;          // /mission/collect | /mission/start
  std::vector<std::string> classes;   // 해석된 대상 종류 (비면 전부)
  std::vector<std::string> stations;  // 해석된 구역 (비면 전부)
  double received = 0.0;       // [s] 노드 시계. 대기열에 있다가 시작되면 시작 시각보다 이르다
};

// 사람 개입 (⑨). 회차 시작 후 사람이 지시를 다시 주거나 대상·위치를 바꾸면 자율 성공에서 뺀다.
struct Intervention
{
  double t = 0.0;              // [s] 노드 시계
  std::string wall;            // 현지 시각 ISO 문자열
  std::string kind;            // reinstruct | select_target | reposition_object | reposition_robot | manual_drive | manual_arm | other
  std::string reason;
  std::string state;           // 개입 때 미션 상태
};

// 개입 종류 검사. 문제가 없으면 "".
std::string check_intervention_kind(const std::string & kind);

// 회차 밖에서 받은 개입 (끝난 회차 뒤·첫 회차 전). run_id 는 "none", 직전 회차는 참고로만 (previous_run_id).
std::string orphan_intervention_json(const Intervention & iv, const std::string & previous_run_id);

// 회차 폴더 이름 (log_dir/<이것>/). 회차가 없으면 "no_run". '/'·'..' 로 밖에 쓰지 않게 거른다.
std::string run_dir_name(const std::string & run_id);

// 회차를 돌린 설정의 지문 (run_start 에 남김): 실제로 읽은 파라미터 파일의 sha256, 실효 파라미터 전체의 sha256,
// 소스 git commit. 나중에 "어느 설정·코드로 돌린 회차인가" 를 대조한다. 못 구하면 "unknown" (멈추지 않는다).
struct ParamFile
{
  std::string path;
  std::string sha256;  // 읽지 못하면 "unreadable"
};
struct ParamSnapshot
{
  std::vector<ParamFile> files;          // --params-file 로 받은 파일 (mission.yaml 등)
  std::string effective_sha256 = "unknown";  // 회차 시작 때 노드 파라미터 전체 (이름=값, 이름순)
  std::string git_commit = "unknown";    // git rev-parse HEAD
  std::string git_dirty = "unknown";     // clean | dirty | unknown
  std::string arena_polygon_sha256 = "unknown";  // vlm_select.arena.polygon 값의 sha256 (반사 필터 경기장)
};
std::string to_json(const ParamSnapshot & p);

// SHA-256 (16진 소문자 64자). 외부 라이브러리 없이.
std::string sha256_hex(const std::string & data);
// 파일 내용의 SHA-256. 읽지 못하면 "unreadable".
std::string sha256_file(const std::string & path);
// dir 이 든 git 저장소의 HEAD commit 과 수정 여부. git 이 없거나 저장소가 아니면 {"unknown","unknown"}.
std::pair<std::string, std::string> git_commit_of(const std::string & dir);

class RunRecorder
{
public:
  // 새 회차를 연다 (이전 회차가 열려 있으면 먼저 닫아야 한다). 회차 ID 를 돌려준다.
  const std::string & begin(const RunMeta & meta, const Instruction & ins, double now, std::time_t wall,
    const ParamSnapshot & params = ParamSnapshot{});
  // 회차를 닫는다. 열린 회차가 없으면 아무것도 하지 않고 false.
  bool end(Outcome o, const std::string & stage, const std::string & reason, double now, std::time_t wall,
    unsigned cycles, unsigned succeeded, unsigned failed);
  // 열린 회차에 개입을 더한다. 열린 회차가 없으면 false (끝난 회차에 넣지 않는다).
  bool add_intervention(const Intervention & iv);
  // 노드가 끝날 때 열린 회차를 aborted (node_shutdown) 로 닫는다. 닫았으면 run_end JSON, 열린 회차가 없으면 "".
  std::string close_on_shutdown(const std::string & state, double now, std::time_t wall, unsigned cycles,
    unsigned succeeded, unsigned failed);

  bool active() const { return active_; }
  // 마지막 회차 ID (닫힌 뒤에도 남는다. 아직 없으면 "")
  const std::string & run_id() const { return run_id_; }
  const RunMeta & meta() const { return meta_; }
  const Instruction & instruction() const { return ins_; }
  // 닫힌 회차의 결과 (열려 있으면 "")
  std::string outcome_str() const { return active_ || run_id_.empty() ? "" : to_string(outcome_); }
  Outcome outcome() const { return outcome_; }
  const std::vector<Intervention> & interventions() const { return interventions_; }
  bool autonomous() const { return interventions_.empty(); }
  // 자율 성공 (⑩ 분자): 결과 SUCCESS 이고 개입 없음
  bool autonomous_success() const { return !active_ && outcome_ == Outcome::SUCCESS && autonomous(); }
  unsigned count() const { return n_; }

  // JSON 한 줄 (기록 파일·/mission/run_log 에 그대로)
  std::string start_json() const;        // {"type":"run_start",...}
  std::string end_json() const;          // {"type":"run_end",...}
  std::string instruction_json() const;  // /mission/instruction 용
  std::string intervention_json(const Intervention & iv) const;  // {"type":"intervention",...}

private:
  std::string meta_fields() const;  // "run_id":..,"run_kind":.. (앞뒤 중괄호 없음)

  unsigned n_ = 0;
  bool active_ = false;
  std::string run_id_;
  RunMeta meta_;
  Instruction ins_;
  ParamSnapshot params_;
  double start_ = 0.0, end_ = 0.0;
  std::string wall_start_, wall_end_;
  Outcome outcome_ = Outcome::UNCONFIRMED;
  std::string fail_stage_, reason_;
  unsigned cycles_ = 0, succeeded_ = 0, failed_ = 0;
  std::vector<Intervention> interventions_;
};

// 현지 시각 ISO 8601 (초 단위, 시간대 포함). 예: 2026-12-02T14:15:03+0900
std::string wall_iso(std::time_t t);

}  // namespace recycle_mission

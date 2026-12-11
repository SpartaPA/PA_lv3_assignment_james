// 기록한 팔 자세와 동작 순서를 YAML 파일로 읽고 쓴다.
//
// 파일 형식 (예)
//   poses:                       # 이름: [joint1, joint2, joint3, joint4] (rad)
//     carry: [0.0, -1.0, 0.7, 0.3]
//   sequences:                   # 이름: [단계, ...]  단계 = 자세 이름, open(그리퍼 열기), close(그리퍼 닫기)
//     pick_lying: [open, above_lying, grasp_lying, close, carry]
//
// sequences 는 사람이 파일에서 직접 쓴다. 자세를 저장하면 파일을 다시 쓰므로 주석은 사라진다.
#pragma once

#include <map>
#include <optional>
#include <string>
#include <vector>

#include "recycle_solo/arm_client.hpp"

namespace recycle_solo
{

class PoseStore
{
public:
  // 파일이 있으면 읽는다. 없으면 빈 상태로 시작한다
  explicit PoseStore(std::string path);

  // 파일을 다시 읽는다 (사람이 sequences 를 고친 뒤). 실패하면 false, 이전 내용 유지
  bool reload();
  // 지금 내용을 파일에 쓴다
  bool save() const;

  std::optional<ArmJoints> pose(const std::string & name) const;
  void setPose(const std::string & name, const ArmJoints & joints);
  std::optional<std::vector<std::string>> sequence(const std::string & name) const;

  std::vector<std::string> poseNames() const;
  std::vector<std::string> sequenceNames() const;
  const std::string & path() const {return path_;}

private:
  std::string path_;
  std::map<std::string, ArmJoints> poses_;
  std::map<std::string, std::vector<std::string>> sequences_;
};

}  // namespace recycle_solo

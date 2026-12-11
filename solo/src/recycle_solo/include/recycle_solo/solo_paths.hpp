// solo 작업 공간 위치 (data/, scripts/ 가 있는 곳).
// scripts/env.bash 가 SOLO_WS 를 자기 위치로 정해 준다:
//   ~/recycle_solo_ws 에서 source 하면 ~/recycle_solo_ws, 팀 저장소 solo/ 에서 source 하면 <팀 저장소>/solo.
// SOLO_WS 가 없으면 예전처럼 ~/recycle_solo_ws.
#pragma once

#include <cstdlib>
#include <string>

namespace recycle_solo
{

inline std::string solo_ws()
{
  const char * ws = std::getenv("SOLO_WS");
  if (ws != nullptr && ws[0] != '\0') {return ws;}
  const char * home = std::getenv("HOME");
  return std::string(home != nullptr ? home : "") + "/recycle_solo_ws";
}

}  // namespace recycle_solo

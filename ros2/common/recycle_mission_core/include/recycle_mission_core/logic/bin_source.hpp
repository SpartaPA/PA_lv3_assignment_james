// 수거함 위치 출처 (2026-12-07). bin_source: live 면 수거함 AprilTag 관측 (/recycle/bins) 으로 클래스 bin_pose 를 정한다.
// 수거함은 사람이 옮기지 않는 한 그대로다: 관측 노드(bin_tags)가 한 번 잡은 위치를 고정해 두고 옮겨진 증거가 쌓일 때만
// 바꾼다. 여기서는 "언제 관측한 값을 쓸 것인가" 만 정한다 (ROS 를 모른다, 시각은 초).
//   회차 시작: max_age_s 안에 관측된 수거함 → 관측값, 아니면 fallback 이면 yaml (오래된 값임을 기록), 아니면 비움
//   회차 중: 새 관측이 오면 바로 갱신
#pragma once

#include <cmath>
#include <cstdio>
#include <optional>
#include <string>
#include <vector>

namespace recycle_mission
{

struct LiveBin
{
  double x = 0.0;        // 수거함 가운데 (map)
  double y = 0.0;
  double facing = 0.0;   // 가운데에서 입구 쪽 방향 [rad]
  double stamp_s = 0.0;  // 마지막 관측 시각
  int n = 0;             // 추정에 쓴 관측 수
  double near_m = 0.0;   // 가장 가까이서 본 거리
  std::string label;     // tag32 등
};

struct BinPoses
{
  std::vector<double> pose;      // [x, y, yaw] 수거함 앞 bin_front_m 에서 수거함을 봄 (비면 모름)
  std::vector<double> approach;  // [x, y, yaw] bin_standoff_m (Nav2 목표)
  std::string origin;            // 로그용: 어디서 온 값인지
};

inline double bin_wrap(double a) {return std::atan2(std::sin(a), std::cos(a));}

// 관측 → 로봇이 설 자세 (가운데에서 입구 방향으로 dist, 수거함을 바라봄)
inline std::vector<double> pose_in_front(const LiveBin & b, double dist)
{
  return {b.x + dist * std::cos(b.facing), b.y + dist * std::sin(b.facing), bin_wrap(b.facing + M_PI)};
}

inline BinPoses live_poses(const LiveBin & b, double front_m, double standoff_m, double now_s)
{
  char buf[160];
  std::snprintf(buf, sizeof(buf), "관측 %s %d 회, %.0f s 전, 가장 가까이 %.2f m", b.label.c_str(), b.n,
    now_s - b.stamp_s, b.near_m);
  return {pose_in_front(b, front_m), pose_in_front(b, standoff_m), buf};
}

// 회차 시작 때 한 종류의 수거함 자세를 고른다
inline BinPoses choose_bin(const std::optional<LiveBin> & live, const std::vector<double> & yaml_pose,
  const std::vector<double> & yaml_approach, double now_s, double max_age_s, bool yaml_fallback,
  double front_m, double standoff_m)
{
  if (live && now_s - live->stamp_s <= max_age_s) {
    return live_poses(*live, front_m, standoff_m, now_s);
  }
  std::string why = live ? "마지막 관측이 " + std::to_string(static_cast<int>(now_s - live->stamp_s)) + " s 전 (오래됨)"
                         : "이번 실행에서 태그를 아직 못 봄";
  if (yaml_fallback && yaml_pose.size() == 3) {
    return {yaml_pose, yaml_approach, "yaml 미리 잰 값 — " + why + " (관측되면 바로 바뀜)"};
  }
  return {{}, {}, "없음 — " + why + (yaml_fallback ? " · yaml 값도 없음" : " · yaml 대체 안 함 (bin_yaml_fallback false)")};
}

}  // namespace recycle_mission
